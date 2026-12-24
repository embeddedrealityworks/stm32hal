// I2C v2 (TIMINGR/ISR) on mock registers, as I2C1. Hooks play a bus with one
// device at 0x19 that answers reads with 0x33, 0x34...: START sets TXIS or
// RXNE, the last byte TC or (AUTOEND) STOPF, other addresses NACK.
#include <hal/platform/i2c.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
using i2c_t = hal::i2c_controller<mcu::i2c1>;
using fast_t =
  hal::i2c_controller<mcu::i2c1, hal::i2c_config{.max_speed = 1 * MHz}>;
constexpr i2c_t bus{};
static_assert(hal::i2c_driver<i2c_t>);
static_assert(fast_t::speed == 400'000); // the fastest it does under 1 MHz
static_assert(
  std::derived_from<i2c_t, hal::ip::i2c_v2<mcu::i2c1, hal::i2c_config{}>>);

// TIMINGR from the kernel clock: the reference manuals' tables (RM0316, RM0351)
// where they give one, and no value below the minimum clock for the speed.
static_assert(hal::ip::i2c_v2_timing(8'000'000, 100'000) == 0x1042'0F13U);
static_assert(hal::ip::i2c_v2_timing(8'000'000, 400'000) == 0x0031'0309U);
static_assert(hal::ip::i2c_v2_timing(16'000'000, 100'000) == 0x3042'0F13U);
static_assert(hal::ip::i2c_v2_timing(48'000'000, 100'000) == 0xB042'0F13U);
static_assert(hal::ip::i2c_v2_timing(48'000'000, 400'000) >> 28U ==
              5); // RM0351: PRESC 5
static_assert(hal::ip::i2c_v2_timing(4'000'000, 400'000) == 0);
static_assert(hal::ip::i2c_v2_timing(170'000'000, 400'000) != 0);

// F0 has one I2C1 interrupt for events and errors, F3 two; hal::interrupts
// takes the repeated IRQ once.
#ifdef HOST_FAMILY_F0
static_assert(not i2c_t::split and std::same_as<i2c_t::ev_irq, i2c_t::er_irq>);
static_assert(std::same_as<hal::interrupts<i2c_t::ev_irq, i2c_t::er_irq>,
                           hal::interrupts_of<i2c_t::ev_irq>>);
#else
static_assert(i2c_t::split and
              hal::device_irq<"i2c1_er"> != hal::device_irq<"i2c1_ev">);
#endif

auto addr(auto reg) {
  return mock::address(mcu::i2c1, reg);
}

constexpr std::uint32_t txis = 1U << 1U, rxne = 1U << 2U, nackf = 1U << 4U,
                        stopf = 1U << 5U, tc = 1U << 6U;
constexpr std::uint32_t start_bit = 1U << 13U;
constexpr std::uint8_t  device    = 0x19;

std::vector<std::uint8_t>  sent;
std::uint32_t              left    = 0;
bool                       autoend = false;
std::vector<std::uint32_t> starts; // CR2 at each START

void hardware() {
  mock::reset();
  sent.clear();
  starts.clear();
  auto &isr                     = mock::regs[addr("isr"_r)];
  mock::on_store[addr("cr2"_r)] = [&isr](std::uint32_t &cr2) {
    if ((cr2 & (1U << 13U)) == 0) {
      return;
    }
    starts.push_back(cr2);
    cr2     &= ~(1U << 13U); // START clears once the address is out
    left     = (cr2 >> 16U) & 0xFFU;
    autoend  = (cr2 & (1U << 25U)) != 0;
    isr     &= ~(txis | rxne | tc);
    if (((cr2 >> 1U) & 0x7FU) != device) {
      isr |= nackf | stopf; // NACK: the hardware sends a STOP
    } else if ((cr2 & (1U << 10U)) != 0) {
      isr                        |= rxne;
      mock::regs[addr("rxdr"_r)]  = 0x33;
    } else {
      isr |= left == 0 ? (autoend ? stopf : tc) : txis;
    }
  };
  mock::on_store[addr("txdr"_r)] = [&isr](std::uint32_t &b) {
    sent.push_back(static_cast<std::uint8_t>(b));
    if (--left == 0) {
      isr = (isr & ~txis) | (autoend ? stopf : tc);
    }
  };
  mock::on_load[addr("rxdr"_r)] =
    [&isr, next = std::uint32_t{0x34}](
      std::uint32_t
        &b) mutable { // runs after the value is read: sets the next one
      b = next++;
      if (--left == 0) {
        isr = (isr & ~rxne) | (autoend ? stopf : tc);
      }
    };
  mock::on_store[addr("icr"_r)] = [&isr](std::uint32_t &icr) {
    isr &= ~icr;
  };
}

// Events with CR1's enables at the flags' own bits, except TCIE (6), STOPIE
// (5), NACKIE (4).
auto raised() -> bool {
  return (mock::regs[addr("cr1"_r)] & mock::regs[addr("isr"_r)] &
          (txis | rxne | nackf | stopf | tc)) != 0;
}

auto finish(auto s) -> outcome {
  return run(std::move(s), raised, [] {
    i2c_t::on_ev_irq();
  });
}

auto irqs_off() -> bool {
  return mock::regs[addr("cr1"_r)] == 1U;
} // PE alone
} // namespace

auto main() -> int {
  "init: TIMINGR for 8 MHz from the reference manual, enabled"_test = [] {
    hardware();
    i2c_t::init();
    expect(mock::regs[addr("timingr"_r)] == 0x1042'0F13U);
    expect((mock::regs[addr("cr1"_r)] & 1U) == 1U); // PE
    fast_t::init();
    expect(mock::regs[addr("timingr"_r)] == 0x0031'0309U);
  };

  "write: address, count and AUTOEND in CR2, the bytes in TXDR"_test = [] {
    hardware();
    std::array const tx{std::byte{0x20}, std::byte{0x57}};
    expect(finish(bus.write(device, tx)).ok());
    expect(starts.size() == 1U and starts[0] == ((device << 1U) | start_bit |
                                                 (2U << 16U) | (1U << 25U)));
    expect(sent == std::vector<std::uint8_t>{0x20, 0x57} and irqs_off());
  };

  "write then read: no AUTOEND, then a repeated START to read"_test = [] {
    hardware();
    std::array const         tx{std::byte{0x0F}};
    std::array<std::byte, 3> rx{};
    expect(finish(bus.write_read(device, tx, rx)).ok());
    expect(starts.size() == 2U);
    expect((starts[0] & (1U << 25U)) == 0U); // TC, not STOP, after the write
    expect(starts[1] == ((device << 1U) | (1U << 10U) | start_bit |
                         (3U << 16U) | (1U << 25U)));
    expect(rx ==
             std::array{std::byte{0x33}, std::byte{0x34}, std::byte{0x35}} and
           irqs_off());
  };

  "read alone: one START"_test = [] {
    hardware();
    std::array<std::byte, 2> rx{};
    expect(finish(bus.read(device, rx)).ok());
    expect(starts.size() == 1U and rx[1] == std::byte{0x34});
  };

  "probe: an empty write; a missing device NACKs and the flags clear"_test =
    [] {
      hardware();
      expect(finish(bus.probe(device)).ok());
      expect(finish(bus.probe(0x50)).error == hal::Error::nack);
      expect((mock::regs[addr("isr"_r)] & (nackf | stopf)) == 0U and
             irqs_off());
    };

  "a bus error ends it"_test = [] {
    hardware();
    std::array const tx{std::byte{9}};
    outcome          out;
    start(bus.write(device, tx), out);
    mock::regs[addr("isr"_r)] |= 1U << 8U; // BERR
    i2c_t::on_er_irq();
    expect(out.error == hal::Error::bus and irqs_off());
  };

  "a busy bus, and more than 255 bytes, fail at once"_test = [] {
    hardware();
    std::array<std::byte, 256> const big{};
    outcome                          out;
    start(bus.write(device, big), out);
    expect(out.error == hal::Error::bus and starts.empty());
    outcome busy;
    mock::regs[addr("isr"_r)] = 1U << 15U;
    start(bus.probe(device), busy);
    expect(busy.error == hal::Error::bus and starts.empty());
  };

  "stopped: PE off and on, the interrupts off"_test = [] {
    hardware();
    std::array<std::byte, 2> rx{};
    outcome                  out;
    stoppable                op{bus.read(device, rx), out};
    op.stop();
    expect(out.stopped and irqs_off());
  };
}
