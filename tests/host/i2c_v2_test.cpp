// I2C v2 (TIMINGR/ISR) on mock registers, as I2C1. Hooks play a bus with one
// device at 0x19 that answers reads with 0x33: START sets TXIS or RXNE, the
// last TXDR byte TC or (AUTOEND) STOPF, other addresses NACK.
#include <hal/platform/i2c.hpp>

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
using i2c_t = hal::i2c<mcu::i2c1>;
using fast_t = hal::i2c<mcu::i2c1, hal::i2c_config{.speed = 400 * kHz}>;
constexpr i2c_t i2c{};
static_assert(std::derived_from<i2c_t, hal::ip::i2c_v2<mcu::i2c1, hal::i2c_config{}>>);

// TIMINGR from the kernel clock: the reference manuals' tables (RM0316, RM0351)
// where they give one, and no value below the minimum clock for the speed.
static_assert(hal::ip::i2c_v2_timing(8'000'000, 100'000) == 0x1042'0F13U);
static_assert(hal::ip::i2c_v2_timing(8'000'000, 400'000) == 0x0031'0309U);
static_assert(hal::ip::i2c_v2_timing(16'000'000, 100'000) == 0x3042'0F13U);
static_assert(hal::ip::i2c_v2_timing(48'000'000, 100'000) == 0xB042'0F13U);
static_assert(hal::ip::i2c_v2_timing(48'000'000, 400'000) >> 28U == 5); // RM0351: PRESC 5
static_assert(hal::ip::i2c_v2_timing(4'000'000, 400'000) == 0);
static_assert(hal::ip::i2c_v2_timing(170'000'000, 400'000) != 0);

// F0 has one I2C1 interrupt for events and errors, F3 two; hal::interrupts
// takes the repeated IRQ once.
#ifdef HOST_FAMILY_F0
static_assert(not i2c_t::split and std::same_as<i2c_t::ev_irq, i2c_t::er_irq>);
static_assert(std::same_as<hal::interrupts<i2c_t::ev_irq, i2c_t::er_irq>, hal::interrupts_of<i2c_t::ev_irq>>);
#else
static_assert(i2c_t::split and hal::device_irq<"i2c1_er"> != hal::device_irq<"i2c1_ev">);
#endif

auto addr(auto reg) { return mock::address(mcu::i2c1, reg); }

constexpr std::uint32_t txis = 1U << 1U, rxne = 1U << 2U, nackf = 1U << 4U,
                        stopf = 1U << 5U, tc = 1U << 6U;
constexpr std::uint32_t start = 1U << 13U;
constexpr std::uint8_t  device = 0x19;

std::vector<std::uint8_t> sent;
std::uint32_t             left    = 0;
bool                      autoend = false;
std::vector<std::uint32_t> starts; // CR2 at each START

void hardware() {
  mock::reset();
  sent.clear();
  starts.clear();
  auto &isr = mock::regs[addr("isr"_r)];
  mock::on_store[addr("cr2"_r)] = [&isr](std::uint32_t &cr2) {
    if ((cr2 & (1U << 13U)) == 0) {
      return;
    }
    starts.push_back(cr2);
    cr2 &= ~(1U << 13U); // START clears once the address is out
    left    = (cr2 >> 16U) & 0xFFU;
    autoend = (cr2 & (1U << 25U)) != 0;
    isr &= ~(txis | rxne | tc);
    if (((cr2 >> 1U) & 0x7FU) != device) {
      isr |= nackf | stopf; // NACK: the hardware sends a STOP
    } else if ((cr2 & (1U << 10U)) != 0) {
      isr |= rxne | stopf;
      mock::regs[addr("rxdr"_r)] = 0x33;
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
  mock::on_store[addr("icr"_r)] = [&isr](std::uint32_t &icr) { isr &= ~icr; };
}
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
    std::array<std::uint8_t, 2> const tx{0x20, 0x57};
    expect(i2c.write(device, tx, 2 * ms).has_value());
    expect(starts.size() == 1U and starts[0] == ((device << 1U) | start | (2U << 16U) | (1U << 25U)));
    expect(sent == std::vector<std::uint8_t>{0x20, 0x57});
  };

  "write then read: no AUTOEND, then a repeated START to read"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> const tx{0x0F};
    std::array<std::uint8_t, 1>       rx{};
    expect(i2c.write_read(device, tx, rx, 2 * ms).has_value());
    expect(starts.size() == 2U);
    expect((starts[0] & (1U << 25U)) == 0U); // TC, not STOP, after the write
    expect(starts[1] == ((device << 1U) | (1U << 10U) | start | (1U << 16U) | (1U << 25U)));
    expect(rx[0] == 0x33);
  };

  "probe: an empty write; a missing device NACKs and the flags clear"_test = [] {
    hardware();
    expect(i2c.probe(device, 2 * ms).has_value());
    expect(not i2c.probe(0x50, 2 * ms).has_value());
    expect((mock::regs[addr("isr"_r)] & (nackf | stopf)) == 0U);
    std::array<std::uint8_t, 1> const tx{0};
    auto const r = i2c.write(0x50, tx, 2 * ms);
    expect(not r and r.error() == hal::Error::nack);
  };

  // The ISR runs until the hardware model reports STOPF.
  auto run_async = [](std::uint8_t to, std::span<std::uint8_t const> tx) {
    i2c_t::begin_write(to, tx);
    for (int n = 0; n < 10 and (mock::regs[addr("cr1"_r)] & (1U << 5U)) != 0; ++n) {
      i2c_t::on_ev_irq();
    }
    return std::pair{hal::detail::i2c_failed<i2c_t::tx_trigger>, hal::detail::i2c_error<i2c_t::tx_trigger>};
  };

  "async write: interrupts on, TXIS feeds TXDR, STOPF ends it"_test = [&] {
    hardware();
    std::array<std::uint8_t, 3> const tx{1, 2, 3};
    i2c_t::begin_write(device, tx);
    expect(mock::regs[addr("cr1"_r)] == (1U | 1U << 1U | 1U << 4U | 1U << 5U | 1U << 7U));
    hardware();
    auto const [failed, e] = run_async(device, tx);
    expect(not failed);
    expect(sent == std::vector<std::uint8_t>{1, 2, 3});
    expect(starts.size() == 1U and (starts[0] & (1U << 25U)) != 0U); // AUTOEND
    expect(mock::regs[addr("cr1"_r)] == 1U);                         // interrupts off again
  };

  "async write: a NACK, then the STOP"_test = [&] {
    hardware();
    std::array<std::uint8_t, 1> const tx{9};
    auto const [failed, e] = run_async(0x50, tx);
    expect(failed and e == hal::Error::nack);
    expect((mock::regs[addr("isr"_r)] & (nackf | stopf)) == 0U);
  };

  "async write: a bus error ends it"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> const tx{9};
    i2c_t::begin_write(device, tx);
    mock::regs[addr("isr"_r)] |= 1U << 8U; // BERR
    i2c_t::on_er_irq();
    expect(hal::detail::i2c_failed<i2c_t::tx_trigger> and
           hal::detail::i2c_error<i2c_t::tx_trigger> == hal::Error::bus);
    expect(mock::regs[addr("cr1"_r)] == 1U);
  };
}
