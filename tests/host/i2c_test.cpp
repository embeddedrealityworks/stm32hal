// I2C v1 (SR1/SR2) on mock registers, as I2C1. Hooks play a bus with one
// device at 0x50: START sets SB, the address byte sets ADDR (AF for an absent
// device), a write's bytes set TXE and BTF, a read gives 1, 2, 3...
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
using bus_t = hal::i2c_controller<mcu::i2c1, {.max_speed = 400 * kHz}>;
constexpr bus_t bus{};
static_assert(hal::i2c_driver<bus_t>);

auto reg(auto r) -> std::uint32_t & {
  return mock::regs[mock::address(mcu::i2c1, r)];
}

constexpr std::uint32_t start_bit = 1U << 8, stop_bit = 1U << 9, ack = 1U << 10,
                        pos = 1U << 11;
constexpr std::uint32_t sb = 1, addr = 1U << 1, btf = 1U << 2, rxne = 1U << 6,
                        txe = 1U << 7, berr = 1U << 8, arlo = 1U << 9,
                        af      = 1U << 10;
constexpr std::uint32_t iterren = 1U << 8, itevten = 1U << 9,
                        itbufen = 1U << 10;

struct model {
  std::vector<std::uint8_t>  sent;        // DR stores: addresses and data
  std::uint8_t               next    = 1; // the byte in DR for the next read
  bool                       reading = false;
  std::vector<std::uint32_t> acks; // CR1 at each byte read
  int                        stops = 0;
} chip;

void hardware(std::uint8_t present = 0x50) {
  mock::reset();
  chip                                              = {};
  mock::on_store[mock::address(mcu::i2c1, "cr1"_r)] = [](std::uint32_t &cr1) {
    if ((cr1 & start_bit) != 0) {
      cr1          &= ~start_bit;
      reg("sr1"_r)  = sb;
    }
    if ((cr1 & stop_bit) != 0) {
      cr1 &= ~stop_bit; // the STOP is out at once
      ++chip.stops;
    }
  };
  mock::on_store[mock::address(mcu::i2c1, "dr"_r)] =
    [present](std::uint32_t &dr) {
      chip.sent.push_back(static_cast<std::uint8_t>(dr));
      auto &sr1 = reg("sr1"_r);
      if ((sr1 & sb) != 0) {
        chip.reading = (dr & 1U) != 0;
        sr1          = (dr >> 1U) == present ? addr : af;
        dr           = chip.next;
      } else {
        sr1 = txe | btf;
      }
    };
  // SR1 then SR2 clears ADDR; then TXE, or the first two bytes received.
  mock::on_load[mock::address(mcu::i2c1, "sr2"_r)] = [](std::uint32_t &) {
    if ((reg("sr1"_r) & addr) != 0) {
      reg("sr1"_r) = chip.reading ? rxne | btf : txe;
    }
  };
  mock::on_load[mock::address(mcu::i2c1, "dr"_r)] = [](std::uint32_t &dr) {
    chip.acks.push_back(reg("cr1"_r) & ack);
    dr = ++chip.next;
  };
}

// The interrupts the flags and CR2 raise now.
auto raised() -> bool {
  auto const cr2 = reg("cr2"_r), sr1 = reg("sr1"_r);
  return ((cr2 & iterren) != 0 and (sr1 & (af | berr | arlo)) != 0) or
         ((cr2 & itevten) != 0 and
          ((sr1 & (sb | addr | btf)) != 0 or
           ((cr2 & itbufen) != 0 and (sr1 & (txe | rxne)) != 0)));
}

void isr() {
  if ((reg("sr1"_r) & (af | berr | arlo)) != 0) {
    bus_t::on_er_irq();
  } else {
    bus_t::on_ev_irq();
  }
}

auto finish(auto s) -> outcome {
  return run(std::move(s), raised, isr);
}

auto irqs_off() -> bool {
  return (reg("cr2"_r) & (iterren | itevten | itbufen)) == 0;
}

template <std::size_t N>
constexpr auto counted = [] {
  std::array<std::byte, N> a{};
  for (std::size_t i = 0; i < N; ++i) {
    a[i] = static_cast<std::byte>(i + 1);
  }
  return a;
}();

template <std::size_t N>
void read_n() {
  hardware();
  std::array<std::byte, N> rx{};
  expect(finish(bus.read(0x50, rx)).ok()) << N;
  expect(rx == counted<N>) << N;
  expect(chip.sent == std::vector<std::uint8_t>{0xA1} and chip.stops == 1 and
         irqs_off())
    << N;
  expect((reg("cr1"_r) & pos) == 0U);
}
} // namespace

auto main() -> int {
  "init: at most 400 kHz fast mode from the APB1 clock"_test = [] {
    hardware();
    bus_t::init();
    expect(bus_t::fast and bus_t::clk / (3 * bus_t::ccr) <= 400'000U);
    expect(reg("ccr"_r) == (1U << 15U | bus_t::ccr));
    expect((reg("cr1"_r) & 1U) == 1U); // PE
  };

  "write: address, data, STOP"_test = [] {
    hardware();
    std::array const tx{std::byte{0x10}, std::byte{0x20}};
    expect(finish(bus.write(0x50, tx)).ok());
    expect(chip.sent == std::vector<std::uint8_t>{0xA0, 0x10, 0x20});
    expect(chip.stops == 1 and irqs_off());
  };

  "read of 1, 2, 3, 4 and 9 bytes: in order, one STOP"_test = [] {
    read_n<1>();
    read_n<2>();
    read_n<3>();
    read_n<4>();
    read_n<9>();
  };

  "read: ACK is off for the last two bytes taken"_test = [] {
    hardware();
    std::array<std::byte, 5> rx{};
    expect(finish(bus.read(0x50, rx)).ok());
    expect(chip.acks == std::vector<std::uint32_t>{ack, ack, 0, 0, 0});
  };

  "write_read: a repeated START, no STOP between"_test = [] {
    hardware();
    std::array const         tx{std::byte{0xD0}};
    std::array<std::byte, 4> rx{};
    expect(finish(bus.write_read(0x50, tx, rx)).ok());
    expect(chip.sent == std::vector<std::uint8_t>{0xA0, 0xD0, 0xA1});
    expect(rx == counted<4> and chip.stops == 1);
  };

  "probe, and a NACK with its STOP"_test = [] {
    hardware();
    expect(finish(bus.probe(0x50)).ok());
    auto const out = finish(bus.probe(0x23));
    expect(out.error == hal::Error::nack and chip.stops == 2 and irqs_off());
  };

  "read_register completes with the value"_test = [] {
    hardware();
    std::byte value{};
    expect(finish(bus.read_register(0x50, std::byte{0x0F}) |
                  async::then([&](std::byte b) {
                    value = b;
                  }))
             .ok());
    expect(value == std::byte{1});
  };

  "lost arbitration: no STOP, the bus is the other controller's"_test = [] {
    hardware();
    std::array const tx{std::byte{1}};
    outcome          out;
    start(bus.write(0x50, tx), out);
    reg("sr1"_r) = arlo;
    bus_t::on_er_irq();
    expect(out.error == hal::Error::arbitration and chip.stops == 0);
  };

  "a bus held busy fails without a START"_test = [] {
    hardware();
    reg("sr2"_r) = 1U << 1U; // BUSY
    std::array const tx{std::byte{0}};
    outcome          out;
    start(bus.write(0x50, tx), out);
    expect(out.error == hal::Error::bus and chip.sent.empty());
  };

  "stopped: the peripheral is reset, a late interrupt touches nothing"_test =
    [] {
      hardware();
      bus_t::init();
      std::array<std::byte, 4> rx{};
      outcome                  out;
      stoppable                op{bus.read(0x50, rx), out};
      isr(); // the address is out
      mock::log.clear();
      op.stop();
      expect(out.stopped);
      bool reset = false;
      for (auto const &e : mock::log) {
        reset = reset or
                (e.store and e.address == mock::address(mcu::i2c1, "cr1"_r) and
                 (e.value >> 15U) == 1U);
      }
      expect(reset); // SWRST, which clears the interrupt enables too
    };
}
