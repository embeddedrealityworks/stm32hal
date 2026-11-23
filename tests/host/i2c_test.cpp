// I2C1 on mock registers. Hooks play the hardware: START sets SB, the
// address byte sets ADDR (AF for an absent device), data always flows.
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

namespace {
constexpr hal::i2c<mcu::i2c1, {.speed = 400 * kHz}> i2c{};

auto addr(auto reg) {
  return mock::address(mcu::i2c1, reg);
}

constexpr std::uint32_t start = 1U << 8U, stop = 1U << 9U, ack = 1U << 10U;

void hardware(std::uint8_t present = 0x50) {
  mock::reset();
  mock::regs[addr("sr1"_r)]     = 0xC4; // TXE RXNE BTF
  mock::regs[addr("dr"_r)]      = 0x5A; // every byte read
  mock::on_store[addr("cr1"_r)] = [](std::uint32_t &cr1) {
    if ((cr1 & start) != 0) {
      mock::regs[addr("sr1"_r)] |= 1U; // SB
      cr1                       &= ~start;
    }
  };
  mock::on_store[addr("dr"_r)] = [present](std::uint32_t &dr) {
    auto &sr1 = mock::regs[addr("sr1"_r)];
    if ((sr1 & 1U) != 0) {
      sr1 &= ~1U;
      sr1 |= (dr >> 1U) == present ? 1U << 1U   // ADDR
                                   : 1U << 10U; // AF
    }
    dr = 0x5A; // DR reads give received data, not what was written
  };
}

auto stores(auto reg) {
  std::vector<std::uint32_t> v;
  for (auto const &e : mock::log) {
    if (e.store and e.address == addr(reg)) {
      v.push_back(e.value);
    }
  }
  return v;
}

auto stored_bits(auto reg, std::uint32_t bits) {
  std::vector<bool> v;
  for (auto const s : stores(reg)) {
    v.push_back((s & bits) != 0);
  }
  return v;
}
} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::i2c_bus<decltype(i2c)>);

auto main() -> int {
  "init: 400 kHz fast mode from the APB1 clock"_test = [] {
    hardware();
    i2c.init();
    // F411: 42 MHz, CCR ceil(42e6 / 1.2e6) = 35, TRISE 42 * 0.3 + 1 = 13.
    // F103: 32 MHz, CCR ceil(32e6 / 1.2e6) = 27, TRISE 32 * 0.3 + 1 = 10.
    bool const f4 = mcu::config::mcu_family == "f4";
    expect(mock::regs[addr("cr2"_r)] == (f4 ? 42U : 32U));
    expect(mock::regs[addr("ccr"_r)] == (1U << 15U | (f4 ? 35U : 27U)));
    expect(mock::regs[addr("trise"_r)] == (f4 ? 13U : 10U));
    expect((mock::regs[addr("cr1"_r)] & 1U) == 1U); // PE
  };

  "write: address, data, STOP"_test = [] {
    hardware();
    std::array<std::uint8_t, 2> const tx{0x10, 0x20};
    expect(i2c.write_now(0x50, tx).has_value());
    expect(stores("dr"_r) == std::vector<std::uint32_t>{0xA0, 0x10, 0x20});
    expect(stored_bits("cr1"_r, stop).back());
  };

  "NACK on the address: Error::nack and a STOP"_test = [] {
    hardware(0x51);
    std::array<std::uint8_t, 1> const tx{0x10};
    expect(i2c.write_now(0x50, tx).error() == hal::Error::nack);
    expect(stores("dr"_r) == std::vector<std::uint32_t>{0xA0});
    expect(stored_bits("cr1"_r, stop).back());
  };

  "probe: an empty write only addresses the device"_test = [] {
    hardware();
    expect(i2c.write_now(0x50, std::span<std::uint8_t const>{}).has_value());
    hardware();
    expect(i2c.write_now(0x23, std::span<std::uint8_t const>{}).error() ==
           hal::Error::nack);
  };

  "write_read: repeated start, N-byte read ends with NACK and STOP"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> const tx{0xD0};
    std::array<std::uint8_t, 4>       rx{};
    expect(i2c.write_read_now(0x50, tx, rx).has_value());
    expect(stores("dr"_r) == std::vector<std::uint32_t>{0xA0, 0xD0, 0xA1});
    expect(rx == std::array<std::uint8_t, 4>{0x5A, 0x5A, 0x5A, 0x5A});
    auto const cr1 = mock::regs[addr("cr1"_r)];
    expect((cr1 & ack) == 0U and (cr1 & stop) != 0U);
  };

  "read of 1 and 2 bytes"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> one{};
    expect(i2c.read_now(0x50, one).has_value() and one[0] == 0x5A);
    expect(stores("dr"_r) == std::vector<std::uint32_t>{0xA1});
    hardware();
    std::array<std::uint8_t, 2> two{};
    expect(i2c.read_now(0x50, two).has_value() and two[1] == 0x5A);
    expect((mock::regs[addr("cr1"_r)] & (1U << 11U)) == 0U); // POS back off
  };

  "a bus held busy fails without a START"_test = [] {
    hardware();
    mock::regs[addr("sr2"_r)] = 1U << 1U; // BUSY
    std::array<std::uint8_t, 1> const tx{0};
    expect(i2c.write_now(0x50, tx).error() == hal::Error::bus);
    expect(stores("dr"_r).empty());
  };
}
