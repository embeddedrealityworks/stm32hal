// spi_v2 (CFG1/CFG2): the configuration bits, and transfer() against a model
// that loops TXDR back to RXDR inverted and raises EOT after TSIZE frames.
#include <hal/platform/spi.hpp>

#include <boost/ut.hpp>

#include <array>
#include <chrono>
#include <thread>
#include <cstdint>
#include <vector>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
using bus = hal::spi<mcu::spi1, {.max_speed = 1'000'000 * Hz, .mode = hal::SpiMode::mode3}>;

template <stdx::ct_string R>
auto addr() {
  return d::reg_address<"spi", R>(mcu::spi1);
}

struct model {
  std::uint32_t sent = 0, starts = 0;
  bool          eot_cleared = false, answer = true;
  std::vector<std::uint8_t> out;
} chip;

void install() {
  chip = {};
  mock::on_store[addr<"cr1">()] = [](std::uint32_t &v) {
    if ((v & bus::cstart) != 0) {
      ++chip.starts;
      chip.sent = 0;
      mock::regs[addr<"sr">()] = bus::txp;
    }
  };
  mock::on_store[addr<"txdr">()] = [](std::uint32_t &v) {
    if (not chip.answer) {
      mock::regs[addr<"sr">()] = 0;
      return;
    }
    chip.out.push_back(static_cast<std::uint8_t>(v));
    mock::regs[addr<"rxdr">()] = ~v & 0xFFU;
    ++chip.sent;
    auto const done = chip.sent == (mock::regs[addr<"cr2">()] & 0xFFFFU);
    mock::regs[addr<"sr">()] = bus::rxp | (done ? bus::eot : bus::txp);
  };
  mock::on_load[addr<"rxdr">()] = [](std::uint32_t &) {
    mock::regs[addr<"sr">()] &= ~bus::rxp;
  };
  mock::on_store[addr<"ifcr">()] = [](std::uint32_t &v) {
    chip.eot_cleared = (v & bus::eotc) != 0;
  };
}
} // namespace

auto main() -> int {
  "init: controller, software chip select, mode 3, 8 bits, divider"_test = [] {
    mock::reset();
    bus::init();
    auto const cfg2 = mock::regs[addr<"cfg2">()];
    expect((cfg2 >> 22 & 1U) == 1U and (cfg2 >> 26 & 1U) == 1U); // MASTER, SSM
    expect((cfg2 >> 24 & 3U) == 3U);                            // CPHA, CPOL
    auto const cfg1 = mock::regs[addr<"cfg1">()];
    expect((cfg1 & 0x1FU) == 7U);
    expect((hal::bus_hz<mcu::spi1> >> ((cfg1 >> 28) + 1)) <= 1'000'000U);
    expect((mock::regs[addr<"cr1">()] & bus::spe) == 0U and (mock::regs[addr<"cr1">()] & bus::ssi) != 0U);
  };

  "transfer: TSIZE, bytes out and in, padding, EOT cleared, SPE off after"_test = [] {
    mock::reset();
    install();
    bus::init();
    std::array<std::uint8_t, 2> const tx{0x12, 0x34};
    std::array<std::uint8_t, 3>       rx{};
    expect(bus::transfer(tx, rx, 10 * ms).has_value());
    expect(chip.starts == 1U and mock::regs[addr<"cr2">()] == 3U);
    expect(chip.out == std::vector<std::uint8_t>{0x12, 0x34, 0xFF});
    expect(rx == std::array<std::uint8_t, 3>{0xED, 0xCB, 0x00});
    expect(chip.eot_cleared and (mock::regs[addr<"cr1">()] & bus::spe) == 0U);
  };

  "transfer: no answer is a timeout, with SPE off"_test = [] {
    mock::reset();
    install();
    bus::init();
    chip.answer = false;
    std::array<std::uint8_t, 2> const tx{1, 2};
    std::jthread                      ticker{[](std::stop_token s) {
      while (not s.stop_requested()) {
        d::ms_ticks = d::ms_ticks + 1;
        std::this_thread::sleep_for(std::chrono::microseconds{50});
      }
    }};
    expect(bus::transfer(tx, {}, 5 * ms).error() == hal::Error::timeout);
    expect((mock::regs[addr<"cr1">()] & bus::spe) == 0U);
  };
}
