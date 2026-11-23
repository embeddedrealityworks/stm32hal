// SPI1 and an spi_device on mock registers. MISO answers each byte with its
// complement. APB2 is 84 MHz on the F411 board and 64 MHz on the F103 board.
#include <hal/device.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/spi.hpp>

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
constexpr hal::spi<mcu::spi1,
                   {.max_speed = 4 * MHz, .mode = hal::spi_mode::mode3}>
                                            spi{};
constexpr hal::pin<mcu::gpiob, 6>           chip_select{};
constexpr hal::spi_device<spi, chip_select> chip{};

auto addr(auto reg) {
  return mock::address(mcu::spi1, reg);
}

void hardware(bool ready = true) {
  mock::reset();
  mock::regs[addr("sr"_r)]     = ready ? 0x03U : 0U; // TXE RXNE, not BSY
  mock::on_store[addr("dr"_r)] = [](std::uint32_t &dr) {
    dr = ~dr & 0xFFU;
  };
}

// Stores to DR, and chip select changes as 'L'/'H', in order.
auto trace() {
  std::vector<std::uint32_t> v;
  auto const                 bsrr = mock::address(mcu::gpiob, "bsrr"_r);
  for (auto const &e : mock::log) {
    if (e.store and e.address == addr("dr"_r)) {
      v.push_back(e.value);
    } else if (e.store and e.address == bsrr) {
      v.push_back(e.value == (1U << 22U) ? 'L' : 'H');
    }
  }
  return v;
}
} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::spi_bus<decltype(spi)> and
              hal::output_pin<decltype(chip_select)>);

auto main() -> int {
  "init: controller, mode 3, fastest divider at or under 4 MHz"_test = [] {
    hardware();
    spi.init();
    auto const br  = mcu::config::mcu_family == "f4" ? 4U  // 84 MHz / 32
                                                     : 3U; // 64 MHz / 16
    auto const cr1 = mock::regs[addr("cr1"_r)];
    expect(((cr1 >> 3U) & 7U) == br);
    expect((cr1 & 0x347U) == 0x347U); // SSM SSI SPE MSTR CPOL CPHA
  };

  "transfer is full duplex; a short tx is padded with 0xFF"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> const tx{0x0F};
    std::array<std::uint8_t, 2>       rx{};
    expect(spi.transfer_now(tx, rx).has_value());
    expect(trace() == std::vector<std::uint32_t>{0x0F, 0xFF});
    expect(rx == std::array<std::uint8_t, 2>{0xF0, 0x00});
  };

  "spi_device: chip select low around write then read"_test = [] {
    hardware();
    std::array<std::uint8_t, 1> const tx{0xD0};
    std::array<std::uint8_t, 1>       rx{};
    expect(chip.write_read_now(tx, rx).has_value());
    expect(trace() == std::vector<std::uint32_t>{'L', 0xD0, 0xFF, 'H'});
    expect(rx[0] == 0x00);
  };

  "spi_device: chip select goes back up on a timeout"_test = [] {
    hardware(false);
    std::array<std::uint8_t, 1> const tx{0x01};
    expect(chip.write_now(tx).error() == hal::Error::timeout);
    expect(trace() == std::vector<std::uint32_t>{'L', 'H'});
  };
}
