// SPI1 on mock registers: the configuration, and with_chip_select() around a
// transfer. The mock's DR keeps what was written: a loopback.
#include <hal/platform/gpio.hpp>
#include <hal/platform/spi.hpp>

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
using spi_t =
  hal::spi_controller<mcu::spi1,
                      {.max_speed = 4 * MHz, .mode = hal::SpiMode::mode3}>;
using lsb_t =
  hal::spi_controller<mcu::spi1, {.bit_order = hal::BitOrder::lsb_first}>;
constexpr spi_t                   bus{};
constexpr hal::pin<mcu::gpiob, 6> chip_select{};

auto addr(auto reg) {
  return mock::address(mcu::spi1, reg);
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

auto main() -> int {
  "init: controller, mode 3, the fastest divider at or under 4 MHz"_test = [] {
    mock::reset();
    spi_t::init();
    auto const cr1 = mock::regs[addr("cr1"_r)];
    auto const br  = (cr1 >> 3U) & 7U;
    expect((spi_t::clk >> (br + 1)) <= 4'000'000U and
           (br == 0 or (spi_t::clk >> br) > 4'000'000U));
    expect((cr1 & 0x3C7U) == 0x347U); // SSM SSI SPE MSTR CPOL CPHA, MSB first
    lsb_t::init();
    expect((mock::regs[addr("cr1"_r)] & 0x80U) != 0U); // LSBFIRST
  };

  "with_chip_select: low before the first byte, high after the last"_test = [] {
    mock::reset();
    auto &sr                     = mock::regs[addr("sr"_r)];
    sr                           = 2; // TXE; BSY clear
    mock::on_store[addr("dr"_r)] = [&sr](std::uint32_t &) {
      sr |= 1U;
    };
    mock::on_load[addr("dr"_r)] = [&sr](std::uint32_t &) {
      sr &= ~1U;
    };
    std::array const tx{std::byte{0xD0}, std::byte{0x01}};
    expect(run(
             hal::with_chip_select(chip_select, bus.write(tx)),
             [&] {
               return (sr & 1U) != 0;
             },
             [] {
               spi_t::on_rxne_irq();
             })
             .ok());
    expect(trace() == std::vector<std::uint32_t>{'L', 0xD0, 0x01, 'H'});
  };
}
