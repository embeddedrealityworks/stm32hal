// SPI with a FIFO (CR2.DS, F3) on mock registers, as SPI1: 8-bit frames with
// RXNE at one byte, and each byte through DR (the mock's DR keeps what was
// written, so reads loop back).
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
using spi_t = hal::spi_controller<mcu::spi1>;
static_assert(spi_t::fifo);

auto addr(auto reg) {
  return mock::address(mcu::spi1, reg);
}
} // namespace

auto main() -> int {
  "init: 8-bit frames, RXNE at one byte, controller, enabled"_test = [] {
    mock::reset();
    spi_t::init();
    auto const cr2 = mock::regs[addr("cr2"_r)];
    expect(((cr2 >> 8U) & 0xFU) == 7U); // DS: 8 bits
    expect((cr2 & (1U << 12U)) != 0U);  // FRXTH
    auto const cr1 = mock::regs[addr("cr1"_r)];
    expect((cr1 & (1U << 2U)) != 0U and (cr1 & (1U << 6U)) != 0U); // MSTR, SPE
  };

  "transfer: one DR write and read a byte"_test = [] {
    mock::reset();
    auto &sr                     = mock::regs[addr("sr"_r)];
    sr                           = 0x2; // TXE; BSY clear
    mock::on_store[addr("dr"_r)] = [&sr](std::uint32_t &) {
      sr |= 1U;
    };
    mock::on_load[addr("dr"_r)] = [&sr](std::uint32_t &) {
      sr &= ~1U;
    };
    std::array const         tx{std::byte{0xA5}, std::byte{0x5A}};
    std::array<std::byte, 2> rx{};
    constexpr spi_t          bus{};
    expect(run(
             bus.transfer(tx, rx),
             [&] {
               return (sr & 1U) != 0;
             },
             [] {
               spi_t::on_rxne_irq();
             })
             .ok());
    expect(rx == tx);
    std::vector<std::uint32_t> dr;
    for (auto const &a : mock::log) {
      if (a.store and a.address == addr("dr"_r)) {
        dr.push_back(a.value);
      }
    }
    expect(dr == std::vector<std::uint32_t>{0xA5, 0x5A});
  };
}
