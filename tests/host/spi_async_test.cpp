// async_transfer's ISR on mock registers, either SPI kind: the first byte
// at begin_transfer, one per RXNE interrupt after, the interrupt off and the
// result stored at the end. The mock's DR keeps what was written: a loopback.
#include <hal/platform/spi.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
using spi_t = hal::spi<mcu::HOST_INSTANCE>;
static_assert(hal::irq_spi_bus<spi_t>);

auto dr() -> std::uint32_t & { return mock::regs[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "spi", "dr">]; }
auto cr2() -> std::uint32_t & { return mock::regs[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "spi", "cr2">]; }
constexpr std::uint32_t rxneie = 1U << 6;

std::vector<std::uint8_t> out;
void record() {
  mock::reset();
  out.clear();
  mock::on_store[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "spi", "dr">] = [](std::uint32_t &v) {
    out.push_back(static_cast<std::uint8_t>(v));
  };
  d::spi_failed<spi_t::xfer_trigger> = true;
}
} // namespace

auto main() -> int {
  "async transfer: a byte per interrupt, padded, looped back"_test = [] {
    record();
    std::array<std::uint8_t, 2> const tx{0xA1, 0xB2};
    std::array<std::uint8_t, 3>       rx{};
    spi_t::begin_transfer(tx, rx);
    expect((cr2() & rxneie) != 0U and out == std::vector<std::uint8_t>{0xA1});
    for (int i = 0; i < 3; ++i) {
      expect(not d::spi_failed<spi_t::xfer_trigger> == (i == 3)); // not done yet
      spi_t::on_rxne_irq();
    }
    expect(out == std::vector<std::uint8_t>{0xA1, 0xB2, 0xFF});
    expect(rx == std::array<std::uint8_t, 3>{0xA1, 0xB2, 0xFF});
    expect((cr2() & rxneie) == 0U);
    expect(not d::spi_failed<spi_t::xfer_trigger>);
  };

  "async transfer: nothing to move ends at once"_test = [] {
    record();
    spi_t::begin_transfer({}, {});
    expect(out.empty() and (cr2() & rxneie) == 0U and not d::spi_failed<spi_t::xfer_trigger>);
  };
}
