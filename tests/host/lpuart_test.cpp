// LPUART through usart_v1: the 256 * clk / baud rate, written whole to BRR.
#include <hal/platform/usart.hpp>

#include <boost/ut.hpp>

#include <cstdint>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
using lp = hal::usart<mcu::lpuart1, {.baud = 19200 * Hz}>;
static_assert(lp::low_power);
constexpr auto clk = hal::kernel_hz<mcu::lpuart1>;
static_assert(lp::brr ==
              static_cast<std::uint32_t>((256ULL * clk + 9600U) / 19200U));
} // namespace

auto main() -> int {
  "init writes 256 * clk / baud to BRR"_test = [] {
    mock::reset();
    lp::init();
    expect(
      mock::regs[d::clk::reg_address<decltype(mcu::lpuart1), "usart", "brr">] ==
      lp::brr);
    expect(lp::actual > 19200U * 98 / 100 and lp::actual < 19200U * 102 / 100);
  };
}
