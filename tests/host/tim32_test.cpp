// TIM2 counting 32 bits, on the families whose TIM2 does.
#include <hal/platform/timer.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[hal::detail::reg_address<"tim", R>(mcu::tim2)];
}
} // namespace

auto main() -> int {
  "encoder: past 16 bits, both ways"_test = [] {
    mock::reset();
    using e = hal::encoder<mcu::tim2>;
    e::init();
    expect(reg<"arr">() == 0xFFFF'FFFFU);
    reg<"cnt">() = 100'000;
    expect(e::count() == 100'000);
    reg<"cnt">() = 0U - 100'000U;
    expect(e::count() == -100'000);
  };

  "capture: a 2 s period"_test = [] {
    mock::reset();
    using c = hal::capture<mcu::tim2, 1>;
    c::init();
    expect(reg<"arr">() == 0xFFFF'FFFFU);
    reg<"sr">() = 2U; // the first edge
    expect(not c::read(0 * ms).has_value());
    reg<"ccr1">() = 1'999'999;
    reg<"ccr2">() = 499'999;
    reg<"sr">()   = 2U;
    auto const p  = c::read(0 * ms);
    expect(p.has_value() and p->period_us == 2'000'000U and
           p->width_us == 500'000U);
  };

  "one pulse: 1 s"_test = [] {
    mock::reset();
    hal::pulse_out<mcu::tim2>::init(1'000'000);
    expect(reg<"arr">() == 1'000'000U);
  };
}
