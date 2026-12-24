// G4's TIM5 registers carry TIM2's prefix (tim2_cr1...): the name lookup
// finds them, so PWM on TIM5 writes TIM5's CCMR1, not another timer's.
#include <hal/platform/timer.hpp>

#include <boost/ut.hpp>

#include <cstdint>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

static_assert(
  hal::detail::has_reg<"tim", hal::ip::ccmr<mcu::tim5, '1'>, mcu::tim5>);

auto main() -> int {
  "pwm on tim5 writes inside tim5's block"_test = [] {
    mock::reset();
    using pwm = hal::pwm<mcu::tim5, {.frequency = 1000 * Hz}>;
    pwm::init();
    auto const a =
      hal::detail::reg_address<"tim", hal::ip::ccmr<mcu::tim5, '1'>>(mcu::tim5);
    expect(a == 0x4000'0C00U + 0x18U); // TIM5 base + CCMR1
  };
}
