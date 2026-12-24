// M26 probe, HRTIM timing unit A as complementary PWM (built when PROBE_HRTIM
// is set).
#include "probe.hpp"

#include <hal/platform/timer.hpp>

void probe_hrtim() {
  using pwm = hal::bridge<mcu::PROBE_HRTIM,
                          {.frequency = 100'000 * Hz, .dead_time_ns = 200}>;
  static_assert(hal::complementary_pwm<pwm>);
  pwm::init();
  pwm::duty(0, 400);
  pwm::outputs(true);
}
