// M24 probe, ADC: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_ADC is set).
#include "probe.hpp"

#include <hal/platform/adc.hpp>

#include <array>
#include <cstdint>

void probe_adc() {
  using adc = hal::adc<mcu::PROBE_ADC>;
  static_assert(hal::adc_device<adc>);
  init<adc>();
  sink = adc{}.convert(1, 1 * ms).has_value();
#ifdef PROBE_ADC_MORE
  using fast = hal::adc<mcu::PROBE_ADC, {.sample_ns = 500}>;
  using dog  = hal::adc_watchdog<mcu::PROBE_ADC, {.high = 3000, .channel = 1}>;
  static_assert(sizeof(dog::irq) > 0);
  sink = fast::init().has_value();
  [](auto a) { // not on F0, G0, L0
    if constexpr (requires { a.inject(1, 1 * ms); }) {
      sink = a.inject(1, 1 * ms).has_value();
    }
  }(fast{});
  sink = dog::enable().has_value();
  dog::on_irq();
  sink = dog::disable().has_value();
#endif
}
