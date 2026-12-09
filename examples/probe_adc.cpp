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
}
