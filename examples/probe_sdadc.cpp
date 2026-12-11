// M26 probe, the F37x sigma-delta ADC (built when PROBE_SDADC is set).
#include "probe.hpp"

#include <hal/platform/sdadc.hpp>

void probe_sdadc() {
  using sd = hal::sdadc<mcu::PROBE_SDADC>;
  static_assert(hal::adc_device<sd>);
  if (sd::init()) {
    sink = sd{}.convert(0, 2 * ms).has_value();
  }
}
