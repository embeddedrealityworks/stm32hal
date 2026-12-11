// M26 probe, the digital temperature sensor (built when PROBE_DTS is set).
#include "probe.hpp"

#include <hal/platform/dts.hpp>

void probe_dts() {
  using dts = hal::dts<mcu::PROBE_DTS>;
  static_assert(hal::temperature_sensor<dts>);
  if (dts::init()) {
    sink = dts::temperature(1 * ms).has_value();
  }
}
