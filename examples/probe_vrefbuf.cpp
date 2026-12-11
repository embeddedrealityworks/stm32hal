// M26 probe, the voltage reference buffer (built when PROBE_VREFBUF is set).
#include "probe.hpp"

#include <hal/platform/vrefbuf.hpp>

void probe_vrefbuf() {
  using vref = hal::vrefbuf<mcu::PROBE_VREFBUF>;
  static_assert(hal::voltage_reference<vref>);
  sink = vref::init().has_value();
  vref::off();
}
