// M25 probe, UCPD as a USB PD sink (built when PROBE_UCPD is set).
#include "probe.hpp"

#include <hal/platform/usb_pd.hpp>

void probe_ucpd() {
  using pd = hal::usb_pd<mcu::PROBE_UCPD>;
  static_assert(hal::pd_sink<pd>);
  pd::init();
  sink = pd::offer() != hal::type_c_current::none;
  sink = pd::request(9000 * mV, 2000, 500 * ms).has_value();
}
