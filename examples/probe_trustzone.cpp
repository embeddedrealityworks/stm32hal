// M27 probe, TrustZone peripheral attributes on GTZC TZSC (built when
// PROBE_TRUSTZONE is set).
#include "probe.hpp"

#include <hal/platform/trustzone.hpp>

void probe_trustzone() {
  using tz = hal::tzsc<mcu::PROBE_TRUSTZONE>;
  sink     = tz::privileged<"tim2">(true).has_value() and
             tz::secure<"tim2">(false).has_value();
}
