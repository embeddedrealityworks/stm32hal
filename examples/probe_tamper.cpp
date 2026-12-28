// A tamper pin (built when PROBE_TAMPER is set).
#include "probe.hpp"

#include <hal/platform/tamp.hpp>

void probe_tamper() {
  using namespace hal::units;
  using pin = hal::tamper<mcu::PROBE_TAMPER, 1, {.active_high = true}>;
  static_assert(hal::tamper_input<pin> and sizeof(pin::irq) > 0);
  pin::enable();
  sink = pin::take();
  sink = pin::wait(1 * ms).has_value();
  pin::on_irq();
  pin::disable();
}
