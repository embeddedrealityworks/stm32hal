// M26 probe, segment LCD glass (built when PROBE_LCD is set).
#include "probe.hpp"

#include <hal/platform/lcd.hpp>

void probe_lcd() {
  using glass = hal::lcd<mcu::PROBE_LCD, {.coms = 4, .bias = 3}>;
  static_assert(hal::segment_display<glass>);
  if (glass::init(10 * ms)) {
    glass::set(0, 0b1011);
    sink = glass::update(20 * ms).has_value();
  }
}
