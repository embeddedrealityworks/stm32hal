// M26 probe, op-amp 1 of OPAMP (built when PROBE_OPAMP is set).
#include "probe.hpp"

#include <hal/platform/opamp.hpp>

void probe_opamp() {
  using amp =
    hal::opamp<mcu::PROBE_OPAMP, 1, {.mode = hal::OpampMode::external}>;
  static_assert(hal::analog_opamp<amp>);
  amp::init();
}
