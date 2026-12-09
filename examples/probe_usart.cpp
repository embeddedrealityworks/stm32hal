// M24 probe, USART: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_USART is set).
#include "probe.hpp"

#include <hal/platform/usart.hpp>

#include <array>
#include <cstdint>

void probe_usart() {
  using usart = hal::usart<mcu::PROBE_USART>;
  static_assert(hal::serial_port<usart>);
  init<usart>();
  sink = usart{}.try_put(0x55);
  sink = usart{}.try_get().has_value();
}
