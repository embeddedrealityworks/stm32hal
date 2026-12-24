// M24 probe, USART: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_USART is
// set).
#include "probe.hpp"

#include <hal/platform/usart.hpp>

#include <async/start_detached.hpp>

void probe_usart() {
  using usart = hal::usart<mcu::PROBE_USART>;
  static_assert(hal::serial_driver<usart>);
  init<usart>();
  constexpr usart port{};
  static_cast<void>(port.write("hi") | async::start_detached());
}
