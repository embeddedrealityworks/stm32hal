// M25 probe, CAN: classic frames through hal::can (bxCAN or FDCAN), FD frames
// through hal::canfd where the instance is an FDCAN (built when PROBE_CAN is set).
#include "probe.hpp"

#include <hal/platform/can.hpp>

namespace {
// A template, so a bxCAN part never instantiates hal::canfd.
template <auto G>
void probe_fd() {
  using canfd = hal::canfd<G, {.mode = hal::CanMode::silent_loopback}>;
  static_assert(hal::canfd_bus<canfd>);
  init<canfd>();
  sink = canfd{}.send(hal::canfd_frame{.id = 0x123, .brs = true, .len = 64}, 1 * ms).has_value();
  sink = canfd{}.receive(0 * ms).has_value();
}
} // namespace

void probe_can() {
  using can = hal::can<mcu::PROBE_CAN, {.mode = hal::CanMode::silent_loopback}>;
  static_assert(hal::can_bus<can>);
  init<can>();
  sink = can{}.send(hal::can_frame{.id = 0x123, .dlc = 1}, 1 * ms).has_value();
  sink = can{}.receive(0 * ms).has_value();
  if constexpr (hal::detail::has_reg<"fdcan", "rxgfc", mcu::PROBE_CAN>) {
    probe_fd<mcu::PROBE_CAN>();
  }
}
