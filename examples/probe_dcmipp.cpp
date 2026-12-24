// M27 probe, DCMIPP pipe 0 camera port (built when PROBE_DCMIPP is set).
#include "probe.hpp"

#include <hal/platform/camera.hpp>

#include <cstdint>
#include <span>

namespace {
struct view {
  static void consume(std::span<hal::frame<std::uint16_t, 160> const> rows) {
    sink = not rows.empty();
  }
};
} // namespace

void probe_dcmipp() {
  using cam =
    hal::camera<mcu::PROBE_DCMIPP, {.width = 160, .height = 120}, view>;
  static_assert(hal::camera_port<cam> and sizeof(cam::irq) > 0);
  cam::start();
  cam::on_frame();
  sink = cam::running();
  cam::stop();
}
