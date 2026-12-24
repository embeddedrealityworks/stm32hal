// M27 probe, PSSI camera port into circular DMA (built when PROBE_PSSI and
// PROBE_DMA are set).
#include "probe.hpp"

#include <hal/platform/camera.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

namespace {
struct view {
  static void consume(std::span<hal::frame<std::uint16_t, 160> const> rows) {
    sink = not rows.empty();
  }
};
} // namespace

void probe_pssi() {
#ifdef PROBE_DMA
  using cam = hal::camera<mcu::PROBE_PSSI, {.width = 160, .height = 120}, view,
                          hal::dma<mcu::PROBE_DMA, 1>>;
  static_assert(hal::camera_port<cam> and sizeof(cam::irq) > 0);
  cam::start();
  cam::on_half();
  sink = cam::running();
  cam::stop();
#endif
}
