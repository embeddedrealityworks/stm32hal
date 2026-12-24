// M25 probe, SPDIFRX into circular DMA (built when PROBE_SPDIFRX and PROBE_DMA
// are set).
#include "probe.hpp"

#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

namespace {
struct drop {
  static void consume(std::span<hal::frame<std::int32_t, 2> const> half) {
    sink = not half.empty();
  }
};
} // namespace

void probe_spdifrx() {
#ifdef PROBE_DMA
  using in = hal::audio_in<mcu::PROBE_SPDIFRX, {.rate = 48000 * Hz, .bits = 24},
                           drop, hal::dma<mcu::PROBE_DMA, 1>>;
  static_assert(hal::audio_port<in> and sizeof(in::irq) > 0);
  in::start();
  in::on_half();
  sink = in::running();
  in::stop();
#endif
}
