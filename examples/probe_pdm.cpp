// M26 probe, a PDM microphone through DFSDM or MDF/ADF into circular DMA
// (built when PROBE_PDM and PROBE_DMA are set).
#include "probe.hpp"

#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

namespace {
struct drop {
  static void consume(std::span<hal::frame<std::int32_t, 1> const> half) {
    sink = not half.empty();
  }
};
} // namespace

void probe_pdm() {
#ifdef PROBE_DMA
  using in = hal::audio_in<mcu::PROBE_PDM,
                           {.rate = 16000 * Hz, .bits = 24, .channels = 1},
                           drop, hal::dma<mcu::PROBE_DMA, 1>>;
  static_assert(hal::audio_port<in> and sizeof(in::irq) > 0);
  in::start();
  in::on_half();
  sink = in::running();
  in::stop();
#endif
}
