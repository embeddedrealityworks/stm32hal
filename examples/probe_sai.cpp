// M25 probe, SAI block A out and block B in, on its clocks, over circular DMA
// (built when PROBE_SAI and PROBE_DMA are set).
#include "probe.hpp"

#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

namespace {
struct silence {
  static void render(std::span<hal::frame<std::int16_t, 2>> half) {
    for (auto &f : half) {
      f.ch = {};
    }
  }
};

struct meter {
  static void consume(std::span<hal::frame<std::int32_t, 2> const> half) {
    sink = half[0].ch[0] != 0;
  }
};
} // namespace

void probe_sai() {
#ifdef PROBE_DMA
  using out = hal::audio_out<mcu::PROBE_SAI, {.rate = 48000 * Hz, .bits = 16},
                             silence, hal::dma<mcu::PROBE_DMA, 1>, 49'152'000>;
  static_assert(hal::audio_port<out> and sizeof(out::irq) > 0);
  out::start();
  out::on_half();
  sink = out::running();
  out::stop();
  using in = hal::audio_in<
    mcu::PROBE_SAI,
    {.rate = 48000 * Hz, .bits = 24, .role = hal::audio_role::linked}, meter,
    hal::dma<mcu::PROBE_DMA, 2>>;
  static_assert(hal::audio_port<in> and sizeof(in::irq) > 0);
  in::start();
  in::on_half();
  in::stop();
#endif
}
