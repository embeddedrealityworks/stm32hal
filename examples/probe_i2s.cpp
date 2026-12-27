// Probe, I2S out and in over circular DMA, as a target: any clock will do
// (built when PROBE_I2S and PROBE_DMA are set).
#include "probe.hpp"

#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

namespace {
struct handler {
  static void render(std::span<hal::frame<std::int32_t, 2>> half) {
    for (auto &f : half) {
      f.ch = {};
    }
  }

  static void consume(std::span<hal::frame<std::int32_t, 2> const> half) {
    sink = static_cast<std::uint32_t>(half[0].ch[0]);
  }
};
} // namespace

void probe_i2s() {
#ifdef PROBE_DMA
  constexpr hal::audio_config target{.role = hal::audio_role::target};
  using dma = hal::dma<mcu::PROBE_DMA, 1>;
  using out = hal::audio_out<mcu::PROBE_I2S, target, handler, dma>;
  using in  = hal::audio_in<mcu::PROBE_I2S, target, handler, dma>;
  static_assert(hal::audio_port<out> and hal::audio_port<in>);
  static_assert(sizeof(out::irq) > 0 and sizeof(in::irq) > 0);
  out::start();
  out::on_half();
  out::stop();
  in::start();
  in::on_half();
  in::stop();
#endif
}
