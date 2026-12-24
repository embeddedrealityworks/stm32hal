// M27 probe, 2D engine on DMA2D (built when PROBE_DMA2D is set).
#include "probe.hpp"

#include <hal/platform/dma2d.hpp>

#include <array>

namespace {
std::array<hal::rgb565, 64 * 32> buf_a{}, buf_b{};
} // namespace

void probe_dma2d() {
  using gpu = hal::dma2d<mcu::PROBE_DMA2D>;
  static_assert(hal::blitter<gpu>);
  hal::surface<hal::rgb565> const sa{buf_a.data(), 64, 64, 32},
    sb{buf_b.data(), 64, 64, 32};
  sink = gpu::fill(sa, {0, 0, 64, 32}, hal::rgb565::from(255, 0, 0), 10 * ms)
           .has_value() and
         gpu::copy(sa, {0, 0, 16, 16}, sb, {8, 8}, 10 * ms).has_value() and
         gpu::blend(sa, {0, 0, 16, 16}, sb, {24, 8}, 128, 10 * ms).has_value();
}
