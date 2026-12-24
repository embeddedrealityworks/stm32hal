// M27 probe, LCD-TFT controller (built when PROBE_LTDC is set): a small 120x80
// panel (the frame fits every probe part's RAM).
#include "probe.hpp"

#include <hal/platform/ltdc.hpp>

#include <array>

namespace {
constexpr hal::ltdc_timing        panel{.width  = 120,
                                        .height = 80,
                                        .hsync  = 4,
                                        .hbp    = 8,
                                        .hfp    = 8,
                                        .vsync  = 2,
                                        .vbp    = 4,
                                        .vfp    = 4};
std::array<hal::rgb565, 120 * 80> frame{};
} // namespace

void probe_ltdc() {
  using lcd = hal::ltdc<mcu::PROBE_LTDC, panel>;
  static_assert(hal::framebuffer_display<lcd>);
  lcd::init();
  lcd::show(frame);
  sink = lcd::vsync(20 * ms).has_value();
}
