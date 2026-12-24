// M27 probe, DSI video link (built when PROBE_DSI is set).
#include "probe.hpp"

#include <hal/platform/dsi.hpp>

#include <array>
#include <cstdint>

namespace {
// ST's F769 example panel (OTM8009A, 800x480) and link: 500 Mbit/s a
// lane, 27.429 MHz pixels.
constexpr hal::ip::ltdc_timing panel{.width  = 800,
                                     .height = 480,
                                     .hsync  = 2,
                                     .hbp    = 34,
                                     .hfp    = 34,
                                     .vsync  = 1,
                                     .vbp    = 15,
                                     .vfp    = 16};
} // namespace

void probe_dsi() {
  using link = hal::dsi<mcu::PROBE_DSI, panel>;
  std::array<std::uint8_t, 4> const cols{0, 0, 0x03, 0x1F};
  sink = link::init({.ndiv        = 100,
                     .idf         = 5,
                     .odf         = 0,
                     .lane_bit_hz = 500'000'000,
                     .pixel_hz    = 27'429'000})
           .has_value() and
         link::write(0x2A, cols).has_value() and
         link::write(0x29, {}).has_value();
}
