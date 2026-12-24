// M26 probe, CORDIC and FMAC (built when PROBE_MATH is set).
#include "probe.hpp"

#include <hal/platform/math.hpp>

#include <array>
#include <cstdint>

void probe_math() {
  using cordic = hal::cordic<mcu::PROBE_MATH>;
  using fir    = hal::fir<mcu::fmac>;
  static_assert(hal::cordic_unit<cordic> and hal::filter_unit<fir>);
  cordic::init();
  sink = cordic::sin_cos(0x2000'0000)[0] + cordic::atan2(1, 2) >
         cordic::sqrt(0x4000'0000);
  std::array<std::int16_t, 2> const taps{0x4000, 0x4000};
  std::array<std::int16_t, 4> const in{1, 2, 3, 4};
  std::array<std::int16_t, 4>       out{};
  if (fir::load(taps)) {
    sink = fir::run(in, out, 1 * ms).has_value();
  }
}
