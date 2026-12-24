// M26 probe, CORDIC and (not on H7R/S) FMAC (built when PROBE_MATH is set).
#include "probe.hpp"

#include <hal/platform/math.hpp>

#include <array>
#include <cstdint>

namespace {
template <auto G>
void probe_fir() {
  if constexpr (hal::detail::group<G>) {
    using fir = hal::fir<G>;
    static_assert(hal::filter_unit<fir>);
    std::array<std::int16_t, 2> const taps{0x4000, 0x4000};
    std::array<std::int16_t, 4> const in{1, 2, 3, 4};
    std::array<std::int16_t, 4>       out{};
    if (fir::load(taps)) {
      sink = fir::run(in, out, 1 * ms).has_value();
    }
  }
}
} // namespace

void probe_math() {
  using cordic = hal::cordic<mcu::PROBE_MATH>;
  static_assert(hal::cordic_unit<cordic>);
  cordic::init();
  sink = cordic::sin_cos(0x2000'0000)[0] + cordic::atan2(1, 2) >
         cordic::sqrt(0x4000'0000);
  probe_fir<mcu::fmac>();
}
