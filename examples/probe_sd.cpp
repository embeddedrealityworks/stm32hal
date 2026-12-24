// M25 probe, SD card host (built when PROBE_SD is set).
#include "probe.hpp"

#include <hal/platform/sd.hpp>

#include <array>
#include <cstddef>

namespace {
// H5/H7/U3 have no known kernel clock at reset: the probe names one.
constexpr std::uint32_t kernel =
  hal::ip::sd_detail::kernel_hz<mcu::PROBE_SD> != 0 ? 0 : 100'000'000;
} // namespace

void probe_sd() {
  using namespace hal::units;
  using sd = hal::sd_card<mcu::PROBE_SD, kernel>;
  static_assert(hal::block_device<sd>);
  static std::array<std::byte, 512> b{};
  start(sd::init());
  start(sd::read(0, b));
  start(sd::write(0, b));
  sink = sd::block_count() != 0;
}
