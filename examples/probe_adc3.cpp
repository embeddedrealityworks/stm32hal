// Probe, ADC3 (ADC4 where there is one): single conversions and a stream
// (built when PROBE_ADC3 is set).
#include "probe.hpp"

#include <hal/platform/adc.hpp>
#include <hal/platform/dma.hpp>

#include <cstdint>
#include <span>

using namespace erworks::hal::units;

namespace {
struct handler {
  static void consume(std::span<hal::frame<std::uint16_t, 2> const> half) {
    sink = half[0].ch[0];
  }
};
} // namespace

void probe_adc3() {
  using adc = hal::adc<mcu::PROBE_ADC3>;
  using scan =
    hal::adc_scan<mcu::PROBE_ADC3,
                  {
                    .channels = 2, .rate = 100 * Hz, .order = {1, 2}
  },
                  handler, hal::dma<mcu::dma2, 2>>;
  static_assert(hal::adc_stream<scan> and sizeof(scan::irq) > 0);
  sink = adc::init().has_value();
  sink = adc{}.convert(1, 1 * ms).has_value();
  scan::start();
  scan::on_half();
  scan::stop();
}
