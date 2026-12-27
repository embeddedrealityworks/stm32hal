#pragma once

/// @defgroup adc ADC
/// stm32 implementation of <hal/adc.hpp>, picked by the registers the
/// instance has. The application sets the pins (analog()) and calls init()
/// in its RuntimeInit step, after hal::clock starts. With a DMA channel
/// (hal::dma, the one the request table gives for the ADC) it also scans a
/// list of channels in one go (adc_v1).
#include <hal/adc.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/exti.hpp> // event_irq
#include <hal/platform/ip/adc_v1.hpp>
#include <hal/platform/ip/adc_v2.hpp>
#include <hal/platform/ip/adc_v3.hpp>
#include <hal/platform/ip/adc_v4.hpp>
#include <hal/platform/ip/adc_watchdog.hpp>

#include <type_traits>

namespace erworks::hal {
/// @addtogroup adc
/// @{

namespace detail {
  template <auto G, adc_config C, typename Dma>
  auto select_adc() {
    if constexpr (has_reg<"adc", "sr", G>) {
      return ip::adc_v1<G, C, Dma>{};
    } else if constexpr (has_reg<"adc", "isr", G> and
                         has_reg<"adc", "sqr1",
                                 G>) { // F3, G4, L4, L5, WB, H5, H7, N6, U5
      static_assert(std::is_same_v<Dma, no_dma>,
                    "hal: ADC v3 has no DMA scan yet");
      return ip::adc_v3<G, C>{};
    } else if constexpr (has_reg<"adc", "cfgr1", G> and
                         has_reg<"adc", "smpr", G> and
                         has_reg<"adc", ip::adc_v2_detail::chselr<G>,
                                 G>) { // F0, C0, G0, L0, U0, WB, WL
      static_assert(std::is_same_v<Dma, no_dma>,
                    "hal: ADC v2 has no DMA scan yet");
      return ip::adc_v2<G, C>{};
    } else if constexpr (has_reg<"adc", "ds_dataout", G> and
                         has_reg<"adc", "seq_1", G>) { // WB0x, WL3x
      static_assert(std::is_same_v<Dma, no_dma>,
                    "hal: ADC v4 has no DMA scan yet");
      return ip::adc_v4<G, C>{};
    } else {
      static_assert(group<G>, "hal: ADC not on this part");
      static_assert(!group<G>, "hal: ADC IP not implemented yet");
    }
  }
} // namespace detail

/// An ADC: ip::adc_v1 (F1/F2/F4) or ip::adc_v3 (F3), by the instance's
/// registers.
/// @tparam G the instance (`mcu::adc1`...).
/// @tparam C its configuration.
/// @tparam Dma a hal::dma channel for scan(), or no_dma (adc_v1 only).
template <auto G, adc_config C = adc_config{}, typename Dma = no_dma>
struct adc : decltype(detail::select_adc<G, C, Dma>()) {};

/// Continuous timer-paced scans into a circular buffer (ip::adc_scan_v1,
/// F1/F2/F4/F7/L1, ip::adc_scan_v2, F0/G0/L0, ip::adc_scan_v3,
/// F3/G4/H5/H7/L4/L5), a hal::adc_stream and a cib component; list its irq in
/// hal::interrupts. TIM3 paces it (TIM2 on L0 and L41x to L44x). On F0, G0 and
/// L0 order goes from the lowest channel to the highest.
/// @code
/// struct pots {
///   static void consume(std::span<hal::frame<std::uint16_t, 2> const>);
/// };
///
/// using scan =
///   hal::adc_scan<mcu::adc1,
///                 {.channels = 2, .rate = 100 * Hz, .order = {0, 1}},
///                 pots, hal::dma<mcu::dma2, 0, 0>>;
/// @endcode
/// @tparam G the instance.
/// @tparam C channels, order, rate, scans per half.
/// @tparam Handler a stream_sink of its frame_type.
/// @tparam Dma the ADC's DMA stream, on F0, F1, F3, L0, L1 and L4 channel
/// (ADC1: `hal::dma<mcu::dma1, 1>`), on the others any with its request (ADC1
/// on G0, G4, L4+, L5: `hal::dma<mcu::dma1, 1, 5>`; H7: `hal::dma<mcu::dma1, 0,
/// 9>`; H5: `hal::dma<mcu::gpdma1, 0, 0>`).
template <auto G, adc_scan_config C, typename Handler, typename Dma>
struct adc_scan : decltype([] {
  if constexpr (detail::has_reg<"adc", "sr", G>) {
    return ip::adc_scan_v1<G, C, Handler, Dma>{};
  } else if constexpr (detail::has_reg<"adc", "isr", G> and
                       detail::has_reg<"adc", "sqr1", G>) {
    return ip::adc_scan_v3<G, C, Handler, Dma>{};
  } else if constexpr (detail::has_reg<"adc", "cfgr1", G> and
                       detail::has_reg<"adc", ip::adc_v2_detail::chselr<G>,
                                       G>) {
    return ip::adc_scan_v2<G, C, Handler, Dma>{};
  } else {
    static_assert(detail::group<G>, "hal: ADC not on this part");
    static_assert(!detail::group<G>,
                  "hal: ADC stream on this ADC IP not implemented yet");
  }
}()) {};

/// An ADC's watchdog (ip::adc_watchdog): polled with take() or wait(), or a cib
/// component (its irq in hal::interrupts) calling
/// hal::adc_out_of_range<adc_watchdog<...>> for every conversion outside C's
/// limits, so scan after scan while it lasts. One a vector: ADC1 and ADC2 often
/// share theirs.
/// @code
/// using guard = hal::adc_watchdog<mcu::adc1, {.high = 3000, .channel = 1}>;
/// guard::enable(); // before scan::start()
/// cib::extend<hal::adc_out_of_range<guard>>([] { load_off(); });
/// @endcode
/// @tparam G the instance.
/// @tparam C limits, in codes, and the channel.
template <auto G, adc_watchdog_config C>
struct adc_watchdog :
  ip::event_irq<ip::adc_watchdog<G, C>,
                decltype(G)::name + stdx::ct_string{"_awd"},
                adc_out_of_range<adc_watchdog<G, C>>> {};

/// @}
} // namespace erworks::hal
