#pragma once

/// @defgroup adc_v2 adc_v2
/// @ingroup ip
/// ADC with CFGR1/CHSELR (F0, C0, G0, L0, U0, WB, WBA, WL; U5's ADC4): 12
/// bits, one software-started conversion of one channel at a time,
/// timeouts on hal::clock. init(): the regulator where CR has ADVREGEN,
/// calibration, the enable (RM0360 13.4, RM0444 15.3). The temperature
/// sensor and VREFINT are turned on, as on the other ADCs. adc_scan_v2 scans
/// continuously on a timer into a circular buffer (F0, G0, L0).
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/adc_v1.hpp> // adc_config
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup adc_v2
/// @{

namespace adc_v2_detail {
  /// CHSELR as this SVD spells it (the bitmap view where there are two).
  template <auto G>
  constexpr auto chselr = [] {
    if constexpr (detail::has_reg<"adc", "chselr", G>) {
      return stdx::ct_string{"chselr"};
    } else if constexpr (detail::has_reg<"adc", "chselr0", G>) {
      return stdx::ct_string{"chselr0"};
    } else if constexpr (detail::has_reg<"adc", "chselr_0", G>) {
      return stdx::ct_string{"chselr_0"};
    } else if constexpr (detail::has_reg<"adc", "chselrmod0", G>) {
      return stdx::ct_string{"chselrmod0"};
    } else {
      return stdx::ct_string{"chselr_mod0"};
    }
  }();
} // namespace adc_v2_detail

/// ADC v2: hal::adc_device.
/// @tparam G the instance (`mcu::adc`, `mcu::adc1`, `mcu::adc4`).
/// @tparam C its configuration.
template <auto G, adc_config C>
struct adc_v2 : adc_base {
  static constexpr unsigned   bits = 12; ///< Resolution.
  static constexpr millivolts full_scale =
    C.vref; ///< The voltage of code 2^bits: VREF+.

  // CR, ISR, CCR, CFGR2 bits.
  static constexpr std::uint32_t            aden = 1U << 0, adstart = 1U << 2,
                                            advregen = 1U << 28, adcal = 1U << 31;
  static constexpr std::uint32_t            adrdy = 1U << 0, eoc = 1U << 2,
                                            ccrdy  = 1U << 13;
  static constexpr std::uint32_t            vrefen = 1U << 22, tsen = 1U << 23;
  /// The ADC clock.
  static constexpr std::uint32_t            adcclk = bus_hz<G> / 4;
  /// ST's headers: F0 1.5 to 239.5 ADC clocks, G0 and L0 1.5 to 160.5.
  static constexpr detail::adc_sample_times sample_times =
    std::string_view{mcu::config::mcu_family} == "f0"
      ? detail::adc_sample_times{3, 15, 27, 57, 83, 111, 143, 479}
      : detail::adc_sample_times{3, 7, 15, 25, 39, 79, 159, 321};
  static constexpr std::uint32_t sample =
    detail::adc_sample_code(sample_times, adcclk, C.sample_ns); ///< SMP.
  static_assert(sample < 8,
                "hal: the ADC can't sample that long: lower sample_ns");
  // shortcut: the others' sample times aren't looked up; the code 7 is their
  // longest too.
  static_assert(C.sample_ns == 0 or
                  std::string_view{mcu::config::mcu_family} == "f0" or
                  std::string_view{mcu::config::mcu_family} == "g0" or
                  std::string_view{mcu::config::mcu_family} == "l0",
                "hal: sample_ns of this family not implemented yet");
  /// ADC clocks a conversion takes: the sample time and 12.5.
  static constexpr std::uint32_t cycles = (sample_times[sample] + 25U) / 2U;
  /// CCR.LFMEN (G0, L0): needed for an ADC clock below 3.5 MHz.
  static constexpr std::uint32_t lfmen =
    detail::has_field<"adc", "ccr", "lfmen", G> and adcclk < 3'500'000
      ? 1U << 25
      : 0U;
  /// PCLK / 4 (CKMODE 2): synchronous, under every family's limit (G0: 35 MHz).
  static constexpr std::uint32_t ckmode = 2U << 30;
  static constexpr bool          regulator =
    detail::has_field<"adc", "cr", "advregen", G>;
  /// CHSELR writes are acknowledged by CCRDY (G0, C0, U0, WL, WBA, U5).
  static constexpr bool acknowledged =
    detail::has_field<"adc", "isr", "ccrdy", G>;
  /// tADCVREG_STUP is 20 us: register reads take a cycle or more.
  static constexpr std::uint32_t vreg_polls =
    20 * (mcu::config::clocks::hclk_hz / 1'000'000);

  /// Regulator, calibration, enable.
  /// @return nothing, or Error::timeout when calibration or enable never ends.
  static auto init() -> result<> {
    enable_clock<G>();
    detail::set_reg<"adc", "cfgr2">(G, ckmode);
    detail::set_reg<"adc", "smpr">(G, sample);
    detail::set_reg<"adc", "ccr">(G, detail::get_reg<"adc", "ccr">(G) | vrefen |
                                       tsen | lfmen);
    if constexpr (regulator) {
      detail::set_reg<"adc", "cr">(G, advregen);
      for (std::uint32_t i = 0; i < vreg_polls; ++i) {
        static_cast<void>(detail::get_reg<"adc", "isr">(G));
      }
    }
    auto const expired =
      clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>);
    detail::set_reg<"adc", "cr">(G, (regulator ? advregen : 0U) | adcal);
    while ((detail::get_reg<"adc", "cr">(G) & adcal) != 0U) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    // ADEN can be lost a few cycles after calibration (F0 errata 2.5.3):
    // set it until ADRDY shows.
    while ((detail::get_reg<"adc", "isr">(G) & adrdy) == 0U) {
      detail::set_reg<"adc", "cr">(G, (regulator ? advregen : 0U) | aden);
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"adc", "isr">(G, adrdy); // write 1 to clear
    return {};
  }

  /// One software-started conversion.
  /// @param channel 0 to 18; the internal channels (temperature, VREFINT)
  /// differ by family.
  /// @param timeout for the conversion.
  /// @return the 12-bit code, or Error::timeout.
  static auto convert(unsigned channel, milliseconds timeout)
    -> result<std::uint16_t> {
    auto const     expired = clock{}.deadline(timeout);
    constexpr auto chselr  = adc_v2_detail::chselr<G>;
    detail::set_reg<"adc", chselr>(G, 1U << (channel & 0x1FU));
    if constexpr (acknowledged) {
      while ((detail::get_reg<"adc", "isr">(G) & ccrdy) == 0U) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      detail::set_reg<"adc", "isr">(G, ccrdy);
    }
    detail::set_reg<"adc", "cr">(G,
                                 (regulator ? advregen : 0U) | aden | adstart);
    while ((detail::get_reg<"adc", "isr">(G) & eoc) == 0U) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return static_cast<std::uint16_t>(detail::get_reg<"adc", "dr">(G) &
                                      0xFFFFU); // reading DR clears EOC
  }
};

/// The timer that paces adc_scan_v2: TIM3, or on L0, where not every part has
/// that, TIM2.
inline constexpr auto scan_v2_timer = [] {
  if constexpr (std::string_view{mcu::config::mcu_family} == "l0") {
    return mcu::tim2;
  } else {
    return mcu::tim3;
  }
}();

/// Continuous scans (hal::adc_stream) on F0, G0 and L0: the update event (TRGO)
/// of scan_v2_timer starts each scan of C.order and the DMA moves the codes
/// round a circular buffer.
///
/// This ADC converts its channels from the lowest to the highest, so C.order
/// has to be in that order.
///
/// shortcut: C0, U0, WB, WBA, WL and U5's ADC4 need their EXTSEL codes looked
/// up; G0's CHSELRMOD could take any order of up to 8 channels below 15.
/// @tparam G the instance.
/// @tparam C channels, order, rate, scans per half.
/// @tparam Handler a stream_sink of frame_type.
/// @tparam Dma the ADC's DMA channel (F0, L0: DMA1 channel 1; G0: any, with
/// DMAMUX request 5).
template <auto G, adc_scan_config C, typename Handler, typename Dma>
struct adc_scan_v2 : adc_scan_base<G, C, Handler, Dma, scan_v2_timer> {
  using base =
    adc_scan_base<G, C, Handler, Dma, scan_v2_timer>; ///< The shared part.
  using adc =
    adc_v2<G, adc_config{.sample_ns = C.sample_ns}>; ///< Sets the ADC up.

  /// @cond INTERNAL
  static constexpr std::string_view family = mcu::config::mcu_family;
  /// @endcond
  static_assert(family == "f0" or family == "g0" or family == "l0",
                "hal: ADC stream of this family not implemented yet");
  static_assert(
    [] {
      for (unsigned i = 1; i < C.channels; ++i) {
        if (C.order[i] <= C.order[i - 1]) {
          return false;
        }
      }
      return C.channels >= 1 and C.order[C.channels - 1] <= 18;
    }(),
    "hal: this ADC scans from the lowest channel to the highest: sort order, "
    "each channel once, 0 to 18");
  /// CFGR1's bits for a scan: DMAEN, DMACFG (circular), EXTSEL (TIM3's TRGO is
  /// trigger 3, TIM2's on L0 2), EXTEN (rising).
  static constexpr std::uint32_t scanning =
    3U | (family == "l0" ? 2U : 3U) << 6U | 1U << 10U;

  /// The rest of CFGR1, the watchdog's bits.
  static constexpr std::uint32_t kept = 0x7CC0'0000U;

  static_assert(std::uint64_t{adc::cycles} * C.channels * hz<C.rate> <
                  adc::adcclk,
                "hal: ADC scan takes longer than its period: lower the rate, "
                "the channels or sample_ns");

  /// The ADC (init as adc_v2), the channels, DMA circular, then the timer.
  /// When the ADC's calibration fails it stays off: see running().
  static void start() {
    enable_clock<G>();
    stop(); // calibration needs the ADC and its DMA requests off
    Dma::init();
    if (not adc::init()) {
      return;
    }
    detail::set_reg<"adc", "isr">(G, 0x209FU); // CCRDY; an old OVR
    std::uint32_t used = 0;
    for (std::uint32_t i = 0; i < C.channels; ++i) {
      used |= 1U << C.order[i];
    }
    detail::set_reg<"adc", adc_v2_detail::chselr<G>>(G, used);
    if constexpr (adc::acknowledged) {
      static_cast<void>(detail::poll([] {
        return (detail::get_reg<"adc", "isr">(G) & adc::ccrdy) != 0;
      }));
    }
    Dma::template start_circular<2>(
      DmaDir::to_memory, detail::reg_address<"adc", "dr">(G),
      base::buffer.data(), static_cast<std::uint16_t>(base::items));
    detail::set_reg<"adc", "cfgr1">(
      G, (detail::get_reg<"adc", "cfgr1">(G) & kept) | scanning);
    command(adc::adstart); // on triggers
    base::trigger::start();
  }

  /// The timer, the ADC and the DMA off; adc_v2's init() turns the ADC on
  /// again for single conversions.
  static void stop() {
    base::trigger::stop();
    // ADSTP and ADDIS may be set only while there is something to stop.
    if (is(adc::adstart)) {
      command(1U << 4U); // ADSTP
      static_cast<void>(detail::poll([] {
        return not is(adc::adstart);
      }));
    }
    if (is(adc::aden)) {
      command(1U << 1U); // ADDIS
      static_cast<void>(detail::poll([] {
        return not is(adc::aden);
      }));
    }
    detail::set_reg<"adc", "cfgr1">(G,
                                    detail::get_reg<"adc", "cfgr1">(G) & kept);
    Dma::stop();
  }

private:
  static auto is(std::uint32_t bit) -> bool {
    return (detail::get_reg<"adc", "cr">(G) & bit) != 0;
  }

  /// CR's bits are write 1 to set.
  static void command(std::uint32_t bit) {
    detail::set_reg<"adc", "cr">(G, detail::get_reg<"adc", "cr">(G) | bit);
  }
};

/// @}
} // namespace erworks::hal::ip
