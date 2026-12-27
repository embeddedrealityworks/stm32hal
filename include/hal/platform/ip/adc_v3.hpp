#pragma once

/// @defgroup adc_v3 adc_v3
/// @ingroup ip
/// ADC with ISR/CR/CFGR/SQR (F3, G4, H5, L4, L5, N6, U3, WB: 12 bits; H7: 16
/// and U5's ADC1: 14; H7, U3, U5 with channel preselection, PCSEL), one
/// software-started conversion at a time, timeouts on hal::clock. init()
/// leaves deep power-down (where CR has DEEPPWD), runs the voltage regulator
/// start-up, the single-ended calibration and the enable (RM0316 15.3,
/// RM0440 21.4.6, RM0351 18.4.6). adc_scan_v3 scans continuously on a timer
/// into a circular buffer (F3, G4, H5, H7, L4, L5).
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/adc_v1.hpp> // adc_config
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup adc_v3
/// @{

/// ADC v3 (F3, G4, L4, L5, WB, H7, U5): hal::adc_device.
/// @tparam G the instance (`mcu::adc1`...`adc4`).
/// @tparam C its configuration.
template <auto G, adc_config C>
struct adc_v3 : adc_base {
  /// H7, U5: a channel converts only when preselected in PCSEL.
  static constexpr bool     pcsel = detail::has_reg<"adc", "pcsel", G>;
  /// H7: BOOST (the analog bias for the ADC clock), set to its highest.
  static constexpr bool     boost = detail::has_field<"adc", "cr", "boost", G>;
  /// Resolution, CFGR.RES at reset: 16 bits on H7 (BOOST), 14 on U5's ADC1
  /// (CALINDEX), else 12 (U3 too, with PCSEL).
  static constexpr unsigned bits =
    boost                                           ? 16
    : detail::has_field<"adc", "cr", "calindex", G> ? 14
                                                    : 12;
  static constexpr millivolts full_scale =
    C.vref; ///< The voltage of code 2^bits: VREF+.

  /// ADC clock HCLK / 2 (CKMODE 2): synchronous, needs no RCC prescaler, at
  /// 36 MHz under the 72 MHz limit.
  /// With DEEPPWD (G4, L4, L5, WB): HCLK / 4, G4's 170 MHz under its 60 MHz
  /// limit.
  static constexpr bool deep_power_down =
    detail::has_field<"adc", "cr", "deeppwd", G>;
  /// N6: no ADVREGEN (no regulator to start), and no CKMODE: the ADC clock
  /// comes from RCC.
  /// shortcut: the N6 ADC kernel clock is left at RCC's reset selection;
  /// pick it in RCC when a part's reset source is too fast or off.
  static constexpr bool regulator =
    detail::has_field<"adc", "cr", "advregen", G>;
  static constexpr std::uint32_t ckmode = not regulator     ? 0
                                          : deep_power_down ? 3
                                                            : 2;

  /// @cond INTERNAL
  static constexpr std::string_view         family = mcu::config::mcu_family;
  /// @endcond
  /// ST's headers: F3 1.5 to 601.5 ADC clocks, H7 at 16 bits 1.5 to 810.5, the
  /// others 2.5 to 640.5.
  static constexpr detail::adc_sample_times sample_times =
    family == "f3" ? detail::adc_sample_times{3, 5, 9, 15, 39, 123, 363, 1203}
    : boost ? detail::adc_sample_times{3, 5, 17, 33, 65, 129, 775, 1621}
            : detail::adc_sample_times{5, 13, 25, 49, 95, 185, 495, 1281};
  /// The ADC clock. H7 with BOOST from revision V on has half of it: sample_ns
  /// counts on the faster, scan rates on the slower.
  static constexpr std::uint32_t adcclk =
    mcu::config::clocks::hclk_hz / (deep_power_down ? 4 : 2);
  static constexpr std::uint32_t sample =
    detail::adc_sample_code(sample_times, adcclk, C.sample_ns); ///< SMPx.
  static_assert(sample < 8,
                "hal: the ADC can't sample that long: lower sample_ns");
  // shortcut: the others' sample times (and N6's clock) aren't looked up; the
  // code 7 is their longest too.
  static_assert(C.sample_ns == 0 or family == "f3" or family == "g4" or
                  family == "h5" or family == "h7" or family == "l4" or
                  family == "l5",
                "hal: sample_ns of this family not implemented yet");
  /// ADC clocks a conversion takes: the sample time and 12.5 (16 bits 8.5).
  static constexpr std::uint32_t cycles =
    (sample_times[sample] + (boost ? 17U : 25U)) / 2U;
  /// Channels 1 to 9 (0 to 9 with PCSEL).
  static constexpr std::uint32_t smpr1 =
    detail::adc_sample_fields(sample) & (pcsel ? 0x3FFF'FFFFU : 0x3FFF'FFF8U);
  /// Channels 10 to 18 (to 19 with PCSEL).
  static constexpr std::uint32_t smpr2 =
    detail::adc_sample_fields(sample) & (pcsel ? 0x3FFF'FFFFU : 0x07FF'FFFFU);
  // shortcut: H7's ADC clock is HCLK / 4 (CKMODE 3) here; its limit is 50
  // MHz. Use the CCR prescaler on the kernel clock when an H7 runs above 200
  // MHz.
  static_assert(not boost or mcu::config::clocks::hclk_hz / 4 <= 50'000'000,
                "hal: H7 ADC clock HCLK / 4 above 50 MHz: lower HCLK or add "
                "the kernel clock prescaler");

  /// tADCVREG_STUP is 10 us: register reads take a cycle or more.
  static constexpr std::uint32_t vreg_polls =
    10 * (mcu::config::clocks::hclk_hz / 1'000'000);

  /// The common block G shares: ADC1/2's, or the one of ADC3 to ADC5 (F3, G4,
  /// H7; L4's three share one).
  static constexpr auto common = [] {
    constexpr std::string_view n{decltype(G)::name};
    if constexpr (detail::group<mcu::adc_common2> and
                  (n == "adc3" or n == "adc4" or n == "adc5")) {
      return mcu::adc_common2;
    } else {
      return mcu::adc_common;
    }
  }();

  /// Regulator start-up, single-ended calibration, enable (RM0316 15.3).
  /// @return nothing, or Error::timeout when calibration or enable never ends.
  static auto init() -> result<> {
    enable_clock<G>();
    // shortcut: the temperature sensor and VREFINT always on, as on ADC v1.
    // CCR: CKMODE 17:16, VREFEN 22, the sensor 23 (TSEN, G4's VSENSESEL,
    // L4's CH17SEL); in the common block, or the ADC's own (WB).
    // N6: VREFEN only (22); its CCR has neither CKMODE nor TSEN.
    constexpr std::uint32_t ccr_mask =
                              regulator ? 3U << 16 | 3U << 22 : 1U << 22,
                            ccr_bits =
                              regulator ? ckmode << 16 | 3U << 22 : 1U << 22;
    if constexpr (detail::group<common>) {
      detail::set_reg<"adc", "ccr">(
        common, (detail::get_reg<"adc", "ccr">(common) & ~ccr_mask) | ccr_bits);
    } else {
      static_assert(detail::has_reg<"adc", "ccr", G>,
                    "hal: no ADC common block on this part");
      detail::set_reg<"adc", "ccr">(
        G, (detail::get_reg<"adc", "ccr">(G) & ~ccr_mask) | ccr_bits);
    }
    // ADVREGEN: reset 10 (off), through 00 to 01 (on); with DEEPPWD (reset
    // 1) a one-bit ADVREGEN, set once DEEPPWD is clear.
    if constexpr (deep_power_down) {
      detail::set<"adc", "cr">(G, detail::value<"deeppwd">{0});
    }
    if constexpr (regulator) {
      detail::set<"adc", "cr">(G, detail::value<"advregen">{0});
      detail::set<"adc", "cr">(G, detail::value<"advregen">{1});
    }
    if constexpr (boost) {
      detail::set_reg<"adc", "cr">(
        G, detail::get_reg<"adc", "cr">(G) |
             detail::field_mask<"adc", "cr", "boost", G>);
    }
    for (std::uint32_t i = 0; i < vreg_polls; ++i) {
      static_cast<void>(detail::get_reg<"adc", "isr">(G));
    }
    auto const expired =
      clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>);
    // ADCAL (31), ADCALDIF (30) clear: single-ended. Raw: U5 has no ADCALDIF.
    detail::set_reg<"adc", "cr">(
      G, (detail::get_reg<"adc", "cr">(G) & ~(1U << 30)) | 1U << 31);
    while (detail::get<"adc", "cr", "adcal">(G) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"adc", "smpr1">(G, smpr1);
    detail::set_reg<"adc", "smpr2">(G, smpr2);
    if constexpr (family == "f3") {
      // JQM: inject()'s context leaves the queue once done. The others have
      // the queue off (JQDIS) from reset.
      detail::set_reg<"adc", "cfgr">(G, detail::get_reg<"adc", "cfgr">(G) |
                                          1U << 21);
    }
    // ADEN no sooner than 4 ADC clocks after ADCAL clears: the writes above
    // take that long.
    detail::set<"adc", "cr">(G, detail::value<"aden">{1});
    while (detail::get<"adc", "isr", "adrdy">(G) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"adc", "isr">(G, 1U); // ADRDY is write 1 to clear
    return {};
  }

  /// One software-started conversion.
  /// @param channel 1 to 18; 16 and up are internal (temperature on ADC1
  /// only, VBAT, VREFINT); init() turns the temperature sensor and VREFINT on.
  /// @param timeout for the conversion.
  /// @return the code (bits wide), or Error::timeout.
  static auto convert(unsigned channel, milliseconds timeout)
    -> result<std::uint16_t> {
    auto const expired = clock{}.deadline(timeout);
    if constexpr (pcsel) {
      detail::set_reg<"adc", "pcsel">(
        G, 1U << (channel & 0x1FU)); // only while ADSTART is clear
    }
    detail::set_reg<"adc", "sqr1">(G, (channel & 0x1FU) << 6U); // SQ1, L = 0
    detail::set<"adc", "cr">(G, detail::value<"adstart">{1});
    while (detail::get<"adc", "isr", "eoc">(G) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    // Reading DR clears EOC.
    return static_cast<std::uint16_t>(detail::get_reg<"adc", "dr">(G) &
                                      0xFFFFU);
  }

  /// One conversion that goes before the regular ones, so also while a stream
  /// scans (an injected conversion).
  /// @param channel as convert(). With PCSEL (H7), while a stream scans, only
  /// one of its channels.
  /// @param timeout for the conversion.
  /// @return the code; Error::denied for another channel there; Error::timeout.
  static auto inject(unsigned channel, milliseconds timeout)
    -> result<std::uint16_t> {
    static_assert(family == "f3" or family == "g4" or family == "h5" or
                    family == "h7" or family == "l4" or family == "l5",
                  "hal: ADC inject() of this family not implemented yet");
    constexpr bool wide = family == "g4" or family == "h5" or family == "h7";
    constexpr std::uint32_t adstart = 1U << 2, jadstart = 1U << 3,
                            jadstp = 1U << 5, jeos = 1U << 6;
    auto const              cr = [] {
      return detail::get_reg<"adc", "cr">(G);
    };
    auto const expired = clock{}.deadline(timeout);
    if constexpr (pcsel) {
      auto const used = detail::get_reg<"adc", "pcsel">(G);
      auto const bit  = 1U << (channel & 0x1FU);
      if ((used & bit) == 0) {
        if ((cr() & adstart) != 0) {
          return std::unexpected(Error::denied);
        }
        detail::set_reg<"adc", "pcsel">(G, used | bit);
      }
    }
    detail::set_reg<"adc", "isr">(G, jeos); // write 1 to clear
    detail::set_reg<"adc", "jsqr">(G, (channel & 0x1FU) << (wide ? 9U : 8U));
    detail::set_reg<"adc", "cr">(G, cr() | jadstart);
    while ((detail::get_reg<"adc", "isr">(G) & jeos) == 0) {
      if (expired()) {
        if ((cr() & jadstart) != 0) {
          detail::set_reg<"adc", "cr">(G, cr() | jadstp);
        }
        return std::unexpected(Error::timeout);
      }
    }
    return static_cast<std::uint16_t>(detail::get_reg<"adc", "jdr1">(G) &
                                      0xFFFFU);
  }
};

/// L41x to L44x have no TIM3, whatever their SVDs say.
inline constexpr bool scan_on_tim2 = [] {
  constexpr std::string_view line = mcu::config::mcu_line;
  return line.starts_with("l41") or line.starts_with("l42") or
         line.starts_with("l43") or line.starts_with("l44");
}();

/// The timer that paces adc_scan_v3: TIM3, or TIM2 on a part without.
inline constexpr auto scan_timer = [] {
  if constexpr (scan_on_tim2) {
    return mcu::tim2;
  } else {
    return mcu::tim3;
  }
}();

/// Continuous scans (hal::adc_stream) on every ADC of F3, G4, L4, L5 and
/// H74x/H75x, and ADC1 and ADC2 of H5 and the other H7: the update event (TRGO)
/// of scan_timer starts each scan of C.order and the DMA moves the codes round
/// a circular buffer.
///
/// Two ADCs may scan at once, at one rate: both use scan_timer, so the last
/// start() sets it and either stop() stops both.
///
/// shortcut: the others need their EXTSEL codes and, on U5 and N6, another DMA
/// setting looked up.
/// @tparam G the instance.
/// @tparam C channels, order, rate, scans per half.
/// @tparam Handler a stream_sink of frame_type.
/// @tparam Dma the ADC's DMA channel (F303, L4: ADC1 DMA1 channel 1; F303's
/// ADC2, ADC4 and ADC3 DMA2 channels 1, 2 and 5; any on the others, ADC1's
/// request being 5 on G4, L4+ and L5, 9 on H7 (a stream), 0 on H5 (GPDMA);
/// ADC2's to ADC5's 36 to 39 on G4; ADC2's 6 on L5, 10 on H7, 1 on H5; ADC3's
/// 115 on H7).
template <auto G, adc_scan_config C, typename Handler, typename Dma>
struct adc_scan_v3 : adc_scan_base<G, C, Handler, Dma, scan_timer> {
  using base =
    adc_scan_base<G, C, Handler, Dma, scan_timer>; ///< The shared part.
  using adc =
    adc_v3<G, adc_config{.sample_ns = C.sample_ns}>; ///< Sets the ADC up.

  /// @cond INTERNAL
  static constexpr std::string_view family = mcu::config::mcu_family;
  /// @endcond
  static_assert(family == "f3" or family == "g4" or family == "h5" or
                  family == "h7" or family == "l4" or family == "l5",
                "hal: ADC stream of this family not implemented yet");
  /// ADC3, 4 or 5.
  static constexpr bool upper = base::name == stdx::ct_string{"adc3"} or
                                base::name == stdx::ct_string{"adc4"} or
                                base::name == stdx::ct_string{"adc5"};
  static_assert(not upper or family == "f3" or family == "g4" or
                  family == "l4" or adc::boost,
                "hal: ADC stream on this part is ADC1 or ADC2");
  /// EXTSEL as wide as on G4, H5 and H7.
  static constexpr bool wide =
    family == "g4" or family == "h5" or family == "h7";
  /// CFGR.EXTSEL, 5 bits from bit 5 when wide, else 4 from bit 6 (in raw bits:
  /// some SVDs split it). TIM3's TRGO is trigger 4, on F3's ADC3 and ADC4 11;
  /// TIM2's is 11.
  static constexpr std::uint32_t extsel =
    (scan_on_tim2 or (family == "f3" and upper) ? 11U : 4U) << (wide ? 5U : 6U);
  /// CFGR's bits for a scan: DMAEN, DMACFG (circular; both are H7's DMNGT),
  /// EXTEN (rising).
  static constexpr std::uint32_t scanning = 3U | extsel | 1U << 10U;
  /// All of those fields.
  static constexpr std::uint32_t scan_mask =
    3U | (wide ? 0x1FU << 5U : 0xFU << 6U) | 3U << 10U;

  static_assert(std::uint64_t{adc::cycles} * C.channels * hz<C.rate> <
                  adc::adcclk / (adc::boost ? 2 : 1),
                "hal: ADC scan takes longer than its period: lower the rate, "
                "the channels or sample_ns");

  /// The ADC (init as adc_v3), the sequence, DMA circular, then the timer.
  /// When the ADC's calibration fails it stays off: see running().
  static void start() {
    enable_clock<G>();
    stop(); // calibration needs the ADC off
    Dma::init();
    if (not adc::init()) {
      return;
    }
    detail::set_reg<"adc", "isr">(G, 0x7FF); // an old OVR would hold it up
    // Five positions a register, 6 bits each; L is SQR1's first.
    std::uint32_t sqr[4] = {C.channels - 1U, 0, 0, 0};
    for (std::uint32_t i = 1; i <= C.channels; ++i) {
      sqr[i / 5] |= (C.order[i - 1] & 0x1FU) << (6U * (i % 5));
    }
    detail::set_reg<"adc", "sqr1">(G, sqr[0]);
    detail::set_reg<"adc", "sqr2">(G, sqr[1]);
    detail::set_reg<"adc", "sqr3">(G, sqr[2]);
    detail::set_reg<"adc", "sqr4">(G, sqr[3]);
    if constexpr (adc::pcsel) {
      std::uint32_t used = 0;
      for (std::uint32_t i = 0; i < C.channels; ++i) {
        used |= 1U << (C.order[i] & 0x1FU);
      }
      detail::set_reg<"adc", "pcsel">(G, used);
    }
    Dma::template start_circular<2>(
      DmaDir::to_memory, detail::reg_address<"adc", "dr">(G),
      base::buffer.data(), static_cast<std::uint16_t>(base::items));
    configure(scanning);
    detail::set<"adc", "cr">(G, detail::value<"adstart">{1}); // on triggers
    base::trigger::start();
  }

  /// The timer, the ADC and the DMA off; adc_v3's init() turns the ADC on
  /// again for single conversions.
  static void stop() {
    base::trigger::stop();
    // ADSTP and ADDIS may be set only while there is something to stop.
    if (detail::get<"adc", "cr", "adstart">(G) != 0) {
      detail::set<"adc", "cr">(G, detail::value<"adstp">{1});
      static_cast<void>(detail::poll([] {
        return detail::get<"adc", "cr", "adstart">(G) == 0;
      }));
    }
    if (detail::get<"adc", "cr", "aden">(G) != 0) {
      detail::set<"adc", "cr">(G, detail::value<"addis">{1});
      static_cast<void>(detail::poll([] {
        return detail::get<"adc", "cr", "aden">(G) == 0;
      }));
    }
    configure(0);
    Dma::stop();
  }

private:
  static void configure(std::uint32_t bits) {
    detail::set_reg<"adc", "cfgr">(
      G, (detail::get_reg<"adc", "cfgr">(G) & ~scan_mask) | bits);
  }
};

/// @}
} // namespace erworks::hal::ip
