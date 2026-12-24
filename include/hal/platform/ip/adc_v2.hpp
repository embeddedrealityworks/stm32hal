#pragma once

/// @defgroup adc_v2 adc_v2
/// @ingroup ip
/// ADC with CFGR1/CHSELR (F0, C0, G0, L0, U0, WB, WBA, WL; U5's ADC4): 12
/// bits, one software-started conversion of one channel at a time,
/// timeouts on hal::clock. init(): the regulator where CR has ADVREGEN,
/// calibration, the enable (RM0360 13.4, RM0444 15.3). The temperature
/// sensor and VREFINT are turned on, as on the other ADCs.
///
/// shortcut: the longest sample time on every channel (SMP 7: 160.5 or
/// 239.5 ADC clocks); add a sample time to adc_config when a fast scan
/// needs it.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/adc_v1.hpp> // adc_config
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <cstdint>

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
  static constexpr std::uint32_t aden = 1U << 0, adstart = 1U << 2,
                                 advregen = 1U << 28, adcal = 1U << 31;
  static constexpr std::uint32_t adrdy = 1U << 0, eoc = 1U << 2,
                                 ccrdy  = 1U << 13;
  static constexpr std::uint32_t vrefen = 1U << 22, tsen = 1U << 23;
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
    detail::set_reg<"adc", "smpr">(G, 7U);
    detail::set_reg<"adc", "ccr">(G, detail::get_reg<"adc", "ccr">(G) | vrefen |
                                       tsen);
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

/// @}
} // namespace erworks::hal::ip
