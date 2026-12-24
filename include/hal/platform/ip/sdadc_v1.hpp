#pragma once

/// @defgroup sdadc_v1 sdadc_v1
/// @ingroup ip
/// SDADC (F37x), a 16-bit sigma-delta converter, as a hal::adc_device:
/// single-ended offset mode at gain 1 (0 V to the reference reads 0 to
/// 65535), one software-started injected conversion per convert().
///
/// The SDADC clock is SYSCLK through RCC_CFGR.SDPRE, kept within 0.5 to
/// 6 MHz; PWR_CR.ENSDx powers the analog part. REFV (the reference) is shared
/// by the three SDADCs and set from this instance.
///
/// shortcut: no calibration, differential mode, gains above 1, regular
/// group, DMA or synchronisation with SDADC1. Add them when an app needs one.
#include <hal/adc.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>
#include <hal/units.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup sdadc_v1
/// @{

/// The SDADC's reference (CR1.REFV).
enum class SdadcRef : std::uint8_t {
  external = 0, ///< VREFSD+ pin: sdadc_config::vref.
  vref1v22 = 1, ///< Internal 1.22 V.
  vref1v8  = 2, ///< Internal 1.8 V.
  vddsd    = 3, ///< VDDSD: sdadc_config::vref.
};

/// SDADC settings.
struct sdadc_config {
  SdadcRef   ref = SdadcRef::vddsd; ///< The reference.
  millivolts vref =
    3300 * mp_units::si::milli<mp_units::si::volt>; ///< Its voltage, for
                                                    ///< external and vddsd.
};

namespace ip {
  /// @addtogroup sdadc_v1
  /// @{

  /// SDADC.
  /// @tparam G the instance (`mcu::sdadc1`, 2 or 3).
  /// @tparam C its settings.
  template <auto G, sdadc_config C = {}>
  struct sdadc_v1 : adc_base {
    static_assert(detail::has_reg<"sdadc", "jchgr", G>,
                  "hal: not an SDADC instance");
    static_assert(detail::group<mcu::pwr>,
                  "hal: SDADC needs PWR (PWR_CR.ENSDx)");

    static constexpr unsigned   bits       = 16; ///< Resolution.
    static constexpr millivolts full_scale = [] {
      using mp_units::si::milli, mp_units::si::volt;
      switch (C.ref) {
      case SdadcRef::vref1v22:
        return millivolts{1220 * milli<volt>};
      case SdadcRef::vref1v8:
        return millivolts{1800 * milli<volt>};
      default:
        return C.vref;
      }
    }(); ///< The voltage of code 2^16.

    /// SDPRE for the smallest SYSCLK divider giving at most 6 MHz (0:
    /// undivided).
    static constexpr auto sdpre = [] {
      constexpr std::uint32_t sys = mcu::config::clocks::sysclk_hz;
      constexpr std::array<std::uint32_t, 16> divs = {
        2, 4, 6, 8, 10, 12, 14, 16, 20, 24, 28, 32, 36, 40, 44, 48};
      struct pick {
        std::uint32_t code, hz;
      };
      if (sys <= 6'000'000) {
        return pick{0, sys};
      }
      for (std::uint32_t i = 0; i < divs.size(); ++i) {
        if (sys / divs[i] <= 6'000'000) {
          return pick{0x10U | i, sys / divs[i]};
        }
      }
      return pick{0x1FU, sys / 48};
    }();
    static_assert(sdpre.hz >= 500'000 and sdpre.hz <= 6'000'000,
                  "hal: SDADC clock out of 0.5 to 6 MHz");

    /// The instance number, for PWR_CR.ENSDx.
    static constexpr char unit = std::string_view{decltype(G)::name}.back();

    /// Clock, analog power, reference, on; channels in single-ended offset
    /// mode.
    static auto init() -> result<> {
      enable_clock<mcu::pwr>();
      if constexpr (unit == '1') {
        detail::set<"pwr", "cr">(mcu::pwr, detail::value<"ensd1">{1});
      } else if constexpr (unit == '2') {
        detail::set<"pwr", "cr">(mcu::pwr, detail::value<"ensd2">{1});
      } else {
        detail::set<"pwr", "cr">(mcu::pwr, detail::value<"ensd3">{1});
      }
      detail::set<"rcc", "cfgr">(mcu::rcc, detail::value<"sdpre">{sdpre.code});
      enable_clock<G>();

      set<"cr1">(std::uint32_t{static_cast<std::uint8_t>(C.ref)}
                 << 8); // REFV, ADON off
      set<"cr2">(1U);   // ADON
      if (auto r = detail::poll([] -> result<bool> {
            return (get<"isr">() & isr_stabip) == 0;
          });
          !r) {
        return r;
      }
      set<"cr1">(get<"cr1">() | cr1_init);
      if (auto r = detail::poll([] -> result<bool> {
            return (get<"isr">() & isr_initrdy) != 0;
          });
          !r) {
        return r;
      }
      set<"conf0r">(
        1U << 26); // SE0 01: single-ended offset; GAIN0 0: x1; COMMON0 VSSSD
      set<"confchr1">(0); // every channel on configuration 0
      set<"confchr2">(0);
      set<"cr1">(get<"cr1">() & ~cr1_init);
      return {};
    }

    /// One injected conversion of channel (0 to 8).
    /// @return the code, or Error::denied past channel 8, Error::timeout.
    auto convert(unsigned channel, milliseconds) const
      -> result<std::uint16_t> {
      if (channel > 8) {
        return std::unexpected(Error::denied);
      }
      set<"jchgr">(1U << channel);
      set<"cr2">(get<"cr2">() | cr2_jswstart);
      if (auto r = detail::poll([] -> result<bool> {
            return (get<"isr">() & isr_jeocf) != 0;
          });
          !r) {
        return std::unexpected(r.error());
      }
      // JDATA is signed in offset mode: -32768 at 0 V. Reading clears JEOCF.
      return static_cast<std::uint16_t>((get<"jdatar">() & 0xFFFFU) ^ 0x8000U);
    }

  private:
    static constexpr std::uint32_t cr1_init     = 1U << 31;
    static constexpr std::uint32_t cr2_jswstart = 1U << 15;
    static constexpr std::uint32_t isr_initrdy  = 1U << 31;
    static constexpr std::uint32_t isr_stabip   = 1U << 15;
    static constexpr std::uint32_t isr_jeocf    = 1U << 1;

    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"sdadc", R>(G, v);
    }

    template <stdx::ct_string R>
    static auto get() -> std::uint32_t {
      return detail::get_reg<"sdadc", R>(G);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
