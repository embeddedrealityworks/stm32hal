#pragma once

/// @defgroup adc_watchdog adc_watchdog
/// @ingroup ip
/// The ADC's analog watchdog (AWD, AWD1): compares every regular conversion, or
/// one channel's, with two limits, on every F, G, H and L family.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <algorithm>
#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup adc_watchdog
/// @{

/// The watchdog of one ADC.
/// @tparam G the instance.
/// @tparam C its limits.
template <auto G, adc_watchdog_config C>
struct adc_watchdog {
  static_assert(C.low <= C.high, "hal: the watchdog's low is above its high");
  static_assert(C.channel >= -1 and C.channel <= 19,
                "hal: the watchdog's channel is -1 (all) to 19");

  /// SR, CR1 (F1, F2, F4, F7, L1), else ISR, IER, CFGR.
  static constexpr bool old = detail::has_reg<"adc", "sr", G>;

  /// The first of the names the ADC has.
  template <stdx::ct_string R, stdx::ct_string... Rs>
  static constexpr auto first() {
    if constexpr (detail::has_reg<"adc", R, G>) {
      return R;
    } else {
      static_assert(sizeof...(Rs) != 0,
                    "hal: ADC watchdog of this IP not implemented yet");
      return first<Rs...>();
    }
  }

  static constexpr auto          status = first<"sr", "isr">(); ///< AWD, AWD1.
  static constexpr std::uint32_t flag   = old ? 1U << 0 : 1U << 7;
  static constexpr auto          config_reg = first<"cr1", "cfgr", "cfgr1">();
  /// CR1: AWDIE 6, AWDSGL 9, AWDEN 23, AWDCH 4:0. CFGR: AWD1SGL 22, AWD1EN 23,
  /// AWD1CH 30:26.
  static constexpr std::uint32_t channel_shift = old ? 0 : 26;
  static constexpr std::uint32_t config_mask =
    old ? 1U << 23 | 1U << 9 | 1U << 6 | 0x1FU : 0x7CC0'0000U;
  static constexpr std::uint32_t config_bits =
    1U << 23 | (old ? 1U << 6 : 0U) |
    (C.channel < 0 ? 0U
                   : (old ? 1U << 9 : 1U << 22) |
                       static_cast<std::uint32_t>(C.channel) << channel_shift);

  /// The limits, the watchdog and its interrupt on. Before the stream's
  /// start(): the ADC takes no settings while it scans.
  /// @return nothing; Error::denied while a stream scans (never on F1, F2, F4,
  /// F7 and L1, which take them).
  static auto enable() -> result<> {
    enable_clock<G>();
    if (scanning()) {
      return std::unexpected(Error::denied);
    }
    if constexpr (old) {
      detail::set_reg<"adc", "ltr">(G, C.low);
      detail::set_reg<"adc", "htr">(G, limit(0xFFF));
    } else if constexpr (detail::has_reg<"adc", "ltr1", G>) { // H7, 16 bits
      detail::set_reg<"adc", "ltr1">(G, C.low);
      detail::set_reg<"adc", first<"htr1", "lhtr1">()>(G, C.high);
    } else {
      detail::set_reg<"adc", first<"tr1", "awd1tr", "tr">()>(
        G, static_cast<std::uint32_t>(limit(0xFFF)) << 16U | C.low);
    }
    static_cast<void>(take()); // a stale flag
    configure(config_bits);
    if constexpr (not old) {
      detail::set_reg<"adc", "ier">(G, detail::get_reg<"adc", "ier">(G) | flag);
    }
    return {};
  }

  /// The watchdog and its interrupt off.
  /// @return as enable().
  static auto disable() -> result<> {
    if (scanning()) {
      return std::unexpected(Error::denied);
    }
    if constexpr (not old) {
      detail::set_reg<"adc", "ier">(G,
                                    detail::get_reg<"adc", "ier">(G) & ~flag);
    }
    configure(0);
    return {};
  }

  /// Whether a code was out of range since the last call.
  static auto take() -> bool {
    if ((detail::get_reg<"adc", status>(G) & flag) == 0) {
      return false;
    }
    // SR: a 0 clears; ISR: a 1.
    detail::set_reg<"adc", status>(G, old ? ~flag : flag);
    return true;
  }

  /// The ADC's exception: its own, or ADC1's for an ADC2 that shares it.
  static constexpr irq_num_t number = [] {
    constexpr std::string_view n{decltype(G)::name};
    constexpr auto const      *own = detail::find_irq(n);
    constexpr auto const      *e =
      own != nullptr ? own : detail::find_irq(n == "adc2" ? "adc1" : "adc");
    static_assert(e != nullptr, "hal: no ADC interrupt in the part data");
    return irq_num_t{16U + e->number};
  }();

private:
  static constexpr auto limit(std::uint16_t top) -> std::uint16_t {
    static_assert(C.low <= 0xFFF or detail::has_reg<"adc", "ltr1", G>,
                  "hal: the watchdog's low is above this ADC's top code");
    return std::min(C.high, top);
  }

  static auto scanning() -> bool {
    if constexpr (old) {
      return false;
    } else { // ADSTART
      return (detail::get_reg<"adc", "cr">(G) & 1U << 2) != 0;
    }
  }

  static void configure(std::uint32_t bits) {
    detail::set_reg<"adc", config_reg>(
      G, (detail::get_reg<"adc", config_reg>(G) & ~config_mask) | bits);
  }
};

/// @}
} // namespace erworks::hal::ip
