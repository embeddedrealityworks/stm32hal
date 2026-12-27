#pragma once

/// @defgroup dac_v1 dac_v1
/// @ingroup ip
/// DAC with CR/DHR12Rx (every family with a DAC but WL3x): two 12-bit channels
/// (one on U0, WL and small parts), output buffer on, no trigger, so the output
/// follows each write one APB cycle later.
#include <hal/dac.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/sender.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup dac_v1
/// @{

/// DAC settings.
struct dac_config {
  millivolts vref = 3300 * mp_units::si::milli<mp_units::si::volt>; ///< VREF+
  bool       channel1 = true;                                       ///< PA4
  bool       channel2 = true;                                       ///< PA5
};

namespace ip {
  /// @addtogroup dac_v1
  /// @{

  /// DAC v1: two 12-bit channels, buffered, untriggered; hal::dac_device.
  /// @tparam G the instance.
  /// @tparam C its configuration.
  template <auto G, dac_config C>
  struct dac_v1 : dac_base {
    /// U0, WL and smaller parts have channel 1 only; so do the lines below
    /// (ST's headers have no EN2), whatever their SVDs say.
    static constexpr bool two_channels =
      detail::has_reg<"dac", "dhr12r2", G> and[] {
      constexpr std::string_view line = mcu::config::mcu_line;
      return not(line.starts_with("l45") or line.starts_with("l46") or
                 line.starts_with("l05") or line.starts_with("l06") or
                 line == "f051" or line == "f058" or line == "f301" or
                 line == "f302" or line == "f318");
    }
    ();
    static constexpr unsigned   channels = two_channels ? 2 : 1; ///< Outputs.
    static constexpr unsigned   bits     = 12; ///< Resolution.
    static constexpr millivolts full_scale =
      C.vref; ///< The voltage of code 2^bits: VREF+.

    /// HFSEL (MCR[15:14], G4, H5, U3, U5): 1 above 80 MHz AHB, 2 above 160 MHz.
    static constexpr bool hfsel = detail::has_field<"dac", "mcr", "hfsel", G> or
                                  detail::has_field<"dac", "mcr", "hfsel0", G>;
    static constexpr std::uint32_t hfsel_code = [] {
      constexpr std::uint32_t hz = mcu::config::clocks::hclk_hz;
      return hz > 160'000'000 ? 2U : hz > 80'000'000 ? 1U : 0U;
    }();
    /// G4's DAC3 and DAC4 have no pins: MODEx 3, on-chip peripherals, buffer
    /// off.
    static constexpr bool internal = [] {
      constexpr std::string_view n{decltype(G)::name};
      return n == "dac3" or n == "dac4";
    }();
    static constexpr bool ready_flags =
      detail::has_field<"dac", "sr", "dac1rdy", G>;

    /// Clock on, the configured channels enabled with their buffer; where SR
    /// has DACxRDY (G4, H5, U3, U5), waits for each.
    ///
    /// shortcut: a channel that never gets ready is not reported (init() is
    /// void in hal::dac_device); write() then goes ahead.
    static void init() {
      enable_clock<G>();
      set_mode();
      // EN1 (bit 0), EN2 (bit 16); trigger off, buffer on: BOFFx = 0 on
      // F1-F4/L1, and the reset MCR (MODEx = 0) where the buffer moved there
      // (G4, L4, U5...).
      constexpr std::uint32_t enabled =
        (C.channel1 ? 1U : 0U) | (two_channels and C.channel2 ? 1U << 16U : 0U);
      detail::set_reg<"dac", "cr">(G, enabled);
      wait_ready(enabled);
    }

    /// MCR, where it needs more than its reset value: while both channels are
    /// off.
    static void set_mode() {
      if constexpr (hfsel or internal) {
        // MODEx 0 (pin, buffered) where the buffer moved to MCR (G0, G4, H5,
        // H7, L4, L5, U0, U3, U5), or 3 on G4's internal DACs.
        constexpr std::uint32_t mode = internal ? 3U : 0U;
        detail::set_reg<"dac", "mcr">(G, hfsel_code << 14 | mode |
                                           (two_channels ? mode << 16 : 0U));
      }
    }

    /// Waits for DACxRDY, where SR has them.
    /// @param enabled the channels, as CR's EN bits (0 and 16).
    static void wait_ready(std::uint32_t enabled) {
      if constexpr (ready_flags) {
        std::uint32_t const want = enabled << 11U;
        static_cast<void>(detail::poll([want] -> result<bool> {
          return (detail::get_reg<"dac", "sr">(G) & want) == want;
        }));
      }
    }

    /// Sets one output (DHR12Rx), in effect one APB cycle later.
    /// @param channel 0 for DAC channel 1 (PA4), 1 for channel 2 (PA5).
    /// @param code 0 to 4095.
    /// @return a sender; fails with Error::absent for channel 1 on a
    /// one-channel DAC.
    static auto write(unsigned channel, std::uint16_t code) -> async::sender
      auto {
      return result_of([channel, code]() -> result<> {
        std::uint32_t const v = code & 0xFFFU;
        if (channel == 0) {
          detail::set_reg<"dac", "dhr12r1">(G, v);
        } else if constexpr (two_channels) {
          detail::set_reg<"dac", "dhr12r2">(G, v);
        } else {
          return std::unexpected(Error::absent);
        }
        return {};
      });
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
