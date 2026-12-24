#pragma once

/// @defgroup lcd_v1 lcd_v1
/// @ingroup ip
/// The segment LCD controller (L0, L1, L4, U0, WB, WL3) as a
/// hal::segment_display: 1 to 8 COMs (static, 1/2 to 1/8 duty), bias 1/2 to
/// 1/4, the internal step-up converter for VLCD, the frame rate from the LCD
/// clock (the RTC's: LSE or LSI, so the RTC clock must run first) by PS and
/// DIV, the contrast (CC) and pulse-on time (PON) from the config.
///
/// The display RAM is one or two words per COM: RAM_COMx_0/1 (L0),
/// RAM_COMx (L1, L4, WB, WL3), RAMn with COMx at 2x and 2x+1 (L4+, U0).
/// set() writes it; update() requests the transfer (UDR) and waits for
/// UDD, so set() after update() returns is never lost.
///
/// shortcut: no blink, dead time, high drive, external VLCD or SEG/COM
/// remap (MUX_SEG) and no interrupts. Add them with the first glass that needs
/// them.
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <utility>

namespace erworks::hal {
/// @addtogroup lcd_v1
/// @{

/// The glass and its drive.
struct lcd_config {
  unsigned      coms     = 4;     ///< 1 (static), 2, 3, 4 or 8.
  unsigned      bias     = 3;     ///< 1/bias: 2, 3 or 4 (static: ignored).
  unsigned      frame_hz = 60;    ///< Wanted frame rate; the closest PS/DIV.
  std::uint32_t clock_hz = 32768; ///< The LCD (RTC) clock.
  unsigned      contrast = 4;     ///< CC, 0 (2.6 V) to 7 (3.5 V).
  unsigned      pulse_on = 4;     ///< PON, 0 to 7 (longer for more current).
};

namespace ip {
  /// @addtogroup lcd_v1
  /// @{

  /// PS and DIV for a frame rate: f = clock / (2^PS x (16 + DIV) x coms).
  struct lcd_div {
    std::uint32_t ps, div, hz;
  };

  constexpr auto lcd_divider(std::uint32_t clock_hz,
                             unsigned      coms,
                             unsigned      frame_hz) -> lcd_div {
    lcd_div       best{0, 0, 0};
    std::uint32_t best_err = ~0U;
    for (std::uint32_t ps = 0; ps <= 15; ++ps) {
      for (std::uint32_t div = 0; div <= 15; ++div) {
        std::uint32_t const hz  = clock_hz / ((1U << ps) * (16U + div) * coms);
        std::uint32_t const err = hz > frame_hz ? hz - frame_hz : frame_hz - hz;
        if (err < best_err) {
          best_err = err;
          best     = {ps, div, hz};
        }
      }
    }
    return best;
  }

  /// Segment LCD.
  /// @tparam G the instance (`mcu::lcd`).
  /// @tparam C the glass.
  template <auto G, lcd_config C = lcd_config{}>
  struct lcd_v1 {
    static_assert(detail::has_reg<"lcd", "fcr", G>,
                  "hal: not a segment LCD controller");
    static_assert(C.coms == 1 or C.coms == 2 or C.coms == 3 or C.coms == 4 or
                    C.coms == 8,
                  "hal: LCD COMs 1, 2, 3, 4 or 8");
    static_assert(C.bias >= 2 and C.bias <= 4, "hal: LCD bias 1/2, 1/3 or 1/4");
    static_assert(C.contrast <= 7 and C.pulse_on <= 7);

    /// The RAM word w (0, 1) of COM n, by layout.
    template <unsigned N, unsigned W>
    static constexpr auto ram = [] {
      constexpr auto split = stdx::ct_string{"ram_com"} + detail::num<N> +
                             stdx::ct_string{"_"} + detail::num<W>;
      constexpr auto com   = stdx::ct_string{"ram_com"} + detail::num<N>;
      constexpr auto flat  = stdx::ct_string{"ram"} + detail::num<2 * N + W>;
      if constexpr (detail::has_reg<"lcd", "ram_com0_0", G>) {
        return split;
      } else if constexpr (detail::has_reg<"lcd", "ram_com0", G>) {
        return com;
      } else {
        return flat;
      }
    }();
    /// Words per COM: 2 where RAM_COMx_1 or RAM1 exists.
    static constexpr unsigned words = detail::has_reg<"lcd", "ram_com0_1", G> or
                                          detail::has_reg<"lcd", "ram1", G>
                                        ? 2
                                        : 1;

    static constexpr unsigned coms     = C.coms;
    static constexpr unsigned segments = 32 * words;

    static constexpr lcd_div div = lcd_divider(C.clock_hz, C.coms, C.frame_hz);
    static_assert(div.hz != 0, "hal: LCD clock too slow for this frame rate");
    /// FCR: PS, DIV, CC, PON.
    static constexpr std::uint32_t fcr =
      div.ps << 22 | div.div << 18 | C.contrast << 10 | C.pulse_on << 4;
    /// CR: BIAS (1/4 0, 1/2 1, 1/3 2), DUTY (static 0, 1/2 1, 1/3 2, 1/4 3, 1/8
    /// 4).
    static constexpr std::uint32_t cr = (C.bias == 4   ? 0U
                                         : C.bias == 2 ? 1U
                                                       : 2U)
                                          << 5 |
                                        (C.coms == 8 ? 4U : C.coms - 1U) << 2;
    static constexpr std::uint32_t lcden = 1U, ens = 1U, sof = 1U << 1,
                                   udr = 1U << 2, udd = 1U << 3, rdy = 1U << 4,
                                   fcrsf = 1U << 5;

    /// Clock, FCR (synchronised), CR, then on with the step-up converter ready.
    /// @return Error::timeout when FCR, ENS or RDY don't follow.
    static auto init(milliseconds) -> result<> {
      enable_clock<G>();
      set<"fcr">(fcr);
      if (auto r = wait(fcrsf); !r) {
        return r;
      }
      set<"cr">(cr);
      set<"cr">(cr | lcden);
      return wait(ens | rdy);
    }

    /// COM com's segment bits, into the display RAM (shown on update()).
    static void set(unsigned com, std::uint64_t bits) {
      [&]<unsigned... N>(std::integer_sequence<unsigned, N...>) {
        static_cast<void>(((com == N ? (write<N>(bits), true) : false) or ...));
      }(std::make_integer_sequence<unsigned, coms>{});
    }

    /// Shows the RAM from the next frame.
    /// @return Error::timeout when the transfer doesn't finish.
    static auto update(milliseconds) -> result<> {
      set<"sr">(udr);
      auto const r = wait(udd);
      set<"clr">(udd); // UDDC
      return r;
    }

  private:
    template <unsigned N>
    static void write(std::uint64_t bits) {
      set<ram<N, 0>>(static_cast<std::uint32_t>(bits));
      if constexpr (words == 2) {
        set<ram<N, 1>>(static_cast<std::uint32_t>(bits >> 32));
      }
    }

    static auto wait(std::uint32_t mask) -> result<> {
      return detail::poll([=] -> result<bool> {
        return (get<"sr">() & mask) == mask;
      });
    }

    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"lcd", R>(G, v);
    }

    template <stdx::ct_string R>
    static auto get() -> std::uint32_t {
      return detail::get_reg<"lcd", R>(G);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
