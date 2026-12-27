#pragma once

/// @defgroup lptim_v1 lptim_v1
/// @ingroup ip
/// LPTIM as a periodic timer (every family that has one): ARR match at a
/// rate, prescaler a power of two up to 128 (CFGR.PRESC), counting from
/// ENABLE then CNTSTRT; ARR is written while enabled and, where ISR has
/// ARROK, waited on.
///
/// shortcut: the kernel clock is taken to be the APB clock, RCC's reset
/// selection on F4, F7, G0, G4, L0, L4, WB and WL (LPTIMxSEL 0). Parts whose
/// reset source differs (U5's MSIK) need the selection set first; add it
/// to RCC when one is used.
#include <hal/platform/ip/tim_v1.hpp> // tim_divider, timer clocks

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup lptim_v1
/// @{

namespace lptim_detail {
  struct div {
    std::uint32_t presc = 0; ///< CFGR.PRESC: divide by 2^presc.
    std::uint32_t arr   = 0; ///< ARR; 0 when out of reach.
  };

  constexpr auto divider(std::uint32_t clk, std::uint32_t hz) -> div {
    if (hz == 0 or hz > clk) {
      return {};
    }
    for (std::uint32_t p = 0; p <= 7; ++p) {
      auto const ticks = clk / hz >> p;
      if (ticks >= 2 and ticks - 1 <= 0xFFFF) {
        return {p, ticks - 1};
      }
    }
    return {};
  }

  static_assert(divider(16'000'000, 1000).arr == 15999 and
                divider(16'000'000, 100).presc == 2);
} // namespace lptim_detail

/// LPTIM: a hal::periodic_timer.
/// @tparam G the instance (`mcu::lptim1`...).
/// @tparam Rate ARR matches per second.
template <auto G, hertz Rate>
struct lptim_periodic_v1 {
  static constexpr std::uint32_t clk = kernel_hz<G>;
  static constexpr auto          div = lptim_detail::divider(clk, hz<Rate>);
  static_assert(div.arr != 0, "hal: periodic rate out of the LPTIM's reach");
  /// CR: ENABLE 0, CNTSTRT 2. ISR/ICR: ARRM 1, ARROK 4.
  static constexpr std::uint32_t enable = 1U << 0, cntstrt = 1U << 2,
                                 arrm = 1U << 1, arrok = 1U << 4;
  /// ISR/ICR, or their output-compare views (H5, H7, N6, U0, U5, WBA).
  template <stdx::ct_string R>
  static constexpr auto view = [] {
    if constexpr (detail::has_reg<"lptim", R, G>) {
      return R;
    } else {
      return R + stdx::ct_string{"_output"};
    }
  }();
  static constexpr auto isr = view<"isr">, icr = view<"icr">;
  static constexpr bool has_arrok = detail::has_field<"lptim", isr, "arrok", G>;

  /// Clock, period, counting.
  static void start() {
    enable_clock<G>();
    detail::set_reg<"lptim", "cr">(G, 0);
    detail::set_reg<"lptim", "cfgr">(G, div.presc << 9); // only while disabled
    detail::set_reg<"lptim", "cr">(G, enable);
    detail::set_reg<"lptim", "arr">(G, div.arr);
    if constexpr (has_arrok) {
      static_cast<void>(detail::poll([] -> result<bool> {
        return (detail::get_reg<"lptim", isr>(G) & arrok) != 0;
      }));
      detail::set_reg<"lptim", icr>(G, arrok);
    }
    detail::set_reg<"lptim", icr>(G, arrm);
    detail::set_reg<"lptim", "cr">(G, enable | cntstrt);
  }

  /// The counter stopped.
  static void stop() {
    detail::set_reg<"lptim", "cr">(G, 0);
  }

  /// Until the next ARR match.
  /// @return nothing, or Error::timeout.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((detail::get_reg<"lptim", isr>(G) & arrm) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"lptim", icr>(G, arrm);
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
