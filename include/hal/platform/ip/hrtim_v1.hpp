#pragma once

/// @defgroup hrtim_v1 hrtim_v1
/// @ingroup ip
/// HRTIM (F334, G4, H7) timing unit X as complementary PWM with dead time
/// (hal::complementary_pwm): output X1 set on the period (SETx1R.PER) and
/// reset on compare 1 (RSTx1R.CMP1), X2 its complement through the dead-time
/// unit (OUTxR.DTEN); continuous, compare 1 preloaded and taken on each
/// repetition (PREEN, TxREPU, REPxR 0). init() leaves the outputs off;
/// outputs(true) enables both (OENR), outputs(false) disables them (ODISR).
///
/// The HRTIM clock is the APB2 timer clock (the reset choice of F334's
/// HRTIM1SW and H7's HRTIMSEL; G4's only one). CKPSC is the smallest that
/// fits the period in PERxR: on F334 and G4 that may be the high-resolution
/// x32 to x2 (CKPSC 0 to 4), after the DLL is calibrated (DLLCR, ISR.DLLRDY);
/// H7 has no DLL and starts at x1 (CKPSC 5). The dead time is the same on
/// both edges, the smallest DTPRSC that fits it in 9 bits.
///
/// shortcut: one pair per timing unit, no fault, burst, event or ADC
/// trigger; DLL calibration that never ends is not reported (init() is void
/// in hal::pwm_output). Duty 0 and 1000 drop the set or the reset source
/// instead of a compare below the minimum.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/timer.hpp>
#include <hal/units.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup hrtim_v1
/// @{

namespace detail {
  /// G is an HRTIM timing unit (hrtim_tima...): its letter, or 0.
  template <auto G>
  constexpr char hrtim_unit = [] {
    if constexpr (group<G>) {
      constexpr std::string_view n{decltype(G)::name};
      return n.starts_with("hrtim_tim") and n.size() == 10 ? n.back() : '\0';
    } else {
      return '\0';
    }
  }();
} // namespace detail

namespace ip {
  /// @addtogroup hrtim_v1
  /// @{

  /// The HRTIM prescaler and period for a frequency.
  struct hrtim_div {
    std::uint32_t ckpsc; ///< CKPSC: fHRCK = fHRTIM x 32 / 2^CKPSC.
    std::uint32_t per;   ///< PERxR.
  };

  /// The smallest CKPSC from min whose period fits PERxR (3 to 0xFFDF); per 0:
  /// none.
  constexpr auto hrtim_divider(std::uint32_t hrtim_hz,
                               std::uint32_t hz,
                               std::uint32_t min) -> hrtim_div {
    for (std::uint32_t k = min; k <= 7; ++k) {
      std::uint64_t const per = (std::uint64_t{hrtim_hz} * 32U >> k) / hz;
      if (per >= 3 and per <= 0xFFDF) {
        return {k, static_cast<std::uint32_t>(per)};
      }
    }
    return {0, 0};
  }

  /// DTxR's prescaler and count for at least ns: tDTG = 2^DTPRSC x tHRTIM / 8.
  struct hrtim_dead {
    std::uint32_t prsc;  ///< DTPRSC.
    std::uint32_t count; ///< DTRx and DTFx, 0 to 511; 512: too long.
  };

  constexpr auto hrtim_dead_time(std::uint32_t hrtim_hz,
                                 std::uint32_t ns,
                                 std::uint32_t min) -> hrtim_dead {
    for (std::uint32_t p = min; p <= 7; ++p) {
      std::uint64_t const f = std::uint64_t{hrtim_hz} * 8U >> p; // fDTG
      std::uint64_t const n =
        (std::uint64_t{ns} * f + 999'999'999U) / 1'000'000'000U;
      if (n <= 511) {
        return {p, static_cast<std::uint32_t>(n)};
      }
    }
    return {7, 512};
  }

  /// HRTIM timing unit as complementary PWM.
  /// @tparam G the unit (`mcu::hrtim_tima` to `hrtim_timf`).
  /// @tparam C frequency, dead time.
  template <auto G, complementary_config C = complementary_config{}>
  struct hrtim_bridge_v1 {
    static constexpr char x = detail::hrtim_unit<G>;
    static_assert(x != '\0', "hal: not an HRTIM timing unit (hrtim_tima...)");
    static_assert(detail::group<mcu::hrtim_master> and
                    detail::group<mcu::hrtim_common>,
                  "hal: no HRTIM master or common block on this part");

    static constexpr auto u = [] {
      char const s[] = {x, 0};
      return stdx::ct_string<2>{s, 1};
    }();
    /// The unit's register: r<"per", "r"> is perar for unit A.
    template <stdx::ct_string A, stdx::ct_string B>
    static constexpr auto     r   = A + u + B;
    static constexpr unsigned idx = static_cast<unsigned>(x - 'a');

    /// F334 and G4 have the DLL (and ODISR); H7 neither (DISR).
    static constexpr bool dll =
      detail::has_reg<"hrtim", "odisr", mcu::hrtim_common>;

    static constexpr std::uint32_t hrtim_hz = timer_hz<G>;
    static constexpr hrtim_div     div =
      hrtim_divider(hrtim_hz, hz<C.frequency>, dll ? 0 : 5);
    static_assert(div.per != 0, "hal: HRTIM can't make this frequency");
    /// The smallest compare the prescaler allows.
    static constexpr std::uint32_t cmp_min =
      (0x60U >> div.ckpsc) > 3 ? 0x60U >> div.ckpsc : 3U;
    static constexpr hrtim_dead dead =
      hrtim_dead_time(hrtim_hz, C.dead_time_ns, dll ? 0 : 3);
    static_assert(dead.count <= 511, "hal: dead time too long for HRTIM");

    /// TIMxCR: PREEN, TxREPU, CONT, CKPSC.
    static constexpr std::uint32_t cr =
      1U << 27 | 1U << 17 | 1U << 3 | div.ckpsc;
    static constexpr std::uint32_t set_per = 1U << 2; ///< SETx1R.PER
    static constexpr std::uint32_t rst_cmp = 1U << 3; ///< RSTx1R.CMP1
    static constexpr std::uint32_t dtr =
      dead.count << 16 | dead.prsc << 10 | dead.count;
    static constexpr std::uint32_t pair =
      3U << (2 * idx); ///< OENR/ODISR: TX1, TX2.

    /// Clock, DLL (high resolution), the unit's period, dead time and outputs
    /// set up, its counter on; outputs off.
    static void init() {
      enable_clock<G>();
      if constexpr (dll and div.ckpsc < 5) {
        detail::set_reg<"hrtim", "dllcr">(
          mcu::hrtim_common, 3U << 2 | 1U << 1 | 1U); // CALRTE 11, CALEN, CAL
        static_cast<void>(detail::poll([] -> result<bool> {
          return (detail::get_reg<"hrtim", "isr">(mcu::hrtim_common) &
                  1U << 16) != 0; // DLLRDY
        }));
      }
      set<r<"tim", "cr">>(cr);
      set<r<"per", "r">>(div.per);
      set<r<"rep", "r">>(0);
      set<r<"cmp1", "r">>(cmp_min);
      set<r<"dt", "r">>(dtr);
      set<r<"set", "1r">>(0); // duty 0 until set
      set<r<"rst", "1r">>(rst_cmp);
      set<r<"out", "r">>(1U << 8); // DTEN
      detail::set_reg<"hrtim", "mcr">(
        mcu::hrtim_master, detail::get_reg<"hrtim", "mcr">(mcu::hrtim_master) |
                             1U << (17 + idx)); // TxCEN
    }

    /// Output X1's duty in permille (X2 its complement); channel is ignored
    /// (one pair).
    static void duty(unsigned channel, std::uint16_t permille) {
      static_cast<void>(channel);
      if (permille == 0) {
        set<r<"set", "1r">>(0); // never set: low
        return;
      }
      if (permille >= 1000) {
        set<r<"set", "1r">>(set_per);
        set<r<"rst", "1r">>(0); // never reset: high
        return;
      }
      std::uint32_t cmp =
        static_cast<std::uint32_t>(std::uint64_t{div.per} * permille / 1000U);
      cmp = cmp < cmp_min ? cmp_min : cmp > div.per - 1 ? div.per - 1 : cmp;
      set<r<"cmp1", "r">>(cmp);
      set<r<"set", "1r">>(set_per);
      set<r<"rst", "1r">>(rst_cmp);
    }

    /// Both outputs on (OENR) or off (ODISR, H7 DISR).
    static void outputs(bool on) {
      if (on) {
        detail::set_reg<"hrtim", "oenr">(mcu::hrtim_common, pair);
      } else if constexpr (dll) {
        detail::set_reg<"hrtim", "odisr">(mcu::hrtim_common, pair);
      } else {
        detail::set_reg<"hrtim", "disr">(mcu::hrtim_common, pair);
      }
    }

  private:
    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"hrtim", R>(G, v);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
