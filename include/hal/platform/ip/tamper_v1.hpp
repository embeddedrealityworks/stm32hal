#pragma once

/// @defgroup tamper_v1 tamper_v1
/// @ingroup ip
/// A tamper pin: an edge or a held level on it is recorded, also on VBAT, and
/// erases the backup registers. Three register layouts: BKP (F1), the RTC's
/// TAFCR or TAMPCR (F0, F2, F3, F4, F7, H74x, L0, L1, L4) and TAMP (G0, G4, H5,
/// H7A3, L5 and later). Bits by position (ST's headers): the SVDs' names
/// differ.
///
/// shortcut: passive pins only, no internal (voltage, temperature, clock) or
/// active tampers, timestamp or potential mode; add them with the first app.
/// Filtered pins are sampled at 128 Hz through the pull-up; make it a setting
/// when a battery's life needs less.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/exti.hpp>
#include <hal/platform/ip/backup_domain.hpp>
#include <hal/platform/ip/rtc_common.hpp> // line_on
#include <hal/platform/rcc.hpp>
#include <hal/power.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup tamper_v1
/// @{

/// What a tamper pin takes for tampering.
struct tamper_config {
  bool active_high = false; ///< High, or a rising edge; else low, or falling.
  /// 0: one edge. 2, 4 or 8: the level held for that
  /// many samples, 1/128 s apart; all filtered pins share the setting.
  std::uint8_t samples      = 0;
  bool         keep_backups = false; ///< Leaves the backup registers alone.
};

/// @}
} // namespace erworks::hal

namespace erworks::hal::ip {
/// @addtogroup tamper_v1
/// @{

/// @cond INTERNAL
namespace tamper_detail {
  constexpr bool valid(tamper_config c) {
    return c.samples == 0 or c.samples == 2 or c.samples == 4 or c.samples == 8;
  }

  /// TAMPFREQ 128 Hz (7) and TAMPFLT, TAMPFREQ at bit 0; precharge 1 cycle.
  constexpr auto filter(tamper_config c) -> std::uint32_t {
    return 7U | (c.samples == 8 ? 3U : c.samples / 2U) << 3U;
  }

  /// TAMPxTRG: 1 is the falling edge, but the high level when filtered.
  constexpr auto trigger(tamper_config c) -> std::uint32_t {
    return c.active_high == (c.samples != 0) ? 1U : 0U;
  }

  inline constexpr std::uint32_t line = 1U << detail::rtc_line_of.tamper;

  /// TAMP..., F1's and L1's TAMPER..., or the RTC's one vector (F0, L0, G0).
  inline constexpr auto vector = [] {
    if constexpr (has_device_irq<"tamp">) {
      return stdx::ct_string{"tamp"};
    } else if constexpr (has_device_irq<"tamper">) {
      return stdx::ct_string{"tamper"};
    } else {
      return stdx::ct_string{"rtc"};
    }
  }();

  template <stdx::ct_string P, stdx::ct_string R, auto G>
  void change(std::uint32_t clear, std::uint32_t set) {
    detail::set_reg<P, R>(G, (detail::get_reg<P, R>(G) & ~clear) | set);
  }
} // namespace tamper_detail

/// @endcond

/// F1's TAMPER pin (PC13), in BKP. It doesn't wake stop mode.
/// @tparam G the instance (`mcu::bkp`).
/// @tparam N 1.
/// @tparam C what counts as tampering.
template <auto G, unsigned N, tamper_config C>
struct tamper_bkp {
  static_assert(N == 1, "hal: F1 has one tamper pin");
  static_assert(C.samples == 0, "hal: F1's tamper pin has no filter");
  static_assert(not C.keep_backups,
                "hal: F1's tamper pin always erases the backup registers");

  /// CR: TPE, TPAL (low). CSR: CTE, CTI, TPIE, TEF.
  static constexpr std::uint32_t tpe = 1U << 0, tpal = 1U << 1, cte = 1U << 0,
                                 cti = 1U << 1, tpie = 1U << 2, tef = 1U << 8;

  /// On, with its interrupt.
  static void enable() {
    open_backup_domain();
    enable_clock<G>();
    constexpr std::uint32_t level = C.active_high ? 0U : tpal;
    detail::set_reg<"bkp", "cr">(G, level); // TPAL changes with TPE off
    detail::set_reg<"bkp", "cr">(G, level | tpe);
    detail::set_reg<"bkp", "csr">(G, tpie);
  }

  /// Off.
  static void disable() {
    detail::set_reg<"bkp", "csr">(G, 0);
    detail::set_reg<"bkp", "cr">(G, 0);
  }

  /// Whether it was tampered with since the last call.
  static auto take() -> bool {
    auto const s = detail::get_reg<"bkp", "csr">(G);
    if ((s & tef) == 0U) {
      return false;
    }
    detail::set_reg<"bkp", "csr">(G, (s & tpie) | cte | cti);
    return true;
  }

  static constexpr irq_num_t number =
    device_irq<tamper_detail::vector>; ///< Its exception.
};

/// RTC_TAMPx, in the RTC's TAFCR or TAMPCR.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam N the pin, 1 to 3.
/// @tparam C what counts as tampering.
template <auto G, unsigned N, tamper_config C>
struct tamper_rtc {
  static constexpr auto cr = [] {
    if constexpr (detail::has_reg<"rtc", "tampcr", G>) {
      return stdx::ct_string{"tampcr"};
    } else {
      return stdx::ct_string{"tafcr"};
    }
  }();
  template <stdx::ct_string F>
  static constexpr bool has  = detail::has_field<"rtc", cr, F, G>;
  static constexpr auto tamp = stdx::ct_string{"tamp"} + detail::num<N>;

  static_assert(has<tamp + stdx::ct_string{"e"}>,
                "hal: no such tamper pin on this part");
  static_assert(tamper_detail::valid(C), "hal: 0, 2, 4 or 8 samples");
  static_assert(C.samples == 0 or has<"tampflt">,
                "hal: this part's tamper pins have no filter");
  /// F7, H74x, L0 and L4: each pin has its interrupt enable and NOERASE.
  static constexpr bool own_bits = has<tamp + stdx::ct_string{"noerase"}>;
  static_assert(own_bits or not C.keep_backups,
                "hal: tampering always erases the backup registers here");

  /// TAMPxE, TAMPxTRG, TAMPxIE (or TAMPIE for all), TAMPxNOERASE; ISR TAMPxF.
  static constexpr std::uint32_t tampe = 1U << (2U * N - (N == 1 ? 2U : 1U)),
                                 trg   = tampe << 1U,
                                 ie = own_bits ? 1U << (13U + 3U * N) : 1U << 2,
                                 noerase = own_bits ? 1U << (14U + 3U * N) : 0U,
                                 tampf = 1U << (12U + N), init = 1U << 7;
  /// TAMPFREQ to TAMPPUDIS.
  static constexpr std::uint32_t filter_bits = 0xFFU << 8U;

  /// On, with its interrupt and EXTI line, which also wakes stop mode.
  /// The RTC runs first: `rtc::init()`.
  static void enable() {
    open_backup_domain();
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    disable(); // set up with the pin off
    if constexpr (C.samples != 0) {
      tamper_detail::change<"rtc", cr, G>(filter_bits, tamper_detail::filter(C)
                                                         << 8U);
    }
    constexpr std::uint32_t mode =
      (tamper_detail::trigger(C) != 0U ? trg : 0U) |
      (C.keep_backups ? noerase : 0U);
    tamper_detail::change<"rtc", cr, G>(trg | noerase, mode | ie);
    tamper_detail::change<"rtc", cr, G>(0U, tampe);
    rtc_detail::line_on(tamper_detail::line);
  }

  /// Off; the line stays on for the other pins.
  static void disable() {
    tamper_detail::change<"rtc", cr, G>(tampe, 0U);
  }

  /// Whether it was tampered with since the last call.
  static auto take() -> bool {
    if ((detail::get_reg<"rtc", "isr">(G) & tampf) == 0U) {
      return false;
    }
    detail::set_reg<"rtc", "isr">(G, ~(tampf | init)); // 0 clears
    rtc_detail::line_clear(tamper_detail::line);
    return true;
  }

  static constexpr irq_num_t number =
    device_irq<tamper_detail::vector>; ///< Its exception.
};

/// TAMP_INx.
/// @tparam G the instance (`mcu::tamp`).
/// @tparam N the pin, 1 to 8.
/// @tparam C what counts as tampering.
template <auto G, unsigned N, tamper_config C>
struct tamper_tamp {
  static_assert(detail::has_field<"tamp",
                                  "cr1",
                                  stdx::ct_string{"tamp"} + detail::num<N> +
                                    stdx::ct_string{"e"},
                                  G>,
                "hal: no such tamper pin on this part");
  static_assert(tamper_detail::valid(C), "hal: 0, 2, 4 or 8 samples");
  static_assert(detail::rtc_line_of.tamper != 0,
                "hal: this part's tamper EXTI line isn't known");

  /// TAMPxE, TAMPxNOER, TAMPxIE, TAMPxF, CTAMPxF; TAMPxTRG.
  static constexpr std::uint32_t bit = 1U << (N - 1U), trg = bit << 24U;

  /// On, with its interrupt and EXTI line, which also wakes stop mode.
  /// The RTC runs first: `rtc::init()`.
  static void enable() {
    open_backup_domain();
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    disable(); // set up with the pin off
    if constexpr (C.samples != 0) {
      detail::set_reg<"tamp", "fltcr">(G, tamper_detail::filter(C));
    }
    tamper_detail::change<"tamp", "cr2", G>(
      trg | bit, (tamper_detail::trigger(C) != 0U ? trg : 0U) |
                   (C.keep_backups ? bit : 0U));
    tamper_detail::change<"tamp", "cr1", G>(0U, bit);
    tamper_detail::change<"tamp", "ier", G>(0U, bit);
    rtc_detail::line_on(tamper_detail::line);
  }

  /// Off; the line stays on for the other pins.
  static void disable() {
    tamper_detail::change<"tamp", "ier", G>(bit, 0U);
    tamper_detail::change<"tamp", "cr1", G>(bit, 0U);
  }

  /// Whether it was tampered with since the last call.
  static auto take() -> bool {
    if ((detail::get_reg<"tamp", "sr">(G) & bit) == 0U) {
      return false;
    }
    detail::set_reg<"tamp", "scr">(G, bit);
    rtc_detail::line_clear(tamper_detail::line);
    return true;
  }

  static constexpr irq_num_t number =
    device_irq<tamper_detail::vector>; ///< Its exception.
};

/// @}
} // namespace erworks::hal::ip
