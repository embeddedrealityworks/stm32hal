#pragma once

/// @defgroup rtc_v1 rtc_v1
/// @ingroup ip
/// The F1 RTC: a 32-bit seconds counter (CNTH/CNTL) and its alarm, with
/// 16-bit backup registers in BKP. The counter counts seconds since
/// 2000-01-01 00:00:00 here. Writes go through configuration mode (CNF),
/// each waiting for RTOFF; reads wait for RSF once after init().
#include <hal/platform/ip/rtc_common.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup rtc_v1
/// @{

/// RTC v1: a hal::real_time_clock.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam Bkp the backup registers (`mcu::bkp`).
/// @tparam C the clock source.
template <auto G, auto Bkp, rtc_config C>
struct rtc_v1 {
  /// Backup register I's name (DR1...).
  template <unsigned I>
  static constexpr auto dr = stdx::ct_string{"dr"} + detail::num<I + 1>;

  // CRL, CRH bits.
  static constexpr std::uint32_t alrf = 1U << 1, rsf = 1U << 3, cnf = 1U << 4,
                                 rtoff   = 1U << 5;
  static constexpr std::uint32_t alrie   = 1U << 1;
  /// PRL: RTC clocks a second, less one.
  static constexpr std::uint32_t prl     = rtc_detail::rtc_hz<C.source> - 1U;
  /// Backup registers of the largest F1: low and medium density parts have
  /// only 10, and the rest do nothing there.
  static constexpr unsigned      backups = [] {
    unsigned n = 0;
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      n = (0U + ... + (detail::has_reg<"bkp", dr<I>, Bkp> ? 1U : 0U));
    }(std::make_integer_sequence<unsigned, 42>{});
    return n;
  }();

  /// Starts the RTC clock and sets the prescaler, unless the RTC already
  /// runs from this source (the time kept over reset and on VBAT); then
  /// waits for the registers to sync (RSF).
  /// @return nothing; Error::timeout.
  static auto init(milliseconds t) -> result<> {
    auto const running = rtc_detail::start_clock<C.source>(t);
    if (not running) {
      return std::unexpected(running.error());
    }
    enable_clock<Bkp>();
    detail::set_reg<"rtc", "crl">(G, detail::get_reg<"rtc", "crl">(G) & ~rsf);
    if (auto r = rtc_detail::wait_set(crl, rsf, t); not r) {
      return r;
    }
    if (*running) {
      return {};
    }
    return configure(t, [] {
      detail::set_reg<"rtc", "prlh">(G, prl >> 16U);
      detail::set_reg<"rtc", "prll">(G, prl & 0xFFFFU);
    });
  }

  /// The date and time.
  static auto now() -> date_time {
    std::uint32_t hi = 0, lo = 0;
    do {
      hi = detail::get_reg<"rtc", "cnth">(G);
      lo = detail::get_reg<"rtc", "cntl">(G);
    } while (hi != detail::get_reg<"rtc", "cnth">(G));
    return rtc_detail::from_seconds(hi << 16U | lo);
  }

  /// Sets the date and time.
  /// @return nothing; Error::denied outside 2000-2099 or not a date;
  /// Error::timeout.
  static auto set(date_time const &d, milliseconds t) -> result<> {
    if (not rtc_detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    auto const s = rtc_detail::to_seconds(d);
    return configure(t, [s] {
      detail::set_reg<"rtc", "cnth">(G, s >> 16U);
      detail::set_reg<"rtc", "cntl">(G, s & 0xFFFFU);
    });
  }

  /// The alarm at d: its flag cleared, its interrupt enable, and EXTI line
  /// 17, so it wakes stop mode.
  /// @return nothing; Error::denied as set(); Error::timeout.
  static auto alarm(date_time const &d, milliseconds t) -> result<> {
    if (not rtc_detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    auto const s = rtc_detail::to_seconds(d);
    auto const r = configure(t, [s] {
      detail::set_reg<"rtc", "alrh">(G, s >> 16U);
      detail::set_reg<"rtc", "alrl">(G, s & 0xFFFFU);
    });
    if (r) {
      static_cast<void>(alarm_fired()); // a stale flag
      detail::set_reg<"rtc", "crh">(G,
                                    detail::get_reg<"rtc", "crh">(G) | alrie);
      rtc_detail::alarm_line_on();
    }
    return r;
  }

  /// The alarm went off (and the flag is cleared).
  static auto alarm_fired() -> bool {
    auto const v = crl();
    if ((v & alrf) == 0U) {
      return false;
    }
    detail::set_reg<"rtc", "crl">(G, v & ~alrf); // rc_w0
    detail::set_reg<"exti", detail::exti_reg<"pr">>(mcu::exti,
                                                    rtc_detail::alarm_line);
    return true;
  }

  /// Backup register i (16 bits); 0 past the last.
  static auto backup(unsigned i) -> std::uint32_t {
    std::uint32_t v = 0;
    rtc_detail::with_index<backups>(i, [&](auto I) {
      v = detail::get_reg<"bkp", dr<I()>>(Bkp) & 0xFFFFU;
    });
    return v;
  }

  /// Writes the low 16 bits of v to backup register i (needs init() first);
  /// ignored past the last.
  static void backup(unsigned i, std::uint32_t v) {
    rtc_detail::with_index<backups>(i, [&](auto I) {
      detail::set_reg<"bkp", dr<I()>>(Bkp, v & 0xFFFFU);
    });
  }

private:
  static auto crl() -> std::uint32_t {
    return detail::get_reg<"rtc", "crl">(G);
  }

  // RTOFF, CNF on, the writes, CNF off, RTOFF: the writes have landed.
  template <typename F>
  static auto configure(milliseconds t, F writes) -> result<> {
    if (auto r = rtc_detail::wait_set(crl, rtoff, t); not r) {
      return r;
    }
    detail::set_reg<"rtc", "crl">(G, crl() | cnf);
    writes();
    detail::set_reg<"rtc", "crl">(G, crl() & ~cnf);
    return rtc_detail::wait_set(crl, rtoff, t);
  }
};

/// @}
} // namespace erworks::hal::ip
