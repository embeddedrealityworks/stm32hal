#pragma once

/// @defgroup rtc_v2 rtc_v2
/// @ingroup ip
/// The calendar RTC (TR/DR/PRER, BCD time and date: all but F1), its flags in
/// ISR (F0 to F7, H74x/H75x, L0, L1, most L4) or in ICSR, SR and SCR (the
/// newer parts, whose backup registers are TAMP's). Reads bypass the shadow
/// registers (BYPSHAD), so they are right straight after a reset or stop mode
/// without waiting for RSF; a read repeats when the second ticks over in the
/// middle of it. 24-hour format; alarm A for the alarm. The wakeup timer counts
/// RTC clock / 16 up to 32 s, and whole seconds above.
#include <hal/platform/ip/rtc_common.hpp>
#include <hal/platform/ip/tamp_v1.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup rtc_v2
/// @{

/// RTC v2: a hal::real_time_clock, and a hal::wakeup_timer.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam C the clock source.
template <auto G, rtc_config C>
struct rtc_v2 {
  /// mcu::tamp, dependent: not looked into where the RTC has the registers.
  template <auto>
  static constexpr auto tamp_of = mcu::tamp;
  /// Backup register I's name.
  template <unsigned I>
  static constexpr auto bkp =
    stdx::ct_string{"bkp"} + detail::num<I> + stdx::ct_string{"r"};
  /// ICSR, SR and SCR rather than ISR.
  static constexpr bool split = detail::has_reg<"rtc", "icsr", G>;
  template <stdx::ct_string New>
  static constexpr auto pick = [] {
    if constexpr (split) {
      return New;
    } else {
      return stdx::ct_string{"isr"};
    }
  }();
  static constexpr auto icsr = pick<"icsr">; ///< INIT and the write flags.
  static constexpr auto sr   = pick<"sr">;   ///< The event flags.
  // ICSR/ISR, SR/ISR, CR bits.
  static constexpr std::uint32_t alrawf = 1U << 0, wutwf = 1U << 2,
                                 initf = 1U << 6, init_mode = 1U << 7;
  static constexpr std::uint32_t alraf   = split ? 1U << 0 : 1U << 8,
                                 wutf    = split ? 1U << 2 : 1U << 10;
  static constexpr std::uint32_t wucksel = 7U, bypshad = 1U << 5,
                                 alrae = 1U << 8, wute = 1U << 10,
                                 alraie = 1U << 12, wutie = 1U << 14;
  /// ALRAWF exists: not in ST's headers for L5 and H7R/S, whatever their SVDs
  /// say.
  static constexpr bool          has_alrawf = [] {
    constexpr std::string_view l = mcu::config::mcu_line;
    return detail::has_field<"rtc", icsr, "alrawf", G> and
           not l.starts_with("l5") and not l.starts_with("h7r") and
           not l.starts_with("h7s");
  }();
  /// PRER: 128 x (PREDIV_S + 1) RTC clocks a second.
  static constexpr std::uint32_t prediv_s =
    rtc_detail::rtc_hz<C.source> / 128U - 1U;
  static constexpr std::uint32_t prer = 127U << 16U | prediv_s;
  /// The backup registers are TAMP's.
  static constexpr bool          tamp_backups =
    split and detail::has_reg<"tamp", "bkp0r", mcu::tamp>;
  /// Backup registers in the SVD (BKP0R...). Some parts have fewer (F303: 16,
  /// or 5 on F303x6/x8): see the reference manual.
  static constexpr unsigned backups = [] {
    unsigned n = 0;
    if constexpr (tamp_backups) {
      return tamp_v1<tamp_of<G>>::count;
    }
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      n = (0U + ... + (detail::has_reg<"rtc", bkp<I>, G> ? 1U : 0U));
    }(std::make_integer_sequence<unsigned, 32>{});
    return n;
  }();

  /// Starts the RTC clock and sets the prescaler, unless the RTC already
  /// runs from this source (the time kept over reset and on VBAT).
  /// @return nothing; Error::timeout (an oscillator, or INITF, never ready).
  static auto init(milliseconds t) -> result<> {
    auto const running = rtc_detail::start_clock<C.source>(t);
    if (not running) {
      return std::unexpected(running.error());
    }
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>(); // RTCAPBEN, where it has one
    }
    unlock();
    auto r = result<>{};
    if (not *running or detail::get_reg<"rtc", "prer">(G) != prer) {
      r = enter_init(t);
      if (r) {
        detail::set_reg<"rtc", "prer">(
          G, prer); // two writes: PREDIV_S, then PREDIV_A
        detail::set_reg<"rtc", "prer">(G, prer);
      }
      leave_init();
    }
    detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) | bypshad);
    lock();
    return r;
  }

  /// The date and time.
  static auto now() -> date_time {
    std::uint32_t tr = 0, dr = 0;
    do {
      tr = detail::get_reg<"rtc", "tr">(G);
      dr = detail::get_reg<"rtc", "dr">(G);
    } while (tr != detail::get_reg<"rtc", "tr">(G));
    return decode(tr, dr);
  }

  /// Sets the date and time.
  /// @return nothing; Error::denied for a date outside 2000-2099 or not a
  /// date at all; Error::timeout.
  static auto set(date_time const &d, milliseconds t) -> result<> {
    if (not rtc_detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    unlock();
    auto const r = enter_init(t);
    if (r) {
      detail::set_reg<"rtc", "tr">(G, time_bits(d));
      detail::set_reg<"rtc", "dr">(G, bcd(d.year - 2000U) << 16U |
                                        rtc_detail::weekday(d) << 13U |
                                        bcd(d.month) << 8U | bcd(d.day));
    }
    leave_init();
    lock();
    return r;
  }

  /// Alarm A at d (date, hour, minute and second all matching): its flag,
  /// its interrupt enable, and EXTI line 17, so it wakes stop mode.
  /// @return nothing; Error::denied as set(); Error::timeout.
  static auto alarm(date_time const &d, milliseconds t) -> result<> {
    if (not rtc_detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    unlock();
    detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) &
                                      ~(alrae | alraie));
    auto r = result<>{};
    if constexpr (has_alrawf) {
      r = rtc_detail::wait_set(status, alrawf, t);
    }
    if (r) {
      detail::set_reg<"rtc", "alrmar">(
        G, bcd(d.day) << 24U | time_bits(d)); // MSK4..1 clear: all match
      alarm_seen = false;
      clear(alraf, detail::rtc_alarm_line);
      detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) | alrae |
                                        alraie);
    }
    lock();
    if (r) {
      rtc_detail::line_on(detail::rtc_alarm_line);
    }
    return r;
  }

  /// The alarm went off (and the flag is cleared).
  static auto alarm_fired() -> bool {
    if (alarm_seen) {
      alarm_seen = false;
      return true;
    }
    return taken(alraf, detail::rtc_alarm_line);
  }

  /// The wakeup timer, over and over, in stop and standby too.
  /// @param period up to 131072 s; from 32 s on (26 s at 40 kHz) to the nearest
  /// second, the first up to a second short; below, to the nearest 0.5 ms. 0:
  /// off.
  /// @param t how long to wait for the timer to take it.
  /// @return nothing; Error::denied for a period too long; Error::timeout.
  static auto wakeup(milliseconds period, milliseconds t) -> result<> {
    static_assert(detail::has_reg<"rtc", "wutr", G> and has_wakeup_timer(),
                  "hal: this part's RTC has no wakeup timer: use alarm()");
    auto const ms = period.numerical_value_in(units::ms);
    auto const c  = wakeup_count(ms);
    if (ms != 0 and c.select == 7U) {
      return std::unexpected(Error::denied);
    }
    unlock();
    detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) &
                                      ~(wute | wutie));
    auto r = result<>{};
    if (ms != 0) {
      r = rtc_detail::wait_set(status, wutwf, t);
    }
    clear(wutf, detail::rtc_wakeup_line);
    if (ms != 0 and r) {
      detail::set_reg<"rtc", "wutr">(G, c.reload);
      detail::set_reg<"rtc", "cr">(
        G, (detail::get_reg<"rtc", "cr">(G) & ~wucksel) | c.select);
      detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) | wute |
                                        wutie);
      rtc_detail::line_on(detail::rtc_wakeup_line);
    }
    lock();
    return r;
  }

  /// A wakeup period went by since the last call (its flag is cleared).
  static auto wakeup_fired() -> bool {
    return taken(wutf, detail::rtc_wakeup_line);
  }

  /// wakeup_fired() for the interrupt. The alarm may share the vector and
  /// would hold it forever: its flag is kept for alarm_fired().
  static auto take() -> bool {
    if (taken(alraf, detail::rtc_alarm_line)) {
      alarm_seen = true;
    }
    return wakeup_fired();
  }

  /// WUTR and CR.WUCKSEL.
  struct wakeup_setting {
    std::uint32_t reload = 0;
    std::uint32_t select = 7; ///< 7: out of reach.
  };

  /// The wakeup timer's setting for a period.
  static constexpr auto wakeup_count(std::uint32_t ms) -> wakeup_setting {
    auto const fast = static_cast<std::uint32_t>(
      (std::uint64_t{ms} * (rtc_detail::rtc_hz<C.source> / 16U) + 500U) /
      1000U);
    if (fast <= 0x10000U) {
      return {fast == 0U ? 0U : fast - 1U, 0U};
    }
    auto const s = ms / 1000U + (ms % 1000U >= 500U ? 1U : 0U);
    if (s <= 0x10000U) {
      return {s - 1U, 4U}; // the 1 Hz clock
    }
    if (s <= 0x20000U) {
      return {s - 0x10000U - 1U, 6U}; // and 2^16 more
    }
    return {};
  }

  /// Backup register i; 0 past the last.
  static auto backup(unsigned i) -> std::uint32_t {
    static_assert(backups != 0, "hal: no backup registers in the part data");
    if constexpr (tamp_backups) {
      return tamp_v1<tamp_of<G>>::read(i);
    } else {
      std::uint32_t v = 0;
      rtc_detail::with_index<backups>(i, [&](auto I) {
        v = detail::get_reg<"rtc", bkp<I()>>(G);
      });
      return v;
    }
  }

  /// Writes backup register i (needs init() first: the backup domain is
  /// write-protected after reset); ignored past the last.
  static void backup(unsigned i, std::uint32_t v) {
    static_assert(backups != 0, "hal: no backup registers in the part data");
    if constexpr (tamp_backups) {
      tamp_v1<tamp_of<G>>::write(i, v);
    } else {
      rtc_detail::with_index<backups>(i, [&](auto I) {
        detail::set_reg<"rtc", bkp<I()>>(G, v);
      });
    }
  }

  /// BCD of a two-digit number.
  static constexpr auto bcd(unsigned v) -> std::uint32_t {
    return (v / 10U) << 4U | v % 10U;
  }

  /// A two-digit number from BCD.
  static constexpr auto from_bcd(std::uint32_t b) -> std::uint8_t {
    return static_cast<std::uint8_t>((b >> 4U & 0xFU) * 10U + (b & 0xFU));
  }

  /// TR's (and ALRMAR's) hour, minute and second fields.
  static constexpr auto time_bits(date_time const &d) -> std::uint32_t {
    return bcd(d.hour) << 16U | bcd(d.minute) << 8U | bcd(d.second);
  }

  /// TR and DR as a date_time.
  static constexpr auto decode(std::uint32_t tr, std::uint32_t dr)
    -> date_time {
    return {static_cast<std::uint16_t>(2000U + from_bcd(dr >> 16U & 0xFFU)),
            from_bcd(dr >> 8U & 0x1FU),
            from_bcd(dr & 0x3FU),
            from_bcd(tr >> 16U & 0x3FU),
            from_bcd(tr >> 8U & 0x7FU),
            from_bcd(tr & 0x7FU)};
  }

private:
  static void unlock() {
    detail::set_reg<"rtc", "wpr">(G, 0xCA);
    detail::set_reg<"rtc", "wpr">(G, 0x53);
  }

  static void lock() {
    detail::set_reg<"rtc", "wpr">(G, 0xFF);
  }

  /// The alarm flag was cleared by take().
  static inline bool volatile alarm_seen = false;

  /// F03x, F04x, F05x: the timer is only in the F07x and F09x (RM0091), which
  /// share their SVD.
  static constexpr auto has_wakeup_timer() -> bool {
    constexpr std::string_view n = mcu::config::mcu_name;
    return not n.starts_with("STM32F03") and not n.starts_with("STM32F04") and
           not n.starts_with("STM32F05");
  }

  static auto status() -> std::uint32_t {
    return detail::get_reg<"rtc", icsr>(G);
  }

  static auto enter_init(milliseconds t) -> result<> {
    if constexpr (split) {
      detail::set_reg<"rtc", icsr>(G, status() | init_mode);
    } else {
      detail::set_reg<"rtc", icsr>(G, ~0U); // 1s leave the rc_w0 flags alone
    }
    return rtc_detail::wait_set(status, initf, t);
  }

  static void leave_init() {
    detail::set_reg<"rtc", icsr>(G, (split ? status() : ~0U) & ~init_mode);
  }

  // SCR: 1 clears. ISR: 0 clears, and INIT (0 here) isn't to be set.
  static void clear(std::uint32_t flag, std::uint32_t line) {
    if constexpr (split) {
      detail::set_reg<"rtc", "scr">(G, flag);
    } else {
      detail::set_reg<"rtc", sr>(G, ~(flag | init_mode));
    }
    rtc_detail::line_clear(line);
  }

  static auto taken(std::uint32_t flag, std::uint32_t line) -> bool {
    if ((detail::get_reg<"rtc", sr>(G) & flag) == 0U) {
      return false;
    }
    clear(flag, line);
    return true;
  }
};

/// @}
} // namespace erworks::hal::ip
