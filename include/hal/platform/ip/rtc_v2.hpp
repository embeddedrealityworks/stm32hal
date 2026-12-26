#pragma once

/// @defgroup rtc_v2 rtc_v2
/// @ingroup ip
/// The calendar RTC (TR/DR/ISR/PRER, BCD time and date: F0, F2, F3, F4, L1,
/// F7...). Reads bypass the shadow registers (BYPSHAD), so they are right
/// straight after a reset or stop mode without waiting for RSF; a read
/// repeats when the second ticks over in the middle of it. 24-hour format;
/// alarm A for the alarm.
#include <hal/platform/ip/rtc_common.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup rtc_v2
/// @{

/// RTC v2: a hal::real_time_clock.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam C the clock source.
template <auto G, rtc_config C>
struct rtc_v2 {
  /// Backup register I's name.
  template <unsigned I>
  static constexpr auto bkp =
    stdx::ct_string{"bkp"} + detail::num<I> + stdx::ct_string{"r"};
  // ISR, CR bits.
  static constexpr std::uint32_t alrawf = 1U << 0, rsf = 1U << 5,
                                 initf = 1U << 6, init_mode = 1U << 7,
                                 alraf   = 1U << 8;
  static constexpr std::uint32_t bypshad = 1U << 5, alrae = 1U << 8,
                                 alraie = 1U << 12;
  /// PRER: 128 x (PREDIV_S + 1) RTC clocks a second.
  static constexpr std::uint32_t prediv_s =
    rtc_detail::rtc_hz<C.source> / 128U - 1U;
  static constexpr std::uint32_t prer    = 127U << 16U | prediv_s;
  /// Backup registers in the SVD (BKP0R...). Some parts have fewer (F303: 16,
  /// or 5 on F303x6/x8): see the reference manual.
  static constexpr unsigned      backups = [] {
    unsigned n = 0;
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
    auto const r = rtc_detail::wait_set(
      [] {
        return detail::get_reg<"rtc", "isr">(G);
      },
      alrawf, t);
    if (r) {
      detail::set_reg<"rtc", "alrmar">(
        G, bcd(d.day) << 24U | time_bits(d)); // MSK4..1 clear: all match
      clear_alarm();
      detail::set_reg<"rtc", "cr">(G, detail::get_reg<"rtc", "cr">(G) | alrae |
                                        alraie);
    }
    lock();
    if (r) {
      rtc_detail::alarm_line_on();
    }
    return r;
  }

  /// The alarm went off (and the flag is cleared).
  static auto alarm_fired() -> bool {
    if ((detail::get_reg<"rtc", "isr">(G) & alraf) == 0U) {
      return false;
    }
    clear_alarm();
    return true;
  }

  /// Backup register i; 0 past the last.
  static auto backup(unsigned i) -> std::uint32_t {
    std::uint32_t v = 0;
    rtc_detail::with_index<backups>(i, [&](auto I) {
      v = detail::get_reg<"rtc", bkp<I()>>(G);
    });
    return v;
  }

  /// Writes backup register i (needs init() first: the backup domain is
  /// write-protected after reset); ignored past the last.
  static void backup(unsigned i, std::uint32_t v) {
    rtc_detail::with_index<backups>(i, [&](auto I) {
      detail::set_reg<"rtc", bkp<I()>>(G, v);
    });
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

  static auto enter_init(milliseconds t) -> result<> {
    detail::set_reg<"rtc", "isr">(G,
                                  detail::get_reg<"rtc", "isr">(G) | init_mode);
    return rtc_detail::wait_set(
      [] {
        return detail::get_reg<"rtc", "isr">(G);
      },
      initf, t);
  }

  static void leave_init() {
    detail::set_reg<"rtc", "isr">(G, detail::get_reg<"rtc", "isr">(G) &
                                       ~init_mode);
  }

  // ISR flags are rc_w0: writing back what was read with ALRAF at 0 clears only
  // it.
  static void clear_alarm() {
    detail::set_reg<"rtc", "isr">(G, detail::get_reg<"rtc", "isr">(G) & ~alraf);
    detail::set_reg<"exti", detail::exti_reg<"pr">>(mcu::exti,
                                                    rtc_detail::alarm_line);
  }
};

/// @}
} // namespace erworks::hal::ip
