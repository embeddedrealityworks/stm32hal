#pragma once

/// @defgroup rtc_common rtc_common
/// @ingroup ip
/// What both RTCs share: the backup domain (PWR DBP, RCC BDCR, the same bits
/// on F1, F3 and F4), the clock source, calendar arithmetic, the alarm's EXTI
/// line 17, and backup registers by a run-time index.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/exti.hpp>       // exti_reg
#include <hal/platform/ip/iwdg_v1.hpp> // lsi_hz
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/rtc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <type_traits>
#include <utility>

namespace erworks::hal {
/// @addtogroup rtc_common
/// @{

/// The RTC's clock (BDCR RTCSEL).
enum class rtc_source : std::uint8_t {
  lse = 1, ///< The 32.768 kHz crystal: keeps time on VBAT.
  lsi =
    2, ///< The internal RC (~32-40 kHz, ±10 % or worse): lost on power down.
};

/// RTC settings.
struct rtc_config {
  rtc_source source = rtc_source::lse; ///< Its clock.
};

/// @}
} // namespace erworks::hal

namespace erworks::hal::ip::rtc_detail {

inline constexpr std::uint32_t dbp   = 1U << 8;                   ///< PWR CR.
inline constexpr std::uint32_t lseon = 1U << 0, lserdy = 1U << 1; ///< RCC BDCR.
inline constexpr std::uint32_t rtcen = 1U << 15, bdrst = 1U << 16;
inline constexpr std::uint32_t lsion = 1U << 0, lsirdy = 1U << 1; ///< RCC CSR.
inline constexpr std::uint32_t alarm_line = 1U << 17; ///< EXTI: the RTC alarm.

/// RTC clock in Hz.
template <rtc_source S>
inline constexpr std::uint32_t rtc_hz = S == rtc_source::lse ? 32768U : lsi_hz;

/// Waits for (get() & bit) != 0.
template <typename Get>
auto wait_set(Get get, std::uint32_t bit, milliseconds t) -> result<> {
  auto const expired = clock{}.deadline(t);
  while ((get() & bit) == 0U) {
    if (expired()) {
      return std::unexpected(Error::timeout);
    }
  }
  return {};
}

/// Opens the backup domain for writes and starts the RTC clock from S,
/// unless it already runs from S (then the time is kept).
/// @return true when it was running already; Error::timeout for an
/// oscillator that never got ready (no LSE crystal fitted).
template <rtc_source S>
auto start_clock(milliseconds t) -> result<bool> {
  enable_clock<mcu::pwr>();
  detail::set_reg<"pwr", "cr">(mcu::pwr,
                               detail::get_reg<"pwr", "cr">(mcu::pwr) | dbp);
  auto const     bdcr = detail::get_reg<"rcc", "bdcr">(mcu::rcc);
  auto const     sel  = (bdcr >> 8U) & 3U;
  constexpr auto want = static_cast<std::uint32_t>(S);
  if ((bdcr & rtcen) != 0U and sel == want) {
    return true;
  }
  if (sel != 0U and
      sel != want) { // RTCSEL only changes through a backup domain reset
    detail::set_reg<"rcc", "bdcr">(mcu::rcc, bdrst);
    detail::set_reg<"rcc", "bdcr">(mcu::rcc, 0);
  }
  if constexpr (S == rtc_source::lse) {
    detail::set_reg<"rcc", "bdcr">(
      mcu::rcc, detail::get_reg<"rcc", "bdcr">(mcu::rcc) | lseon);
    if (auto r = wait_set(
          [] {
            return detail::get_reg<"rcc", "bdcr">(mcu::rcc);
          },
          lserdy, t);
        not r) {
      return std::unexpected(r.error());
    }
  } else {
    detail::set_reg<"rcc", "csr">(
      mcu::rcc, detail::get_reg<"rcc", "csr">(mcu::rcc) | lsion);
    if (auto r = wait_set(
          [] {
            return detail::get_reg<"rcc", "csr">(mcu::rcc);
          },
          lsirdy, t);
        not r) {
      return std::unexpected(r.error());
    }
  }
  detail::set_reg<"rcc", "bdcr">(
    mcu::rcc, detail::get_reg<"rcc", "bdcr">(mcu::rcc) | want << 8U | rtcen);
  return false;
}

/// The alarm on EXTI line 17, rising, unmasked: it sets the RTC alarm
/// interrupt pending and wakes stop mode.
inline void alarm_line_on() {
  using namespace detail;
  set_reg<"exti", exti_reg<"rtsr">>(
    mcu::exti, get_reg<"exti", exti_reg<"rtsr">>(mcu::exti) | alarm_line);
  set_reg<"exti", exti_reg<"pr">>(mcu::exti,
                                  alarm_line); // a stale edge, write 1 to clear
  set_reg<"exti", exti_reg<"imr">>(
    mcu::exti, get_reg<"exti", exti_reg<"imr">>(mcu::exti) | alarm_line);
}

/// Days from 1970-01-01 (H. Hinnant's days_from_civil).
constexpr auto days_from_civil(int y, unsigned m, unsigned d) -> int {
  y                  -= m <= 2 ? 1 : 0;
  int const      era  = (y >= 0 ? y : y - 399) / 400;
  unsigned const yoe  = static_cast<unsigned>(y - era * 400);
  unsigned const doy  = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  unsigned const doe  = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146'097 + static_cast<int>(doe) - 719'468;
}

/// Days in a month of a year.
constexpr auto month_days(unsigned y, unsigned m) -> unsigned {
  constexpr unsigned days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  bool const         leap   = (y % 4 == 0 and y % 100 != 0) or y % 400 == 0;
  return m == 2 and leap ? 29 : days[m - 1];
}

/// A time both RTCs can hold: 2000-01-01 to 2099-12-31.
constexpr auto valid(date_time const &d) -> bool {
  return d.year >= 2000 and d.year <= 2099 and d.month >= 1 and
         d.month <= 12 and d.day >= 1 and
         d.day <= month_days(d.year, d.month) and d.hour < 24 and
         d.minute < 60 and d.second < 60;
}

inline constexpr int epoch =
  days_from_civil(2000, 1, 1); ///< The F1 counter's zero.

/// Seconds since 2000-01-01 00:00:00.
constexpr auto to_seconds(date_time const &d) -> std::uint32_t {
  auto const days =
    static_cast<std::uint32_t>(days_from_civil(d.year, d.month, d.day) - epoch);
  return days * 86400U + d.hour * 3600U + d.minute * 60U + d.second;
}

/// The date and time s seconds after 2000-01-01 (H. Hinnant's civil_from_days).
constexpr auto from_seconds(std::uint32_t s) -> date_time {
  int const      z   = static_cast<int>(s / 86400U) + epoch + 719'468;
  int const      era = z / 146'097; // z >= 0 from 2000 on
  unsigned const doe = static_cast<unsigned>(z - era * 146'097);
  unsigned const yoe = (doe - doe / 1460 + doe / 36524 - doe / 146'096) / 365;
  unsigned const doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  unsigned const mp  = (5 * doy + 2) / 153;
  unsigned const d   = doy - (153 * mp + 2) / 5 + 1;
  unsigned const m   = mp < 10 ? mp + 3 : mp - 9;
  unsigned const y = yoe + static_cast<unsigned>(era) * 400 + (m <= 2 ? 1 : 0);
  unsigned const sec = s % 86400U;
  return {static_cast<std::uint16_t>(y),
          static_cast<std::uint8_t>(m),
          static_cast<std::uint8_t>(d),
          static_cast<std::uint8_t>(sec / 3600),
          static_cast<std::uint8_t>(sec / 60 % 60),
          static_cast<std::uint8_t>(sec % 60)};
}

/// ISO weekday, 1 Monday to 7 Sunday (1970-01-01 was a Thursday).
constexpr auto weekday(date_time const &d) -> unsigned {
  int const z = days_from_civil(d.year, d.month, d.day);
  return static_cast<unsigned>((z % 7 + 7 + 3) % 7) + 1;
}

/// Calls f(std::integral_constant<unsigned, I>) for I == i, if I < N.
template <unsigned N, typename F>
void with_index(unsigned i, F f) {
  [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
    static_cast<void>(
      ((i == I ? (f(std::integral_constant<unsigned, I>{}), true) : false) or
       ...));
  }(std::make_integer_sequence<unsigned, N>{});
}

} // namespace erworks::hal::ip::rtc_detail
