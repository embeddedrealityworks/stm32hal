#pragma once

/// @defgroup rtc_common rtc_common
/// @ingroup ip
/// What both RTCs share: the backup domain (PWR DBP; RCC BDCR, on L0 and L1
/// CSR), the clock source, calendar arithmetic, the EXTI lines, and backup
/// registers by a run-time index.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/exti.hpp> // exti_rising
#include <hal/platform/ip/backup_domain.hpp>
#include <hal/platform/ip/iwdg_v1.hpp> // lsi_hz
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/rtc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>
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

/// The backup domain's register: BDCR, or CSR on L0 and L1.
inline constexpr auto bdcr = [] {
  if constexpr (detail::has_field<"rcc", "csr", "rtcen", mcu::rcc>) {
    return stdx::ct_string{"csr"};
  } else {
    return stdx::ct_string{"bdcr"};
  }
}();
inline constexpr bool          bdcr_is_csr = std::string_view{bdcr} == "csr";
inline constexpr std::uint32_t lseon       = bdcr_is_csr ? 1U << 8 : 1U << 0,
                               lserdy      = lseon << 1U;
inline constexpr std::uint32_t rtcen =
  detail::field_mask<"rcc", bdcr, "rtcen", mcu::rcc>;
/// RTCRST on L0 and L1, else BDRST or VSWRST.
inline constexpr std::uint32_t bdrst  = bdcr_is_csr ? rtcen << 1U : 1U << 16;
inline constexpr unsigned      rtcsel = bdcr_is_csr ? 16 : 8; ///< Its shift.
/// The LSI's switch: CSR bit 0, on H5 BDCR bit 26.
inline constexpr bool          lsi_in_bdcr =
  detail::has_field<"rcc", "bdcr", "lsion", mcu::rcc>;
inline constexpr auto lsi_reg = [] {
  if constexpr (lsi_in_bdcr) {
    return stdx::ct_string{"bdcr"};
  } else {
    return stdx::ct_string{"csr"};
  }
}();
inline constexpr std::uint32_t lsion  = lsi_in_bdcr ? 1U << 26 : 1U << 0,
                               lsirdy = lsion << 1U;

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
  open_backup_domain();
  constexpr auto rcc = [] {
    return detail::get_reg<"rcc", bdcr>(mcu::rcc);
  };
  constexpr auto want = static_cast<std::uint32_t>(S);
  auto const     sel  = (rcc() >> rtcsel) & 3U;
  if ((rcc() & rtcen) != 0U and sel == want) {
    return true;
  }
  if (sel != 0U and
      sel != want) { // RTCSEL only changes through a backup domain reset
    detail::set_reg<"rcc", bdcr>(mcu::rcc, rcc() | bdrst);
    detail::set_reg<"rcc", bdcr>(mcu::rcc, rcc() & ~bdrst);
  }
  if constexpr (S == rtc_source::lse) {
    detail::set_reg<"rcc", bdcr>(mcu::rcc, rcc() | lseon);
    if (auto r = wait_set(rcc, lserdy, t); not r) {
      return std::unexpected(r.error());
    }
  } else {
    constexpr auto lsi = [] {
      return detail::get_reg<"rcc", lsi_reg>(mcu::rcc);
    };
    detail::set_reg<"rcc", lsi_reg>(mcu::rcc, lsi() | lsion);
    if (auto r = wait_set(lsi, lsirdy, t); not r) {
      return std::unexpected(r.error());
    }
  }
  detail::set_reg<"rcc", bdcr>(mcu::rcc, (rcc() & ~(3U << rtcsel)) |
                                           want << rtcsel | rtcen);
  return false;
}

/// One of the RTC's EXTI lines unmasked, so it interrupts and wakes stop mode:
/// on its rising edge, or as it is where the line has no edge (the parts with
/// split pending registers).
inline void line_on(std::uint32_t line) {
  using namespace detail;
  if constexpr (split_pending) {
    set_reg<"exti", exti_reg<"imr">>(
      mcu::exti, get_reg<"exti", exti_reg<"imr">>(mcu::exti) | line);
  } else {
    exti_rising(line);
  }
}

/// The line's pending bit cleared, where it has one.
inline void line_clear(std::uint32_t line) {
  if constexpr (not detail::split_pending) {
    detail::exti_clear(line);
  }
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
