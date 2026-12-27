// The RTC on mock registers: v1 (F1 counter) or v2 (calendar), whichever
// the part has, on every F, G, H and L family; hooks play the LSE, INITF, RSF
// and RTOFF. Needs rtc (and bkp on F1) in the part's peripherals.
#include <hal/platform/power.hpp>
#include <hal/platform/rtc.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
namespace cal = erworks::hal::ip::rtc_detail;
using namespace hal::units;

namespace {
using rtc = hal::rtc<mcu::rtc>;
using lsi = hal::rtc<mcu::rtc, {.source = hal::rtc_source::lsi}>;

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(G), P, R>];
}

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == d::clk::reg_address<decltype(G), P, R>) {
      v.push_back(a.value);
    }
  }
  return v;
}

template <auto G, stdx::ct_string P, stdx::ct_string R, typename F>
void hook(F f) {
  mock::on_store[d::clk::reg_address<decltype(G), P, R>] = f;
}

// The instances, dependent on the IP: the other IP's register names are
// never looked up.
template <typename R>
constexpr auto rtc_of = mcu::rtc;
template <typename R>
constexpr auto bkp_of = mcu::bkp;

std::uint32_t isr = 0; // the flags the ISR hook keeps

constexpr hal::date_time when{
  .year = 2026, .month = 12, .day = 7, .hour = 13, .minute = 45, .second = 9};

// ST's headers: where each family keeps the backup domain and the RTC lines.
#if defined(HOST_FAMILY_L0) || defined(HOST_FAMILY_L1)
constexpr auto          bdcr   = stdx::ct_string{"csr"};
constexpr std::uint32_t lse_on = 3U << 8, select = 16;
#if defined(HOST_FAMILY_L0)
constexpr std::uint32_t enabled = 1U << 18, reset = 1U << 19;
#else
constexpr std::uint32_t enabled = 1U << 22, reset = 1U << 23;
#endif
#else
constexpr auto          bdcr   = stdx::ct_string{"bdcr"};
constexpr std::uint32_t lse_on = 3U, select = 8, enabled = 1U << 15,
                        reset = 1U << 16;
#endif
#if defined(HOST_FAMILY_L4)
constexpr std::uint32_t alarm_line = 1U << 18, wakeup_line = 1U << 20;
#elif defined(HOST_FAMILY_G0)
constexpr std::uint32_t alarm_line = 1U << 19, wakeup_line = 1U << 19;
#elif defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_L5)
constexpr std::uint32_t alarm_line = 1U << 17, wakeup_line = 1U << 17;
#elif defined(HOST_FAMILY_H7)
constexpr std::uint32_t alarm_line  = 1U << 17;
constexpr std::uint32_t wakeup_line = // H7R/S: one line, not in ST's HAL
  std::string_view{mcu::config::mcu_line}.substr(0, 3) == "h7r" or
      std::string_view{mcu::config::mcu_line}.substr(0, 3) == "h7s"
    ? 1U << 17
    : 1U << 19;
#elif defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                    \
  defined(HOST_FAMILY_F7)
constexpr std::uint32_t alarm_line = 1U << 17, wakeup_line = 1U << 22;
#else
constexpr std::uint32_t alarm_line = 1U << 17, wakeup_line = 1U << 20;
#endif

#if defined(HOST_FAMILY_H5)
constexpr std::uint32_t lsi_on = 1U << 26; // in BDCR
#else
constexpr std::uint32_t lsi_on = 1U << 0; // in CSR
#endif

// What power::stop() reports as rtc.
static_assert(hal::power<mcu::pwr>::rtc_line == (alarm_line | wakeup_line));

// The event flags: SR (alarm bit 0, wakeup bit 2), or ISR (8 and 10), where a
// 1 written leaves them alone and a 0 clears.
template <typename R>
void flags_like_hardware() {
  if constexpr (R::split) {
    hook<rtc_of<R>, "rtc", "scr">([](std::uint32_t &v) {
      reg<rtc_of<R>, "rtc", "sr">() &= ~v;
    });
  } else {
    hook<rtc_of<R>, "rtc", R::icsr>([](std::uint32_t &v) {
      isr = (isr & v & 0x500U) | 0x5U;
      v   = isr;
    });
  }
}

template <typename R>
void raise(std::uint32_t split_bit) {
  if constexpr (R::split) {
    reg<rtc_of<R>, "rtc", "sr">() |= split_bit;
  } else {
    isr                            |= split_bit << 8U;
    reg<rtc_of<R>, "rtc", "isr">()  = isr;
  }
}

// The oscillators get ready as soon as they are switched on.
void oscillators() {
  mock::reset();
  // LSE and LSI: "ready" next to "on" (L0, L1: both in CSR; H5: both in BDCR).
  static constexpr std::uint32_t lse = lse_on & (lse_on >> 1U);
  hook<mcu::rcc, "rcc", bdcr>([](std::uint32_t &v) {
    v |= (v & lse) << 1U;
    if constexpr (std::string_view{bdcr} == std::string_view{cal::lsi_reg}) {
      v |= (v & lsi_on) << 1U;
    }
  });
  if constexpr (std::string_view{bdcr} != std::string_view{cal::lsi_reg}) {
    hook<mcu::rcc, "rcc", "csr">([](std::uint32_t &v) {
      v |= (v & 1U) << 1U;
    });
  }
}

// Calendar arithmetic, at compile time.
static_assert(cal::to_seconds({.year = 2000}) == 0);
static_assert(cal::to_seconds({.year = 2000, .month = 3, .day = 1}) ==
              (31 + 29) * 86400U);
static_assert(cal::from_seconds(cal::to_seconds(when)) == when);
static_assert(cal::from_seconds(cal::to_seconds({.year   = 2099,
                                                 .month  = 12,
                                                 .day    = 31,
                                                 .hour   = 23,
                                                 .minute = 59,
                                                 .second = 59})) ==
              hal::date_time{.year   = 2099,
                             .month  = 12,
                             .day    = 31,
                             .hour   = 23,
                             .minute = 59,
                             .second = 59});
static_assert(cal::weekday({.year = 2000}) == 6 and
              cal::weekday(when) == 1); // Saturday, Monday
static_assert(cal::valid({.year = 2000, .month = 2, .day = 29}) and
              not cal::valid({.year = 2001, .month = 2, .day = 29}));
static_assert(not cal::valid({.year = 2100}) and
              not cal::valid({.year = 2026, .month = 13}) and
              not cal::valid({.year = 2026, .month = 4, .day = 31}) and
              not cal::valid({.year = 2026, .hour = 24}));

// Templates, so the other IP's branch is never compiled.
template <typename R>
void cold_init() {
  oscillators();
  if constexpr (requires { R::prl; }) {
    reg<rtc_of<R>, "rtc", "crl">() = R::rtoff;
    hook<rtc_of<R>, "rtc", "crl">([](std::uint32_t &v) {
      v |= R::rsf | R::rtoff;
    }); // synced at once
    expect(R::init(10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "prll">() ==
           std::vector<std::uint32_t>{0x7FFF});
    expect(stores<rtc_of<R>, "rtc", "prlh">() == std::vector<std::uint32_t>{0});
    expect((reg<rtc_of<R>, "rtc", "crl">() & R::cnf) ==
           0U); // out of configuration mode
  } else {
    hook<rtc_of<R>, "rtc", R::icsr>([](std::uint32_t &v) {
      v = (v & R::init_mode) != 0U ? v | R::initf : v & ~R::initf;
    });
    expect(R::init(10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "prer">() ==
           std::vector<std::uint32_t>{127U << 16U | 255U, 127U << 16U | 255U});
    expect(stores<rtc_of<R>, "rtc", "wpr">() ==
           std::vector<std::uint32_t>{0xCA, 0x53, 0xFF});
    expect((reg<rtc_of<R>, "rtc", "cr">() & R::bypshad) != 0U);
    expect((reg<rtc_of<R>, "rtc", R::icsr>() & R::init_mode) == 0U);
  }
#if defined(HOST_FAMILY_H5)
  expect((reg<mcu::pwr, "pwr", "dbpcr">() & 1U) != 0U); // DBP
#elif defined(HOST_FAMILY_F7) || defined(HOST_FAMILY_G0) ||                    \
  defined(HOST_FAMILY_G4) || defined(HOST_FAMILY_H7) ||                        \
  defined(HOST_FAMILY_L4) || defined(HOST_FAMILY_L5)
  expect((reg<mcu::pwr, "pwr", "cr1">() & 1U << 8U) != 0U);
#else
  expect((reg<mcu::pwr, "pwr", "cr">() & 1U << 8U) != 0U);
#endif
  expect(reg<mcu::rcc, "rcc", bdcr>() == (lse_on | 1U << select | enabled));
}

template <typename R>
void warm_init() {
  oscillators();
  reg<mcu::rcc, "rcc", bdcr>() = lse_on | 1U << select | enabled;
  if constexpr (requires { R::prl; }) {
    hook<rtc_of<R>, "rtc", "crl">([](std::uint32_t &v) {
      v |= R::rsf;
    });
    expect(R::init(10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "prll">().empty());
    expect(stores<rtc_of<R>, "rtc", "cntl">().empty());
  } else {
    reg<rtc_of<R>, "rtc", "prer">() = R::prer;
    expect(R::init(10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "prer">().empty());
    expect(stores<rtc_of<R>, "rtc", "tr">().empty());
  }
  expect(
    stores<mcu::rcc, "rcc", bdcr>().empty()); // the running clock left alone
}

template <typename R>
void switch_source() {
  oscillators();
  reg<mcu::rcc, "rcc", bdcr>() = lse_on | 1U << select | enabled;
  if constexpr (requires { R::prl; }) {
    hook<rtc_of<R>, "rtc", "crl">([](std::uint32_t &v) {
      v |= R::rsf | R::rtoff;
    });
  } else {
    hook<rtc_of<R>, "rtc", R::icsr>([](std::uint32_t &v) {
      v |= R::initf;
    });
  }
  expect(R::init(10 * ms).has_value());
  auto const v = stores<mcu::rcc, "rcc", bdcr>();
  expect(v.size() >= 3U and (v[0] & reset) != 0U and (v[1] & reset) == 0U);
  expect((v.back() & (3U << select | enabled)) == (2U << select | enabled));
  expect((reg<mcu::rcc, "rcc", cal::lsi_reg>() & lsi_on << 1U) != 0U);
}

template <typename R>
void set_and_read() {
  mock::reset();
  if constexpr (requires { R::prl; }) {
    reg<rtc_of<R>, "rtc", "crl">() = R::rtoff;
    expect(R::set(when, 10 * ms).has_value());
    auto const s = cal::to_seconds(when);
    expect(stores<rtc_of<R>, "rtc", "cnth">() ==
           std::vector<std::uint32_t>{s >> 16U});
    expect(stores<rtc_of<R>, "rtc", "cntl">() ==
           std::vector<std::uint32_t>{s & 0xFFFFU});
    expect(stores<rtc_of<R>, "rtc", "crl">().size() == 2U); // CNF on, off
  } else {
    hook<rtc_of<R>, "rtc", R::icsr>([](std::uint32_t &v) {
      v = (v & R::init_mode) != 0U ? v | R::initf : v & ~R::initf;
    });
    expect(R::set(when, 10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "tr">() ==
           std::vector<std::uint32_t>{0x13'4509});
    expect(stores<rtc_of<R>, "rtc", "dr">() ==
           std::vector<std::uint32_t>{0x26'3207}); // Monday: WDU 1
  }
  expect(R::now() == when);
  mock::log.clear();
  expect(R::set({.year = 2026, .month = 2, .day = 30}, 10 * ms).error() ==
         hal::Error::denied);
  expect(mock::log.empty());
}

template <typename R>
void alarm() {
  mock::reset();
  if constexpr (requires { R::prl; }) {
    reg<rtc_of<R>, "rtc", "crl">() = R::rtoff | R::alrf;
    expect(R::alarm(when, 10 * ms).has_value());
    auto const s = cal::to_seconds(when);
    expect(reg<rtc_of<R>, "rtc", "alrh">() == s >> 16U and
           reg<rtc_of<R>, "rtc", "alrl">() == (s & 0xFFFFU));
    expect((reg<rtc_of<R>, "rtc", "crl">() & R::alrf) ==
           0U); // the stale flag cleared
    expect((reg<rtc_of<R>, "rtc", "crh">() & R::alrie) != 0U);
    reg<rtc_of<R>, "rtc", "crl">() |= R::alrf;
  } else {
    isr = 0;
    flags_like_hardware<R>();
    raise<R>(1);
    reg<rtc_of<R>, "rtc", R::icsr>() |= 1U; // ALRAWF
    expect(R::alarm(when, 10 * ms).has_value());
    expect(reg<rtc_of<R>, "rtc", "alrmar">() == 0x0713'4509U);
    expect((reg<rtc_of<R>, "rtc", "cr">() & 0x1100U) == 0x1100U);
    expect(not R::alarm_fired()); // the stale flag cleared
    raise<R>(1);
  }
  expect((reg<mcu::exti, "exti", d::exti_reg<"imr">>() & alarm_line) != 0U);
  expect(((reg<mcu::exti, "exti", d::exti_reg<"rtsr">>() & alarm_line) == 0U) ==
         d::split_pending); // those lines have no edge
  expect(R::alarm_fired());
  expect(not R::alarm_fired());
}

// 32.768 kHz / 16: 2048 a second.
template <typename R>
void wakeup() {
  if constexpr (not requires { R::prl; }) {
    static_assert(hal::wakeup_timer<R>);
    constexpr auto is = [](std::uint32_t ms, unsigned reload, unsigned select) {
      auto const c = R::wakeup_count(ms);
      return c.reload == reload and c.select == select;
    };
    static_assert(is(1000, 2047, 0) and is(1, 1, 0) and is(32000, 65535, 0));
    static_assert(is(33000, 32, 4) and is(33500, 33, 4));
    static_assert(is(65'536'000, 65535, 4) and is(65'537'000, 0, 6) and
                  is(131'072'000, 65535, 6));
    static_assert(R::wakeup_count(131'073'000).select == 7);

    mock::reset();
    isr = 0;
    flags_like_hardware<R>();
    raise<R>(4);
    raise<R>(1);                            // an alarm that fired must stay
    reg<rtc_of<R>, "rtc", R::icsr>() |= 4U; // WUTWF
    reg<rtc_of<R>, "rtc", "cr">()     = 1U << 10U | 7U;
    expect(R::wakeup(1000 * ms, 10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "wutr">() ==
           std::vector<std::uint32_t>{2047});
    auto const cr = stores<rtc_of<R>, "rtc", "cr">();
    expect(cr.front() == 7U); // stopped before WUTR and WUCKSEL
    expect(cr.back() == (1U << 10U | 1U << 14U));
    expect(stores<rtc_of<R>, "rtc", "wpr">().back() == 0xFFU);
    expect((reg<mcu::exti, "exti", d::exti_reg<"imr">>() & wakeup_line) != 0U);
    expect(((reg<mcu::exti, "exti", d::exti_reg<"rtsr">>() & wakeup_line) ==
            0U) == d::split_pending);
    expect(not R::wakeup_fired()); // the stale flag
    raise<R>(4);
    expect(R::wakeup_fired() and not R::wakeup_fired());
    expect(R::alarm_fired() and not R::alarm_fired());

    // The interrupt takes both flags, or a shared vector never lets go.
    raise<R>(5);
    expect(R::take() and not R::take());
    expect(R::alarm_fired() and not R::alarm_fired());

    mock::log.clear();
    expect(R::wakeup(131'073'000 * ms, 10 * ms).error() == hal::Error::denied);
    expect(mock::log.empty());
    expect(R::wakeup(0 * ms, 10 * ms).has_value());
    expect((reg<rtc_of<R>, "rtc", "cr">() & (1U << 10U | 1U << 14U)) == 0U);
  }
}

template <typename R>
void backups() {
  mock::reset();
  static_assert(R::backups >= 5);
  R::backup(3, 0x12345);
  if constexpr (requires { R::prl; }) {
    expect(reg<bkp_of<R>, "bkp", "dr4">() == 0x2345U); // 16 bits
  } else if constexpr (R::tamp_backups) {
    expect(R::backup(3) == 0x12345U); // in TAMP
  } else {
    expect(reg<rtc_of<R>, "rtc", "bkp3r">() == 0x12345U);
  }
  expect(R::backup(3) != 0U);
  mock::log.clear();
  R::backup(99, 1);
  expect(R::backup(99) == 0U and mock::log.empty());
}
} // namespace

static_assert(hal::real_time_clock<rtc>);

auto main() -> int {
  "init from cold: LSE, RTCSEL, RTCEN, the prescaler"_test = [] {
    cold_init<rtc>();
  };

  "init while running: the time and the clock left alone"_test = [] {
    warm_init<rtc>();
  };

  "another source: through a backup domain reset"_test = [] {
    switch_source<lsi>();
  };

  "set and now"_test = [] {
    set_and_read<rtc>();
  };

  "wakeup timer: period, flag, EXTI line, beside an alarm"_test = [] {
    wakeup<rtc>();
  };

  "alarm: compare value, flag, EXTI line"_test = [] {
    alarm<rtc>();
  };

  "backup registers by index"_test = [] {
    backups<rtc>();
  };
}
