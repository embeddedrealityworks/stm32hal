// The RTC on mock registers: v1 (F1 counter) or v2 (calendar), whichever
// the part has; hooks play the LSE, INITF, RSF and RTOFF. Needs rtc (and bkp
// on F1) in the part's peripherals.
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

constexpr hal::date_time when{
  .year = 2026, .month = 12, .day = 7, .hour = 13, .minute = 45, .second = 9};

// The oscillators get ready as soon as they are switched on.
void oscillators() {
  mock::reset();
  hook<mcu::rcc, "rcc", "bdcr">([](std::uint32_t &v) {
    v |= (v & cal::lseon) << 1U;
  });
  hook<mcu::rcc, "rcc", "csr">([](std::uint32_t &v) {
    v |= (v & cal::lsion) << 1U;
  });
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
    hook<rtc_of<R>, "rtc", "isr">([](std::uint32_t &v) {
      v = (v & R::init_mode) != 0U ? v | R::initf : v & ~R::initf;
    });
    expect(R::init(10 * ms).has_value());
    expect(stores<rtc_of<R>, "rtc", "prer">() ==
           std::vector<std::uint32_t>{127U << 16U | 255U, 127U << 16U | 255U});
    expect(stores<rtc_of<R>, "rtc", "wpr">() ==
           std::vector<std::uint32_t>{0xCA, 0x53, 0xFF});
    expect((reg<rtc_of<R>, "rtc", "cr">() & R::bypshad) != 0U);
    expect((reg<rtc_of<R>, "rtc", "isr">() & R::init_mode) == 0U);
  }
  expect((reg<mcu::pwr, "pwr", "cr">() & cal::dbp) != 0U);
  expect(reg<mcu::rcc, "rcc", "bdcr">() ==
         (cal::lseon | cal::lserdy | 1U << 8U | cal::rtcen));
}

template <typename R>
void warm_init() {
  oscillators();
  reg<mcu::rcc, "rcc", "bdcr">() =
    cal::lseon | cal::lserdy | 1U << 8U | cal::rtcen;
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
    stores<mcu::rcc, "rcc", "bdcr">().empty()); // the running clock left alone
}

template <typename R>
void switch_source() {
  oscillators();
  reg<mcu::rcc, "rcc", "bdcr">() =
    cal::lseon | cal::lserdy | 1U << 8U | cal::rtcen;
  if constexpr (requires { R::prl; }) {
    hook<rtc_of<R>, "rtc", "crl">([](std::uint32_t &v) {
      v |= R::rsf | R::rtoff;
    });
  } else {
    hook<rtc_of<R>, "rtc", "isr">([](std::uint32_t &v) {
      v |= R::initf;
    });
  }
  expect(R::init(10 * ms).has_value());
  auto const bdcr = stores<mcu::rcc, "rcc", "bdcr">();
  expect(bdcr.size() == 3U and bdcr[0] == cal::bdrst and bdcr[1] == 0U);
  expect(bdcr[2] == (2U << 8U | cal::rtcen));
  expect((reg<mcu::rcc, "rcc", "csr">() & cal::lsirdy) != 0U);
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
    hook<rtc_of<R>, "rtc", "isr">([](std::uint32_t &v) {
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
    reg<rtc_of<R>, "rtc", "isr">() = R::alrawf | R::alraf;
    expect(R::alarm(when, 10 * ms).has_value());
    expect(reg<rtc_of<R>, "rtc", "alrmar">() == 0x0713'4509U);
    expect((reg<rtc_of<R>, "rtc", "isr">() & R::alraf) == 0U);
    expect((reg<rtc_of<R>, "rtc", "cr">() & (R::alrae | R::alraie)) ==
           (R::alrae | R::alraie));
    reg<rtc_of<R>, "rtc", "isr">() |= R::alraf;
  }
  auto const line = cal::alarm_line;
  expect((reg<mcu::exti, "exti", d::exti_reg<"imr">>() & line) != 0U);
  expect((reg<mcu::exti, "exti", d::exti_reg<"rtsr">>() & line) != 0U);
  expect(R::alarm_fired());
  expect(not R::alarm_fired());
}

template <typename R>
void backups() {
  mock::reset();
  static_assert(R::backups >= 10);
  R::backup(3, 0x12345);
  if constexpr (requires { R::prl; }) {
    expect(reg<bkp_of<R>, "bkp", "dr4">() == 0x2345U); // 16 bits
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

  "alarm: compare value, flag, EXTI line 17"_test = [] {
    alarm<rtc>();
  };

  "backup registers by index"_test = [] {
    backups<rtc>();
  };
}
