// The ADC's sample time, injected conversions and watchdog on mock registers.
// The codes, bits and vectors are ST's headers'.
#include <hal/platform/adc.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto             G      = mcu::HOST_INSTANCE;
constexpr std::string_view family = mcu::config::mcu_family;
constexpr bool v2 = family == "f0" or family == "g0" or family == "l0";
constexpr bool v1 = family == "f1" or family == "f2" or family == "f4" or
                    family == "f7" or family == "l1";
constexpr bool v3 = not v1 and not v2;

template <stdx::ct_string R, auto I = G>
constexpr auto addr = d::clk::reg_address<decltype(I), "adc", R>;

template <stdx::ct_string R, auto I = G>
auto reg() -> std::uint32_t & {
  return mock::regs[addr<R, I>];
}

template <auto I = G>
auto status_address() -> std::uintptr_t {
  if constexpr (v1) {
    return addr<"sr", I>;
  } else {
    return addr<"isr", I>;
  }
}

// Everything the ADC does at once: calibrate, enable, HSI16 (L1).
template <auto I = G>
void hardware() {
  mock::reset();
  if constexpr (v1) {
    mock::on_load[d::clk::reg_address<decltype(mcu::rcc), "rcc", "cr">] =
      [](std::uint32_t &v) {
        v |= 2U;
      };
    mock::on_store[addr<"cr2", I>] = [](std::uint32_t &v) {
      v &= ~(3U << 2U); // F1: CAL, RSTCAL
    };
  } else {
    mock::on_store[addr<"cr", I>] = [](std::uint32_t &v) {
      v &= ~(1U << 31U);
      if ((v & 1U) != 0) {
        reg<"isr", I>() |= 1U;
      }
    };
  }
}

// The sample codes, from the times in half ADC clocks.
constexpr d::adc_sample_times times{3, 15, 27, 57, 83, 111, 143, 479};
static_assert(d::adc_sample_code(times, 10'000'000, 0) == 7);
static_assert(d::adc_sample_code(times, 10'000'000, 150) == 0);  // 1.5 clocks
static_assert(d::adc_sample_code(times, 10'000'000, 151) == 1);  // 7.5
static_assert(d::adc_sample_code(times, 10'000'000, 7150) == 6); // 71.5
static_assert(d::adc_sample_code(times, 10'000'000, 23950) == 7);
static_assert(d::adc_sample_code(times, 10'000'000, 23951) == 8);
static_assert(d::adc_sample_fields(5) == 05555555555);

template <auto I = G>
void sample_test() {
  "sample time: the shortest, the longest, code 4's"_test = [] {
    using fast                   = hal::adc<I, {.sample_ns = 1}>;
    using slow                   = hal::adc<I>;
    // Code 4 in half clocks.
    constexpr std::uint32_t half = family == "f0" or family == "f1" ? 83
                                   : v2 or family == "f3"           ? 39
                                   : family == "l1"                 ? 96
                                   : v1                             ? 168
                                   : slow::bits == 16               ? 65
                                                                    : 95;
    using mid =
      hal::adc<I, {.sample_ns = static_cast<std::uint32_t>(
                     std::uint64_t{half} * 500'000'000 / slow::adcclk)}>;
    // Half a clock more takes the next code.
    static_assert(d::adc_sample_code(slow::sample_times, 500'000'000, half) ==
                  4);
    static_assert(
      d::adc_sample_code(slow::sample_times, 500'000'000, half + 1) == 5);
    constexpr auto one = [] {
      if constexpr (v2) {
        return stdx::ct_string{"smpr"};
      } else {
        return stdx::ct_string{"smpr2"};
      }
    }();
    hardware<I>();
    expect(slow::init().has_value());
    expect((reg<one, I>() & 7U) == 7U);
    expect(fast::init().has_value());
    expect(reg<one, I>() == 0U);
    expect(mid::init().has_value());
    expect((reg<one, I>() & 7U) == 4U);
    if constexpr (not v2) { // every channel's
      expect((reg<one, I>() & 0x00FF'FFFFU) == 044444444U);
      expect((reg<"smpr1", I>() & 0x00FF'FFF8U) == 044444440U);
    }
  };
}

template <auto I = G>
void inject_test() {
  if constexpr (v1) {
    "inject: JSQ4 alone, JSWSTART, JDR1; the stream's settings stay"_test = [] {
      hardware<I>();
      reg<"cr2", I>()                = 1U | 1U << 8U; // ADON, DMA
      reg<"jdr1", I>()               = 1234;
      reg<"sr", I>()                 = 0;
      mock::on_store[addr<"cr2", I>] = [](std::uint32_t &v) {
        constexpr auto start = family == "f1" ? 1U << 21U : 1U << 22U;
        if ((v & start) != 0) {
          if (family == "f1") { // JEXTTRIG, JEXTSEL 7
            expect((v & 0xF000U) == 0xF000U);
          }
          v              &= ~start;
          reg<"sr", I>()  = 1U << 2U;
        }
      };
      expect(hal::adc<I>::inject(9, 2 * ms) == std::uint16_t{1234});
      expect(reg<"jsqr", I>() == 9U << 15U);
      expect((reg<"cr2", I>() & 0x101U) == 0x101U);
    };
  } else if constexpr (v3) {
    "inject: JSQ1 alone, JADSTART, JDR1; the scan goes on"_test = [] {
      hardware<I>();
      using adc = hal::adc<I>;
      expect(adc::init().has_value());
      if constexpr (family == "f3") {
        expect((reg<"cfgr", I>() & 1U << 21U) != 0U); // JQM
      }
      reg<"jdr1", I>()               = 1234;
      reg<"cr", I>()                |= 1U << 2U; // ADSTART: a stream
      reg<"isr", I>()                = 0;
      mock::on_store[addr<"cr", I>]  = [](std::uint32_t &v) {
        if ((v & 1U << 3U) != 0) {
          v               &= ~(1U << 3U);
          reg<"isr", I>()  = 1U << 6U; // JEOS
        }
      };
      if constexpr (adc::pcsel) {
        expect(adc::inject(9, 2 * ms).error() == hal::Error::denied);
        reg<"pcsel", I>() = 1U << 9U;
      }
      mock::on_store[addr<"isr", I>] = [](std::uint32_t &v) {
        v = 0; // write 1 to clear
      };
      expect(adc::inject(9, 2 * ms) == std::uint16_t{1234});
      constexpr bool wide = family == "g4" or family == "h5" or family == "h7";
      expect(reg<"jsqr", I>() == 9U << (wide ? 9U : 8U));
      expect((reg<"cr", I>() & 5U) == 5U);
    };
  }
  if constexpr (not v2) {
    "inject: an ADC that never finishes"_test = [] {
      mock::reset();
      mock::on_load[status_address<I>()] = [](std::uint32_t &) {
        d::ms_ticks = d::ms_ticks + 1;
      };
      if constexpr (v3) {
        mock::on_store[addr<"isr", I>] = [](std::uint32_t &v) {
          v = 0; // write 1 to clear
        };
      }
      expect(hal::adc<I>::inject(1, 2 * ms).error() == hal::Error::timeout);
      if constexpr (v3) {
        expect((reg<"cr", I>() & 1U << 5U) != 0U); // JADSTP
      }
    };
  }
}

template <auto I = G>
void watchdog_test() {
  using all = hal::adc_watchdog<I, {.low = 100, .high = 3000}>;
  using one = hal::adc_watchdog<I, {.high = 3000, .channel = 5}>;
  static_assert(all::number == interrupt::irq_num_t{16U + 18U} or
                family == "f0" or family == "g0" or family == "l0" or
                family == "h5" or family == "l5");
  static_assert(family != "h5" or
                all::number == interrupt::irq_num_t{16U + 37U});
  static_assert(family != "l5" or
                all::number == interrupt::irq_num_t{16U + 37U});
  static_assert(not v2 or all::number == interrupt::irq_num_t{16U + 12U});

  "watchdog: limits, every channel or one, its interrupt"_test = [] {
    hardware<I>();
    if constexpr (v1) {
      reg<"cr1", I>() = 1U << 8U; // SCAN stays
      expect(all::enable().has_value());
      expect(reg<"ltr", I>() == 100U and reg<"htr", I>() == 3000U);
      expect(reg<"cr1", I>() == (1U << 8U | 1U << 23U | 1U << 6U));
      expect(one::enable().has_value());
      expect(reg<"cr1", I>() ==
             (1U << 8U | 1U << 23U | 1U << 6U | 1U << 9U | 5U));
      expect(one::disable().has_value());
      expect(reg<"cr1", I>() == 1U << 8U);
    } else {
      constexpr auto cfgr = [] {
        if constexpr (v2) {
          return stdx::ct_string{"cfgr1"};
        } else {
          return stdx::ct_string{"cfgr"};
        }
      }();
      reg<cfgr, I>() = 3U;
      expect(all::enable().has_value());
      if constexpr (family == "h7") {
        expect(mock::regs[addr<"isr", I> + 0x20U] == 100U);
        expect(mock::regs[addr<"isr", I> + 0x24U] == 3000U);
      } else { // TR, TR1, AWD1TR
        expect(mock::regs[addr<"isr", I> + 0x20U] == (3000U << 16U | 100U));
      }
      expect(reg<cfgr, I>() == (3U | 1U << 23U));
      expect(reg<"ier", I>() == 1U << 7U);
      expect(one::enable().has_value());
      expect(reg<cfgr, I>() == (3U | 1U << 23U | 1U << 22U | 5U << 26U));
      reg<"cr", I>() = 1U << 2U; // scanning: CFGR is locked
      expect(one::disable().error() == hal::Error::denied);
      expect(one::enable().error() == hal::Error::denied);
      reg<"cr", I>() = 0;
      expect(one::disable().has_value());
      expect(reg<cfgr, I>() == 3U and reg<"ier", I>() == 0U);
    }
  };

  "watchdog: take and wait"_test = [] {
    hardware<I>();
    auto &flags = [] -> std::uint32_t & {
      if constexpr (v1) {
        return reg<"sr", I>();
      } else {
        return reg<"isr", I>();
      }
    }();
    if constexpr (v3 or v2) {
      mock::on_store[addr<"isr", I>] = [](std::uint32_t &v) {
        expect(v == 1U << 7U);
        v = 0; // write 1 to clear
      };
    }
    expect(all::wait(0 * ms).error() == hal::Error::timeout);
    flags = v1 ? 1U : 1U << 7U;
    expect(all::wait(0 * ms).has_value());
    expect(not all::take());
  };
}
} // namespace

auto main() -> int {
  sample_test();
  inject_test();
  watchdog_test();
}
