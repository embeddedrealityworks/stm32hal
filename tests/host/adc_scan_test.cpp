// Timed scans on mock registers, on the families that adc_test and adc_v3_test
// don't stream on: F0, G0, L0 (CHSELR), L1 (CR2), H5, H7, L5 (CFGR). Hooks play
// the ADC: calibration ends at once, ADEN sets ADRDY.
#include <hal/platform/adc.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>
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
constexpr bool l1 = family == "l1";
constexpr bool v3 = not v2 and not l1;

#if defined(HOST_FAMILY_H5)
using dma                        = hal::dma<mcu::gpdma1, 0, 0>;
constexpr stdx::ct_string dma_ip = "gpdma";
constexpr stdx::ct_string to     = "c0sar";
constexpr stdx::ct_string count  = "c0br1";
constexpr stdx::ct_string memory = "c0dar";
constexpr stdx::ct_string flags  = "c0sr";
constexpr std::uint32_t   half = 1U << 9U, full = 1U << 8U, item_size = 2;
#elif defined(HOST_FAMILY_H7)
using dma                        = hal::dma<mcu::dma1, 0, 9>;
constexpr stdx::ct_string dma_ip = "dma";
constexpr stdx::ct_string to     = "s0par";
constexpr stdx::ct_string count  = "s0ndtr";
constexpr stdx::ct_string memory = "s0m0ar";
constexpr stdx::ct_string flags  = "lisr";
constexpr std::uint32_t   half = 1U << 4U, full = 1U << 5U, item_size = 1;
#else
using dma = hal::dma<mcu::dma1, 1, family == "g0" or family == "l5" ? 5 : 0>;
constexpr stdx::ct_string dma_ip = "dma";
constexpr stdx::ct_string to     = "cpar1";
constexpr stdx::ct_string count  = "cndtr1";
constexpr auto            memory = dma::cmar;
constexpr stdx::ct_string flags  = "isr";
constexpr std::uint32_t   half = 1U << 2U, full = 1U << 1U, item_size = 1;
#endif

template <stdx::ct_string R, auto D = dma::instance>
auto dma_reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(D), dma_ip, R>];
}

template <stdx::ct_string R, auto I = G>
constexpr auto addr = d::clk::reg_address<decltype(I), "adc", R>;

template <stdx::ct_string R, auto I = G>
auto reg() -> std::uint32_t & {
  return mock::regs[addr<R, I>];
}

#if defined(HOST_FAMILY_L0)
constexpr auto timer = mcu::tim2;
#else
constexpr auto timer = mcu::tim3;
#endif

template <stdx::ct_string R>
auto tim() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(timer), "tim", R>];
}

struct pots {
  static inline unsigned      calls = 0;
  static inline std::uint16_t first = 0, last = 0;

  static void consume(std::span<hal::frame<std::uint16_t, 8> const> h) {
    ++calls;
    first = h.front().ch[0];
    last  = h.back().ch[7];
  }
};

// Eight channels: more than one sequence register.
using scan = hal::adc_scan<G,
                           {
                             .channels = 8,
                             .rate     = 10 * Hz,
                             .order    = {1, 2, 3, 5, 6, 7, 9, 17},
                             .frames   = 2
},
                           pots,
                           dma>;
static_assert(hal::adc_stream<scan>);

constexpr std::uint32_t aden = 1U, addis = 2U, adstart = 4U, adstp = 1U << 4U,
                        adcal = 1U << 31U;

template <auto I = G>
void hardware() {
  mock::reset();
  if constexpr (l1) {
    mock::on_load[d::clk::reg_address<decltype(mcu::rcc), "rcc", "cr">] =
      [](std::uint32_t &v) {
        v |= 2U; // HSIRDY
      };
  } else {
    mock::on_store[addr<"cr", I>] = [](std::uint32_t &cr) {
      cr &= ~adcal;
      if ((cr & aden) != 0) {
        reg<"isr", I>() |= 1U;
      }
      if ((cr & addis) != 0) {
        cr &= ~(aden | addis);
      }
      if ((cr & adstp) != 0) {
        cr &= ~(adstart | adstp);
      }
    };
    // Flags clear by writing 1; CCRDY shows at once.
    mock::on_store[addr<"isr", I>] = [](std::uint32_t &v) {
      v = reg<"isr", I>() & ~v;
    };
    mock::on_load[addr<"isr", I>] = [](std::uint32_t &v) {
      v |= 1U << 13U;
    };
  }
}

// The channels and the trigger, from the reference manuals.
template <auto I = G>
void set_up() {
  if constexpr (l1) {
    expect(reg<"sqr1", I>() == 7U << 20U);
    expect(reg<"sqr5", I>() ==
           (1U | 2U << 5U | 3U << 10U | 5U << 15U | 6U << 20U | 7U << 25U));
    expect(reg<"sqr4", I>() == (9U | 17U << 5U));
    expect(reg<"sqr3", I>() == 0U);
    expect((reg<"cr1", I>() & 1U << 8U) != 0U); // SCAN
    // EXTEN rising, EXTSEL 4, DDS, DMA, ADON.
    expect(reg<"cr2", I>() ==
           (1U << 28U | 4U << 24U | 1U << 9U | 1U << 8U | 1U));
  } else if constexpr (v2) {
    expect(reg<hal::ip::adc_v2_detail::chselr<I>, I>() == 0x202EEU);
    expect(reg<"cfgr1", I>() ==
           (3U | (family == "l0" ? 2U : 3U) << 6U | 1U << 10U));
    expect((reg<"cr", I>() & 0x1FU) == (aden | adstart));
  } else {
    expect(reg<"sqr1", I>() ==
           (7U | 1U << 6U | 2U << 12U | 3U << 18U | 5U << 24U));
    expect(reg<"sqr2", I>() == (6U | 7U << 6U | 9U << 12U | 17U << 18U));
    expect(reg<"cfgr", I>() ==
           (3U | 4U << (family == "l5" ? 6U : 5U) | 1U << 10U));
    expect((reg<"cr", I>() & 0x1FU) == (aden | adstart));
    if constexpr (family == "h7") {
      expect(reg<"pcsel", I>() == 0x202EEU);
    }
  }
}

template <auto I = G>
void off() {
  if constexpr (l1) {
    expect(reg<"cr2", I>() == 0U and reg<"sqr1", I>() == 0U);
  } else {
    expect((reg<"cr", I>() & 0x1FU) == 0U);
    if constexpr (v2) {
      expect(reg<"cfgr1", I>() == 0U);
    } else {
      expect(reg<"cfgr", I>() == 0U);
    }
  }
}

template <auto I = G>
void restart_test() {
  if constexpr (not l1) {
    "started again: off before it calibrates"_test = [] {
      hardware();
      scan::start();
      mock::log.clear();
      scan::start();
      bool stopped = false, disabled = false, calibrated = false;
      for (auto const &a : mock::log) {
        if (a.store and a.address == addr<"cr", I>) {
          stopped    = stopped or (a.value & adstp) != 0;
          disabled   = disabled or (stopped and (a.value & addis) != 0);
          calibrated = calibrated or (disabled and (a.value & adcal) != 0);
        }
      }
      expect(calibrated);
      expect(scan::running());
    };

    "a calibration that never ends leaves it off"_test = [] {
      mock::reset();
      mock::on_load[addr<"cr", I>] = [](std::uint32_t &) {
        d::ms_ticks = d::ms_ticks + 1;
      };
      scan::start();
      expect(not scan::running());
      expect(tim<"cr1">() == 0U);
    };
  }
}

// L0, G0: LFMEN with an ADC clock below 3.5 MHz.
template <auto I = G>
void slow_clock_test() {
  if constexpr (d::has_field<"adc", "ccr", "lfmen", I>) {
    "LFMEN follows the clock"_test = [] {
      hardware();
      expect(hal::adc<I>::init().has_value());
      bool const slow = hal::bus_hz<I> / 4 < 3'500'000;
      expect(((reg<"ccr", I>() & 1U << 25U) != 0U) == slow);
    };
  }
}
} // namespace

auto main() -> int {
  "start: channels, trigger, circular DMA, the timer last"_test = [] {
    hardware();
    scan::start();
    expect(mock::log.back().address ==
           d::clk::reg_address<decltype(timer), "tim", "cr1">);
    set_up();
    expect(scan::running());
    expect(dma_reg<to>() == addr<"dr">);
    expect(dma_reg<memory>() ==
           static_cast<std::uint32_t>(
             reinterpret_cast<std::uintptr_t>(scan::buffer.data())));
    expect(dma_reg<count>() == 32U * item_size); // 2 halves x 2 scans x 8
    expect(tim<"cr2">() == 0x20U and tim<"cr1">() == 1U);
  };

  "each half to the handler, everything off after stop"_test = [] {
    hardware();
    pots::calls = 0;
    scan::start();
    for (std::uint16_t i = 0; i < scan::buffer.size(); ++i) {
      scan::buffer[i].ch[0] = static_cast<std::uint16_t>(10 * i);
      scan::buffer[i].ch[7] = static_cast<std::uint16_t>(10 * i + 7);
    }
    dma_reg<flags>() = half;
    scan::on_half();
    expect(pots::calls == 1U and pots::first == 0U and pots::last == 17U);
    dma_reg<flags>() = full;
    scan::on_half();
    expect(pots::calls == 2U and pots::first == 20U and pots::last == 37U);
    scan::stop();
    expect(not scan::running() and tim<"cr1">() == 0U);
    off();
  };

  restart_test();
  slow_clock_test();
}
