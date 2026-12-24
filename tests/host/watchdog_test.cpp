// IWDG, WWDG and reset_cause on mock registers. Needs iwdg and wwdg (and
// rcc) in the part's peripherals.
#include <hal/platform/watchdog.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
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

constexpr auto iw = mcu::iwdg;
constexpr auto ww = mcu::wwdg;
using dog2s       = hal::iwdg<iw, {.timeout = 2000 * ms}>;
using dog20s      = hal::iwdg<iw, {.timeout = 20000 * ms}>;
using win         = hal::wwdg<ww, {.timeout = 30 * ms, .window = 10 * ms}>;
} // namespace

static_assert(hal::watchdog<dog2s> and hal::watchdog<win>);

auto main() -> int {
  "iwdg: prescaler and reload cover the timeout"_test = [] {
    constexpr auto lsi = hal::ip::lsi_hz;
    // (RL + 1) * prescaler LSI ticks, within one prescaler step of 2 s.
    constexpr auto t   = (dog2s::rl + 1) * dog2s::div;
    static_assert(dog2s::rl <= 0xFFF and t <= 2 * lsi and
                  t + dog2s::div > 2 * lsi);
    static_assert(dog20s::rl <= 0xFFF and dog20s::div == 256);
  };

  "iwdg: start unlocks, programs, reloads"_test = [] {
    mock::reset();
    dog2s::start();
    expect(stores<iw, "iwdg", "kr">() ==
           std::vector<std::uint32_t>{0xCCCC, 0x5555, 0xAAAA});
    expect(reg<iw, "iwdg", "pr">() == dog2s::pr);
    expect(reg<iw, "iwdg", "rlr">() == dog2s::rl);
    mock::log.clear();
    dog2s::kick();
    expect(stores<iw, "iwdg", "kr">() == std::vector<std::uint32_t>{0xAAAA});
  };

  "wwdg: counter, window and prescaler for 30 ms, 10 ms"_test = [] {
    mock::reset();
    win::start();
    constexpr std::uint64_t pclk = hal::bus_hz<ww>;
    auto const              cfr  = reg<ww, "wwdg", "cfr">();
    auto const              tb = (cfr >> 7U) & 3U, w = cfr & 0x7FU;
    auto const              cr = reg<ww, "wwdg", "cr">();
    expect((cr & 0x80U) != 0U); // WDGA
    auto const counts  = (cr & 0x7FU) - 0x3FU;
    // counts ticks of 4096 << tb PCLK1 cycles: just under 30 ms.
    auto const tick_us = (4096U << tb) * 1'000'000ULL / pclk;
    expect(counts <= 64U and counts * tick_us <= 30000U and
           (counts + 1) * tick_us > 30000U);
    // A kick is allowed from (T - W) ticks on: at or before 10 ms.
    expect(((cr & 0x7FU) - w) * tick_us <= 10000U);
    expect((reg<ww, "wwdg", "cfr">() & 0x7FU) == win::w);
  };

  "reset_cause: watchdog flags win over PINRSTF, then cleared"_test = [] {
    mock::reset();
    reg<mcu::rcc, "rcc", "csr">() = (1U << 29U) | (1U << 26U);
    expect(hal::reset_cause() == hal::ResetCause::iwdg);
    expect((reg<mcu::rcc, "rcc", "csr">() & (1U << 24U)) != 0U); // RMVF
    reg<mcu::rcc, "rcc", "csr">() = 1U << 26U;
    expect(hal::reset_cause() == hal::ResetCause::pin);
    reg<mcu::rcc, "rcc", "csr">() = 1U << 30U;
    expect(hal::reset_cause() == hal::ResetCause::wwdg);
  };
}
