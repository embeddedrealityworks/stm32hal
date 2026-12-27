// ADC3 to ADC5 on mock registers: their own clock enable and common block, and
// a stream on TIM3. The addresses and codes are ST's headers'.
#include <hal/platform/adc.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr std::string_view family = mcu::config::mcu_family;

// The CCR of the ADC's common block and of ADC1's (on L4 they are one), and the
// trigger in CFGR.
struct expected {
  std::uintptr_t ccr;
  std::uintptr_t ccr1;
  std::uint32_t  extsel;
};

constexpr expected st =
  family == "f3"   ? expected{0x5000'0708, 0x5000'0308, 11U << 6U}
  : family == "g4" ? expected{0x5000'0708, 0x5000'0308, 4U << 5U}
  : family == "h7" ? expected{0x5802'6308, 0x4002'2308, 4U << 5U}
                   : expected{0x5004'0308, 0x5004'0308, 4U << 6U};

template <auto G>
auto reg(auto r) -> std::uint32_t & {
  return mock::regs[mock::address(G, r)];
}

template <auto G>
void hardware() {
  mock::reset();
  mock::on_store[mock::address(G, "cr"_r)] = [](std::uint32_t &cr) {
    cr &= ~(1U << 31U); // calibrated at once
    if ((cr & 1U) != 0) {
      reg<G>("isr"_r) |= 1U; // ADEN: ADRDY
    }
  };
}

struct sink {
  static void consume(std::span<hal::frame<std::uint16_t, 2> const>) {}
};

template <auto G>
using scan = hal::adc_scan<G,
                           {
                             .channels = 2, .rate = 100 * Hz, .order = {1, 2}
},
                           sink,
                           hal::dma<mcu::dma2, 1>>;

template <auto G>
void check_present() {
  hardware<G>();
  expect(hal::adc<G>::init().has_value());
  // CKMODE and VREFEN in its own common block, and only there.
  expect((mock::regs[st.ccr] & (3U << 16U)) != 0U);
  expect((mock::regs[st.ccr] & (1U << 22U)) != 0U);
  expect(st.ccr == st.ccr1 or mock::regs[st.ccr1] == 0U);

  hardware<G>();
  scan<G>::start();
  expect(scan<G>::running());
  expect((reg<G>("cfgr"_r) & 0xFFFU) == (3U | st.extsel | 1U << 10U));
  expect((mock::regs[st.ccr] & (3U << 16U)) != 0U);
}

// Not every G4 has ADC4 and ADC5.
template <auto G>
void check() {
  if constexpr (hal::detail::group<G>) {
    check_present<G>();
  }
}
} // namespace

auto main() -> int {
  "adc3"_test = [] {
    check<mcu::adc3>();
  };
#if defined(HOST_FAMILY_F3) || defined(HOST_FAMILY_G4)
  "adc4"_test = [] {
    check<mcu::adc4>();
  };
#endif
#if defined(HOST_FAMILY_G4)
  "adc5"_test = [] {
    check<mcu::adc5>();
  };
#endif
}
