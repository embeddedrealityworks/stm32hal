// ADC v2 (CFGR1/CHSELR: C0, G0, U0...) or v3 with deep power-down (G4,
// L4, WB), whichever the part's HOST_INSTANCE has, on mock registers. Hooks
// play the hardware: calibration ends at once, ADEN sets ADRDY, a CHSELR
// write sets CCRDY, ADSTART ends a conversion with a code per channel.
#include <hal/platform/adc.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <string_view>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto g = mcu::HOST_INSTANCE;
using adc        = hal::adc<g>;
static_assert(hal::adc_device<adc>);
constexpr bool v2 =
  std::derived_from<adc, hal::ip::adc_v2<g, hal::adc_config{}>>;
static_assert(v2 or
              std::derived_from<adc, hal::ip::adc_v3<g, hal::adc_config{}>>);

// g, as a name that depends on a template parameter: discarded branches
// for the other ADC are then not looked up.
template <typename...>
constexpr auto dep = g;

template <stdx::ct_string R, auto G = g>
auto addr() {
  return d::clk::reg_address<decltype(G), "adc", R>;
}

auto stores(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &x : mock::log) {
    if (x.store and x.address == a) {
      v.push_back(x.value);
    }
  }
  return v;
}

constexpr std::uint32_t aden = 1U << 0, adstart = 1U << 2, adcal = 1U << 31,
                        deeppwd = 1U << 29;
constexpr std::uint32_t adrdy = 1U << 0, eoc = 1U << 2, ccrdy = 1U << 13;

// The v2 channel select, named only where it exists (a dependent name).
template <bool V2 = v2, typename... T>
auto chselr_addr() -> std::uintptr_t {
  if constexpr (V2) {
    return addr<hal::ip::adc_v2_detail::chselr<dep<T...>>, dep<T...>>();
  } else {
    return 0;
  }
}

// The channel a conversion was started on: v2 from CHSELR's bitmap, v3 from
// SQR1's SQ1.
template <bool V2>
auto channel() -> unsigned {
  if constexpr (V2) {
    auto const m = mock::regs[chselr_addr<V2>()];
    return m == 0 ? 99U : static_cast<unsigned>(__builtin_ctz(m));
  } else {
    return (mock::regs[addr<"sqr1", dep<std::bool_constant<V2>>>()] >> 6) &
           0x1FU;
  }
}

void hardware() {
  mock::reset();
  if constexpr (not v2) {
    mock::regs[addr<"cr">()] = deeppwd | 0U; // the reset value: deep power-down
  }
  // ISR flags are write 1 to clear: keep the state apart from what is written.
  static std::uint32_t isr     = 0;
  isr                          = 0;
  mock::on_load[addr<"isr">()] = [](std::uint32_t &v) {
    v = isr;
  };
  mock::on_store[addr<"isr">()] = [](std::uint32_t &v) {
    v = isr &= ~v;
  };
  mock::on_load[addr<"dr">()] = [](std::uint32_t &) { // reading DR clears EOC
    isr                       &= ~eoc;
    mock::regs[addr<"isr">()]  = isr;
  };
  mock::on_store[addr<"cr">()] = [](std::uint32_t &cr) {
    cr &= ~adcal;
    if ((cr & aden) != 0) {
      isr                       |= adrdy;
      mock::regs[addr<"isr">()]  = isr;
    }
    if ((cr & adstart) != 0) {
      cr                        &= ~adstart;
      isr                       |= eoc;
      mock::regs[addr<"isr">()]  = isr;
      mock::regs[addr<"dr">()]   = 100U + channel<v2>();
    }
  };
  if constexpr (v2) {
    mock::on_store[chselr_addr()] = [](std::uint32_t &) {
      isr                       |= ccrdy;
      mock::regs[addr<"isr">()]  = isr;
    };
  }
}

// v2 only: CHSELR writes acknowledged by CCRDY.
template <typename A>
constexpr bool acknowledged = [] {
  if constexpr (requires { A::acknowledged; }) {
    return A::acknowledged;
  } else {
    return false;
  }
}();

// H7, U3, U5: the channel preselected in PCSEL too.
template <typename A>
constexpr bool has_pcsel = [] {
  if constexpr (requires { A::pcsel; }) {
    return A::pcsel;
  } else {
    return false;
  }
}();

template <typename A>
void preselected(unsigned ch) {
  if constexpr (has_pcsel<A>) {
    expect(mock::regs[addr<"pcsel", dep<A>>()] == 1U << ch);
  }
}

template <typename A>
void init_regs() {
  if constexpr (requires { A::tsen; }) { // v2
    expect(mock::regs[addr<"cfgr2", dep<A>>()] == A::ckmode and
           mock::regs[addr<"smpr", dep<A>>()] == 7U);
    expect((mock::regs[addr<"ccr", dep<A>>()] & (A::tsen | A::vrefen)) ==
           (A::tsen | A::vrefen));
    auto const reg = A::regulator ? A::advregen : 0U;
    auto const cr  = stores(addr<"cr">());
    expect(std::find(cr.begin(), cr.end(), reg | adcal) != cr.end());
    expect(cr.back() == (reg | aden));
  } else {
    expect(A::deep_power_down and A::ckmode == 3U);
    auto const cr = stores(addr<"cr">());
    expect(not cr.empty() and
           (cr.front() & deeppwd) == 0U); // out of deep power-down first
    expect((mock::regs[addr<"cr">()] & deeppwd) == 0U);
  }
  expect((mock::regs[addr<"isr">()] & adrdy) == 0U); // cleared after the enable
}
} // namespace

auto main() -> int {
  "init: regulator, calibration, enable"_test = [] {
    hardware();
    expect(adc::init().has_value());
    init_regs<adc>();
  };

  "convert: the channel selected, started, the code read"_test = [] {
    hardware();
    expect(adc::init().has_value());
    auto const c = adc::convert(5, 10 * ms);
    expect(c.has_value() and *c == 105U);
    if constexpr (v2) {
      expect(mock::regs[chselr_addr()] == 1U << 5);
      if constexpr (acknowledged<adc>) {
        expect((mock::regs[addr<"isr">()] & ccrdy) == 0U); // CCRDY cleared
      }
    }
    expect(adc::convert(9, 10 * ms).value() == 109U);
    preselected<adc>(9);
  };

  "resolution as the part has it"_test = [] {
    constexpr std::string_view line{erworks::stm32::config::mcu_line};
    expect(adc::bits == (line.starts_with("u5") ? 14U : 12U));
  };

  "no end of conversion: timeout"_test = [] {
    hardware();
    expect(adc::init().has_value());
    mock::on_store.erase(addr<"cr">());
    expect(adc::convert(1, 0 * ms).error() == hal::Error::timeout);
  };
}
