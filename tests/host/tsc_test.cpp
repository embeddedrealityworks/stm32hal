// TSC on mock registers: a hook plays the acquisition (START -> EOAF and a
// count in the group's counter).
#include <hal/platform/touch.hpp>

#include <boost/ut.hpp>

#include <cstdint>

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
using G          = decltype(g);
using key        = hal::touch_key<g, 6, 1, 2>;

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<G, "tsc", R>];
}

void hardware(std::uint32_t isr, std::uint32_t count) {
  mock::reset();
  mock::on_store[d::clk::reg_address<G, "tsc", "cr">] = [=](std::uint32_t &cr) {
    if ((cr & 2U) != 0) {
      cr              &= ~2U;
      reg<"isr">()     = isr;
      reg<"iog6cr">()  = count;
    }
  };
}
} // namespace

static_assert(hal::touch_sensor<key>);

auto main() -> int {
  "init: group 6, IO1 samples, IO2 is the key"_test = [] {
    hardware(1, 0);
    key::init();
#if defined(HOST_FAMILY_L0) // RCC_AHBENR.TSCEN, which the SVD calls TOUCHEN
    expect((mock::regs[0x4002'1030U] & 1U << 16U) != 0U);
#endif
    expect(reg<"ioscr">() == 1U << 20U);
    expect(reg<"ioccr">() == 1U << 21U);
    expect(reg<"iogcsr">() == 1U << 5U);
    expect((reg<"iohcr">() & (3U << 20U)) == 0U);
    expect((reg<"cr">() & 1U) == 1U and ((reg<"cr">() >> 5U) & 7U) == 6U);
  };

  "acquire returns the group's count"_test = [] {
    hardware(1, 1234);
    auto const c = key::acquire(0 * ms);
    expect(c.has_value() and *c == 1234U);
    expect(reg<"icr">() == 3U);
  };

  "max count reached is an error, no end a timeout"_test = [] {
    hardware(3, 16383);
    expect(key::acquire(0 * ms).error() == hal::Error::bus);
    hardware(0, 0);
    expect(key::acquire(0 * ms).error() == hal::Error::timeout);
  };
}
