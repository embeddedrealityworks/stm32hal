// The supply voltage detector on mock registers: its level, PVDO, and EXTI
// line 16. The bits are ST's headers'.
#include <hal/platform/power.hpp>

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
using pvd = hal::pvd<mcu::pwr, {.level = 5}>;
static_assert(hal::supply_monitor<pvd>);

struct bits {
  std::uint32_t on;      ///< PVDE and level 5.
  std::uint32_t on_mask; ///< PVDE and the whole level.
  std::uint32_t low;     ///< PVDO.
};

constexpr bits expected = [] -> bits {
#if defined(HOST_FAMILY_G0)
  return {1U | 5U << 1U | 5U << 4U, 0x7FU, 1U << 11U};
#elif defined(HOST_FAMILY_G4) || defined(HOST_FAMILY_L4) ||                    \
  defined(HOST_FAMILY_L5)
  return {1U | 5U << 1U, 0xFU, 1U << 11U};
#elif defined(HOST_FAMILY_H5)
  return {1U | 5U << 1U, 0xFU, 1U << 22U};
#elif defined(HOST_FAMILY_H7)
  return {1U << 4U | 5U << 5U, 0xF0U, 1U << 4U};
#else
  return {1U << 4U | 5U << 5U, 0xF0U, 1U << 2U};
#endif
}();

constexpr std::uint32_t line = 1U << 16U;

template <stdx::ct_string P, stdx::ct_string R, typename G>
auto reg(G g) -> std::uint32_t & {
  return mock::regs[d::reg_address<P, R>(g)];
}

constexpr auto pending = [] {
  if constexpr (d::split_pending) {
    return stdx::ct_string{"rpr1"};
  } else {
    return d::exti_reg<"pr">;
  }
}();
} // namespace

auto main() -> int {
  "enable: the level, on, the rising edge of line 16"_test = [] {
    mock::reset();
    reg<"pwr", pvd::cr>(mcu::pwr) = expected.on_mask | 1U << 8U; // level 7, DBP
    pvd::enable();
    expect((reg<"pwr", pvd::cr>(mcu::pwr) & expected.on_mask) == expected.on);
    if constexpr (d::has_field<"pwr", pvd::cr, "dbp", mcu::pwr>) {
      expect((reg<"pwr", pvd::cr>(mcu::pwr) & 1U << 8U) != 0U);
    }
    expect(reg<"exti", d::exti_reg<"rtsr">>(mcu::exti) == line);
    expect(reg<"exti", d::exti_reg<"imr">>(mcu::exti) == line);
  };

  "low, take, wait, disable"_test = [] {
    mock::reset();
    expect(not pvd::low());
    reg<"pwr", pvd::sr>(mcu::pwr) = expected.low;
    expect(pvd::low());
    mock::on_store[d::reg_address<"exti", pending>(mcu::exti)] =
      [](std::uint32_t &v) {
        v = 0; // write 1 to clear
      };
    expect(pvd::wait(0 * ms).error() == hal::Error::timeout);
    reg<"exti", pending>(mcu::exti) = line;
    expect(pvd::wait(0 * ms).has_value());
    expect(not pvd::take());
    pvd::enable();
    pvd::disable();
    expect((reg<"exti", d::exti_reg<"imr">>(mcu::exti) & line) == 0U);
    expect((reg<"pwr", pvd::cr>(mcu::pwr) & expected.on) !=
           expected.on); // PVDE off
  };

  "its vector"_test = [] {
#if defined(HOST_FAMILY_H7)
    expect(pvd::number == hal::irq_num_t{17U} or
           pvd::number == hal::irq_num_t{16U}); // H7R/S
#else
    expect(pvd::number == hal::irq_num_t{17U}); // IRQ 1
#endif
  };
}
