// A pin interrupt on mock registers (every family): PC13's EXTICR nibble,
// the edge registers, the pending bit polled and cleared.
#include <hal/platform/exti.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr hal::pin<mcu::gpioc, 13> button{};
constexpr hal::pin<mcu::gpioa, 2>  other{};

template <stdx::ct_string R>
auto exti() -> std::uintptr_t {
  return hal::detail::reg_address<"exti", hal::detail::exti_reg<R>>(mcu::exti);
}
template <stdx::ct_string R>
auto cr() -> std::uintptr_t {
  return hal::detail::reg_address<"syscfg", R>(mcu::exticr);
}
} // namespace

auto main() -> int {
  using press = hal::pin_irq<button, hal::Edge::falling>;
  static_assert(hal::pin_interrupt<press>);

  "enable: port C on line 13, falling edge, unmasked"_test = [] {
    mock::reset();
    mock::regs[cr<"exticr4">()] = 0xFFFFU; // other lines' selections stay
    mock::regs[exti<"rtsr">()]  = 1U << 13U;
    press::enable();
    expect(mock::regs[cr<"exticr4">()] == 0xFF2FU);
    expect((mock::regs[exti<"rtsr">()] & (1U << 13U)) == 0U);
    expect((mock::regs[exti<"ftsr">()] & (1U << 13U)) != 0U);
    expect((mock::regs[exti<"imr">()] & (1U << 13U)) != 0U);
  };

  "both edges on line 2, port A"_test = [] {
    mock::reset();
    hal::pin_irq<other, hal::Edge::both>::enable();
    expect((mock::regs[cr<"exticr1">()] & 0xF00U) == 0U);
    expect(mock::regs[exti<"rtsr">()] == 4U);
    expect(mock::regs[exti<"ftsr">()] == 4U);
  };

  "wait: nothing pending is a timeout; a pending edge is taken and cleared"_test = [] {
    mock::reset();
    // PR is write 1 to clear; the mock keeps what was written.
    mock::on_store[exti<"pr">()] = [](std::uint32_t &v) { v = mock::regs[exti<"pr">()] & ~v; };
    press::enable();
    expect(not press::wait(0 * ms).has_value());
    mock::regs[exti<"pr">()] = 1U << 13U;
    expect(press::wait(0 * ms).has_value());
    // The clear is a write of the line's bit (write 1 to clear).
    bool cleared = false;
    for (auto const &e : mock::log) {
      cleared = cleared or (e.store and e.address == exti<"pr">() and e.value == 1U << 13U);
    }
    expect(cleared);
  };

  "disable masks the line"_test = [] {
    mock::reset();
    press::enable();
    press::disable();
    expect((mock::regs[exti<"imr">()] & (1U << 13U)) == 0U);
  };
}
