// A pin interrupt on mock registers (every family): PC13's EXTICR nibble,
// the edge registers, the pending bit polled and cleared.
#include <hal/platform/exti.hpp>

#include <boost/ut.hpp>
#include <cib/cib.hpp>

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

// EXTICR in SYSCFG/AFIO, four bits a line, or in EXTI, a byte a line (C0, G0,
// U0).
constexpr bool     in_exti = hal::detail::exticr_in_exti;
constexpr unsigned width   = in_exti ? 8 : 4;

// EXTICR N (1-4); SBS on H7R/S numbers them 0-3.
template <unsigned N>
auto cr() -> std::uintptr_t {
  constexpr auto R = hal::detail::indexed<"exticr", N>;
  if constexpr (in_exti) {
    return hal::detail::reg_address<"exti", R>(mcu::exti);
  } else if constexpr (hal::detail::has_reg<"sbs", "exticr0", mcu::exticr>) {
    return hal::detail::reg_address<"sbs",
                                    hal::detail::indexed<"exticr", N - 1>>(
      mcu::exticr);
  } else {
    return hal::detail::reg_address<"syscfg", R>(mcu::exticr);
  }
}

// Where a falling edge is recorded: PR, or FPR1 where rising and falling are
// split.
template <auto Exti = mcu::exti>
auto falling_pending() -> std::uintptr_t {
  if constexpr (hal::detail::split_pending) {
    return hal::detail::reg_address<"exti", "fpr1">(Exti);
  } else {
    return exti<"pr">();
  }
}

// Write 1 to clear, for pending at the falling register; nothing rising.
template <auto Exti = mcu::exti>
void play(std::uint32_t &pending) {
  mock::on_store[falling_pending()] = [&pending](std::uint32_t &v) {
    v = pending &= ~v;
  };
  mock::on_load[falling_pending()] = [&pending](std::uint32_t &v) {
    v = pending;
  };
  if constexpr (hal::detail::split_pending) {
    mock::on_store[hal::detail::reg_address<"exti", "rpr1">(Exti)] =
      [](std::uint32_t &v) {
        v = 0;
      };
  }
}

using press = hal::pin_irq<button, hal::Edge::falling>;
static_assert(hal::pin_interrupt<press>);

int edges = 0;

struct app {
  constexpr static auto config =
    cib::config(cib::extend<hal::gpio_changed<press::pin_t>>([] {
      ++edges;
    }));
};

struct project {
  constexpr static auto config = cib::components<press, app>;
};

// The vector of line 13, by any of its names.
static_assert(press::number ==
              hal::irq_num_t{16U + hal::detail::exti_vector(13)->number});
} // namespace

auto main() -> int {

  "enable: port C on line 13, falling edge, unmasked"_test = [] {
    mock::reset();
    mock::regs[cr<4>()]        = 0xFFFFU; // other lines' selections stay
    mock::regs[exti<"rtsr">()] = 1U << 13U;
    press::enable();
    auto const mask = ((1U << width) - 1U)
                      << width; // line 13: the second field of EXTICR4
    expect(mock::regs[cr<4>()] == ((0xFFFFU & ~mask) | 2U << width));
    expect((mock::regs[exti<"rtsr">()] & (1U << 13U)) == 0U);
    expect((mock::regs[exti<"ftsr">()] & (1U << 13U)) != 0U);
    expect((mock::regs[exti<"imr">()] & (1U << 13U)) != 0U);
  };

  "both edges on line 2, port A"_test = [] {
    mock::reset();
    hal::pin_irq<other, hal::Edge::both>::enable();
    expect((mock::regs[cr<1>()] & (((1U << width) - 1U) << 2 * width)) == 0U);
    expect(mock::regs[exti<"rtsr">()] == 4U);
    expect(mock::regs[exti<"ftsr">()] == 4U);
  };

  "wait: nothing pending is a timeout; a pending edge is taken and cleared"_test =
    [] {
      mock::reset();
      std::uint32_t pending = 0;
      play(pending);
      press::enable();
      expect(not press::wait(0 * ms).has_value());
      pending                       = 1U << 13U;
      mock::regs[falling_pending()] = pending;
      expect(press::wait(0 * ms).has_value());
      // The clear is a write of the line's bit (write 1 to clear).
      bool cleared = false;
      for (auto const &e : mock::log) {
        cleared = cleared or (e.store and e.address == falling_pending());
      }
      expect(cleared and pending == 0U);
    };

  "as a component: an edge calls gpio_changed once"_test = [] {
    cib::nexus<project>{}.init();
    mock::reset();
    std::uint32_t pending =
      1U << 13U | 1U << 10U; // and another line of the vector
    play(pending);
    press::on_irq();
    press::on_irq();
    expect(edges == 1 and pending == 1U << 10U);
  };

  "disable masks the line"_test = [] {
    mock::reset();
    press::enable();
    press::disable();
    expect((mock::regs[exti<"imr">()] & (1U << 13U)) == 0U);
  };
}
