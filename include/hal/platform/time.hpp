#pragma once

/// @defgroup time Time
/// stm32 implementation of <hal/time.hpp>: SysTick at 1 kHz from HCLK.
/// A cib component, listed next to hal::system with its IRQ:
/// @code
/// cib::components<hal::system, hal::clock,
///                 hal::interrupts<hal::clock::irq, hal::clock::timer_irq>,
///                 app>
/// @endcode
/// tick_flow runs every millisecond; components may extend it.
///
/// Including this makes async's timers (`hal::delay`, `hal::timeout_after`,
/// `hal::poll_until`) run on this clock. SysTick only counts; what waits for a
/// timer continues in PendSV, the lowest priority, so that the clock and the
/// other interrupts go on meanwhile.
#include <hal/platform/interrupt.hpp>
#include <hal/platform/system.hpp>
#include <hal/time.hpp>

#include <stm32/clock.hpp>
#include <stm32/common/atomic.hpp> // conc's and atomic's policies, for the timers
#include <stm32/common/bittypes.hpp>
#include <stm32/mcu.hpp>

#include <async/schedulers/timer_manager.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <groov/groov.hpp>

#include <cstddef>
#include <cstdint>

namespace erworks::hal {
/// @addtogroup time
/// @{
namespace detail {
  extern std::uint32_t volatile ms_ticks; ///< src/time.cpp

  inline void pend_timers() {
    *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED04U) =
      1U << 28U; // ICSR.PENDSVSET
  }
} // namespace detail

/// The platform clock: SysTick at 1 kHz from HCLK, counted in ms_ticks.
/// A cib component; hal::monotonic_clock with delay() and deadline() from
/// hal::clock_base.
struct clock : clock_base {
  /// The priority of PendSV: below every other interrupt.
  static constexpr std::size_t lowest_priority = (1U << nvic::prio_bits) - 1;

  /// Milliseconds since SysTick started (wraps after about 49 days).
  /// @return the tick count.
  [[nodiscard]] static auto now() -> milliseconds {
    return detail::ms_ticks * mp_units::si::milli<mp_units::si::second>;
  }

  /// SysTick reload for 1 ms at HCLK.
  constexpr static std::uint32_t reload =
    (mcu::config::clocks::hclk_hz / 1000) - 1;
  static_assert(reload < (1U << 24U), "hal: HCLK too fast for a 1 ms SysTick");

  /// Unlogged: a named flow logs start, steps and end on every run.
  struct tick_flow : flow::service<"hal_tick", flow::log_policies::none> {};

  /// The SysTick interrupt: list it in hal::interrupts<>.
  using irq = interrupt::irq<"systick",
                             systick_irq,
                             0,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             tick_flow>;

  /// async's timers on this clock.
  using timer = tick_timer<clock>;

  /// Unlogged, as tick_flow.
  struct timer_flow : flow::service<"hal_timers", flow::log_policies::none> {};

  /// Runs what waited for a timer: list it in hal::interrupts<> too.
  using timer_irq = interrupt::irq<"pendsv",
                                   pendsv_irq,
                                   lowest_priority,
                                   interrupt::no_field_t,
                                   interrupt::policies<>,
                                   timer_flow>;

  /// tick_flow's step: counts the millisecond, and raises PendSV when a timer
  /// is due.
  constexpr static auto count = flow::action<"hal_count_ms">([] {
    detail::ms_ticks = detail::ms_ticks + 1;
    if (timer::due()) {
      detail::pend_timers();
    }
  });

  /// timer_flow's step.
  static void           run_timers();
  constexpr static auto timers = flow::action<"hal_run_timers">([] {
    run_timers();
  });

  /// Programs and starts SysTick (after the clock tree).
  constexpr static auto start = flow::action<"hal_systick">([] {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    groov::sync_write(mcu::systick("load.reload"_f = reload));
    groov::sync_write(mcu::systick("val.current"_f = 0U));
    groov::sync_write(
      mcu::systick("ctrl.clksource"_f = stm32::common::bit_value::one, // HCLK
                   "ctrl.tickint"_f   = bit_enable::ENABLE,
                   "ctrl.enable"_f    = bit_enable::ENABLE));
  });

  /// After the clock tree: the reload is for its HCLK. Naming system's step
  /// without * also makes hal::system a requirement.
  constexpr static auto config = cib::config(
    cib::exports<tick_flow, timer_flow>,
    cib::extend<tick_flow>(*count),
    cib::extend<timer_flow>(*timers),
    cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *start));
};

/// @}
} // namespace erworks::hal

/// @cond INTERNAL
template <>
inline auto async::injected_timer_manager<> =
  async::generic_timer_manager<erworks::hal::clock::timer>{};
/// @endcond

inline void erworks::hal::clock::run_timers() {
  timer::tick(async::injected_timer_manager<>);
}
