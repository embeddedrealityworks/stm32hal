#pragma once

/// @file
/// The cib component part of a driver with one interrupt of its own.
#include <hal/platform/interrupt.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <cstddef>

namespace erworks::hal::detail {

/// The ISR step, out of the class: instantiated once the driver is complete.
template <typename T>
void on_irq_of() {
  T::on_irq();
}

/// Base of a driver that has no interrupt.
struct no_irq {};

/// Base of driver T on instance G: `irq` for hal::interrupts, and the `config`
/// that calls T::on_irq() from it.
template <typename T, auto G>
struct with_irq {
  static constexpr auto name = decltype(G)::name; ///< "sdio".

  /// Unlogged: a named flow logs start, steps and end on every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.
  /// The instance's interrupt.
  using irq = interrupt::irq<name,
                             device_irq<name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;
  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      on_irq_of<T>();
    });
  /// The flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));
};

} // namespace erworks::hal::detail
