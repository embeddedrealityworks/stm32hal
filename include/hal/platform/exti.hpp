#pragma once

/// @file
/// An edge on one pin through its EXTI line (F1, F3, F4): a
/// hal::pin_interrupt, polled.
///
/// @code
/// constexpr hal::pin<mcu::gpioc, 13> button{};       // NUCLEO B1, low when pressed
/// using press = hal::pin_irq<button, hal::Edge::falling>;
/// button.input(hal::Pull::none);
/// press::enable();
/// if (press::wait(0 * ms)) { ... }                   // an edge since the last call
/// @endcode
///
/// The line's port comes from EXTICR (AFIO on F1, SYSCFG elsewhere:
/// mcu::exticr), so one pin per line number: PA13 and PC13 share line 13.
/// Add `exti` and `afio` (F1) or `syscfg` to `stm32_peripherals`.
///
/// shortcut: polled, the NVIC line left off; add the interrupt (a flow, an
/// async trigger) when a user needs a callback.
#include <hal/exti.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>
#include <type_traits>

namespace erworks::hal {

namespace detail {
  template <typename>
  struct pin_parts;
  template <auto Port, unsigned N>
  struct pin_parts<pin<Port, N>> {
    static constexpr unsigned port = std::string_view{decltype(Port)::name}[4] - 'a'; ///< "gpioc" -> 2.
    static constexpr unsigned n    = N;                             ///< The pin, 0 to 15.
  };

  /// EXTI register R, or R1 on parts with more than 32 lines (F3): those
  /// have IMR2 (F4's "pr1" is a field of PR, so that name can't tell).
  template <stdx::ct_string R>
  constexpr auto exti_reg = [] {
    if constexpr (has_reg<"exti", "imr2", mcu::exti>) {
      return R + stdx::ct_string{"1"};
    } else {
      return R;
    }
  }();
} // namespace detail

/// An edge on Pin (hal::pin_interrupt): enable(), disable(), wait(timeout).
/// @tparam Pin a hal::pin.
/// @tparam E rising, falling or both.
template <auto Pin, Edge E>
struct pin_irq {
  using parts = detail::pin_parts<std::remove_cv_t<decltype(Pin)>>; ///< Port and number.
  static constexpr std::uint32_t bit = 1U << parts::n;              ///< The line's bit.

  static_assert(detail::group<mcu::exti>, "hal: add exti to stm32_peripherals");
  static_assert(detail::group<mcu::exticr>,
                "hal: add afio (F1) or syscfg to stm32_peripherals (EXTICR)");

  /// The port select, the edges, a stale edge cleared, the line unmasked.
  static void enable() {
    enable_clock<mcu::exticr>();
    constexpr auto exticr = stdx::ct_string{"exticr"} + detail::num<parts::n / 4 + 1>;
    constexpr auto shift  = 4U * (parts::n % 4);
    detail::set_reg<"syscfg", exticr>(
      mcu::exticr, (detail::get_reg<"syscfg", exticr>(mcu::exticr) & ~(0xFU << shift)) |
                     parts::port << shift);
    update<detail::exti_reg<"rtsr">>(E != Edge::falling);
    update<detail::exti_reg<"ftsr">>(E != Edge::rising);
    detail::set_reg<"exti", detail::exti_reg<"pr">>(mcu::exti, bit);
    update<detail::exti_reg<"imr">>(true);
  }

  /// The line masked; edges no longer recorded.
  static void disable() { update<detail::exti_reg<"imr">>(false); }

  /// Until the next edge, or one since the last wait(); 0 ms only looks.
  /// @param timeout how long to wait.
  /// @return nothing, or Error::timeout.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((detail::get_reg<"exti", detail::exti_reg<"pr">>(mcu::exti) & bit) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"exti", detail::exti_reg<"pr">>(mcu::exti, bit); // write 1 to clear
    return {};
  }

private:
  template <stdx::ct_string R>
  static void update(bool on) {
    auto const v = detail::get_reg<"exti", R>(mcu::exti);
    detail::set_reg<"exti", R>(mcu::exti, on ? v | bit : v & ~bit);
  }
};

} // namespace erworks::hal
