#pragma once

/// @file
/// An edge on one pin through its EXTI line (every family): a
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
/// mcu::exticr; inside EXTI on C0, G0, U0, L5, U5), so one pin per line
/// number: PA13 and PC13 share line 13. Add `exti` and `afio` (F1) or
/// `syscfg` to `stm32_peripherals`.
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

  /// EXTI register R, or R1 where the part numbers them (F3, G0, G4, L4...;
  /// has_reg sees registers only, so F4's PR.PR1 field doesn't count).
  /// Dual-core parts give each core its own masks: C1IMR1 (WB, WL), CPUIMR1
  /// (H7); this core is CPU1.
  template <stdx::ct_string R>
  constexpr auto exti_reg = [] {
    constexpr auto one = R + stdx::ct_string{"1"};
    if constexpr (has_reg<"exti", one, mcu::exti>) {
      return one;
    } else if constexpr (has_reg<"exti", stdx::ct_string{"c1"} + one, mcu::exti>) {
      return stdx::ct_string{"c1"} + one;
    } else if constexpr (has_reg<"exti", stdx::ct_string{"cpu"} + one, mcu::exti>) {
      return stdx::ct_string{"cpu"} + one;
    } else {
      return R;
    }
  }();
  /// EXTICR1-4 inside EXTI, a byte per line (C0, G0, U0, L5, U5...),
  /// rather than in AFIO/SYSCFG with four bits per line.
  constexpr bool exticr_in_exti = has_reg<"exti", "exticr1", mcu::exti>;
  /// Pending edges split into rising and falling registers (the same parts).
  constexpr bool split_pending = has_reg<"exti", "rpr1", mcu::exti>;
} // namespace detail

/// An edge on Pin (hal::pin_interrupt): enable(), disable(), wait(timeout).
/// @tparam Pin a hal::pin.
/// @tparam E rising, falling or both.
template <auto Pin, Edge E>
struct pin_irq {
  using parts = detail::pin_parts<std::remove_cv_t<decltype(Pin)>>; ///< Port and number.
  static constexpr std::uint32_t bit = 1U << parts::n;              ///< The line's bit.

  static_assert(detail::group<mcu::exti>, "hal: add exti to stm32_peripherals");
  static_assert(detail::exticr_in_exti or detail::group<mcu::exticr>,
                "hal: add afio (F1) or syscfg to stm32_peripherals (EXTICR)");

  /// The port select, the edges, a stale edge cleared, the line unmasked.
  static void enable() {
    constexpr auto exticr = stdx::ct_string{"exticr"} + detail::num<parts::n / 4 + 1>;
    if constexpr (detail::exticr_in_exti) {
      constexpr auto shift = 8U * (parts::n % 4);
      detail::set_reg<"exti", exticr>(
        mcu::exti, (detail::get_reg<"exti", exticr>(mcu::exti) & ~(0xFFU << shift)) | parts::port << shift);
    } else {
      if constexpr (detail::has_enable<mcu::exticr>) { // always clocked on WB
        enable_clock<mcu::exticr>();
      }
      constexpr auto shift = 4U * (parts::n % 4);
      detail::set_reg<"syscfg", exticr>(
        mcu::exticr, (detail::get_reg<"syscfg", exticr>(mcu::exticr) & ~(0xFU << shift)) |
                       parts::port << shift);
    }
    update<detail::exti_reg<"rtsr">>(E != Edge::falling);
    update<detail::exti_reg<"ftsr">>(E != Edge::rising);
    clear();
    update<detail::exti_reg<"imr">>(true);
  }

  /// The line masked; edges no longer recorded.
  static void disable() { update<detail::exti_reg<"imr">>(false); }

  /// Until the next edge, or one since the last wait(); 0 ms only looks.
  /// @param timeout how long to wait.
  /// @return nothing, or Error::timeout.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((pending() & bit) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    clear();
    return {};
  }

private:
  static auto pending() -> std::uint32_t {
    if constexpr (detail::split_pending) {
      return detail::get_reg<"exti", "rpr1">(mcu::exti) | detail::get_reg<"exti", "fpr1">(mcu::exti);
    } else {
      return detail::get_reg<"exti", detail::exti_reg<"pr">>(mcu::exti);
    }
  }
  static void clear() { // write 1 to clear
    if constexpr (detail::split_pending) {
      detail::set_reg<"exti", "rpr1">(mcu::exti, bit);
      detail::set_reg<"exti", "fpr1">(mcu::exti, bit);
    } else {
      detail::set_reg<"exti", detail::exti_reg<"pr">>(mcu::exti, bit);
    }
  }

  template <stdx::ct_string R>
  static void update(bool on) {
    auto const v = detail::get_reg<"exti", R>(mcu::exti);
    detail::set_reg<"exti", R>(mcu::exti, on ? v | bit : v & ~bit);
  }
};

} // namespace erworks::hal
