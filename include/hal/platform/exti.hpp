#pragma once

/// @defgroup exti EXTI
/// An edge on one pin through its EXTI line (every family; SYSTEM_CTRL on
/// WB0x/WL3x): a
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

#include <algorithm>
#include <cstdint>
#include <string_view>
#include <type_traits>

namespace erworks::hal {
/// @addtogroup exti
/// @{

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

namespace ip {
  /// @addtogroup exti
  /// @{

/// An edge on Pin through its EXTI line.
template <auto Pin, Edge E>
struct pin_irq_exti {
  using parts = detail::pin_parts<std::remove_cv_t<decltype(Pin)>>; ///< Port and number.
  static constexpr std::uint32_t bit = 1U << parts::n;              ///< The line's bit.

  static_assert(detail::group<mcu::exti>, "hal: add exti to stm32_peripherals");
  static_assert(detail::exticr_in_exti or detail::group<mcu::exticr>,
                "hal: add afio (F1), sbs (H7R/S) or syscfg to stm32_peripherals (EXTICR)");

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
      // H7R/S: SBS numbers them EXTICR0-3.
      constexpr bool sbs   = detail::has_reg<"sbs", "exticr0", mcu::exticr>;
      constexpr auto p     = [] {
        if constexpr (sbs) { return stdx::ct_string{"sbs"}; } else { return stdx::ct_string{"syscfg"}; }
      }();
      constexpr auto r = [&] {
        if constexpr (sbs) { return stdx::ct_string{"exticr"} + detail::num<parts::n / 4>; } else { return exticr; }
      }();
      constexpr auto shift = 4U * (parts::n % 4);
      detail::set_reg<p, r>(mcu::exticr,
                            (detail::get_reg<p, r>(mcu::exticr) & ~(0xFU << shift)) | parts::port << shift);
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

/// An edge on Pin through SYSTEM_CTRL's IO registers (WB0x, WL3x: no EXTI):
/// one bit per pin, PA at bit n, PB at 16 + n; IO_DTR edge (0) or level,
/// IO_IBER both edges, IO_IEVR rising (1) or falling, IO_IER enable,
/// IO_ISCR pending (write 1 to clear).
template <auto Pin, Edge E>
struct pin_irq_io {
  using parts = detail::pin_parts<std::remove_cv_t<decltype(Pin)>>;
  static_assert(parts::port <= 1, "hal: pin interrupts on PA and PB only");
  static constexpr std::uint32_t bit = 1U << (16 * parts::port + parts::n);
  static_assert(detail::group<mcu::system_ctrl>, "hal: add system_ctrl to stm32_peripherals");

  static void enable() {
    if constexpr (detail::has_enable<mcu::system_ctrl>) {
      enable_clock<mcu::system_ctrl>();
    }
    update<"io_dtr">(false);
    update<"io_iber">(E == Edge::both);
    update<"io_ievr">(E == Edge::rising);
    clear();
    update<"io_ier">(true);
  }

  static void disable() { update<"io_ier">(false); }

  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((detail::get_reg<"system_ctrl", "io_iscr">(mcu::system_ctrl) & bit) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    clear();
    return {};
  }

private:
  static void clear() { detail::set_reg<"system_ctrl", "io_iscr">(mcu::system_ctrl, bit); }
  template <stdx::ct_string R>
  static void update(bool on) {
    auto const v = detail::get_reg<"system_ctrl", R>(mcu::system_ctrl);
    detail::set_reg<"system_ctrl", R>(mcu::system_ctrl, on ? v | bit : v & ~bit);
  }
};
  /// @}
} // namespace ip

namespace detail {
  /// The part has an EXTI (all but WB0x and WL3x).
  inline constexpr bool has_exti = [] {
    std::string_view n = mcu::config::names;
    for (std::size_t i = 0; i < n.size();) {
      auto const j = std::min(n.find(',', i), n.size());
      if (n.substr(i, j - i) == "exti") {
        return true;
      }
      i = j + 1;
    }
    return false;
  }();
} // namespace detail

/// An edge on Pin (hal::pin_interrupt): enable(), disable(), wait(timeout);
/// ip::pin_irq_exti, or ip::pin_irq_io on WB0x/WL3x.
/// @tparam Pin a hal::pin.
/// @tparam E rising, falling or both.
template <auto Pin, Edge E>
struct pin_irq : std::conditional_t<detail::has_exti, ip::pin_irq_exti<Pin, E>, ip::pin_irq_io<Pin, E>> {};

/// @}
} // namespace erworks::hal
