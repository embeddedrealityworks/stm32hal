#pragma once

/// @defgroup exti EXTI
/// Edges on one pin through its EXTI line (every family; SYSTEM_CTRL on
/// WB0x/WL3x): polled (a hal::pin_interrupt), or as a cib component that calls
/// hal::gpio_changed on each edge.
///
/// @code
/// // NUCLEO B1, low when pressed
/// constexpr hal::pin<mcu::gpioc, 13> button{};
/// using press = hal::pin_irq<button, hal::Edge::falling>;
/// button.input();
/// press::enable();
/// // polled: an edge since the last call
/// if (press::wait(0 * ms)) {
///   ...
/// }
///
/// // or: list press as a component, press::irq in hal::interrupts, and extend
/// cib::extend<hal::gpio_changed<press::pin_t>>([] {
///   ...
/// })
/// @endcode
///
/// The line's port comes from EXTICR (AFIO on F1, SYSCFG elsewhere:
/// mcu::exticr; inside EXTI on C0, G0, U0, L5, U5), so one pin per line
/// number: PA13 and PC13 share line 13.
///
/// Lines that share a vector (F4's 10 to 15) may all be listed.
#include <hal/exti.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <cstddef>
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
    static constexpr auto     instance = Port;
    static constexpr unsigned port =
      std::string_view{decltype(Port)::name}[4] - 'a'; ///< "gpioc" -> 2.
    static constexpr unsigned n = N;                   ///< The pin, 0 to 15.
  };

  /// The vector of EXTI line n: "exti3", "exti9_5", "exti4_15", "exti2_tsc"...
  constexpr auto exti_vector(unsigned n) -> irq_entry const * {
    for (auto const &e : device_irqs) {
      auto s = e.name;
      if (not s.starts_with("exti")) {
        continue;
      }
      s.remove_prefix(4);
      auto const number = [&s] {
        unsigned v = 0;
        while (not s.empty() and s.front() >= '0' and s.front() <= '9') {
          v = v * 10 + static_cast<unsigned>(s.front() - '0');
          s.remove_prefix(1);
        }
        return v;
      };
      auto const a = number();
      auto       b = a;
      if (s.size() > 1 and s[0] == '_' and s[1] >= '0' and s[1] <= '9') {
        s.remove_prefix(1);
        b = number();
      }
      if (n >= std::min(a, b) and n <= std::max(a, b)) {
        return &e;
      }
    }
    return nullptr;
  }

  /// EXTI register R, or R1 where the part numbers them (F3, G0, G4, L4...;
  /// has_reg sees registers only, so F4's PR.PR1 field doesn't count).
  /// Dual-core parts give each core its own masks: C1IMR1 (WB, WL), CPUIMR1
  /// (H7); this core is CPU1.
  template <stdx::ct_string R>
  constexpr auto exti_reg = [] {
    constexpr auto one = R + stdx::ct_string{"1"};
    if constexpr (has_reg<"exti", one, mcu::exti>) {
      return one;
    } else if constexpr (has_reg<"exti", stdx::ct_string{"c1"} + one,
                                 mcu::exti>) {
      return stdx::ct_string{"c1"} + one;
    } else if constexpr (has_reg<"exti", stdx::ct_string{"cpu"} + one,
                                 mcu::exti>) {
      return stdx::ct_string{"cpu"} + one;
    } else {
      return R;
    }
  }();
  /// EXTICR1-4 inside EXTI, a byte per line (C0, G0, U0, L5, U5...),
  /// rather than in AFIO/SYSCFG with four bits per line.
  constexpr bool exticr_in_exti = has_reg<"exti", "exticr1", mcu::exti>;
  /// Pending edges split into rising and falling registers (the same parts).
  constexpr bool split_pending  = has_reg<"exti", "rpr1", mcu::exti>;

  /// The RTC's EXTI lines (ST's RTC_EXTI_LINE_ALARM_EVENT and
  /// RTC_EXTI_LINE_WAKEUPTIMER_EVENT).
  struct rtc_line_numbers {
    unsigned alarm;
    unsigned wakeup;
    unsigned tamper; // RTC_EXTI_LINE_TAMPER_TIMESTAMP_EVENT; 0: not known
  };

  constexpr rtc_line_numbers rtc_line_of = [] -> rtc_line_numbers {
    constexpr std::string_view f = mcu::config::mcu_family;
    constexpr std::string_view l = mcu::config::mcu_line;
    if (f == "l4") {
      return {18, 20, 19};
    }
    if (f == "g0" or f == "c0" or f == "u0") {
      return {19, 19, 21};
    }
    // H7R/S, U3, N6: not in ST's HAL, so unchecked.
    if (l.starts_with("h7r") or l.starts_with("h7s") or f == "h5" or
        f == "l5" or f == "u5" or f == "u3" or f == "wba" or f == "n6") {
      return {17, 17, f == "h7" ? 0U : 19U}; // H7R/S: tamper's not known
    }
    if (f == "h7" or f == "wb") {
      return {17, 19, 18};
    }
    if (f == "f2" or f == "f4" or f == "f7") {
      return {17, 22, 21};
    }
    return {17, 20, 19};
  }();
  constexpr std::uint32_t rtc_alarm_line  = 1U << rtc_line_of.alarm,
                          rtc_wakeup_line = 1U << rtc_line_of.wakeup;

  /// EXTI pending bits, write 1 to clear.
  inline void exti_clear(std::uint32_t lines) {
    if constexpr (split_pending) {
      set_reg<"exti", "rpr1">(mcu::exti, lines);
    } else {
      set_reg<"exti", exti_reg<"pr">>(mcu::exti, lines);
    }
  }

  /// Lines from inside the chip, unmasked on their rising edge.
  inline void exti_rising(std::uint32_t lines) {
    set_reg<"exti", exti_reg<"rtsr">>(
      mcu::exti, get_reg<"exti", exti_reg<"rtsr">>(mcu::exti) | lines);
    exti_clear(lines); // a stale edge
    set_reg<"exti", exti_reg<"imr">>(
      mcu::exti, get_reg<"exti", exti_reg<"imr">>(mcu::exti) | lines);
  }
} // namespace detail

namespace ip {
  /// @addtogroup exti
  /// @{

  /// @cond INTERNAL
  // The ISR step, out of the class: instantiated once the type is complete.
  template <typename Irq>
  void on_event_irq_of() {
    Irq::on_irq();
  }

  /// @endcond

  /// An edge on Pin through its EXTI line.
  template <auto Pin, Edge E>
  struct pin_irq_exti {
    using parts =
      detail::pin_parts<std::remove_cv_t<decltype(Pin)>>; ///< Port and number.
    static constexpr std::uint32_t bit = 1U << parts::n;  ///< The line's bit.

    static_assert(detail::group<mcu::exti>, "hal: no EXTI on this part");
    static_assert(detail::exticr_in_exti or detail::group<mcu::exticr>,
                  "hal: no EXTICR block (AFIO, SBS or SYSCFG) on this part");

    /// The port select, the edges, a stale edge cleared, the line unmasked.
    static void enable() {
      constexpr auto exticr =
        stdx::ct_string{"exticr"} + detail::num<parts::n / 4 + 1>;
      if constexpr (detail::exticr_in_exti) {
        constexpr auto shift = 8U * (parts::n % 4);
        detail::set_reg<"exti", exticr>(
          mcu::exti,
          (detail::get_reg<"exti", exticr>(mcu::exti) & ~(0xFFU << shift)) |
            parts::port << shift);
      } else {
        if constexpr (detail::has_enable<mcu::exticr>) { // always clocked on WB
          enable_clock<mcu::exticr>();
        }
        // H7R/S: SBS numbers them EXTICR0-3.
        constexpr bool sbs = detail::has_reg<"sbs", "exticr0", mcu::exticr>;
        constexpr auto p   = [] {
          if constexpr (sbs) {
            return stdx::ct_string{"sbs"};
          } else {
            return stdx::ct_string{"syscfg"};
          }
        }();
        constexpr auto r = [&] {
          if constexpr (sbs) {
            return stdx::ct_string{"exticr"} + detail::num<parts::n / 4>;
          } else {
            return exticr;
          }
        }();
        constexpr auto shift = 4U * (parts::n % 4);
        detail::set_reg<p, r>(
          mcu::exticr, (detail::get_reg<p, r>(mcu::exticr) & ~(0xFU << shift)) |
                         parts::port << shift);
      }
      update<detail::exti_reg<"rtsr">>(E != Edge::falling);
      update<detail::exti_reg<"ftsr">>(E != Edge::rising);
      clear();
      update<detail::exti_reg<"imr">>(true);
    }

    /// The line masked; edges no longer recorded.
    static void disable() {
      update<detail::exti_reg<"imr">>(false);
    }

    /// Whether an edge came since the last call.
    static auto take() -> bool {
      if ((pending() & bit) == 0) {
        return false;
      }
      clear();
      return true;
    }

    /// The line's exception number.
    static constexpr irq_num_t number = [] {
      constexpr auto const *e = detail::exti_vector(parts::n);
      static_assert(e != nullptr,
                    "hal: no EXTI vector for this line on the part");
      return irq_num_t{16U + e->number};
    }();

  private:
    static auto pending() -> std::uint32_t {
      if constexpr (detail::split_pending) {
        return detail::get_reg<"exti", "rpr1">(mcu::exti) |
               detail::get_reg<"exti", "fpr1">(mcu::exti);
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
    static_assert(detail::group<mcu::system_ctrl>,
                  "hal: no system_ctrl on this part");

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

    static void disable() {
      update<"io_ier">(false);
    }

    static auto take() -> bool {
      if ((detail::get_reg<"system_ctrl", "io_iscr">(mcu::system_ctrl) & bit) ==
          0) {
        return false;
      }
      clear();
      return true;
    }

    static constexpr irq_num_t number =
      device_irq<stdx::ct_string{decltype(parts::instance)::name}>;

  private:
    static void clear() {
      detail::set_reg<"system_ctrl", "io_iscr">(mcu::system_ctrl, bit);
    }

    template <stdx::ct_string R>
    static void update(bool on) {
      auto const v = detail::get_reg<"system_ctrl", R>(mcu::system_ctrl);
      detail::set_reg<"system_ctrl", R>(mcu::system_ctrl,
                                        on ? v | bit : v & ~bit);
    }
  };

  /// @}
} // namespace ip

namespace detail {
  /// The part has an EXTI (all but WB0x and WL3x).
  inline constexpr bool has_exti =
    mcu::has(mcu::family::members, mcu::family::line, "exti");
} // namespace detail

namespace ip {
  /// An event polled with wait(), or, as a cib component with its irq in
  /// hal::interrupts, calling Service.
  /// @tparam Src the event: `take()`, `number`.
  /// @tparam Name names the interrupt and its flow.
  /// @tparam Service the cib service.
  template <typename Src, stdx::ct_string Name, typename Service>
  struct event_irq : Src {
    /// Until the next event, or one since the last wait(); 0 ms only looks.
    /// @param timeout how long to wait.
    /// @return nothing, or Error::timeout.
    static auto wait(milliseconds timeout) -> result<> {
      auto const expired = clock{}.deadline(timeout);
      while (not Src::take()) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return {};
    }

    /// The interrupt: takes the event and calls the service.
    static void on_irq() {
      if (Src::take()) {
        cib::service<Service>();
      }
    }

    static constexpr auto name = Name; ///< "exti13".

    /// The interrupt's flow. Unlogged: a named flow logs start, steps and end
    /// on every run.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {
    };

    static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

    /// The interrupt, for hal::interrupts.
    using irq = interrupt::irq<name,
                               event_irq::number,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;

    /// irq_flow's step.
    static constexpr auto irq_step =
      flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>(
        [] {
          on_event_irq_of<event_irq>();
        });

    /// Its cib configuration: the flow, its step, and the service it calls.
    constexpr static auto config = cib::config(
      cib::exports<irq_flow, Service>, cib::extend<irq_flow>(*irq_step));
  };
} // namespace ip

/// Edges on Pin: polled with wait() (a hal::pin_interrupt), or, as a cib
/// component with its irq in hal::interrupts, calling hal::gpio_changed<pin_t>.
/// ip::pin_irq_exti, or ip::pin_irq_io on WB0x/WL3x.
/// @tparam Pin a hal::pin.
/// @tparam E rising, falling or both.
template <auto Pin, Edge E>
struct pin_irq :
  ip::event_irq<
    std::conditional_t<detail::has_exti,
                       ip::pin_irq_exti<Pin, E>,
                       ip::pin_irq_io<Pin, E>>,
    stdx::ct_string{"exti"} +
      detail::num<detail::pin_parts<std::remove_cv_t<decltype(Pin)>>::n>,
    gpio_changed<std::remove_cv_t<decltype(Pin)>>> {
  static_assert(E != Edge::none, "hal: a pin interrupt needs an edge");

  using pin_t =
    std::remove_cv_t<decltype(Pin)>; ///< The pin's type, for hal::gpio_changed.
};

/// @}
} // namespace erworks::hal
