#pragma once

/// @file
/// Interrupts through cib's interrupt::manager on the NVIC, and the vector
/// table generated from it. hal::interrupts<Irqs...> is a cib component; the
/// components that use an interrupt export its flow and give its config:
///
/// @code
/// cib::components<hal::system, hal::clock, vcp_t,
///                 hal::interrupts<hal::clock::irq, vcp_t::irq>, app>
/// @endcode
///
/// Every image lists hal::interrupts (with no irqs if it uses none): it holds
/// the only vector table, initial stack pointer and reset vector included.
/// IRQ numbers are exception numbers: SysTick is 15, device IRQ n is 16 + n.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/system.hpp>

#include <irq_numbers.hpp> // generated from the part's irq_vector.cpp

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <interrupt/config.hpp>
#include <interrupt/manager.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <string_view>
#include <utility>

// startup.cpp; the fault and core handlers are weak, an image may define them.
/// @cond INTERNAL
// NOLINTBEGIN(*-identifier-naming)
extern "C" {
extern std::uint32_t _estack;
void                 _reset();
void                 _default();
void                 _nmi();
void                 _hardfault();
void                 _memmanage();
void                 _busfault();
void                 _usagefault();
void                 _svcall();
void                 _debugmon();
void                 _pendsv();
void                 _systick();
}
// NOLINTEND(*-identifier-naming)
/// @endcond

namespace erworks::hal {

using interrupt::irq_num_t;

/// SysTick's exception number.
inline constexpr irq_num_t systick_irq{15};

/// The exception number of the part's device IRQ called Name ("usart2"), or
/// else the one Name shares with others ("usart1" -> F3 "usart1_exti25").
template <stdx::ct_string Name>
constexpr irq_num_t device_irq = [] {
  constexpr std::string_view n{Name};
  constexpr auto             exact = std::ranges::find(
    detail::device_irqs, n, &detail::irq_entry::name);
  constexpr auto prefixed =
    exact != std::end(detail::device_irqs)
      ? exact
      : std::ranges::find_if(detail::device_irqs, [&](auto const &e) {
          std::string_view const s{e.name};
          return s.starts_with(n) and s.size() > n.size() and s[n.size()] == '_';
        });
  // The name without its number: G4's LPUART1 interrupt is "lpuart".
  constexpr auto stem = n.substr(0, n.find_last_not_of("0123456789") + 1);
  constexpr auto it =
    prefixed != std::end(detail::device_irqs)
      ? prefixed
      : std::ranges::find(detail::device_irqs, stem, &detail::irq_entry::name);
  static_assert(it != std::end(detail::device_irqs),
                "hal: no IRQ of this name on the part");
  return irq_num_t{16U + it->number};
}();

/// cib's interrupt HAL on the NVIC. Top-level IRQs only, without enable or
/// status fields (interrupt::no_field_t): a peripheral enables its own
/// interrupt sources.
struct nvic {
  /// Implemented priority bits.
  /// shortcut: 4 priority bits (F1, F2, F4, F7, L4); read __NVIC_PRIO_BITS from
  /// the part data when a part with 2 or 3 is added.
  static constexpr unsigned prio_bits = 4;

  /// Nothing to set up globally.
  static void init() {}

  /// Sets an IRQ's priority and enables or disables it (core exceptions:
  /// always on, priority 0).
  /// @tparam Enable on or off.
  /// @tparam Number the exception number.
  /// @tparam Priority 0 (highest) to 2^prio_bits - 1.
  template <bool Enable, irq_num_t Number, std::size_t Priority>
  static void irq_init() {
    constexpr unsigned n = stdx::to_underlying(Number);
    static_assert(Priority < (1U << prio_bits), "hal: IRQ priority too high");
    if constexpr (n >= 16) {
      constexpr unsigned irq = n - 16;
      detail::set<"nvic", detail::indexed<"ipr", irq / 4>>(
        mcu::nvic, detail::value<detail::indexed<"pri", irq>>{
                     Priority << (8U - prio_bits)});
      // Whole-register writes: a read-modify-write of ICER would write back
      // every enabled bit and disable them all.
      if constexpr (Enable) {
        detail::set_reg<"nvic", detail::indexed<"iser", irq / 32>>(
          mcu::nvic, 1U << (irq % 32));
      } else {
        detail::set_reg<"nvic", detail::indexed<"icer", irq / 32>>(
          mcu::nvic, 1U << (irq % 32));
      }
    } else {
      // Core exceptions are always enabled (SysTick by its own CTRL.TICKINT).
      // shortcut: priority 0 (reset value) only; add SHPR1-3 to the stm32 core
      // SCB headers to set others.
      static_assert(Priority == 0, "hal: core exception priority is fixed at 0");
    }
  }

  /// @cond INTERNAL
  // Unused with no_field_t; the manager needs the names.
  template <typename> static auto get_field() {}
  template <typename> static auto get_register() {}
  template <typename> using register_datatype_t = std::uint32_t;
  template <typename, typename> static constexpr std::uint32_t mask = 0;
  static auto write(auto, auto) -> void {}
  static auto read(auto) -> bool { return true; }
  static auto clear(auto) -> void {}
  /// @endcond
};

namespace detail {
  /// A stand-in nexus for interrupt::manager: ISRs call the flows cib::top
  /// built (flow::run), so a component can list its own IRQ without naming
  /// the project's nexus, which cib::top keeps private.
  template <typename Flow>
  struct top_flow {
    static constexpr bool active = true;
    void                  operator()() const { flow::run<Flow>(); }
  };

  struct top_flows {
    template <typename Flow>
    static constexpr top_flow<Flow> service_v{};

    template <typename Flow>
    static void service() {
      service_v<Flow>();
    }
  };

  using handler = void (*)();

  template <std::size_t N>
  struct vector_table {
    std::uint32_t const     *stack;
    std::array<handler, N - 1> vectors; ///< exception 1 (reset) on
  };

  template <typename Manager, irq_num_t N>
  void isr() {
    Manager::template run<N>();
  }

  template <typename Manager, std::size_t I, typename... Irqs>
  constexpr auto vector() -> handler {
    if constexpr (((stdx::to_underlying(Irqs::irq_number) == I) or ...)) {
      return &isr<Manager, irq_num_t{I}>;
    } else if constexpr (I == 1) {
      return &_reset;
    } else if constexpr (I == 2) {
      return &_nmi;
    } else if constexpr (I == 3) {
      return &_hardfault;
    } else if constexpr (I == 4) {
      return &_memmanage;
    } else if constexpr (I == 5) {
      return &_busfault;
    } else if constexpr (I == 6) {
      return &_usagefault;
    } else if constexpr (I == 11) {
      return &_svcall;
    } else if constexpr (I == 12) {
      return &_debugmon;
    } else if constexpr (I == 14) {
      return &_pendsv;
    } else if constexpr (I == 15) {
      return &_systick;
    } else if constexpr (I < 16) {
      return nullptr; // reserved
    } else {
      return &_default;
    }
  }

  template <typename Manager, typename... Irqs>
  constexpr auto make_vector_table() {
    constexpr std::size_t n =
      std::max({std::size_t{16},
                (std::size_t{stdx::to_underlying(Irqs::irq_number)} + 1)...});
    return [&]<std::size_t... I>(std::index_sequence<I...>) {
      return vector_table<n>{&_estack, {vector<Manager, I + 1, Irqs...>()...}};
    }(std::make_index_sequence<n - 1>{});
  }
} // namespace detail

/// The cib component that owns the vector table and enables the listed IRQs.
/// Every image lists it, with no IRQs if it uses none.
/// @tparam Irqs each component's `irq` type (hal::clock::irq, a USART's irq...).
template <typename... Irqs>
struct interrupts {
  /// cib's interrupt manager over the listed IRQs.
  using manager =
    interrupt::manager<interrupt::root<Irqs...>, nvic, detail::top_flows>;

  /// At the start of flash (linker script: .isr_vector first).
  [[gnu::used, gnu::section(".isr_vector")]] static constexpr auto
    vector_table = detail::make_vector_table<manager, Irqs...>();

  /// Instantiates the vector table and enables the IRQs.
  static constexpr auto init = flow::action<"hal_interrupts">([] {
    static_cast<void>(&vector_table); // instantiates the table
    manager::init();
  });

  /// After the clock tree, like the components whose IRQs it enables.
  constexpr static auto config =
    cib::config(cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *init));
};

} // namespace erworks::hal
