#pragma once

/// @defgroup interrupt Interrupt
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

#include <boost/mp11/algorithm.hpp>
#include <boost/mp11/list.hpp>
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
#include <initializer_list>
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
/// @addtogroup interrupt
/// @{

using interrupt::irq_num_t;

/// SysTick's exception number.
inline constexpr irq_num_t systick_irq{15};

/// PendSV's exception number: raised by software, for work that an interrupt
/// leaves to a lower priority.
inline constexpr irq_num_t pendsv_irq{14};

namespace detail {
  /// t is one of irq's '_'-separated names ("i2c3" in "i2c2_i2c3"). C0 calls
  /// SPI1 "spi2s1" (SPI/I2S1), so that reads as "spi1".
  constexpr auto has_token(std::string_view irq, std::string_view t) -> bool {
    while (not irq.empty()) {
      auto tok = irq.substr(0, irq.find('_'));
      irq.remove_prefix(std::min(irq.size(), tok.size() + 1));
      if (tok == t or (tok.starts_with("spi2s") and t.starts_with("spi") and
                       tok.substr(5) == t.substr(3))) {
        return true;
      }
    }
    return false;
  }

  /// The IRQ for name n, or nullptr: n itself; a shared one starting with
  /// it ("usart1" -> F3 "usart1_exti25") or listing it ("i2c3" -> G0
  /// "i2c2_i2c3"); n's first part ("i2c1_i3c1_ev" -> "i2c1_ev"); n numbered
  /// 1 ("i2c_ev" -> WBA "i2c1_ev", "spi" -> WL3x "spi1"); n without its
  /// number (G4's LPUART1 is "lpuart"). "i2c1_ev" matches F3's "i2c1_ev_exti23"
  /// but never a combined "i2c1".
  constexpr auto find_irq(std::string_view n) -> irq_entry const * {
    // Where an SVD spells it another way: F412, and H7A3/B0/B3's OCTOSPI1.
    if (n == "quadspi" or n == "octospi1") {
      std::string_view const other = n == "quadspi" ? "quad_sp" : "quadspi";
      if (std::ranges::any_of(device_irqs, [&](auto const &e) {
            return e.name == other;
          })) {
        n = other;
      }
    }
    std::string_view suffix{};
    if (n.ends_with("_ev") or n.ends_with("_er")) {
      suffix = n.substr(n.size() - 3);
      n.remove_suffix(3);
    }
    auto const first = n.substr(0, n.find('_'));
    auto const stem  = n.substr(0, n.find_last_not_of("0123456789") + 1);
    auto const unnumbered =
      first.find_last_not_of("0123456789") == first.size() - 1;
    // Exact names first, then shared IRQs, then the stem.
    auto const find = [](auto pred) -> irq_entry const * {
      auto const it = std::ranges::find_if(device_irqs, [&](auto const &e) {
        return pred(e.name);
      });
      return it != std::end(device_irqs) ? it : nullptr;
    };

    // A name joined from parts (GCC 14 cannot compare constexpr std::strings).
    struct joined {
      std::array<char, 64> buf{};
      std::size_t          size{};

      constexpr joined(std::initializer_list<std::string_view> parts) {
        for (auto p : parts) {
          size = std::ranges::copy(p, buf.begin() +
                                        static_cast<std::ptrdiff_t>(size))
                   .out -
                 buf.begin();
        }
      }

      constexpr operator std::string_view() const {
        return {buf.data(), size};
      }
    };

    for (joined const &c : {
           joined{n},
           joined{first},
           joined{first, unnumbered ? "1" : ""}
    }) {
      joined const name{c, suffix};
      if (auto const *e = find([&](std::string_view s) {
            return s == std::string_view{name};
          })) {
        return e;
      }
      joined const prefix{name, "_"};
      if (auto const *e = find([&](std::string_view s) {
            return s.starts_with(prefix);
          })) {
        return e;
      }
      if (suffix.empty()) {
        if (auto const *e = find([&](std::string_view s) {
              return has_token(s, c);
            })) {
          return e;
        }
      }
    }
    return suffix.empty() ? find([&](std::string_view s) {
      return s == stem;
    })
                          : nullptr;
  }
} // namespace detail

/// The part has a device IRQ for Name (see detail::find_irq).
template <stdx::ct_string Name>
constexpr bool has_device_irq =
  detail::find_irq(std::string_view{Name}) != nullptr;

/// The exception number of the part's device IRQ for Name ("usart2"; see
/// detail::find_irq for shared and differently named ones).
template <stdx::ct_string Name>
constexpr irq_num_t device_irq = [] {
  constexpr auto e = detail::find_irq(std::string_view{Name});
  static_assert(e != nullptr, "hal: no IRQ of this name on the part");
  return irq_num_t{16U + e->number};
}();

/// Name has its own Suffix IRQ ("i2c1" "_ev"), not one for all its
/// events (C0, F0, G0, L0, U0, WB0x, WL3x I2C).
template <stdx::ct_string Name, stdx::ct_string Suffix>
constexpr bool has_split_irq = has_device_irq<Name + Suffix>;

/// Name's Suffix IRQ, or its one IRQ where it has no split ones.
template <stdx::ct_string Name, stdx::ct_string Suffix>
constexpr irq_num_t split_irq = [] {
  if constexpr (has_split_irq<Name, Suffix>) {
    return device_irq<Name + Suffix>;
  } else {
    return device_irq<Name>;
  }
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
  /// always on).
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
      // SHPR1-3: a byte each from exception 4 on; words only on Cortex-M0.
      static_assert(n >= 4 or Priority == 0,
                    "hal: this exception's priority is fixed");
      if constexpr (Priority != 0) {
        constexpr unsigned shift = 8U * (n % 4);
        auto              &shpr  = *reinterpret_cast<std::uint32_t volatile *>(
          0xE000'ED18U + (n / 4 - 1) * 4);
        shpr = (shpr & ~(0xFFU << shift)) | Priority
                                              << (shift + 8U - prio_bits);
      }
    }
  }

  /// @cond INTERNAL
  // Unused with no_field_t; the manager needs the names.
  template <typename>
  static auto get_field() {}

  template <typename>
  static auto get_register() {}

  template <typename>
  using register_datatype_t = std::uint32_t;
  template <typename, typename>
  static constexpr std::uint32_t mask = 0;

  static auto write(auto, auto) -> void {}

  static auto read(auto) -> bool {
    return true;
  }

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

    void operator()() const {
      flow::run<Flow>();
    }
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
    std::uint32_t const       *stack;
    std::array<handler, N - 1> vectors; ///< exception 1 (reset) on
  };

  /// Runs each of Irqs that has number N: several share a vector (F4's
  /// EXTI15_10), and the manager would run none of them.
  template <irq_num_t N, typename... Irqs>
  void isr() {
    (
      [] {
        if constexpr (Irqs::irq_number == N) {
          interrupt::manager<interrupt::root<Irqs>, nvic,
                             top_flows>::template run<N>();
        }
      }(),
      ...);
  }

  template <std::size_t I, typename... Irqs>
  constexpr auto vector() -> handler {
    if constexpr (((stdx::to_underlying(Irqs::irq_number) == I) or ...)) {
      return &isr<irq_num_t{I}, Irqs...>;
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

  template <typename... Irqs>
  constexpr auto make_vector_table() {
    constexpr std::size_t n =
      std::max({std::size_t{16},
                (std::size_t{stdx::to_underlying(Irqs::irq_number)} + 1)...});
    return [&]<std::size_t... I>(std::index_sequence<I...>) {
      return vector_table<n>{&_estack, {vector<I + 1, Irqs...>()...}};
    }(std::make_index_sequence<n - 1>{});
  }
} // namespace detail

/// The cib component that owns the vector table and enables the listed IRQs.
/// Every image lists it, with no IRQs if it uses none.
/// @tparam Irqs each component's `irq` type (hal::clock::irq, a USART's
/// irq...),
///   each once (see hal::interrupts). Those on one vector all run, so each
///   checks its own flags; the last one listed sets the priority.
template <typename... Irqs>
struct interrupts_of {
  /// cib's interrupt manager over the listed IRQs.
  using manager =
    interrupt::manager<interrupt::root<Irqs...>, nvic, detail::top_flows>;

  /// At the start of flash (linker script: .isr_vector first).
  [[gnu::used,
    gnu::section(".isr_vector")]] static constexpr auto vector_table =
    detail::make_vector_table<Irqs...>();

  /// Instantiates the vector table and enables the IRQs.
  static constexpr auto init = flow::action<"hal_interrupts">([] {
    static_cast<void>(&vector_table); // instantiates the table
    manager::init();
  });

  /// After the clock tree, like the components whose IRQs it enables.
  constexpr static auto config = cib::config(
    cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *init));
};

/// hal::interrupts_of over the listed IRQs with repeats dropped: an I2C's
/// ev_irq and er_irq are one type on parts with one I2C interrupt.
template <typename... Irqs>
using interrupts =
  boost::mp11::mp_rename<boost::mp11::mp_unique<boost::mp11::mp_list<Irqs...>>,
                         interrupts_of>;

/// @}
} // namespace erworks::hal
