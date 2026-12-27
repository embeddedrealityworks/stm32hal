#pragma once

/// @defgroup pwr_v1 pwr_v1
/// @ingroup ip
/// PWR with CR/CSR (F0, F1, F2, F3, F4): sleep, stop and standby. The core's
/// SCR picks deep sleep; stop waits with WFE and SEVONPEND, so any EXTI line
/// set pending (a pin_irq, the RTC alarm) wakes it, with or without its
/// interrupt enabled in the NVIC.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/exti.hpp> // exti_reg
#include <hal/platform/rcc.hpp>
#include <hal/power.hpp>

#include <stm32/clock.hpp>
#include <stm32/mcu.hpp>

#include <cstdint>
#if !defined(__arm__)
#include <cstdlib>
#include <map>
#endif

namespace erworks::hal::ip {
/// @addtogroup pwr_v1
/// @{

namespace pwr_detail {
#if defined(__arm__)
  /// A core register (SCB, NVIC).
  inline auto core(std::uintptr_t a) -> std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(a);
  }
#else
  /// Host tests: the core registers in a map.
  inline std::map<std::uintptr_t, std::uint32_t> core_regs;

  inline auto core(std::uintptr_t a) -> std::uint32_t & {
    return core_regs[a];
  }
#endif
  inline constexpr std::uintptr_t scr = 0xE000'ED10U, iser = 0xE000'E100U,
                                  icpr      = 0xE000'E280U;
  inline constexpr std::uint32_t  sleepdeep = 1U << 2, sevonpend = 1U << 4;

  /// Deep sleep until an event, PWR already set for the mode: SEVONPEND so
  /// any pending interrupt wakes it, the IRQs not enabled cleared first (a
  /// pending one would never pend again). Then Clocks::apply() and after(),
  /// both before any interrupt runs; returns what after() returns.
  template <typename Clocks, typename After>
  auto deep_sleep(After after) {
    for (std::uintptr_t i = 0; i < 8; ++i) {
      core(icpr + 4 * i) = ~core(iser + 4 * i);
    }
    auto const scr_was = core(scr);
    core(scr)          = scr_was | sleepdeep | sevonpend;
#if defined(__arm__)
    std::uint32_t primask = 0;
    asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask)::"memory");
    asm volatile("dsb\n sev\n wfe\n wfe" ::
                   : "memory"); // the first WFE clears the event register
#endif
    core(scr)    = scr_was;
    auto const r = after();
    Clocks::apply();
#if defined(__arm__)
    asm volatile("msr primask, %0" ::"r"(primask)
                 : "memory"); // pending interrupts run now
#endif
    return r;
  }
} // namespace pwr_detail

/// The cross file's clock tree, as hal::system applies it.
struct system_clocks {
  /// Applies it.
  static void apply() {
    mcu::config::clocks::apply(STM32_CLOCK_GROUPS);
  }
};

/// PWR v1: a hal::power_control.
/// @tparam G the instance (`mcu::pwr`).
/// @tparam Clocks what stop() re-applies on waking.
template <auto G, typename Clocks = system_clocks>
struct pwr_v1 {
  /// F7: CR1/CSR1, with the wakeup pins in CSR2 (enable) and CR2 (flags).
  static constexpr bool f7 = detail::has_reg<"pwr", "csr2", G>;
  static constexpr auto cr = [] {
    if constexpr (f7) {
      return stdx::ct_string{"cr1"};
    } else {
      return stdx::ct_string{"cr"};
    }
  }();
  static constexpr auto csr = [] {
    if constexpr (f7) {
      return stdx::ct_string{"csr1"};
    } else {
      return stdx::ct_string{"csr"};
    }
  }();
  // CR, CSR bits (the same on F1, F3, F4 and F7's CR1/CSR1, where bit 2 is
  // reserved: CWUF is CR2's CWUPF1-6 there).
  static constexpr std::uint32_t lpds = 1U << 0, pdds = 1U << 1,
                                 cwuf = f7 ? 0U : 1U << 2, csbf = 1U << 3;
  static constexpr std::uint32_t sbf   = 1U << 1,
                                 ewup  = 1U << 8; // F7: CSR2.EWUP1, also bit 8
  static constexpr std::uint32_t cwupf = 0x3FU;   ///< F7 CR2: CWUPF1-6.
  /// EXTI lines: 0-15 pins; the RTC alarm and wakeup timer.
  static constexpr std::uint32_t pin_lines = 0xFFFFU,
                                 rtc_line  = detail::rtc_alarm_line |
                                             detail::rtc_wakeup_line;

  /// WFI: the core stops until an interrupt; peripherals run on.
  static void sleep() {
#if defined(__arm__)
    asm volatile("dsb\n wfi" ::: "memory");
#endif
  }

  /// Stop mode: clocks off but the LSE/LSI, regulator in low-power, RAM and
  /// registers kept. Woken by an EXTI line, it restores the clock tree from
  /// the cross file before any interrupt runs (it wakes on HSI). SysTick
  /// stops too: hal::clock doesn't count the time spent here.
  /// @param w what the caller armed (a pin_irq, rtc::alarm): informational.
  /// @return rtc for the alarm or wakeup timer, pin for a pin line, none for
  /// neither (another event); the lines stay pending for their owners to clear.
  static auto stop(wake_source w) -> wake_source {
    static_cast<void>(w);
    using namespace pwr_detail;
    enable_clock<G>();
    auto const was = detail::get_reg<"pwr", cr>(G);
    detail::set_reg<"pwr", cr>(G, (was & ~pdds) | lpds | cwuf);
    auto const pr = deep_sleep<Clocks>([was] {
      detail::set_reg<"pwr", cr>(G, was);
      return detail::get_reg<"exti", detail::exti_reg<"pr">>(mcu::exti);
    });
    return (pr & rtc_line) != 0U    ? wake_source::rtc
           : (pr & pin_lines) != 0U ? wake_source::pin
                                    : wake_source::none;
  }

  /// Standby: everything off but the backup domain; wakes through a reset
  /// (woke_from_standby() then says so). pin enables WKUP (PA0); the RTC
  /// alarm wakes when rtc::alarm() armed it.
  [[noreturn]] static void standby(wake_source w) {
    using namespace pwr_detail;
    enable_clock<G>();
    constexpr auto pins = [] {
      if constexpr (f7) {
        return stdx::ct_string{"csr2"};
      } else {
        return csr;
      }
    }();
    if ((w & wake_source::pin) != wake_source::none) {
      detail::set_reg<"pwr", pins>(G, detail::get_reg<"pwr", pins>(G) | ewup);
    }
    if constexpr (f7) {
      detail::set_reg<"pwr", "cr2">(
        G, detail::get_reg<"pwr", "cr2">(G) |
             cwupf); // old pin flags would wake at once
    }
    detail::set_reg<"pwr", cr>(G, detail::get_reg<"pwr", cr>(G) | pdds | cwuf);
    core(scr) = core(scr) | sleepdeep;
    while (true) {
#if defined(__arm__)
      asm volatile("dsb\n wfi" ::: "memory");
#else
      std::abort(); // host tests: no core to stop
#endif
    }
  }

  /// This start is a wake from standby; the flag is cleared.
  static auto woke_from_standby() -> bool {
    enable_clock<G>();
    if ((detail::get_reg<"pwr", csr>(G) & sbf) == 0U) {
      return false;
    }
    detail::set_reg<"pwr", cr>(G, detail::get_reg<"pwr", cr>(G) | csbf);
    return true;
  }
};

/// @}
} // namespace erworks::hal::ip
