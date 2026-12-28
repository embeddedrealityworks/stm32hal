#pragma once

/// @defgroup boot Boot
/// Bootloader helpers: is there an app behind the bootloader, start it, and
/// reset the chip. Core registers (SysTick, NVIC, SCB) are at the same
/// addresses on every Cortex-M, so they are written directly.
///
/// @code
/// constexpr std::uintptr_t app = 0x0800'0000 + 16 * 1024;
/// if (hal::app_present(app)) { hal::start_app(app); }
/// @endcode
#include <cstdint>

namespace erworks::hal {
/// @addtogroup boot
/// @{

/// An image at addr looks bootable: its initial stack pointer is in SRAM
/// (0x20000000, H7: also 0x24000000) and its reset vector in flash
/// (0x08000000). Erased flash (0xFFFFFFFF) is not.
/// @param addr the image's vector table (its first byte in flash).
inline auto app_present(std::uintptr_t addr) -> bool {
  auto const *v = reinterpret_cast<std::uint32_t const volatile *>(addr);
  return (v[0] & 0xFB00'0000U) == 0x2000'0000U and
         (v[1] & 0xFF00'0000U) == 0x0800'0000U;
}

/// Starts the image at addr as reset would: SysTick off, every interrupt
/// disabled and unpended, VTOR to its table, MSP from word 0, PRIMASK clear,
/// then jumps to word 1. Peripherals the bootloader set up stay as they are.
/// @param addr the image's vector table.
[[noreturn]] inline void start_app(std::uintptr_t addr) {
  auto reg = [](std::uintptr_t a)->std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(a);
  };
  reg(0xE000'E010U) = 0; // SysTick CTRL
  for (std::uintptr_t i = 0; i < 8; ++i) {
    reg(0xE000'E180U + 4 * i) = 0xFFFF'FFFFU; // NVIC ICER
    reg(0xE000'E280U + 4 * i) = 0xFFFF'FFFFU; // NVIC ICPR
  }
  reg(0xE000'ED04U) = 1U << 27U | 1U << 25U; // ICSR: PENDSVCLR, PENDSTCLR
  reg(0xE000'ED08U) = static_cast<std::uint32_t>(addr); // VTOR
  auto const *v     = reinterpret_cast<std::uint32_t const volatile *>(addr);
  std::uint32_t const sp = v[0], pc = v[1];
#if defined(__arm__)
  asm volatile("dsb\n isb\n cpsie i\n msr msp, %0\n bx %1"
               :
               : "r"(sp), "r"(pc)
               : "memory");
#else
  static_cast<void>(sp);
  static_cast<void>(pc);
#endif
  __builtin_unreachable();
}

/// A jump asked for over a reset: magic, then the address. In .noinit at the
/// start of RAM (startup.cpp), so the app and the bootloader agree on it.
extern "C"
  [[gnu::section(".noinit")]] std::uint32_t volatile erworks_boot_request[2];
/// erworks_boot_request[0] when a jump is asked for.
inline constexpr std::uint32_t boot_magic = 0xB007'10ADU;

/// Resets the chip (AIRCR SYSRESETREQ).
[[noreturn]] inline void system_reset() {
#if defined(__arm__)
  asm volatile("dsb" ::: "memory");
#endif
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED0CU) = 0x05FA'0004U;
  while (true) {}
}

/// Resets, then starts the image at addr from reset state, before any of
/// the next image's own startup (startup.cpp checks first thing).
/// @param addr the image's vector table: ST's system memory bootloader, say.
[[noreturn]] inline void reset_into(std::uintptr_t addr) {
  erworks_boot_request[1] = static_cast<std::uint32_t>(addr);
  erworks_boot_request[0] = boot_magic;
  system_reset();
}

/// @}
} // namespace erworks::hal
