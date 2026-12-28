#include <algorithm>
#if __has_include(<__verbose_abort>) // libc++ only
#include <__verbose_abort>
#endif
#include <cstdint>
#include <string_view>

#include <fmt/base.h>
#include <hal/platform/boot.hpp>
#include <stm32/mcu.hpp>

// Linker-provided symbols

// NOLINTBEGIN:(*-identifier-naming)
extern "C" std::uint32_t _estack;
extern "C" std::uint32_t __data_start_flash;
extern "C" std::uint32_t _sdata;
extern "C" std::uint32_t _edata;
extern "C" std::uint32_t _sbss;
extern "C" std::uint32_t _ebss;
extern "C" std::uint32_t _sisr_vector;

// Forward declaration of functions
extern auto main() -> int;

extern "C" void _reset();
extern "C" void _default();

extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

// forward declaration of the exit function
extern "C" [[noreturn]] void _exit(int);

// Weak aliases for core exception handlers
extern "C" void _nmi() __attribute__((weak, alias("_default")));
extern "C" void _hardfault() __attribute__((weak, alias("_default")));
extern "C" void _memmanage() __attribute__((weak, alias("_default")));
extern "C" void _busfault() __attribute__((weak, alias("_default")));
extern "C" void _usagefault() __attribute__((weak, alias("_default")));
extern "C" void _securefault() __attribute__((weak, alias("_default")));
extern "C" void _svcall() __attribute__((weak, alias("_default")));
extern "C" void _debugmon() __attribute__((weak, alias("_default")));
extern "C" void _pendsv() __attribute__((weak, alias("_default")));
extern "C" void _systick() __attribute__((weak, alias("_default")));

// The vector table is generated in the application from its cib interrupt
// manager: hal::interrupts in <hal/platform/interrupt.hpp>.

// hal::reset_into's request; not zeroed by startup, garbage after power on.
extern "C" {
[[gnu::section(".noinit")]] std::uint32_t volatile erworks_boot_request[2];
}

extern "C" void _reset() {
  // A jump asked for before the reset (hal::chip::enter_bootloader): taken
  // with the chip in reset state, as the ROM bootloader expects.
  if (erworks_boot_request[0] == erworks::hal::boot_magic) {
    erworks_boot_request[0] = 0;
    erworks::hal::start_app(erworks_boot_request[1]);
  }
#if defined(__ARM_FP)
  // The FPU is off after reset, and its first instruction would fault.
  // CPACR: full access to CP10 and CP11.
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED88U) |= 0xFU << 20U;
  asm volatile("dsb\n isb" ::: "memory");
#endif
  // VTOR: this image's vector table, which is not at 0 behind a bootloader.
  // ARMv6-M parts without VTOR ignore the write.
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED08U) =
    static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&_sisr_vector));
  // H742 to H757 before revision V (DBGMCU_IDCODE): reads from AXI SRAM can
  // return wrong data unless it gets one at a time (AXI_TARG7_FN_MOD, as in
  // ST's SystemInit).
  if constexpr (constexpr std::string_view line =
                  erworks::stm32::config::mcu_line;
                line.starts_with("h74") or line.starts_with("h75")) {
    if (*reinterpret_cast<std::uint32_t volatile *>(0x5C00'1000U) <
        0x2000'0000U) {
      *reinterpret_cast<std::uint32_t volatile *>(0x5100'8108U) = 1;
    }
  }
  std::copy(&__data_start_flash, &__data_start_flash + (&_edata - &_sdata),
            &_sdata);
  std::fill(&_sbss, &_ebss, 0u);
  std::for_each(__init_array_start, __init_array_end, [](auto init_func) {
    init_func();
  });
  // Calling main: clang warns under -Wmain, GCC under -Wpedantic.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmain"
#pragma GCC diagnostic ignored "-Wpedantic"
  _exit(main());
#pragma GCC diagnostic pop
  while (true) {}
}

extern "C" void _default() {
  // The asm keeps the loop: an empty infinite loop is UB, and under LTO
  // handlers aliased to this compiled to nothing and ran into the next
  // function.
  while (true) {
    asm volatile("");
  }
}

// No semihosting: exit() halts.

extern "C" void _exit(int) {
  asm volatile("cpsid i" ::: "memory");
  while (true) {
    asm volatile("wfi");
  }
}

// No semihosting: abort() and libc++ assertions trap into the HardFault
// handler. Weak, so the HAL can replace them with real debug output later.
#ifdef _LIBCPP_VERSION
[[noreturn]] void std::__libcpp_verbose_abort(char const *, ...) noexcept {
  __builtin_trap();
}
#endif
#ifdef __GLIBCXX__ // libstdc++'s own pulls in fprintf, abort and malloc
[[noreturn]] void std::__glibcxx_assert_fail(char const *,
                                             int,
                                             char const *,
                                             char const *) noexcept {
  __builtin_trap();
}

// libstdc++ calls abort() for exceptions when they are off
// (bad_variant_access); newlib's raises a signal, which needs _kill and
// _getpid.
extern "C" [[noreturn]] void abort() {
  __builtin_trap();
}
#endif

// fmt's assert (FMT_CUSTOM_ASSERT_FAIL, set by meson): no stderr here.
[[noreturn]] void fmt::assert_fail(char const *, int, char const *) {
  __builtin_trap();
}

// NOLINTEND:(*-identifier-naming)
