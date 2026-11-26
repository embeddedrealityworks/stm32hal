#include <algorithm>
#if __has_include(<__verbose_abort>) // libc++ only
#include <__verbose_abort>
#endif
#include <cstdint>

#include <fmt/base.h>

// Linker-provided symbols

// NOLINTBEGIN:(*-identifier-naming)
extern "C" std::uint32_t _estack;
extern "C" std::uint32_t __data_start_flash;
extern "C" std::uint32_t _sdata;
extern "C" std::uint32_t _edata;
extern "C" std::uint32_t _sbss;
extern "C" std::uint32_t _ebss;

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

// Weak aliases for peripheral interrupt handlers


// used: nothing references the table, and LTO would otherwise discard it
extern "C" const volatile std::uintptr_t vector_table[]
  __attribute__((section(".isr_vector"), used)) = {
    reinterpret_cast<std::uintptr_t>(&_estack),    // 0: Initial stack pointer
    reinterpret_cast<std::uintptr_t>(&_reset),     // 1: Reset handler
    reinterpret_cast<std::uintptr_t>(&_nmi),       // 2: NMI handler
    reinterpret_cast<std::uintptr_t>(&_hardfault), // 3: Hard fault handler
    reinterpret_cast<std::uintptr_t>(
      &_memmanage), // 4: Memory management fault handler
    reinterpret_cast<std::uintptr_t>(&_busfault),   // 5: Bus fault handler
    reinterpret_cast<std::uintptr_t>(&_usagefault), // 6: Usage fault handler
    0,                                              // 7: Reserved / SecureFault
    0,                                              // 8: Reserved
    0,                                              // 9: Reserved
    0,                                              // 10: Reserved
    reinterpret_cast<std::uintptr_t>(&_svcall),     // 11: SVCall handler
    reinterpret_cast<std::uintptr_t>(&_debugmon),   // 12: Debug monitor handler
    0,                                              // 13: Reserved
    reinterpret_cast<std::uintptr_t>(&_pendsv),     // 14: PendSV handler
    reinterpret_cast<std::uintptr_t>(
      &_systick) // 15: SysTick handler (entry point)
};

extern "C" void _reset() {
  std::copy(&__data_start_flash, &__data_start_flash + (&_edata - &_sdata),
            &_sdata);
  std::fill(&_sbss, &_ebss, 0u);
  std::for_each(__init_array_start, __init_array_end,
                [](auto init_func) { init_func(); });
  // Calling main: clang warns under -Wmain, GCC under -Wpedantic.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmain"
#pragma GCC diagnostic ignored "-Wpedantic"
  _exit(main());
#pragma GCC diagnostic pop
  while (true) {}
}

extern "C" void _default() {
  // The asm keeps the loop: an empty infinite loop is UB, and under LTO the
  // weak IRQ handlers calling this compiled to nothing and ran into the next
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

// No semihosting: abort() and libc++ assertions trap into the HardFault handler.
// Weak, so the HAL can replace them with real debug output later.
#ifdef _LIBCPP_VERSION
[[noreturn]] void
std::__libcpp_verbose_abort(char const *, ...) noexcept {
  __builtin_trap();
}
#endif
#ifdef __GLIBCXX__ // libstdc++'s own pulls in fprintf, abort and malloc
[[noreturn]] void std::__glibcxx_assert_fail(char const *, int, char const *,
                                             char const *) noexcept {
  __builtin_trap();
}
// libstdc++ calls abort() for exceptions when they are off (bad_variant_access);
// newlib's raises a signal, which needs _kill and _getpid.
extern "C" [[noreturn]] void abort() { __builtin_trap(); }
#endif

// fmt's assert (FMT_CUSTOM_ASSERT_FAIL, set by meson): no stderr here.
[[noreturn]] void fmt::assert_fail(char const *, int, char const *) {
  __builtin_trap();
}

// NOLINTEND:(*-identifier-naming)
