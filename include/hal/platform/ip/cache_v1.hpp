#pragma once

/// @defgroup cache_v1 cache_v1
/// @ingroup ip
/// Caches as hal::cache:
///
/// - ICACHE (H5, L5, N6, U3, U5, WBA, H7R/S): EN; flush() is CACHEINV, waits
///   BSYENDF; disable() waits for the invalidation it starts.
/// - DCACHE (H5, U5): write-back, so flush() is clean-and-invalidate over the
///   whole address range (CACHECMD 3, STARTCMD, CMDENDF), and disable()
///   flushes first: clearing EN alone drops dirty lines.
/// - ART, the flash accelerator: FLASH ACR's PRFTEN (PRFTBE on F0, F1), ICEN,
/// DCEN, ARTEN
///   (whichever the part has; flush pulses ICRST, DCRST, ARTRST with the
///   caches off), or H7's ART block for the CM4 (CTR.EN, PCACHEADDR at reset).
///
/// shortcut: no hit/miss monitors, regions (ICACHE CRRx), one-way mode,
/// interrupts or by-address DCACHE maintenance. Add them with the first app.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/system.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup cache_v1
/// @{

/// ICACHE.
/// @tparam G the instance (`mcu::icache`).
template <auto G>
struct icache_v1 {
  static_assert(detail::has_field<"icache", "cr", "cacheinv", G>,
                "hal: not an ICACHE");
  static constexpr std::uint32_t en = 1U, inv = 1U << 1, busy = 1U,
                                 busyend = 1U << 1;

  static void enable() {
    set<"cr">(get<"cr">() | en);
  }

  static void disable() {
    set<"cr">(get<"cr">() & ~en);
    static_cast<void>(detail::poll([] -> result<bool> {
      return (get<"sr">() & busy) == 0;
    }));
  }

  static void flush() {
    set<"cr">(get<"cr">() | inv);
    static_cast<void>(detail::poll([] -> result<bool> {
      return (get<"sr">() & busyend) != 0;
    }));
    set<"fcr">(busyend);
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"icache", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"icache", R>(G);
  }
};

/// DCACHE.
/// @tparam G the instance (`mcu::dcache`, `dcache1`, `dcache2`).
template <auto G>
struct dcache_v1 {
  static_assert(detail::has_field<"dcache", "cr", "cachecmd", G>,
                "hal: not a DCACHE");
  static constexpr std::uint32_t en = 1U, busy = 1U, cmdend = 1U << 4;
  /// CR: CACHECMD 3 (clean and invalidate), STARTCMD.
  static constexpr std::uint32_t clean_inv = 3U << 8 | 1U << 11;

  /// Clock (U5's DCACHE1/2, H5's) and EN.
  static void enable() {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    set<"cr">(get<"cr">() | en);
  }

  /// Flushed, then EN off (and its invalidation waited for).
  static void disable() {
    flush();
    set<"cr">(get<"cr">() & ~en);
    static_cast<void>(detail::poll([] -> result<bool> {
      return (get<"sr">() & busy) == 0;
    }));
  }

  /// Dirty lines written back and all dropped (nothing while disabled).
  static void flush() {
    if ((get<"cr">() & en) == 0) {
      return;
    }
    set<"cmdrsaddrr">(0);
    set<"cmdreaddrr">(0xFFFF'FFF0);
    set<"cr">((get<"cr">() & ~(7U << 8)) | clean_inv);
    static_cast<void>(detail::poll([] -> result<bool> {
      return (get<"sr">() & cmdend) != 0;
    }));
    set<"fcr">(cmdend);
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"dcache", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"dcache", R>(G);
  }
};

/// The flash accelerator: FLASH ACR's bits, or H7's ART block.
/// @tparam G `mcu::flash`, or `mcu::art` (H7 dual core, the CM4's).
template <auto G>
struct art_v1 {
  static constexpr bool block = detail::has_field<"art", "ctr", "en", G>;

  template <stdx::ct_string F>
  static constexpr std::uint32_t acr_bit = [] {
    if constexpr (block) {
      return 0U;
    } else if constexpr (detail::has_field<"flash", "acr", F, G>) {
      return detail::field_mask<"flash", "acr", F, G>;
    } else {
      return 0U;
    }
  }();
  static constexpr std::uint32_t on = acr_bit<"prften"> | acr_bit<"prftbe"> |
                                      acr_bit<"icen"> | acr_bit<"dcen"> |
                                      acr_bit<"arten">;
  static constexpr std::uint32_t rst =
    acr_bit<"icrst"> | acr_bit<"dcrst"> | acr_bit<"artrst">;
  /// Whether there is one (L5, H7 without an ART block and N6 have none).
  static constexpr bool exists = block or on != 0;

  static void enable() {
    static_assert(
      exists,
      "hal: no flash accelerator (ACR PRFTEN/ICEN/ARTEN or an ART block)");
    if constexpr (block) {
      detail::set_reg<"art", "ctr">(G, detail::get_reg<"art", "ctr">(G) | 1U);
    } else {
      acr(acr() | on);
    }
  }

  static void disable() {
    static_assert(
      exists,
      "hal: no flash accelerator (ACR PRFTEN/ICEN/ARTEN or an ART block)");
    if constexpr (block) {
      detail::set_reg<"art", "ctr">(G, detail::get_reg<"art", "ctr">(G) & ~1U);
    } else {
      acr(acr() & ~on);
    }
  }

  /// Emptied: off, reset (ICRST, DCRST, ARTRST), back as it was.
  static void flush() {
    static_assert(
      exists,
      "hal: no flash accelerator (ACR PRFTEN/ICEN/ARTEN or an ART block)");
    if constexpr (block) {
      auto const ctr = detail::get_reg<"art", "ctr">(G);
      detail::set_reg<"art", "ctr">(G, ctr & ~1U);
      detail::set_reg<"art", "ctr">(G, ctr);
    } else {
      auto const was = acr();
      acr(was & ~on);
      if constexpr (rst != 0) {
        acr((was & ~on) | rst);
        acr(was & ~on & ~rst);
      }
      acr(was & ~rst);
    }
  }

private:
  static auto acr() -> std::uint32_t {
    return detail::get_reg<"flash", "acr">(G);
  }

  static void acr(std::uint32_t v) {
    detail::set_reg<"flash", "acr">(G, v);
  }
};

/// @}
} // namespace erworks::hal::ip
