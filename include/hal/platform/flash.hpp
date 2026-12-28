#pragma once

/// @defgroup flash Flash
/// stm32 implementation of <hal/flash.hpp> for the internal flash, picked by
/// the registers the instance has:
///
/// @code
/// using flash = hal::flash<mcu::flash, 512>;      // F411: 512 KB, sectors
/// flash::erase(256 * 1024);            // a sender: sector 6
/// flash::program(256 * 1024, bytes);   // bytes must live until it is done
/// @endcode
///
/// Addresses count from the start of flash (0, not 0x08000000).
#include <hal/flash.hpp>
#include <hal/platform/ip/flash_cmd.hpp>
#include <hal/platform/ip/flash_v1.hpp>
#include <hal/platform/ip/flash_v2.hpp>
#include <hal/platform/ip/flash_v3.hpp>
#include <hal/platform/ip/flash_v4.hpp>
#include <hal/platform/ip/options_v1.hpp>
#include <hal/platform/ip/options_v3.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup flash
/// @{

namespace detail {
  template <auto G, std::uint32_t Kb, typename Mem>
  auto select_flash() {
    if constexpr (has_reg<"flash", "ar", G>) {
      return ip::flash_pages<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "pecr", G> and
                         has_reg<"flash", "prgkeyr", G>) { // L0, L1
      return ip::flash_pecr<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "nsccr", G> or
                         has_reg<"flash", "ccr1", G> or
                         ((has_reg<"flash", "ccr", G> or
                           has_reg<"flash", "icr", G>) and
                          has_field<"flash", "cr", "fw", G>)) { // H5, H7, H7R/S
      return ip::flash_words<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "optcr", G> and
                         has_field<"flash", "cr", "snb", G> and
                         not has_field<"flash", "cr", "fw",
                                       G>) { // H7: 256-bit words {
      return ip::flash_sectors<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "keyr", G> and
                         has_reg<"flash", "cr", G> and
                         has_field<"flash", "cr", "pnb",
                                   G>) { // and U3 (quad words)
      return ip::flash_dwords<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "nskeyr", G> and
                         not has_reg<"flash", "nsccr",
                                     G>) { // L5, U5, WBA; not H5
      return ip::flash_dwords<G, Kb, Mem>{};
    } else if constexpr (has_reg<"flash", "command", G> and
                         has_reg<"flash", "irqraw", G>) { // WB0x, WL3x
      return ip::flash_cmd<G, Kb, Mem>{};
    } else {
      static_assert(group<G>, "hal: FLASH not in the stm32 instances");
      static_assert(!group<G>, "hal: this FLASH IP not implemented yet");
    }
  }
} // namespace detail

/// The internal flash: ip::flash_pages (F0/F1/F3), ip::flash_sectors
/// (F2/F4/F7), ip::flash_dwords (C0, G0, G4, L4, L5, U0, U3, U5, WB, WBA, WL),
/// ip::flash_pecr (L0, L1), ip::flash_words (H5, H7, H7R/S) or ip::flash_cmd
/// (FLASH_CTRL: WB0x, WL3x, instance `mcu::flash_ctrl`).
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size in KB (the cross file's stm32_flash_kb).
/// @tparam Mem where it is mapped; host tests pass a buffer.
template <auto G, std::uint32_t Kb, typename Mem = ip::mapped_flash>
struct flash : decltype(detail::select_flash<G, Kb, Mem>()) {};

namespace detail {
  template <auto G, std::uint32_t Kb, typename Mem>
  auto select_options() {
    constexpr std::string_view f = mcu::config::mcu_family;
    if constexpr (f == "f0" or f == "f1" or f == "f3") {
      return ip::option_bytes_v1<G>{};
    } else if constexpr (f == "f2" or f == "f4" or f == "f7") {
      return ip::option_bytes_v2<G, Kb, Mem>{};
    } else if constexpr (f == "g0" or f == "g4" or f == "l4" or f == "l5") {
      return ip::option_bytes_v3<G, Kb, Mem>{};
    } else if constexpr (f == "l0" or f == "l1") {
      return ip::option_bytes_v4<G, Kb>{};
    } else if constexpr (f == "h5" or
                         (f == "h7" and not has_reg<"flash", "icr", G>)) {
      return ip::option_bytes_v5<G, Kb, Mem>{};
    } else {
      static_assert(group<G>, "hal: flash not on this part");
      static_assert(!group<G>, "hal: option bytes of this family not "
                               "implemented yet (F, G, H5, H7, L)");
    }
  }
} // namespace detail

/// The option bytes, a hal::option_bytes: read-out and write protection, the
/// hardware watchdog, resets in stop and standby. ip::option_bytes_v1 (F0, F1,
/// F3), ip::option_bytes_v2 (F2, F4, F7), ip::option_bytes_v3 (G0, G4, L4, L5),
/// ip::option_bytes_v4 (L0, L1) or ip::option_bytes_v5 (H5, H7).
/// @code
/// using options = hal::options<mcu::flash>;
/// auto s = options::read();
/// s.write_protected |= options::write_bit(0); // the bootloader
/// if (options::write(s, 1000 * ms)) {         // nothing to do: no wear
///   options::apply();                         // resets
/// }
/// @endcode
///
/// Read-out protection level1 keeps debuggers out, and taking it off again
/// erases the whole flash.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size in KB; not needed on F, but for F76x and F77x in
/// two banks, and for swap_banks(), which most parts with two banks have.
/// @tparam Mem where the flash is mapped; host tests pass a buffer.
template <auto G, std::uint32_t Kb = 0, typename Mem = ip::mapped_flash>
struct options : decltype(detail::select_options<G, Kb, Mem>()) {};

/// @}
} // namespace erworks::hal
