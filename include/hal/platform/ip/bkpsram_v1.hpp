#pragma once

/// @defgroup bkpsram_v1 bkpsram_v1
/// @ingroup ip
/// The backup SRAM (F2, F405 to F479 but not F410 to F413, F7, H5, H7,
/// U5) as hal::backup_memory: 2 or 4 KB beside the main RAM, kept in standby
/// and on VBAT by a regulator of its own.
///
/// shortcut: not N6, whose address depends on the security set-up (RISAF); add
/// it with the first N6 app. With TrustZone on (H5, U5), only a RAM left
/// non-secure.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/backup_domain.hpp>
#include <hal/power.hpp>

#include <stm32/mcu.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup bkpsram_v1
/// @{

/// The backup SRAM.
/// @tparam G PWR, which has its regulator (`mcu::pwr`).
template <auto G>
struct bkpsram_v1 {
  /// F2, F4, F7: AHB1ENR bit 18.
  static constexpr bool on_f =
    detail::has_field<"rcc", "ahb1enr", "bkpsramen", mcu::rcc> and
    (detail::has_field<"pwr", "csr", "bre", G> or
     detail::has_field<"pwr", "csr1", "bre", G>);
  static constexpr bool on_h7 =
    detail::has_field<"rcc", "ahb4enr", "bkpramen", mcu::rcc>; ///< H7.
  static constexpr bool on_h5 =
    detail::has_field<"rcc", "ahb1enr", "bkpramen", mcu::rcc>; ///< H5.
  static constexpr bool on_u5 =
    detail::has_field<"pwr", "bdcr1", "bren", G>; ///< U5.
  static_assert(on_f or on_h7 or on_h5 or on_u5,
                "hal: no backup SRAM on this part (or N6: not implemented)");

  /// Where it is.
  static constexpr std::uintptr_t address = on_f    ? 0x4002'4000U
                                            : on_h7 ? 0x3880'0000U
                                                    : 0x4003'6400U;

  /// Its bytes: 2 KB on H503, H523, H533 and U5, else 4 KB.
  static constexpr std::size_t size = [] {
    constexpr std::string_view line = mcu::family::lines[mcu::family::line];
    return on_u5 or line == "stm32h503" or line == "stm32h523" or
               line == "stm32h533"
             ? 2048U
             : 4096U;
  }();

  /// Its clock, write access, and the regulator that keeps it in standby and
  /// on VBAT, which takes a moment: see ready().
  static void enable() {
    open_backup_domain();
    constexpr auto on = [] {
      if constexpr (on_f or on_u5) {
        return stdx::ct_string{"bkpsramen"};
      } else {
        return stdx::ct_string{"bkpramen"};
      }
    }();
    constexpr auto enr = [] {
      if constexpr (on_h7) {
        return stdx::ct_string{"ahb4enr"};
      } else {
        return stdx::ct_string{"ahb1enr"};
      }
    }();
    detail::set<"rcc", enr>(mcu::rcc, detail::value<on>{1});
    static_cast<void>(
      detail::get<"rcc", enr, on>(mcu::rcc)); // as in enable_clock()
    if constexpr (on_f) {
      detail::set<"pwr", regulator>(G, detail::value<"bre">{1});
    } else {
      detail::set<"pwr", regulator>(G, detail::value<"bren">{1});
    }
  }

  /// The regulator is up: what is written is kept. U5 has no flag for it:
  /// always true. Up to there it is plain RAM.
  static auto ready() -> bool {
    if constexpr (on_f) {
      return detail::get<"pwr", regulator, "brr">(G) != 0;
    } else if constexpr (on_h5) {
      return detail::get<"pwr", "bdsr", "brrdy">(G) != 0;
    } else if constexpr (on_h7) {
      return detail::get<"pwr", regulator, "brrdy">(G) != 0;
    } else {
      return true;
    }
  }

  /// The memory, after enable(). What it holds after the first power-up is
  /// random: keep a magic number or a CRC with the data.
  static auto data() -> std::span<std::byte> {
    return {reinterpret_cast<std::byte *>(address), size};
  }

private:
  /// PWR's register with the regulator's enable.
  static constexpr auto regulator = [] {
    if constexpr (on_u5) {
      return stdx::ct_string{"bdcr1"};
    } else if constexpr (on_h5) {
      return stdx::ct_string{"bdcr"};
    } else if constexpr (detail::has_field<"pwr", "cr2", "bren", G>) {
      return stdx::ct_string{"cr2"}; // H7
    } else if constexpr (detail::has_reg<"pwr", "csr1", G>) {
      return stdx::ct_string{"csr1"}; // F7, H7R/S
    } else {
      return stdx::ct_string{"csr"};
    }
  }();
};

/// @}
} // namespace erworks::hal::ip
