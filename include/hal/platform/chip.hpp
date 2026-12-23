#pragma once

/// @defgroup chip Chip
/// stm32 implementation of <hal/system.hpp>: the factory unique id and flash
/// size from system memory, reset, and ST's ROM bootloader (system memory:
/// USART, and USB DFU or CAN on parts that have them).
///
/// @code
/// auto const id = hal::chip<>::uid();          // a USB serial number
/// hal::chip<>::enter_bootloader();             // then `STM32_Programmer_CLI -c port=usb1` or stm32flash
/// @endcode
///
/// enter_bootloader() resets first, and startup.cpp jumps to system memory
/// before anything else runs, so the ROM bootloader gets the chip as after
/// a reset with BOOT0 high.
#include <hal/platform/boot.hpp>
#include <hal/system.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>

namespace erworks::hal {
/// @addtogroup chip
/// @{

/// Reads system memory where it is mapped. Host tests pass a buffer instead.
struct mapped_rom {
  /// The byte at address a.
  static auto at(std::uintptr_t a) -> void const * { return reinterpret_cast<void const *>(a); }
};

namespace detail {
  /// Where a family keeps its unique id, flash size and ROM bootloader
  /// (RM "Device electronic signature", AN2606).
  struct chip_addresses {
    std::uintptr_t uid, flash_size, system_memory;
  };
  inline constexpr chip_addresses chip_at = [] {
    constexpr std::string_view f = mcu::config::mcu_family;
    if (f == "f1") {
      return chip_addresses{0x1FFF'F7E8U, 0x1FFF'F7E0U, 0x1FFF'F000U};
    }
    if (f == "f3") {
      return chip_addresses{0x1FFF'F7ACU, 0x1FFF'F7CCU, 0x1FFF'D800U};
    }
    if (f == "f2" or f == "f4") {
      return chip_addresses{0x1FFF'7A10U, 0x1FFF'7A22U, 0x1FFF'0000U};
    }
    return chip_addresses{}; // not known yet: chip<> refuses
  }();
} // namespace detail

/// The chip: a hal::chip_info.
/// @tparam Rom where system memory is read.
template <typename Rom = mapped_rom>
struct chip {
  static_assert(sizeof(Rom) > 0 and detail::chip_at.uid != 0,
                "hal: chip addresses not known for this family yet (F1, F2, F3, F4)");
  /// The 96-bit unique id, as stored (little-endian words).
  static auto uid() -> std::array<std::uint8_t, 12> {
    std::array<std::uint8_t, 12> id{};
    std::memcpy(id.data(), Rom::at(detail::chip_at.uid), id.size());
    return id;
  }
  /// Flash size in KB, from the flash size register.
  static auto flash_kb() -> std::uint32_t {
    std::uint16_t kb = 0;
    std::memcpy(&kb, Rom::at(detail::chip_at.flash_size), sizeof(kb));
    return kb;
  }
  /// Resets the chip.
  [[noreturn]] static void reset() { system_reset(); }
  /// Resets into ST's ROM bootloader.
  [[noreturn]] static void enter_bootloader() { reset_into(detail::chip_at.system_memory); }
};

/// @}
} // namespace erworks::hal
