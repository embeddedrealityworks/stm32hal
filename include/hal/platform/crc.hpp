#pragma once

/// @defgroup crc CRC
/// stm32 implementation of <hal/crc.hpp>: the CRC unit at its reset settings
/// (F1/F2/F4 have no others; F0/F3/F7/L4 keep their defaults): CRC-32 poly
/// 0x04C11DB7, init 0xFFFFFFFF, 32-bit little-endian words MSB first, no
/// reflection, no final XOR. A tail under 4 bytes is padded with 0xFF, as
/// hal::soft_crc does.
///
/// @code
/// using crc = hal::crc<mcu::crc>;   // "crc" in stm32_peripherals
/// crc::reset();
/// auto c = crc::feed(bytes);
/// @endcode
#include <hal/crc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup crc
/// @{

/// The CRC unit.
/// @tparam G the instance (`mcu::crc`).
template <auto G>
struct crc {
  static_assert(detail::group<G>, "hal: CRC not in the stm32 peripherals option");

  /// Clock on (once), then the init value.
  static void reset() {
    enable_clock<G>();
    detail::set_reg<"crc", "cr">(G, 1U); // RESET
  }

  /// Feeds whole words; returns the CRC so far.
  static auto feed(std::span<std::byte const> data) -> std::uint32_t {
    for (std::size_t i = 0; i < data.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4; ++k) {
        auto const b = i + k < data.size() ? data[i + k] : std::byte{0xFF};
        w |= std::to_integer<std::uint32_t>(b) << (8 * k);
      }
      detail::set_reg<"crc", "dr">(G, w);
    }
    return detail::get_reg<"crc", "dr">(G);
  }
};

/// @}
} // namespace erworks::hal
