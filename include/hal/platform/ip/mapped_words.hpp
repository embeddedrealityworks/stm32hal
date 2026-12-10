#pragma once

/// @file
/// 32-bit memory access by address, for IPs reached at raw offsets (OTG
/// FS, SDIO FIFOs): the chip's memory here, a model in host tests.
#include <cstdint>

namespace erworks::hal::ip {

/// The chip's memory, 32-bit words.
struct mapped_words {
  /// The word at a.
  static auto load(std::uintptr_t a) -> std::uint32_t { return *reinterpret_cast<std::uint32_t volatile *>(a); }
  /// Stores v at a.
  static void store(std::uintptr_t a, std::uint32_t v) { *reinterpret_cast<std::uint32_t volatile *>(a) = v; }
  /// The byte at a (a FIFO popped one byte at a time).
  static auto load8(std::uintptr_t a) -> std::uint8_t { return *reinterpret_cast<std::uint8_t volatile *>(a); }
  /// Stores the byte v at a.
  static void store8(std::uintptr_t a, std::uint8_t v) { *reinterpret_cast<std::uint8_t volatile *>(a) = v; }
};

} // namespace erworks::hal::ip
