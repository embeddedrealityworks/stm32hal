#pragma once

/// @defgroup hash_v1 hash_v1
/// @ingroup ip
/// HASH (F4, F7, H5, H7, L4, L5, N6, U3, U5, WBA) as a SHA-256
/// hal::hash_unit, polled: begin() sets CR (ALGO SHA-256: bits 18 and 7 on
/// F4/F7/H7/L4, the field at 17 elsewhere; DATATYPE 2: bytes swapped, so
/// words go in memory order; INIT). update() collects bytes into words and
/// writes DIN, waiting at each 16-word block for the FIFO (DINIS, or not
/// BUSY). finish() writes NBLW (valid bits of the last word), the last word,
/// then DCAL, waits DCIS and reads HR0 to HR7 as big-endian words.
///
/// F2's HASH has no SHA-256 (MD5, SHA-1 only) and is refused.
///
/// shortcut: SHA-256 only (no SHA-1/224/384/512, MD5, HMAC), no DMA,
/// interrupts or context swap. Add them with the protocol that needs them.
#include <hal/crypto.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup hash_v1
/// @{

/// HASH as SHA-256.
/// @tparam G the instance (`mcu::hash`).
template <auto G>
struct hash_v1 {
  /// CR's ALGO for SHA-256: split bits (ALGO1 18, ALGO0 7), or the field at 17.
  static constexpr std::uint32_t algo = [] {
    if constexpr (detail::has_field<"hash", "cr", "algo0", G>) {
      return 1U << 18 | 1U << 7;
    } else if constexpr (detail::has_field<"hash", "cr", "algo", G>) {
      return detail::field_mask<"hash", "cr", "algo", G> == 1U << 7 ? 0U
                                                                    : 3U << 17;
    } else {
      return 0U;
    }
  }();
  static_assert(algo != 0,
                "hal: this HASH has no SHA-256 (F2: MD5, SHA-1 only)");

  static constexpr std::uint32_t init_bit = 1U << 2, bytes = 2U << 4,
                                 dcal  = 1U << 8;
  static constexpr std::uint32_t dinis = 1U, dcis = 1U << 1, busy = 1U << 3;

  /// A new digest.
  static void begin() {
    enable_clock<G>();
    pending = 0;
    count   = 0;
    words   = 0;
    set<"cr">(algo | bytes | init_bit);
  }

  /// More of the message.
  /// @return Error::timeout when the FIFO doesn't take a block.
  static auto update(std::span<std::byte const> in, milliseconds) -> result<> {
    for (auto b : in) {
      pending |= std::to_integer<std::uint32_t>(b) << (8 * count);
      if (++count == 4) {
        if (auto r = put(pending); !r) {
          return r;
        }
        pending = 0;
        count   = 0;
      }
    }
    return {};
  }

  /// The digest of everything since begin().
  /// @return the 32 bytes, Error::timeout.
  static auto finish(milliseconds) -> result<std::array<std::byte, 32>> {
    std::uint32_t const nblw = 8 * count; // 0: the last word is whole
    set<"str">(nblw);
    if (count != 0) {
      if (auto r = put(pending); !r) {
        return std::unexpected(r.error());
      }
    }
    set<"str">(nblw | dcal);
    if (auto r = detail::poll([] -> result<bool> {
          return (get<"sr">() & dcis) != 0;
        });
        !r) {
      return std::unexpected(r.error());
    }
    std::array<std::byte, 32> d{};
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      ((store(d, I, get<stdx::ct_string{"hr"} + detail::num<I>>())), ...);
    }(std::make_index_sequence<8>{});
    return d;
  }

private:
  static inline std::uint32_t pending =
    0; ///< Bytes not yet a word, little-endian.
  static inline unsigned      count = 0; ///< How many.
  static inline std::uint32_t words = 0; ///< Words written since begin().

  static auto put(std::uint32_t w) -> result<> {
    if (words % 16 == 0) {
      if (auto r = detail::poll([] -> result<bool> {
            auto const sr = get<"sr">();
            return (sr & dinis) != 0 or (sr & busy) == 0;
          });
          !r) {
        return r;
      }
    }
    set<"din">(w);
    ++words;
    return {};
  }

  static void
    store(std::array<std::byte, 32> &d, std::size_t i, std::uint32_t w) {
    for (std::size_t k = 0; k < 4; ++k) {
      d[4 * i + k] = static_cast<std::byte>(w >> (24 - 8 * k));
    }
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"hash", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"hash", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
