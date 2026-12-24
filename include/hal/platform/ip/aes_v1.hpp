#pragma once

/// @defgroup aes_v1 aes_v1
/// @ingroup ip
/// AES (TinyAES: F4, F7, G0, G4, H5, L0, L1, L4, L5, U0, U3, U5, WB, WBA, WL),
/// SAES (H5, H7R/S, N6, U3, U5, WBA) and F7's CRYP that is the same IP, as
/// a hal::aes_cipher: ECB, CBC, CTR, 128- or 256-bit keys (128 only where
/// KEYR4 is missing: L0, L1, L4's first AES), polled one block at a time.
///
/// run() writes the whole configuration each time: CR (KEYSIZE, CHMOD,
/// MODE, DATATYPE 2: bytes swapped, so DINR/DOUTR take the block's bytes in
/// memory order), the key from the copy key() kept, for ECB/CBC decryption
/// the key derivation (MODE 1, CCF) first, the IV, then each block through
/// DINR, CCF, DOUTR. The key and IV registers take big-endian words, the
/// first in the highest (KEYR3 or KEYR7, IVR3). CCF is in SR (cleared with
/// CR.CCFC) or ISR (cleared through ICR) by part; WRERR/RDERR give
/// Error::bus.
///
/// SAES draws on the RNG: run it first (hal::rng<mcu::rng>::init()); key()
/// waits for SAES to leave BUSY and gives Error::timeout when it doesn't.
///
/// shortcut: the key is kept in RAM (key()'s copy) and written each run; no
/// GCM/CCM, hardware or shared keys (KEYSEL), DMA, suspend or interrupts.
/// Add them with a protocol that needs them (TLS, secure boot).
#include <hal/crypto.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup aes_v1
/// @{

namespace aes_detail {
  /// Bytes b[i..i+3] as a big-endian word.
  inline auto be(std::span<std::byte const> b, std::size_t i) -> std::uint32_t {
    return std::to_integer<std::uint32_t>(b[i]) << 24 |
           std::to_integer<std::uint32_t>(b[i + 1]) << 16 |
           std::to_integer<std::uint32_t>(b[i + 2]) << 8 |
           std::to_integer<std::uint32_t>(b[i + 3]);
  }
} // namespace aes_detail

/// TinyAES and SAES.
/// @tparam G the instance (`mcu::aes`, `aes1`, `aes2`, `saes`, F7's `cryp`).
template <auto G>
struct aes_v1 {
  static_assert(detail::has_field<"aes", "cr", "mode", G>,
                "hal: not an AES (TinyAES layout)");

  static constexpr bool saes   = std::string_view{decltype(G)::name} == "saes";
  static constexpr bool key256 = detail::has_reg<"aes", "keyr4", G>;
  static constexpr bool icr    = detail::has_reg<"aes", "icr", G>;
  static constexpr bool isr    = detail::has_reg<"aes", "isr", G>;

  static constexpr std::uint32_t en = 1U, datatype_bytes = 2U << 1,
                                 ccfc = 1U << 7, keysize = 1U << 18;
  static constexpr std::uint32_t ccf = 1U, errs = 3U << 1, busy = 1U << 3;

  /// The key, 16 or 32 bytes (32 where KEYR4 exists).
  /// @return Error::denied for another size; Error::timeout when SAES stays
  /// busy (RNG not running).
  static auto key(std::span<std::byte const> k, milliseconds) -> result<> {
    if (k.size() != 16 and not(key256 and k.size() == 32)) {
      return std::unexpected(Error::denied);
    }
    enable_clock<G>();
    if constexpr (saes) {
      if (auto r = detail::poll([] -> result<bool> {
            return (get<"sr">() & busy) == 0;
          });
          !r) {
        return r;
      }
    }
    words = static_cast<unsigned>(k.size() / 4);
    for (unsigned i = 0; i < words; ++i) {
      kw[i] = aes_detail::be(k, 4 * i);
    }
    return {};
  }

  /// in through the cipher into out (out at least as long).
  /// @return Error::denied without a key, for a short out, or ECB/CBC not in
  /// 16-byte blocks; Error::bus on a read or write error; Error::timeout.
  static auto run(aes_mode                       m,
                  bool                           encrypt,
                  std::span<std::byte const, 16> iv,
                  std::span<std::byte const>     in,
                  std::span<std::byte>           out,
                  milliseconds) -> result<> {
    if (words == 0 or out.size() < in.size() or
        (m != aes_mode::ctr and in.size() % 16 != 0)) {
      return std::unexpected(Error::denied);
    }
    std::uint32_t const chmod = m == aes_mode::ecb   ? 0U
                                : m == aes_mode::cbc ? 1U
                                                     : 2U;
    std::uint32_t const base =
      (words == 8 ? keysize : 0U) | chmod << 5 | datatype_bytes;
    bool const derive = not encrypt and m != aes_mode::ctr;
    set<"cr">(base);
    write_key();
    if (derive) {
      set<"cr">(base | 1U << 3); // MODE 1: key derivation
      set<"cr">(base | 1U << 3 | en);
      if (auto r = wait(); !r) {
        return r;
      }
      set<"cr">(base | 2U << 3); // MODE 2: decrypt, EN off
    }
    std::uint32_t const cr = base | (derive ? 2U << 3 : 0U);
    if (m != aes_mode::ecb) {
      set<"ivr3">(aes_detail::be(iv, 0));
      set<"ivr2">(aes_detail::be(iv, 4));
      set<"ivr1">(aes_detail::be(iv, 8));
      set<"ivr0">(aes_detail::be(iv, 12));
    }
    set<"cr">(cr | en);
    for (std::size_t i = 0; i < in.size(); i += 16) {
      std::array<std::uint32_t, 4> blk{};
      auto const                   n = in.size() - i < 16 ? in.size() - i : 16;
      std::memcpy(blk.data(), in.data() + i, n); // CTR's last block zero-padded
      for (auto w : blk) {
        set<"dinr">(w);
      }
      if (auto r = wait(); !r) {
        set<"cr">(cr);
        return r;
      }
      for (auto &w : blk) {
        w = get<"doutr">();
      }
      std::memcpy(out.data() + i, blk.data(), n);
    }
    set<"cr">(cr); // EN off
    return {};
  }

private:
  static inline std::array<std::uint32_t, 8> kw{};
  static inline unsigned                     words = 0;

  /// KEYRn ascending (SAES wants KEYR0 first); KEYR3 or KEYR7 holds the key's
  /// first word.
  static void write_key() {
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      ((I < words
          ? set<stdx::ct_string{"keyr"} + detail::num<I>>(kw[words - 1 - I])
          : void()),
       ...);
    }(std::make_index_sequence<key256 ? 8 : 4>{});
  }

  /// CCF, then cleared; Error::bus on WRERR/RDERR.
  static auto wait() -> result<> {
    std::uint32_t sr = 0;
    auto const    r  = detail::poll([&] -> result<bool> {
      sr = get<"sr">();
      if ((sr & errs) != 0) {
        return std::unexpected(Error::bus);
      }
      if constexpr (isr) {
        return (get<"isr">() & ccf) != 0;
      } else {
        return (sr & ccf) != 0;
      }
    });
    if constexpr (icr) {
      set<"icr">(ccf);
    } else {
      set<"cr">(get<"cr">() | ccfc);
    }
    return r;
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"aes", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"aes", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
