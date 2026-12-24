#pragma once

/// @defgroup cryp_v1 cryp_v1
/// @ingroup ip
/// CRYP (F2, F4, F7, H7, N6) as a hal::aes_cipher: AES ECB, CBC, CTR with
/// 128- or 256-bit keys, polled through its FIFOs.
///
/// run() writes the whole configuration each time: the key (big-endian
/// words; a 128-bit key in K2LR to K3RR, 256 from K0LR), for ECB/CBC
/// decryption the key preparation (ALGOMODE 7, wait BUSY) first, CR
/// (ALGOMODE 4/5/6, ALGODIR, DATATYPE 2: bytes swapped, KEYSIZE), the IV
/// (IV0LR first), FFLUSH, CRYPEN, then each block: four words in when IFNF,
/// four out when OFNE.
///
/// shortcut: the key is kept in RAM and written each run; no DES/TDES,
/// GCM/CCM, DMA or interrupts. Add them with a protocol that needs them.
#include <hal/crypto.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/aes_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup cryp_v1
/// @{

/// CRYP.
/// @tparam G the instance (`mcu::cryp`).
template <auto G>
struct cryp_v1 {
  static_assert(detail::has_field<"cryp", "cr", "crypen", G>,
                "hal: not a CRYP (FIFO layout)");

  /// Data registers: DIN/DOUT, or DINR/DOUTR (N6, H7's later).
  static constexpr auto din = [] {
    if constexpr (detail::has_reg<"cryp", "din", G>) {
      return stdx::ct_string{"din"};
    } else {
      return stdx::ct_string{"dinr"};
    }
  }();
  static constexpr auto dout = [] {
    if constexpr (detail::has_reg<"cryp", "dout", G>) {
      return stdx::ct_string{"dout"};
    } else {
      return stdx::ct_string{"doutr"};
    }
  }();

  static constexpr std::uint32_t crypen = 1U << 15, fflush = 1U << 14,
                                 decrypt = 1U << 2, bytes = 2U << 6;
  static constexpr std::uint32_t ifnf = 1U << 1, ofne = 1U << 2, busy = 1U << 4;

  /// The key, 16 or 32 bytes.
  /// @return Error::denied for another size.
  static auto key(std::span<std::byte const> k, milliseconds) -> result<> {
    if (k.size() != 16 and k.size() != 32) {
      return std::unexpected(Error::denied);
    }
    enable_clock<G>();
    words = static_cast<unsigned>(k.size() / 4);
    for (unsigned i = 0; i < words; ++i) {
      kw[i] = aes_detail::be(k, 4 * i);
    }
    return {};
  }

  /// in through the cipher into out (out at least as long).
  /// @return Error::denied without a key, for a short out, or ECB/CBC not in
  /// 16-byte blocks; Error::timeout.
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
    std::uint32_t const algo   = m == aes_mode::ecb   ? 4U
                                 : m == aes_mode::cbc ? 5U
                                                      : 6U;
    std::uint32_t const ks     = words == 8 ? 2U << 8 : 0U;
    bool const          derive = not encrypt and m != aes_mode::ctr;
    set<"cr">(0);
    write_key();
    if (derive) {
      set<"cr">(ks | bytes | 7U << 3 | decrypt | crypen); // key preparation
      if (auto r = detail::poll([] -> result<bool> {
            return (get<"sr">() & busy) == 0;
          });
          !r) {
        set<"cr">(0);
        return r;
      }
    }
    std::uint32_t const cr = ks | bytes | algo << 3 | (encrypt ? 0U : decrypt);
    set<"cr">(cr);
    if (m != aes_mode::ecb) {
      set<"iv0lr">(aes_detail::be(iv, 0));
      set<"iv0rr">(aes_detail::be(iv, 4));
      set<"iv1lr">(aes_detail::be(iv, 8));
      set<"iv1rr">(aes_detail::be(iv, 12));
    }
    set<"cr">(cr | fflush);
    set<"cr">(cr | crypen);
    for (std::size_t i = 0; i < in.size(); i += 16) {
      std::array<std::uint32_t, 4> blk{};
      auto const                   n = in.size() - i < 16 ? in.size() - i : 16;
      std::memcpy(blk.data(), in.data() + i, n);
      for (auto w : blk) {
        if (auto r = until(ifnf); !r) {
          set<"cr">(cr);
          return r;
        }
        set<din>(w);
      }
      for (auto &w : blk) {
        if (auto r = until(ofne); !r) {
          set<"cr">(cr);
          return r;
        }
        w = get<dout>();
      }
      std::memcpy(out.data() + i, blk.data(), n);
    }
    set<"cr">(cr); // CRYPEN off
    return {};
  }

private:
  static inline std::array<std::uint32_t, 8> kw{};
  static inline unsigned                     words = 0;

  /// K0LR..K3RR in order; a 128-bit key from K2LR.
  static void write_key() {
    unsigned const first = 8 - words;
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      ((I >= first
          ? set<stdx::ct_string{"k"} + detail::num<I / 2> +
                stdx::ct_string{I % 2 == 0 ? "lr" : "rr"}>(kw[I - first])
          : void()),
       ...);
    }(std::make_index_sequence<8>{});
  }

  static auto until(std::uint32_t flag) -> result<> {
    return detail::poll([=] -> result<bool> {
      return (get<"sr">() & flag) != 0;
    });
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"cryp", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"cryp", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
