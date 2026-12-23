#pragma once

/// @defgroup pka_v1 pka_v1
/// @ingroup ip
/// PKA as an ECDSA P-256 hal::ecdsa_verifier (mode 0x26), polled, after ST's
/// HAL (HAL_PKA_ECDSAVerif):
///
/// - init(): EN written until it reads back (the RAM erase), on the newer
///   PKA (H5, H7R/S, N6, U3, U5, WBA: SR.INITOK) INITOK waited for, flags
///   cleared. The newer PKA draws on the RNG: run hal::rng first.
/// - verify(): the curve (bit sizes, |a| = 3 with sign 1, p, G, n), the
///   public key, r, s and the hash into the PKA RAM (base + 0x400), each
///   operand least significant word first, followed by one zero word (older:
///   L5, WB, WL) or two (newer); MODE, START; PROCENDF; the result word is
///   0 (older) or 0xD60D (newer) for a valid signature.
///
/// The RAM offsets are the CMSIS device headers' PKA_ECDSA_VERIF_* (ST's
/// cmsis_device_*): one table for the newer PKA, one for the older.
///
/// shortcut: verification over P-256 only; no signing, RSA, other curves,
/// interrupts or the RNG seed-error recovery the HAL does before init.
#include <hal/crypto.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup pka_v1
/// @{

/// ECDSA verification's PKA RAM offsets (bytes from the PKA base).
struct pka_ecdsa_map {
  std::uint32_t order_bits, mod_bits, a_sign, a, p, gx, gy, qx, qy, r, s, e, n, result;
};
/// L5, WB, WL.
inline constexpr pka_ecdsa_map pka_old{0x404, 0x4B4, 0x45C, 0x460, 0x4B8, 0x5E8, 0x63C,
                                       0xF40, 0xF94, 0x1098, 0xA44, 0xFE8, 0xD5C, 0x5B0};
/// H5, H7R/S, N6, U3, U5, WBA.
inline constexpr pka_ecdsa_map pka_new{0x408, 0x4C8, 0x468, 0x470, 0x4D0, 0x678, 0x6D0,
                                       0x12F8, 0x1350, 0x10E0, 0xC68, 0x13A8, 0x1088, 0x5D0};

/// NIST P-256 (SEC 2 secp256r1), big-endian.
namespace p256 {
  /// @addtogroup pka_v1
  /// @{
  inline constexpr std::array<std::uint8_t, 32> p{0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
                                                  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff,
                                                  0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  inline constexpr std::array<std::uint8_t, 32> n{0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff,
                                                  0xff, 0xff, 0xff, 0xff, 0xff, 0xbc, 0xe6, 0xfa, 0xad, 0xa7, 0x17,
                                                  0x9e, 0x84, 0xf3, 0xb9, 0xca, 0xc2, 0xfc, 0x63, 0x25, 0x51};
  inline constexpr std::array<std::uint8_t, 32> gx{0x6b, 0x17, 0xd1, 0xf2, 0xe1, 0x2c, 0x42, 0x47, 0xf8, 0xbc, 0xe6,
                                                   0xe5, 0x63, 0xa4, 0x40, 0xf2, 0x77, 0x03, 0x7d, 0x81, 0x2d, 0xeb,
                                                   0x33, 0xa0, 0xf4, 0xa1, 0x39, 0x45, 0xd8, 0x98, 0xc2, 0x96};
  inline constexpr std::array<std::uint8_t, 32> gy{0x4f, 0xe3, 0x42, 0xe2, 0xfe, 0x1a, 0x7f, 0x9b, 0x8e, 0xe7, 0xeb,
                                                   0x4a, 0x7c, 0x0f, 0x9e, 0x16, 0x2b, 0xce, 0x33, 0x57, 0x6b, 0x31,
                                                   0x5e, 0xce, 0xcb, 0xb6, 0x40, 0x68, 0x37, 0xbf, 0x51, 0xf5};
  /// |a|: a = -3.
  inline constexpr std::array<std::uint8_t, 32> abs_a = [] {
    std::array<std::uint8_t, 32> a{};
    a[31] = 3;
    return a;
  }();
  /// @}
} // namespace p256

/// PKA.
/// @tparam G the instance (`mcu::pka`).
/// @tparam Mem PKA RAM access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct pka_v1 {
  static_assert(detail::has_field<"pka", "cr", "mode", G>, "hal: not a PKA with CR.MODE (WB0x's is another IP)");

  /// The newer PKA: INITOK, two zero words after each operand, 0xD60D for valid.
  static constexpr bool          newer = detail::has_field<"pka", "sr", "initok", G>;
  static constexpr pka_ecdsa_map map   = newer ? pka_new : pka_old;
  static constexpr std::uint32_t valid = newer ? 0xD60DU : 0U;
  static constexpr std::uint32_t mode  = 0x26; ///< ECDSA verification.

  static constexpr std::uint32_t en = 1U, start = 1U << 1, initok = 1U, procend = 1U << 17;
  static constexpr std::uint32_t errors = 1U << 19 | 1U << 20 | (detail::has_field<"pka", "sr", "operrf", G> ? 1U << 21 : 0U);
  /// CR bits a new operation sets: MODE and the interrupt enables cleared.
  static constexpr std::uint32_t cr_op = 0x3FU << 8 | 1U << 17 | 1U << 19 | 1U << 20 | 1U << 21;

  /// Clock, EN through the RAM erase, INITOK (newer), flags cleared.
  /// @return Error::timeout.
  static auto init(milliseconds) -> result<> {
    enable_clock<G>();
    if (auto r = detail::poll([] -> result<bool> {
          set<"cr">(en);
          return (get<"cr">() & en) != 0;
        });
        !r) {
      return r;
    }
    if constexpr (newer) {
      if (auto r = detail::poll([] -> result<bool> { return (get<"sr">() & initok) != 0; }); !r) {
        return r;
      }
    }
    set<"clrfr">(procend | errors);
    return {};
  }

  /// Whether sig is a valid P-256 signature by key over hash.
  /// @return true or false; Error::bus on a PKA RAM, address or operation error; Error::timeout.
  static auto verify(std::span<std::byte const, 32> hash, p256_public_key const &key, p256_signature const &sig,
                     milliseconds) -> result<bool> {
    ram(map.order_bits, 256);
    ram(map.mod_bits, 256);
    ram(map.a_sign, 1);
    operand(map.a, p256::abs_a);
    operand(map.p, p256::p);
    operand(map.gx, p256::gx);
    operand(map.gy, p256::gy);
    operand(map.qx, key.x);
    operand(map.qy, key.y);
    operand(map.r, sig.r);
    operand(map.s, sig.s);
    operand(map.e, hash);
    operand(map.n, p256::n);

    set<"cr">((get<"cr">() & ~cr_op) | mode << 8);
    set<"cr">(get<"cr">() | start);
    std::uint32_t sr = 0;
    auto const    r  = detail::poll([&] -> result<bool> {
      sr = get<"sr">();
      return (sr & (procend | errors)) != 0;
    });
    set<"clrfr">(procend | errors);
    if (!r) {
      return std::unexpected(r.error());
    }
    if ((sr & errors) != 0) {
      return std::unexpected(Error::bus);
    }
    return Mem::load(base + map.result) == valid;
  }

private:
  static constexpr std::uintptr_t base = detail::reg_address<"pka", "cr">(G);

  static void ram(std::uint32_t at, std::uint32_t v) { Mem::store(base + at, v); }

  /// 32 big-endian bytes, least significant word first, then the zero end word(s).
  template <typename B>
  static void operand(std::uint32_t at, std::span<B const, 32> b) {
    for (std::uint32_t i = 0; i < 8; ++i) {
      auto const     k = 28 - 4 * i;
      auto const byte = [&](std::uint32_t j) { return static_cast<std::uint32_t>(b[j]); };
      ram(at + 4 * i, byte(k) << 24 | byte(k + 1) << 16 | byte(k + 2) << 8 | byte(k + 3));
    }
    ram(at + 32, 0);
    if constexpr (newer) {
      ram(at + 36, 0);
    }
  }
  template <typename B>
  static void operand(std::uint32_t at, std::array<B, 32> const &b) {
    operand(at, std::span<B const, 32>{b});
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"pka", R>(G, v);
  }
  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"pka", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
