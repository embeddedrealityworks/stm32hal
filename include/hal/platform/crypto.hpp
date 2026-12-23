#pragma once

/// @defgroup crypto Crypto
/// AES, a hal::aes_cipher: ip::aes_v1 on AES and SAES (and F7's CRYP of
/// that layout), ip::cryp_v1 on the FIFO CRYP (F2, F4, F7, H7, N6); SHA-256
/// on HASH (ip::hash_v1), a hal::hash_unit; ECDSA P-256 verification on PKA
/// (ip::pka_v1), a hal::ecdsa_verifier; OTFDEC (ip::otfdec_v1), a
/// hal::memory_decryptor:
///
/// @code
/// using aes = hal::aes<mcu::aes>;
/// aes::key(key, 1 * ms);
/// aes::run(hal::aes_mode::cbc, true, iv, plain, cipher, 10 * ms);
///
/// using sha = hal::sha256<mcu::hash>;
/// sha::begin();
/// sha::update(message, 10 * ms);
/// auto digest = sha::finish(1 * ms);
/// @endcode
#include <hal/crypto.hpp>
#include <hal/platform/ip/aes_v1.hpp>
#include <hal/platform/ip/cryp_v1.hpp>
#include <hal/platform/ip/hash_v1.hpp>
#include <hal/platform/ip/otfdec_v1.hpp>
#include <hal/platform/ip/pka_v1.hpp>

namespace erworks::hal {
/// @addtogroup crypto
/// @{

namespace detail {
  template <auto G>
  auto select_aes() {
    if constexpr (has_field<"cryp", "cr", "crypen", G>) {
      return ip::cryp_v1<G>{};
    } else {
      return ip::aes_v1<G>{};
    }
  }
} // namespace detail

/// AES.
/// @tparam G the instance (`mcu::aes`, `aes1`, `aes2`, `saes`, `cryp`).
template <auto G>
struct aes : decltype(detail::select_aes<G>()) {};

/// On-the-fly decryption on OTFDEC.
/// @tparam G the instance (`mcu::otfdec1`, `mcu::otfdec2`).
template <auto G>
struct otfdec : ip::otfdec_v1<G> {};

/// ECDSA P-256 verification on PKA.
/// @tparam G the instance (`mcu::pka`).
template <auto G>
struct ecdsa : ip::pka_v1<G> {};

/// SHA-256 on HASH.
/// @tparam G the instance (`mcu::hash`).
template <auto G>
struct sha256 : ip::hash_v1<G> {};

/// @}
} // namespace erworks::hal
