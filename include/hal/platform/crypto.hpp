#pragma once

/// @file
/// AES, a hal::aes_cipher: ip::aes_v1 on AES and SAES (and F7's CRYP of
/// that layout), ip::cryp_v1 on the FIFO CRYP (F2, F4, F7, H7, N6):
///
/// @code
/// using aes = hal::aes<mcu::aes>;
/// aes::key(key, 1 * ms);
/// aes::run(hal::aes_mode::cbc, true, iv, plain, cipher, 10 * ms);
/// @endcode
#include <hal/crypto.hpp>
#include <hal/platform/ip/aes_v1.hpp>
#include <hal/platform/ip/cryp_v1.hpp>

namespace erworks::hal {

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

} // namespace erworks::hal
