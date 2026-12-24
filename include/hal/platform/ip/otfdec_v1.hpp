#pragma once

/// @defgroup otfdec_v1 otfdec_v1
/// @ingroup ip
/// OTFDEC as a hal::memory_decryptor: four regions of the OCTOSPI memory
/// map read back AES-128-CTR decrypted. After ST's HAL
/// (HAL_OTFDEC_RegionSetMode, RegionSetKey, RegionConfig):
///
/// region(n, r): REG_EN cleared (a key is only taken with the region off),
/// MODE 2 (instruction and data reads), KEYR0-3, the 8-bit KEYCRC the unit
/// computes checked against ST's CRC of the key, NONCER0-1, start, end,
/// VERSION, REG_EN; with r.lock, CONFIGLOCK and KEYLOCK.
///
/// H7's part data has no OTFDEC clock enable: there the unit is clocked
/// with the OCTOSPI it sits behind, so enable that first.
///
/// shortcut: no enciphering mode (CR.ENC, writing encrypted images through
/// the unit), the proprietary-cipher mode, privilege setup or the
/// security-error interrupts; add them when a board writes its external
/// flash on the chip.
#include <hal/crypto.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup otfdec_v1
/// @{

/// ST's key CRC (HAL_OTFDEC_KeyCRCComputation): CRC-8, polynomial 7, over
/// the key words with strobes; what the unit shows in KEYCRC.
constexpr auto otfdec_key_crc(std::array<std::uint32_t, 4> const &key)
  -> std::uint8_t {
  constexpr std::array<std::uint32_t, 4> strobe{0xAA55'AA55U, 0x3U, 0x18U,
                                                0xC0U};
  std::uint8_t                           crc = 0;
  for (std::size_t j = 0; j < 4; ++j) {
    auto v = key[j] ^ (j == 0 ? strobe[0]
                              : strobe[j] << 24 | std::uint32_t{crc} << 16 |
                                  strobe[j] << 8 | crc);
    crc    = 0;
    for (int i = 0; i < 32; ++i) {
      auto const k = ((crc >> 7) ^ (v >> (31 - i))) & 1U;
      crc          = static_cast<std::uint8_t>(crc << 1);
      if (k != 0) {
        crc ^= 0x7U;
      }
    }
    crc ^= 0x55U;
  }
  return crc;
}

/// OTFDEC.
/// @tparam G the instance (`mcu::otfdec1`, `mcu::otfdec2`).
template <auto G>
struct otfdec_v1 {
  static constexpr std::uint32_t reg_en = 1U, configlock = 1U << 1,
                                 keylock = 1U << 2, mode_all = 2U << 4;

  /// Region n (0-3) decrypts reads of r.start..r.end.
  /// @return Error::denied for a locked region or n > 3; Error::crc for a key
  /// the unit took differently.
  static auto region(std::uint8_t n, decrypt_region const &r) -> result<> {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } // H7: no OTFDEC enable in the part data
    return each(n, [&]<std::size_t I> -> result<> {
      auto const cfg = get<I, "cfgr">();
      if ((cfg & (configlock | keylock)) != 0) {
        return std::unexpected(Error::denied);
      }
      set<I, "cfgr">((cfg & ~(reg_en | 0x30U)) | mode_all);
      set<I, "keyr0">(r.key[0]);
      set<I, "keyr1">(r.key[1]);
      set<I, "keyr2">(r.key[2]);
      set<I, "keyr3">(r.key[3]);
      if ((get<I, "cfgr">() >> 8 & 0xFFU) != otfdec_key_crc(r.key)) {
        return std::unexpected(Error::crc);
      }
      set<I, "noncer0">(r.nonce[0]);
      set<I, "noncer1">(r.nonce[1]);
      set<I, "startaddr">(r.start);
      set<I, "endaddr">(r.end);
      auto const on =
        (get<I, "cfgr">() & 0xFFU) | std::uint32_t{r.version} << 16 | reg_en;
      set<I, "cfgr">(on);
      if (r.lock) {
        set<I, "cfgr">(on | configlock | keylock);
      }
      return {};
    });
  }

  /// Region n reads back raw (a locked region stays on).
  static void disable(std::uint8_t n) {
    static_cast<void>(each(n, []<std::size_t I> -> result<> {
      set<I, "cfgr">(get<I, "cfgr">() & ~reg_en);
      return {};
    }));
  }

private:
  template <typename F>
  static auto each(std::uint8_t n, F f) -> result<> {
    return [&]<std::size_t... I>(std::index_sequence<I...>) {
      result<> r = std::unexpected(Error::denied);
      static_cast<void>(
        ((n == I ? (r = f.template operator()<I>(), true) : false) || ...));
      return r;
    }(std::make_index_sequence<4>{});
  }

  template <std::size_t I, stdx::ct_string R>
  static constexpr auto name = stdx::ct_string{"r"} + detail::num<I + 1> + R;

  template <std::size_t I, stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"otfdec", name<I, R>>(G, v);
  }

  template <std::size_t I, stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"otfdec", name<I, R>>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
