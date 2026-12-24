#pragma once

/// @defgroup cec_v1 cec_v1
/// @ingroup ip
/// HDMI-CEC (F0, F3, F4x6, F7, G0, H5, H7: CR, CFGR, TXDR, RXDR, ISR) as a
/// polled hal::cec_bus. The hardware times the bits, arbitrates and retries
/// lost arbitration; the header byte goes first with TXSOM, TXEOM before the
/// last byte; ISR flags clear by writing 1.
///
/// The CEC clock (32.768 kHz: LSE, or HSI divided) is the application's.
/// CFGR is written whole with the own address as a bitmask at bits 30:16:
/// F0/F3's part data says a 4-bit OAR at 3:0, ST's CMSIS headers say 30:16.
///
/// shortcut: one own address, default signal-free times and error handling,
/// no listen mode; add them with the first bus that needs them.
#include <hal/cec.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup cec_v1
/// @{

/// @cond INTERNAL
namespace cec_detail {
  /// The register name prefix: "cec_" (F4, G0, H5...) or none.
  template <auto G>
  constexpr auto prefix() {
    if constexpr (detail::has_reg<"cec", "cec_isr", G>) {
      return stdx::ct_string{"cec_"};
    } else {
      return stdx::ct_string{""};
    }
  }

  /// CR: CECEN, TXSOM, TXEOM.
  constexpr std::uint32_t cecen = 1U << 0, txsom = 1U << 1, txeom = 1U << 2;
  /// ISR flags.
  constexpr std::uint32_t rxbr = 1U << 0, rxend = 1U << 1, rxovr = 1U << 2,
                          bre = 1U << 3, sbpe = 1U << 4, lbpe = 1U << 5,
                          rxacke = 1U << 6, arblst = 1U << 7, txbr = 1U << 8,
                          txend = 1U << 9, txudr = 1U << 10, txerr = 1U << 11,
                          txacke    = 1U << 12;
  constexpr std::uint32_t rx_errors = rxovr | bre | sbpe | lbpe,
                          tx_flags  = 0x1F80U;
} // namespace cec_detail

/// @endcond

/// HDMI-CEC.
/// @tparam G the instance (`mcu::cec`, F4/G0 `mcu::hdmi_cec`).
template <auto G>
struct cec_v1 {
  static constexpr auto pre = cec_detail::prefix<G>();
  static_assert(detail::has_reg<"cec", pre + stdx::ct_string{"isr"}, G>,
                "hal: not a CEC instance");

  /// Clock on, own logical address (0 to 14), on.
  static void init(std::uint8_t own_address) {
    enable_clock<G>();
    set<"cr">(0); // CFGR is written with CEC off
    set<"cfgr">(1U << (16 + (own_address & 0xFU)));
    set<"isr">(~0U);
    set<"cr">(cec_detail::cecen);
    own = own_address;
  }

  /// A frame to `to` (15: broadcast), data with the opcode first.
  /// @return Error::nack (not acknowledged, or a broadcast refused),
  /// Error::bus (underrun, bit errors), Error::timeout.
  static auto send(std::uint8_t               to,
                   std::span<std::byte const> data,
                   milliseconds               t) -> result<> {
    using namespace cec_detail;
    set<"isr">(tx_flags);
    set<"txdr">(std::uint32_t{own} << 4 | (to & 0xFU));
    set<"cr">(cecen | txsom | (data.empty() ? txeom : 0U));
    auto const  expired = clock{}.deadline(t);
    std::size_t i       = 0;
    while (true) {
      auto const isr = get<"isr">();
      if ((isr & txacke) != 0) {
        set<"isr">(tx_flags);
        return std::unexpected(Error::nack);
      }
      if ((isr & (txerr | txudr)) != 0) {
        set<"isr">(tx_flags);
        return std::unexpected(Error::bus);
      }
      if ((isr & txend) != 0) {
        set<"isr">(tx_flags);
        return {};
      }
      if ((isr & arblst) != 0) {
        set<"isr">(
          arblst); // TXSOM stays: the hardware sends again when the bus is free
      }
      if ((isr & txbr) != 0 and i < data.size()) {
        set<"isr">(txbr);
        if (i + 1 == data.size()) {
          set<"cr">(cecen | txeom);
        }
        set<"txdr">(std::to_integer<std::uint32_t>(data[i++]));
      }
      if (expired()) {
        set<"cr">(0); // the only way to abort a message
        set<"cr">(cecen);
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// The next frame to us (or broadcast): data into buffer (opcode first,
  /// bytes past its end dropped).
  /// @return the header and the bytes kept, Error::bus (bit errors,
  /// overrun), Error::timeout.
  static auto receive(std::span<std::byte> buffer, milliseconds t)
    -> result<cec_frame> {
    using namespace cec_detail;
    auto const expired = clock{}.deadline(t);
    cec_frame  f{};
    bool       header = true;
    while (true) {
      auto const isr = get<"isr">();
      if ((isr & rx_errors) != 0) {
        set<"isr">(rx_errors | rxbr | rxend | rxacke);
        return std::unexpected(Error::bus);
      }
      if ((isr & rxbr) != 0) {
        auto const b = static_cast<std::uint8_t>(get<"rxdr">());
        if (header) {
          f.from = static_cast<std::uint8_t>(b >> 4);
          f.to   = static_cast<std::uint8_t>(b & 0xFU);
          header = false;
        } else if (f.length < buffer.size()) {
          buffer[f.length++] = static_cast<std::byte>(b);
        }
        set<"isr">(rxbr | (isr & rxend));
        if ((isr & rxend) != 0) {
          return f;
        }
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"cec", pre + R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"cec", pre + R>(G);
  }

  static inline std::uint8_t own = 0;
};

/// @}
} // namespace erworks::hal::ip
