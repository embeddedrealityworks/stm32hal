#pragma once

/// @defgroup cec_f1 cec_f1
/// @ingroup ip
/// HDMI-CEC on F100 (CFGR, OAR, PRES, ESR, CSR, TXD, RXD) as a polled
/// hal::cec_bus: a byte at a time through CSR's handshake. TSOM starts the
/// header, TEOM marks the last byte; TBTRF asks for the next byte, or says
/// the message is done after TEOM; RBTF a byte received (RSOM the first,
/// REOM the last). Software clears TBTRF, RBTF, TERR and RERR by writing 0.
///
/// shortcut: PRES gives a 50 us time quantum from PCLK1 (the CEC block's
/// clock), from the reference manual as remembered; check it with a scope
/// on the first board.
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
/// @addtogroup cec_f1
/// @{

/// @cond INTERNAL
namespace cec_f1_detail {
  /// CSR bits.
  constexpr std::uint32_t tsom = 1U << 0, teom = 1U << 1, terr = 1U << 2,
                          tbtrf = 1U << 3, rsom = 1U << 4, reom = 1U << 5,
                          rerr = 1U << 6, rbtf = 1U << 7;
  /// ESR: ACKE.
  constexpr std::uint32_t acke = 1U << 4;
} // namespace cec_f1_detail

/// @endcond

/// F100's HDMI-CEC.
/// @tparam G the instance (`mcu::cec`).
template <auto G>
struct cec_f1 {
  static_assert(detail::has_reg<"cec", "csr", G>,
                "hal: not an F1 CEC instance");
  static constexpr std::uint32_t pres = bus_hz<G> / 20000U - 1U; ///< 50 us.
  static_assert(pres <= 0x3FFFU, "hal: PCLK1 too fast for CEC_PRES");

  /// Clock on, time quantum, own logical address (0 to 14), on.
  static void init(std::uint8_t own_address) {
    enable_clock<G>();
    set<"cfgr">(0);
    set<"pres">(pres);
    set<"oar">(own_address & 0xFU);
    set<"csr">(0);
    set<"cfgr">(1U); // PE
    own = own_address;
  }

  /// A frame to `to` (15: broadcast), data with the opcode first.
  /// @return Error::nack (not acknowledged), Error::bus, Error::timeout.
  static auto send(std::uint8_t               to,
                   std::span<std::byte const> data,
                   milliseconds               t) -> result<> {
    using namespace cec_f1_detail;
    set<"txd">(std::uint32_t{own} << 4 | (to & 0xFU));
    set<"csr">(tsom | (data.empty() ? teom : 0U));
    auto const  expired = clock{}.deadline(t);
    std::size_t i       = 0;
    bool        last    = data.empty(); // TEOM given: the next TBTRF ends it
    while (true) {
      auto const csr = get<"csr">();
      if ((csr & terr) != 0) {
        auto const esr = get<"esr">();
        set<"csr">(0);
        return std::unexpected((esr & acke) != 0 ? Error::nack : Error::bus);
      }
      if ((csr & tbtrf) != 0) {
        if (last) {
          set<"csr">(0);
          return {};
        }
        set<"txd">(std::to_integer<std::uint32_t>(data[i++]));
        last = i == data.size();
        set<"csr">(last ? teom : 0U); // TBTRF written 0: send it
      }
      if (expired()) {
        set<"cfgr">(0); // PE off aborts
        set<"csr">(0);
        set<"cfgr">(1U);
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// The next frame to us (or broadcast), data into buffer (opcode first,
  /// bytes past its end dropped).
  /// @return the header and the bytes kept, Error::bus, Error::timeout.
  static auto receive(std::span<std::byte> buffer, milliseconds t)
    -> result<cec_frame> {
    using namespace cec_f1_detail;
    auto const expired = clock{}.deadline(t);
    cec_frame  f{};
    while (true) {
      auto const csr = get<"csr">();
      if ((csr & rerr) != 0) {
        set<"csr">(0);
        return std::unexpected(Error::bus);
      }
      if ((csr & rbtf) != 0) {
        auto const b = static_cast<std::uint8_t>(get<"rxd">());
        if ((csr & rsom) != 0) {
          f = {static_cast<std::uint8_t>(b >> 4),
               static_cast<std::uint8_t>(b & 0xFU), 0};
        } else if (f.length < buffer.size()) {
          buffer[f.length++] = static_cast<std::byte>(b);
        }
        set<"csr">(0); // RBTF cleared: the next byte
        if ((csr & reom) != 0) {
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
    detail::set_reg<"cec", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"cec", R>(G);
  }

  static inline std::uint8_t own = 0;
};

/// @}
} // namespace erworks::hal::ip
