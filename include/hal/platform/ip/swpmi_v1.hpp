#pragma once

/// @defgroup swpmi_v1 swpmi_v1
/// @ingroup ip
/// SWPMI (L4, H7) as a polled hal::swp_link: the SWP master with its
/// SWPMI_IO transceiver. No software buffer mode: a frame goes out as 32-bit
/// words, the first holding the byte count and the first three bytes; TCF
/// says it went. A frame comes in a word at a time (RXNE), RXBFF at its end
/// with RFL bytes; RXBERF is a bad CRC.
///
/// The bit rate comes from the kernel clock (PCLK1, the reset choice):
/// rate = kernel / (4 x (BR + 2)). The transceiver works in class B (3 V)
/// unless ClassB is false (class C, 1.8 V).
///
/// shortcut: no DMA or multi-buffer modes, no suspend or resume handling
/// (SRF, SUSP); deactivate() just clears SWPACT. Add them with the first
/// UICC session that needs low power.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/swp.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup swpmi_v1
/// @{

/// @cond INTERNAL
namespace swpmi_detail {
  /// CR: SWPACT, DEACT, SWPTEN (H7's transceiver enable).
  constexpr std::uint32_t swpact = 1U << 5, swpten = 1U << 11;
  /// ISR flags (ICR clears the same bits).
  constexpr std::uint32_t rxbff = 1U << 0, rxberf = 1U << 2, rxovrf = 1U << 3,
                          txunrf = 1U << 4, rxne = 1U << 5, txe = 1U << 6,
                          tcf = 1U << 7, rdyf = 1U << 11;

  /// BR for a bit rate: kernel / (4 x (BR + 2)), rounded; -1 if under 2 counts.
  constexpr auto br(std::uint32_t hz, std::uint32_t rate) -> int {
    return static_cast<int>((hz + 2 * rate) / (4 * rate)) - 2;
  }
} // namespace swpmi_detail

/// @endcond

/// SWPMI.
/// @tparam G the instance (`mcu::swpmi1`, H7 `mcu::swpmi`).
/// @tparam BitRate bits per second (100 kbit/s to 2 Mbit/s).
/// @tparam ClassB the transceiver's supply class: B (3 V) or C (1.8 V).
template <auto G, std::uint32_t BitRate = 1'000'000, bool ClassB = true>
struct swpmi_v1 {
  static_assert(detail::has_reg<"swpmi", "rfl", G>,
                "hal: not an SWPMI instance");
  static constexpr std::uint32_t kernel = kernel_hz<G>;
  static constexpr int           br     = swpmi_detail::br(kernel, BitRate);
  static constexpr int           br_max =
    detail::has_field<"swpmi", "cr", "swpten", G> ? 255 : 63;
  static_assert(br >= 0 and br <= br_max,
                "hal: SWPMI bit rate out of reach of the kernel clock");
  static constexpr std::uint32_t rate =
    kernel / (4U * static_cast<std::uint32_t>(br + 2)); ///< The real bit rate.
  static_assert((rate > BitRate ? rate - BitRate : BitRate - rate) * 100 <=
                  3 * BitRate,
                "hal: no BR makes this SWPMI bit rate within 3%");
  /// The transceiver has an enable and a ready flag (H7).
  static constexpr bool ten = detail::has_field<"swpmi", "cr", "swpten", G>;

  /// Clock, bit rate, transceiver class, transceiver on (and ready), SWPACT.
  /// @return Error::timeout if the transceiver never got ready.
  static auto activate(milliseconds t) -> result<> {
    using namespace swpmi_detail;
    enable_clock<G>();
    set<"cr">(0);
    set<"brr">(static_cast<std::uint32_t>(br));
    if constexpr (detail::has_reg<"swpmi", "or", G>) {
      set<"or">(ClassB ? 1U << 1
                       : 0U); // SWP_CLASS; SWP_TBYP 0: the internal transceiver
    }
    set<"icr">(0xFFFU);
    if constexpr (ten) {
      set<"cr">(swpten);
      auto const expired = clock{}.deadline(t);
      while ((get<"isr">() & rdyf) == 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
    }
    set<"cr">((ten ? swpten : 0U) | swpact);
    return {};
  }

  /// One frame of 1 to 30 bytes.
  /// @return Error::denied (empty or too long), Error::bus (underrun),
  /// Error::timeout.
  static auto send(std::span<std::byte const> frame, milliseconds t)
    -> result<> {
    using namespace swpmi_detail;
    if (frame.empty() or frame.size() > swp_frame_max) {
      return std::unexpected(Error::denied);
    }
    set<"icr">(tcf | txunrf);
    // Byte 0 of the first word is the count, then the frame.
    auto const total = frame.size() + 1;
    auto const byte  = [&](std::size_t i) -> std::uint32_t {
      return i == 0 ? static_cast<std::uint32_t>(frame.size())
                    : std::to_integer<std::uint32_t>(frame[i - 1]);
    };
    auto const  expired = clock{}.deadline(t);
    std::size_t at      = 0;
    while (true) {
      auto const isr = get<"isr">();
      if ((isr & txunrf) != 0) {
        set<"icr">(txunrf);
        return std::unexpected(Error::bus);
      }
      if ((isr & tcf) != 0) {
        set<"icr">(tcf);
        return {};
      }
      if ((isr & txe) != 0 and at < total) {
        std::uint32_t w = 0;
        for (std::size_t k = 0; k < 4 and at < total; ++k) {
          w |= byte(at++) << (8 * k);
        }
        set<"tdr">(w);
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// The next frame into buffer (bytes past its end dropped).
  /// @return the frame's length, Error::crc, Error::overrun, Error::timeout.
  static auto receive(std::span<std::byte> buffer, milliseconds t)
    -> result<std::size_t> {
    using namespace swpmi_detail;
    auto const  expired = clock{}.deadline(t);
    std::size_t at      = 0;
    while (true) {
      auto const isr = get<"isr">();
      if ((isr & rxberf) != 0) {
        set<"icr">(rxberf | rxbff);
        return std::unexpected(Error::crc);
      }
      if ((isr & rxovrf) != 0) {
        set<"icr">(rxovrf | rxbff);
        return std::unexpected(Error::overrun);
      }
      if ((isr & rxne) != 0) {
        auto const w = get<"rdr">();
        for (std::size_t k = 0; k < 4; ++k, ++at) {
          if (at < buffer.size()) {
            buffer[at] = static_cast<std::byte>(w >> (8 * k));
          }
        }
      } else if ((isr & rxbff) != 0) {
        auto const n = static_cast<std::size_t>(get<"rfl">() & 0x1FU);
        set<"icr">(rxbff); // frees the receiver for the next frame
        return n;
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// SWPACT (and the transceiver) off: the bus goes deactivated.
  static void deactivate() {
    set<"cr">(0);
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"swpmi", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"swpmi", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
