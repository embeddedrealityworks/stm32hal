#pragma once

/// @defgroup usb_host_transfers usb_host_transfers
/// @ingroup ip
/// What the USB host drivers (otg_host_v1, usb_drd_host_v1) share: control and
/// data transfers, cut into packets. The driver moves one packet at a time.
#include <hal/platform/time.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup usb_host_transfers
/// @{

/// One transaction with the device.
struct usb_host_packet {
  /// What it is sent as; data moves with the endpoint's direction.
  enum pid_t : std::uint8_t { data0, data1, setup };

  std::uint8_t            address; ///< The device's.
  std::uint8_t            ep;      ///< The endpoint's, 0x80 set for IN.
  usb_ep_type             type;    ///< As in its descriptor.
  pid_t                   pid;     ///< DATA0, DATA1 or SETUP.
  std::uint16_t           max;     ///< The endpoint's packet size.
  std::span<std::uint8_t> data;    ///< To send, or room for what comes.

  /// From the device?
  [[nodiscard]] constexpr auto in() const -> bool {
    return (ep & 0x80U) != 0;
  }

  /// At most one a frame: interrupt and isochronous.
  [[nodiscard]] constexpr auto periodic() const -> bool {
    return type == usb_ep_type::interrupt or type == usb_ep_type::iso;
  }
};

/// Transfers of a hal::usb_host_controller.
/// @tparam Port the driver. Its `packet(usb_host_packet const &, late)` moves
/// one and gives its bytes, or Error::denied (stalled), nack (busy, or late),
/// timeout (no answer), overrun (more than fits) or bus (garbled).
template <typename Port>
struct usb_host_transfers {
  /// The largest packet; shortcut: bigger isochronous ones need more FIFO.
  static constexpr std::uint16_t largest = 256;

  /// An endpoint's packet size, from DATA0. Ignored when 0 or above largest.
  /// @param ep its address, 0x80 set for IN; 0 is EP0 both ways.
  /// @param max wMaxPacketSize, for EP0 bMaxPacketSize0.
  static void open(std::uint8_t ep, std::uint16_t max) {
    if (max == 0 or max > largest) {
      return;
    }
    if ((ep & 0xFU) == 0) {
      size[0] = size[1] = max;
      return;
    }
    size[index(ep)]  = max;
    data1           &= ~(1U << index(ep));
  }

  /// A control transfer.
  /// @param addr the device's address.
  /// @param setup the SETUP packet; its wLength is at most data.size().
  /// @param data the data stage, in the direction that setup tells.
  /// @param t for all of it.
  /// @return the bytes of the data stage, or why not: Error::denied (stalled,
  /// or data too small), Error::nack (the device was still busy after t),
  /// Error::timeout (no answer), Error::overrun (longer packets than open()
  /// was told), Error::bus.
  static auto control(std::uint8_t                     addr,
                      std::span<std::uint8_t const, 8> setup,
                      std::span<std::uint8_t>          data,
                      milliseconds t) -> result<std::size_t> {
    std::size_t const length = setup[6] | setup[7] << 8U;
    if (length > data.size()) {
      return std::unexpected(Error::denied);
    }
    auto const                  late = clock{}.deadline(t);
    std::array<std::uint8_t, 8> request{};
    std::ranges::copy(setup, request.begin());
    if (auto const r = attempt({.address = addr,
                                .ep      = 0,
                                .type    = usb_ep_type::control,
                                .pid     = usb_host_packet::setup,
                                .max     = size[0],
                                .data    = request},
                               late);
        not r) {
      return r;
    }
    data1              |= 0b11U; // both stages start with DATA1
    bool const to_host  = length != 0 and (setup[0] & 0x80U) != 0;
    auto       moved    = result<std::size_t>{0};
    if (length != 0) {
      moved = move(addr, to_host ? 0x80 : 0, usb_ep_type::control,
                   data.first(length), late);
      if (not moved) {
        return moved;
      }
    }
    // The status stage: an empty packet the other way, still at DATA1.
    if (auto const r =
          move(addr, to_host ? 0 : 0x80, usb_ep_type::control, {}, late);
        not r) {
      return r;
    }
    return moved;
  }

  /// Moves data to or from an open endpoint; IN until data is full or a
  /// shorter packet comes.
  /// @param addr the device's address.
  /// @param ep the endpoint's, 0x80 set for IN.
  /// @param type as in its descriptor.
  /// @param data the bytes; for IN a multiple of the packet size.
  /// @param t for all of it.
  /// @return the bytes moved, also when t ends it after the first packet; else
  /// as control(), and Error::denied for an endpoint that is not open.
  static auto transfer(std::uint8_t            addr,
                       std::uint8_t            ep,
                       usb_ep_type             type,
                       std::span<std::uint8_t> data,
                       milliseconds            t) -> result<std::size_t> {
    if ((ep & 0xFU) == 0 or size[index(ep)] == 0) {
      return std::unexpected(Error::denied);
    }
    return move(addr, ep, type, data, clock{}.deadline(t));
  }

protected:
  /// After a bus reset: EP0 with 8 bytes, the others closed.
  static void forget() {
    size    = {};
    size[0] = size[1] = 8;
    data1             = 0;
  }

private:
  // OUT n at 2n, IN n at 2n + 1.
  static inline std::array<std::uint16_t, 32> size{};  ///< Largest packets.
  static inline std::uint32_t                 data1{}; ///< Next is DATA1.

  static constexpr auto index(unsigned ep) -> unsigned {
    return (ep & 0xFU) * 2 + ((ep & 0x80U) != 0 ? 1 : 0);
  }

  /// One packet: again after a NAK, three times when it went wrong.
  static auto attempt(usb_host_packet const &p, auto const &late)
    -> result<std::size_t> {
    for (int wrong = 0;;) {
      auto const r = Port::packet(p, late);
      if (r or r.error() == Error::denied or r.error() == Error::overrun) {
        return r;
      }
      if (r.error() == Error::nack) {
        wrong = 0;
      } else if (++wrong == 3) {
        return r;
      }
      if (late()) {
        return r;
      }
    }
  }

  static auto move(std::uint8_t            addr,
                   std::uint8_t            ep,
                   usb_ep_type             type,
                   std::span<std::uint8_t> data,
                   auto const             &late) -> result<std::size_t> {
    auto const  e    = index(ep);
    auto const  max  = size[e];
    std::size_t done = 0;
    do {
      auto const n = std::min<std::size_t>(max, data.size() - done);
      auto const r =
        attempt({.address = addr,
                 .ep      = ep,
                 .type    = type,
                 .pid     = (data1 >> e & 1U) != 0 ? usb_host_packet::data1
                                                   : usb_host_packet::data0,
                 .max     = max,
                 .data    = data.subspan(done, n)},
                late);
      if (not r) {
        // What came before counts, or it would be lost.
        if (r.error() == Error::nack and done != 0) {
          return done;
        }
        return r;
      }
      if (type != usb_ep_type::iso) {
        data1 ^= 1U << e;
      }
      done += *r;
      if (*r < max) {
        break;
      }
    } while (done < data.size());
    return done;
  }
};

/// @}
} // namespace erworks::hal::ip
