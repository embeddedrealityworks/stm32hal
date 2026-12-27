#pragma once

/// @defgroup usb_drd_host_v1 usb_drd_host_v1
/// @ingroup ip
/// The host half of the dual-role USB of usb_drd_v1 (C0, G0, H5, U3), for one
/// low- or full-speed device: a polled hal::usb_host_controller. Clock and pins
/// as there; it has the pull-downs.
///
/// shortcut: channel 0 only, one packet at a time; the double buffers for when
/// a flash drive must be faster.
#include <hal/platform/ip/usb_drd_v1.hpp>
#include <hal/platform/ip/usb_host_transfers.hpp>

namespace erworks::hal::ip {
/// @addtogroup usb_drd_host_v1
/// @{

/// USB DRD as a host.
/// @tparam G the instance (`mcu::usb`).
/// @tparam Mem channel register and packet memory access (mapped_words on the
/// chip).
template <auto G, typename Mem = mapped_words>
struct usb_drd_host_v1 : usb_host_transfers<usb_drd_host_v1<G, Mem>> {
  using drd = usb_drd_v1<G, Mem>; ///< The device half.
  static_assert(detail::has_field<"usb", "cntr", "host", G>,
                "hal: this USB is a device only");

  /// Clock on, out of power down and reset, host mode, the pull-downs.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"usb", "cntr">(G, host | reset); // PDWN off
    usb_drd_detail::wait_ns(1000);                   // tSTARTUP
    detail::set_reg<"usb", "cntr">(G, host);
    detail::set_reg<"usb", "istr">(G, 0);
    detail::set_reg<"usb", "bcdr">(G, 1U << 15U); // DPPD
    usb_host_transfers<usb_drd_host_v1>::forget();
  }

  /// Whether a device is on the port.
  static auto connected() -> bool {
    return (detail::get_reg<"usb", "istr">(G) & 1U << 29U) != 0; // DCON_STAT
  }

  /// Resets the bus: the device answers at address 0, EP0 has 8 bytes. Takes
  /// at least 80 ms.
  /// @param t for the device to come back, from the end of the reset.
  /// @return its speed, Error::absent without one, or Error::timeout.
  static auto reset_port(milliseconds t) -> result<usb_speed> {
    constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
    if (not connected()) {
      return std::unexpected(Error::absent);
    }
    usb_host_transfers<usb_drd_host_v1>::forget();
    detail::set_reg<"usb", "cntr">(G, host | reset);
    clock{}.delay(50 * ms);
    detail::set_reg<"usb", "cntr">(G, host);
    clock{}.delay(30 * ms); // the port's and the device's time to recover
    auto const late = clock{}.deadline(t);
    while (not connected()) {
      if (late()) {
        return std::unexpected(Error::timeout);
      }
    }
    return low_speed() ? usb_speed::low : usb_speed::full;
  }

  /// @cond INTERNAL
  static auto packet(usb_host_packet const &p, auto const &late)
    -> result<std::size_t> {
    if (p.in()) {
      Mem::store(drd::pma + 4U,
                 drd::rx_count_field(p.max) << 16U | drd::table_end); // RXBD
    } else {
      for (std::size_t i = 0; i < p.data.size(); i += 4) {
        std::uint32_t w = 0;
        for (std::size_t k = 0; k < 4 and i + k < p.data.size(); ++k) {
          w |= std::uint32_t{p.data[i + k]} << (8U * k);
        }
        Mem::store(drd::pma + drd::table_end + i, w);
      }
      Mem::store(drd::pma, static_cast<std::uint32_t>(p.data.size()) << 16U |
                             drd::table_end); // TXBD
    }
    constexpr std::uint32_t types[] = {1, 2, 0,
                                       3}; // control, iso, bulk, interrupt
    auto const              side    = p.in() ? 8U : 0U; // RX's bits, or TX's
    auto const              plain =
      (p.address & 0x7FU) << 16U | types[static_cast<int>(p.type)] << 9U |
      (p.pid == usb_host_packet::setup ? 1U << 11U : 0U) | (p.ep & 0xFU);
    auto const valid = 3U << (4U + side), ended = 1U << (7U + side);
    auto const failed = p.in() ? 1U << 26U : 1U << 25U; // ERR_RX, ERR_TX
    auto const pid = p.pid == usb_host_packet::data1 ? 1U << (6U + side) : 0U;
    write(plain, both, valid | pid);

    bool       naked = false;
    bool const again = not p.periodic();
    for (bool last = false;;) {
      auto const r = Mem::load(drd::base);
      if ((r & failed) != 0) {
        write(plain, both, 0);
        return std::unexpected(Error::timeout);
      }
      if ((r & ended) != 0) {
        auto const status = (r & valid) >> (4U + side);
        if (status == 0 and not(last and (r & nak) != 0)) {
          return p.in() ? receive(p.data) : p.data.size();
        }
        if (status == 1) {
          write(plain, both, 0);
          return std::unexpected(Error::denied);
        }
        // A NAK. It tries again in the next frame, or at once when told to.
        naked = true;
        if (not last) {
          write(plain, again ? valid : 0U, valid);
        }
      }
      if (last) {
        write(plain, both, 0);
        return std::unexpected(naked ? Error::nack : Error::timeout);
      }
      if (late() or not connected()) {
        // Off; what is on the bus just now still ends, and counts.
        write(plain | ended | nak, valid, 0);
        usb_drd_detail::wait_ns(200'000);
        last = true;
      }
    }
  }

  /// @endcond

private:
  static constexpr std::uint32_t host = 1U << 31U, reset = 1U; // CNTR
  // CHEP0R
  static constexpr std::uint32_t nak  = 1U << 23U;
  static constexpr std::uint32_t both = 0x7070U; // STAT and DTOG, RX and TX

  static auto low_speed() -> bool {
    return (detail::get_reg<"usb", "istr">(G) & 1U << 30U) != 0; // LS_DCONN
  }

  /// Channel 0: plain as it is (flags written 0 are cleared), the bits in mask,
  /// which toggle when written 1, to what want has.
  static void
    write(std::uint32_t plain, std::uint32_t mask, std::uint32_t want) {
    Mem::store(drd::base, plain | ((Mem::load(drd::base) ^ want) & mask));
  }

  static auto receive(std::span<std::uint8_t> to) -> result<std::size_t> {
    usb_drd_detail::wait_ns(low_speed() ? 7000 : 800);
    std::size_t const n = Mem::load(drd::pma + 4U) >> 16U & 0x3FFU;
    if (n > to.size()) {
      return std::unexpected(Error::overrun);
    }
    for (std::size_t i = 0; i < n; i += 4) {
      auto const w = Mem::load(drd::pma + drd::table_end + i);
      for (std::size_t k = 0; k < 4 and i + k < n; ++k) {
        to[i + k] = static_cast<std::uint8_t>(w >> (8U * k));
      }
    }
    return n;
  }
};

/// @}
} // namespace erworks::hal::ip
