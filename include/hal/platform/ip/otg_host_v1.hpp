#pragma once

/// @defgroup otg_host_v1 otg_host_v1
/// @ingroup ip
/// The USB OTG core of otg_fs_v1 as a host for one low- or full-speed device:
/// a polled hal::usb_host_controller. Pins, 48 MHz clock and USB supply as
/// there; the core has the pull-downs.
///
/// FIFO RAM (320 words): RX 128, bulk and control TX 96, periodic TX 64.
///
/// shortcut: channel 0 only, one packet at a time, no DMA, no high speed; more
/// channels for when a flash drive must be faster.
#include <hal/platform/ip/otg_fs_v1.hpp>
#include <hal/platform/ip/usb_host_transfers.hpp>

namespace erworks::hal::ip {
/// @addtogroup otg_host_v1
/// @{

/// USB OTG as a host.
/// @tparam G the global block (`mcu::otg_fs_global`).
/// @tparam Mem word access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct otg_host_v1 : usb_host_transfers<otg_host_v1<G, Mem>> {
  using otg = otg_fs_v1<G, Mem>; ///< The core.
  static_assert(not otg::high_speed,
                "hal: no USB host on the integrated high-speed PHY yet");
  /// Register offsets, of channel 0 for hc*.
  static constexpr std::uintptr_t hnptxfsiz = 0x028, hptxfsiz = 0x100,
                                  hcfg = 0x400, hfir = 0x404, hfnum = 0x408,
                                  hprt = 0x440, hcchar = 0x500, hcint = 0x508,
                                  hctsiz = 0x510;

  /// Clock, core reset, host mode, the FIFOs, port power on.
  static void init() {
    otg::start(1U << 29U); // FHMOD
    otg::wr(hcfg, 1U);     // the PHY's 48 MHz
    otg::wr(otg::grxfsiz, 128);
    otg::wr(hnptxfsiz, 96U << 16U | 128U);
    otg::wr(hptxfsiz, 64U << 16U | 224U);
    otg::flush();
    otg::wr(otg::gintsts, ~0U);
    port(power);
    usb_host_transfers<otg_host_v1>::forget();
  }

  /// Whether a device is on the port.
  static auto connected() -> bool {
    return (otg::rd(hprt) & 1U) != 0; // PCSTS
  }

  /// Resets the bus: the device answers at address 0, EP0 has 8 bytes. Takes
  /// at least 60 ms.
  /// @param t for the device to come back, from the end of the reset.
  /// @return its speed, Error::absent without one, or Error::timeout.
  static auto reset_port(milliseconds t) -> result<usb_speed> {
    constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
    if (not connected()) {
      return std::unexpected(Error::absent);
    }
    usb_host_transfers<otg_host_v1>::forget();
    port(power | 1U << 8U); // PRST
    clock{}.delay(50 * ms);
    port(power);
    auto const late = clock{}.deadline(t);
    while (not enabled()) {
      if (late()) {
        return std::unexpected(Error::timeout);
      }
    }
    bool const low = (otg::rd(hprt) >> 17U & 3U) == 2; // PSPD
    otg::wr(hcfg, low ? 2U : 1U);        // the PHY runs at 6 MHz for low speed
    otg::wr(hfir, low ? 6000U : 48000U); // 1 ms
    clock{}.delay(10 * ms);              // the device's time to recover
    return low ? usb_speed::low : usb_speed::full;
  }

  /// @cond INTERNAL
  static auto packet(usb_host_packet const &p, auto const &late)
    -> result<std::size_t> {
    otg::wr(hcint, ~0U);
    constexpr std::uint32_t pids[] = {0, 2, 3}; // DATA0, DATA1, SETUP
    otg::wr(hctsiz, pids[p.pid] << 29U | 1U << 19U |
                      (p.in() ? std::uint32_t{p.max}
                              : static_cast<std::uint32_t>(p.data.size())));
    // Periodic ones go out in the next frame: ODDFRM when this one is even.
    bool const odd     = p.periodic() and (otg::rd(hfnum) & 1U) == 0;
    auto const channel = (p.address & 0x7FU) << 22U | 1U << 20U |
                         static_cast<std::uint32_t>(p.type) << 18U |
                         (p.in() ? 1U << 15U : 0U) | (p.ep & 0xFU) << 11U |
                         p.max | (odd ? 1U << 29U : 0U);
    otg::wr(hcchar, channel);
    otg::wr(hcchar, channel | chena);
    if (not p.in()) {
      push(p.data);
    }

    std::size_t   got  = 0;
    std::uint32_t seen = 0;
    while (seen == 0 and enabled() and not late()) {
      got  = take(p.data, got);
      seen = otg::rd(hcint) & outcomes;
    }
    // The core halts the channel itself only after these.
    if ((seen & done) == 0 or (p.in() and not p.periodic())) {
      constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
      otg::wr(hcchar, channel | chena | chdis);
      auto const stuck = clock{}.deadline(5 * ms);
      while ((otg::rd(hcint) & halted) == 0 and not stuck()) {
        got = take(p.data, got);
      }
      got = take(p.data, got);
      if (seen == 0) { // it may have ended just before; else its data is stale
        seen = otg::rd(hcint) & outcomes;
        otg::flush();
      }
    }
    if ((seen & done) != 0) {
      if (got > p.data.size() and p.in()) {
        return std::unexpected(Error::overrun);
      }
      return p.in() ? got : p.data.size();
    }
    return std::unexpected((seen & stall) != 0    ? Error::denied
                           : (seen & babble) != 0 ? Error::overrun
                           : (seen & toggle) != 0 ? Error::bus
                           : (seen & no_answer) != 0 or seen == 0
                             ? Error::timeout
                             : Error::nack); // NAK; a frame missed
  }

  /// @endcond

private:
  static constexpr std::uint32_t power = 1U << 12U;                    // PPWR
  static constexpr std::uint32_t chena = 1U << 31U, chdis = 1U << 30U; // HCCHAR
  // HCINT
  static constexpr std::uint32_t done = 1U << 0U, halted = 1U << 1U,
                                 stall = 1U << 3U, nak = 1U << 4U,
                                 no_answer = 1U << 7U, babble = 1U << 8U,
                                 frame = 1U << 9U, toggle = 1U << 10U;
  static constexpr std::uint32_t outcomes =
    done | stall | nak | no_answer | babble | frame | toggle;

  static auto enabled() -> bool {
    return (otg::rd(hprt) & 1U << 2U) != 0; // PENA
  }

  /// HPRT's control bits. PENA is written 0: a 1 would turn the port off.
  static void port(std::uint32_t bits) {
    otg::wr(hprt, bits);
  }

  static void push(std::span<std::uint8_t const> data) {
    for (std::size_t i = 0; i < data.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 and i + k < data.size(); ++k) {
        w |= std::uint32_t{data[i + k]} << (8U * k);
      }
      otg::wr(otg::fifo(0), w);
    }
  }

  /// Empties the RX FIFO.
  /// @param to where a packet goes, as far as it fits.
  /// @param got the bytes of the packet so far.
  /// @return the bytes of the packet, also those that did not fit.
  static auto take(std::span<std::uint8_t> to, std::size_t got) -> std::size_t {
    while ((otg::rd(otg::gintsts) & otg::rxflvl) != 0) {
      auto const status = otg::rd(otg::grxstsp);
      if ((status >> 17U & 0xFU) != 2) { // PKTSTS: not IN data
        continue;
      }
      got = status >> 4U & 0x7FFU;
      for (std::size_t i = 0; i < got; i += 4) {
        auto const w = otg::rd(otg::fifo(0));
        for (std::size_t k = 0; k < 4 and i + k < std::min(got, to.size());
             ++k) {
          to[i + k] = static_cast<std::uint8_t>(w >> (8U * k));
        }
      }
    }
    return got;
  }
};

/// @}
} // namespace erworks::hal::ip
