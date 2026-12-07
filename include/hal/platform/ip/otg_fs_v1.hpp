#pragma once

/// @file
/// USB OTG FS core (F2, F4, F7, L4...) as a full-speed device: a polled
/// hal::usb_controller. Pins PA11/PA12 alternate function 10; no VBUS
/// sensing (PA9 free). Its registers sit at fixed offsets from the global
/// block, reached through Mem (the chip's memory, or a model in tests).
///
/// Received packets come through one shared RX FIFO that must be emptied
/// as they arrive: poll() copies each into its endpoint's buffer and reports
/// it; read() hands it over and re-arms the endpoint, which NAKs until then.
///
/// FIFO RAM (320 words): RX 128, EP0 TX 16, EP1-3 TX 48 each.
/// shortcut: 4 endpoints of up to 64 bytes, one packet per write(); no
/// isochronous, no OTG roles (SRP/HNP), no low-power clock gating.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {

/// The chip's memory, 32-bit words.
struct mapped_words {
  /// The word at a.
  static auto load(std::uintptr_t a) -> std::uint32_t { return *reinterpret_cast<std::uint32_t volatile *>(a); }
  /// Stores v at a.
  static void store(std::uintptr_t a, std::uint32_t v) { *reinterpret_cast<std::uint32_t volatile *>(a) = v; }
};

/// USB OTG FS as a device.
/// @tparam G the global block (`mcu::otg_fs_global`).
/// @tparam Mem word access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct otg_fs_v1 {
  /// Register offsets.
  static constexpr std::uintptr_t gusbcfg = 0x00C, grstctl = 0x010, gintsts = 0x014, grxstsp = 0x020,
                                  grxfsiz = 0x024, dieptxf0 = 0x028, gccfg = 0x038, dieptxf1 = 0x104,
                                  dcfg = 0x800, dctl = 0x804, daint = 0x818, pcgcctl = 0xE00;
  static constexpr auto diepctl(unsigned n) -> std::uintptr_t { return 0x900 + 0x20 * n; }
  static constexpr auto diepint(unsigned n) -> std::uintptr_t { return 0x908 + 0x20 * n; }
  static constexpr auto dieptsiz(unsigned n) -> std::uintptr_t { return 0x910 + 0x20 * n; }
  static constexpr auto dtxfsts(unsigned n) -> std::uintptr_t { return 0x918 + 0x20 * n; }
  static constexpr auto doepctl(unsigned n) -> std::uintptr_t { return 0xB00 + 0x20 * n; }
  static constexpr auto doepint(unsigned n) -> std::uintptr_t { return 0xB08 + 0x20 * n; }
  static constexpr auto doeptsiz(unsigned n) -> std::uintptr_t { return 0xB10 + 0x20 * n; }
  static constexpr auto fifo(unsigned n) -> std::uintptr_t { return 0x1000 + 0x1000 * n; }

  /// GINTSTS bits.
  static constexpr std::uint32_t rxflvl = 1U << 4, usbsusp = 1U << 11, usbrst = 1U << 12, enumdne = 1U << 13,
                                 iepint = 1U << 18, wkupint = 1U << 31, cleared_quietly = 0x0000'2C0AU;
  /// D/IEPCTL bits.
  static constexpr std::uint32_t epena = 1U << 31, epdis = 1U << 30, sd0pid = 1U << 28, snak = 1U << 27,
                                 cnak = 1U << 26, stall_bit = 1U << 21, usbaep = 1U << 15;
  static constexpr unsigned endpoints = 4, max_packet = 64;

  /// Clock, core reset, forced device mode, no VBUS sensing, the FIFOs,
  /// disconnected (connect() pulls D+ up).
  static void init() {
    enable_clock<G>();
    wait_clear(grstctl, 0, 1U << 31);      // AHBIDL
    wr(grstctl, 1U);                       // CSRST
    wait_clear(grstctl, 1U, 0);
    wr(gusbcfg, 1U << 30 | 6U << 10 | 1U << 6); // FDMOD, TRDT 6 (AHB over 32 MHz), PHYSEL
    clock{}.delay(25 * mp_units::si::milli<mp_units::si::second>); // force mode takes 25 ms
    wr(gccfg, 1U << 16 | 1U << 21);    // PWRDWN off (transceiver on), NOVBUSSENS
    wr(pcgcctl, 0);
    wr(dcfg, 3U);                     // full speed
    wr(dctl, 1U << 1);                // SDIS: disconnected
    wr(grxfsiz, 128);
    wr(dieptxf0, 16U << 16 | 128U);
    for (unsigned n = 1; n < endpoints; ++n) {
      wr(dieptxf1 + 4 * (n - 1), 48U << 16 | (144U + 48U * (n - 1)));
    }
    flush();
    wr(gintsts, ~0U);
  }

  /// The D+ pull-up (DCTL.SDIS clear).
  static void connect(bool on) { wr(dctl, on ? 0U : 1U << 1); }

  /// DCFG.DAD.
  static void set_address(std::uint8_t a) { wr(dcfg, (rd(dcfg) & ~0x7F0U) | (std::uint32_t{a} & 0x7FU) << 4); }

  /// Opens one direction of ep (both for EP0, opened again on each reset).
  static void open(std::uint8_t ep, usb_ep_type type, std::uint16_t max) {
    auto const n = ep & 0x7FU;
    if (n >= endpoints) {
      return;
    }
    mps[n] = std::min<std::uint16_t>(max, max_packet);
    if (n == 0) {
      wr(diepctl(0), 0); // MPSIZ 0: 64 bytes
      arm_out(0);
      return;
    }
    auto const t = std::uint32_t{static_cast<std::uint8_t>(type)} << 18;
    if ((ep & 0x80U) != 0) {
      wr(diepctl(n), usbaep | sd0pid | t | n << 22 | mps[n]); // TXFNUM n
    } else {
      wr(doepctl(n), usbaep | sd0pid | t | mps[n]);
      arm_out(n);
    }
  }

  /// STALL or not; EP0 in both directions.
  static void stall(std::uint8_t ep, bool on) {
    auto const n = ep & 0x7FU;
    auto set     = [on](std::uintptr_t a) {
      wr(a, on ? rd(a) | stall_bit : (rd(a) & ~stall_bit) | (a == diepctl(0) or a == doepctl(0) ? 0 : sd0pid));
    };
    if ((ep & 0x80U) != 0 or n == 0) {
      set(diepctl(n));
    }
    if ((ep & 0x80U) == 0) {
      set(doepctl(n));
    }
  }

  /// One IN packet into the endpoint's TX FIFO; false while the last one
  /// is unsent or the FIFO lacks room.
  static auto write(std::uint8_t ep, std::span<std::uint8_t const> tx) -> bool {
    auto const n     = ep & 0x7FU;
    auto const words = (tx.size() + 3) / 4;
    if ((rd(diepctl(n)) & epena) != 0 or (rd(dtxfsts(n)) & 0xFFFFU) < words) {
      return false;
    }
    wr(dieptsiz(n), 1U << 19 | static_cast<std::uint32_t>(tx.size())); // one packet
    wr(diepctl(n), rd(diepctl(n)) | epena | cnak);
    for (std::size_t i = 0; i < tx.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 and i + k < tx.size(); ++k) {
        w |= std::uint32_t{tx[i + k]} << (8 * k);
      }
      wr(fifo(n), w);
    }
    return true;
  }

  /// The packet poll() took for ep (up to rx.size()); re-arms the endpoint.
  static auto read(std::uint8_t ep, std::span<std::uint8_t> rx) -> std::size_t {
    auto const n = ep & 0x7FU;
    auto const k = std::min<std::size_t>(rx_len[n], rx.size());
    std::copy_n(rx_buf[n].begin(), k, rx.begin());
    rx_len[n] = 0;
    arm_out(n);
    return k;
  }

  /// One event: reset first, then received packets, finished INs,
  /// suspend/resume; other flags cleared.
  static auto poll() -> usb_event {
    auto const s = rd(gintsts);
    if ((s & usbrst) != 0) {
      wr(gintsts, usbrst);
      for (unsigned n = 0; n < endpoints; ++n) {
        wr(doepctl(n), rd(doepctl(n)) | snak);
        wr(diepint(n), 0xFFU);
        wr(doepint(n), 0xFFU);
      }
      flush();
      set_address(0);
      return {usb_event::reset, 0};
    }
    if ((s & rxflvl) != 0) {
      auto const st     = rd(grxstsp);
      auto const n      = st & 0xFU;
      auto const bytes  = (st >> 4) & 0x7FFU;
      auto const status = (st >> 17) & 0xFU;
      if (status == 2 or status == 6) { // OUT data, SETUP data
        pop(n, bytes);
        return {status == 6 ? usb_event::setup : usb_event::out, static_cast<std::uint8_t>(n)};
      }
      return {}; // transfer and setup "complete" entries
    }
    if ((s & iepint) != 0) {
      auto const bits = rd(daint) & 0xFFFFU;
      for (unsigned n = 0; n < endpoints; ++n) {
        if ((bits & 1U << n) != 0 and (rd(diepint(n)) & 1U) != 0) { // XFRC
          wr(diepint(n), 1U);
          return {usb_event::in, static_cast<std::uint8_t>(n | 0x80U)};
        }
      }
    }
    if ((s & usbsusp) != 0) {
      wr(gintsts, usbsusp);
      return {usb_event::suspend, 0};
    }
    if ((s & wkupint) != 0) {
      wr(gintsts, wkupint);
      return {usb_event::resume, 0};
    }
    if ((s & cleared_quietly) != 0) {
      wr(gintsts, s & cleared_quietly); // MMIS, SOF, ESUSP, ENUMDNE
    }
    return {};
  }

private:
  static inline std::array<std::array<std::uint8_t, max_packet>, endpoints> rx_buf{};
  static inline std::array<std::size_t, endpoints>                         rx_len{};
  static inline std::array<std::uint16_t, endpoints>                       mps{64, 64, 64, 64};

  static auto base() -> std::uintptr_t { return detail::reg_address<"otg", "fs_gotgctl">(G); }
  static auto rd(std::uintptr_t off) -> std::uint32_t { return Mem::load(base() + off); }
  static void wr(std::uintptr_t off, std::uint32_t v) { Mem::store(base() + off, v); }

  // Bits set to wait while (set), or clear to wait for (clear); a stuck
  // core gives up after a while rather than hang init().
  static void wait_clear(std::uintptr_t off, std::uint32_t set, std::uint32_t clear) {
    for (std::uint32_t i = 0; i < 100'000; ++i) {
      auto const v = rd(off);
      if ((v & set) == 0 and (v & clear) == clear) {
        return;
      }
    }
  }
  static void flush() {
    wr(grstctl, 0x10U << 6 | 1U << 5); // TXFFLSH, all FIFOs
    wait_clear(grstctl, 1U << 5, 0);
    wr(grstctl, 1U << 4); // RXFFLSH
    wait_clear(grstctl, 1U << 4, 0);
  }
  static void arm_out(unsigned n) {
    wr(doeptsiz(n), (n == 0 ? 3U << 29 : 0U) | 1U << 19 | mps[n]); // STUPCNT 3 on EP0, one packet
    wr(doepctl(n), rd(doepctl(n)) | epena | cnak);
  }
  static void pop(unsigned n, std::uint32_t bytes) {
    std::size_t kept = 0;
    for (std::uint32_t i = 0; i < bytes; i += 4) {
      auto const w = rd(fifo(0));
      for (std::uint32_t k = 0; k < 4 and i + k < bytes; ++k) {
        if (n < endpoints and kept < max_packet) {
          rx_buf[n][kept++] = static_cast<std::uint8_t>(w >> (8 * k));
        }
      }
    }
    if (n < endpoints) {
      rx_len[n] = kept;
    }
  }
};

} // namespace erworks::hal::ip
