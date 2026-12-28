#pragma once

/// @defgroup otg_fs_v1 otg_fs_v1
/// @ingroup ip
/// USB OTG core (OTG FS on F2, F4, F7, L4, H5, U5; OTG HS on F2, F4, F7,
/// H7 through its embedded full-speed PHY) as a full-speed device, and the
/// OTG HS of F723, F730 and F733 as a high-speed one: a polled
/// hal::usb_controller, there also a hal::usb_high_speed. Pins PA11/PA12 (OTG
/// HS on F2/F4/F7: PB14/PB15) alternate function 10 or 12; no VBUS sensing (PA9
/// free). Its registers sit at fixed offsets from the global block, reached
/// through Mem (the chip's memory, or a model in tests).
///
/// The application provides the 48 MHz clock (at high speed: HSE) and, where
/// the chip has one, the USB supply (L4/U5 PWR USV, H7 PWR USB33DEN).
///
/// Received packets come through one shared RX FIFO that must be emptied
/// as they arrive: poll() copies each into its endpoint's buffer and reports
/// it; read() hands it over and re-arms the endpoint, which NAKs until then.
///
/// FIFO RAM (320 words: the smallest core's): RX 128, EP0 TX 16, EP1-3 TX 48
/// each; at high speed, of 1024 words: RX 512, EP0 TX 16, EP1-3 TX 128 each.
/// shortcut: 4 endpoints of up to 64 bytes (high speed 512), one packet per
/// write(); no isochronous, no OTG roles (SRP/HNP), no low-power clock gating,
/// no DMA, no test modes. The other integrated HS PHYs (U59x/U5Ax and H5 OTG
/// HS, H7R/S, N6) are refused: they need PHY setup, not done. F722/F732 OTG HS
/// is taken to have the FS PHY.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/ip/usbphyc_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup otg_fs_v1
/// @{

/// @cond INTERNAL
namespace otg_detail {
  /// GOTGCTL's address: the register prefix differs by layout (`fs_`,
  /// `hs_`, `otg_hs_`, `otg_fs_`, `otg_`, none); 0 when G is no OTG global
  /// block.
  template <auto G>
  constexpr auto core() -> std::uintptr_t {
    if constexpr (detail::has_reg<"otg", "fs_gotgctl", G>) {
      return detail::reg_address<"otg", "fs_gotgctl">(G);
    } else if constexpr (detail::has_reg<"otg", "hs_gotgctl", G>) {
      return detail::reg_address<"otg", "hs_gotgctl">(G);
    } else if constexpr (detail::has_reg<"otg", "otg_hs_gotgctl", G>) {
      return detail::reg_address<"otg", "otg_hs_gotgctl">(G);
    } else if constexpr (detail::has_reg<"otg", "otg_fs_gotgctl", G>) {
      return detail::reg_address<"otg", "otg_fs_gotgctl">(G);
    } else if constexpr (detail::has_reg<"otg", "otg_gotgctl", G>) {
      return detail::reg_address<"otg", "otg_gotgctl">(G);
    } else if constexpr (detail::has_reg<"otg", "gotgctl", G>) {
      return detail::reg_address<"otg", "gotgctl">(G);
    } else {
      return 0;
    }
  }

  /// A GCCFG field, under any prefix.
  template <stdx::ct_string F, auto G>
  constexpr bool gccfg_has = detail::has_field<"otg", "fs_gccfg", F, G> or
                             detail::has_field<"otg", "hs_gccfg", F, G> or
                             detail::has_field<"otg", "otg_hs_gccfg", F, G> or
                             detail::has_field<"otg", "otg_fs_gccfg", F, G> or
                             detail::has_field<"otg", "otg_gccfg", F, G> or
                             detail::has_field<"otg", "gccfg", F, G>;

  /// The HS instances whose integrated PHY usbphyc_v1 runs.
  constexpr auto has_usbphyc(std::string_view line, std::string_view name)
    -> bool {
    return name.find("hs") != std::string_view::npos and
           (line == "f723" or line == "f730" or line == "f733");
  }

  /// HSE's frequency, 0 when it doesn't run.
  template <typename Clocks>
  constexpr std::uint32_t hse =
    detail::clk::source_hz<Clocks, detail::rcc_t>(detail::clk::source::hse);

  /// The HS instances wired only to an integrated HS PHY.
  constexpr auto hs_phy_only(std::string_view family,
                             std::string_view line,
                             std::string_view name) -> bool {
    return name.find("hs") != std::string_view::npos and
           (line == "f723" or line == "f730" or line == "f733" or
            family == "u5");
  }
} // namespace otg_detail

/// @endcond

/// USB OTG FS as a device.
/// @tparam G the global block (`mcu::otg_fs_global`).
/// @tparam Mem word access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct otg_fs_v1 {
  static constexpr std::uintptr_t core =
    otg_detail::core<G>(); ///< GOTGCTL, the registers' base.
  static_assert(core != 0, "hal: not an OTG global block");
  /// A high-speed device, through USBPHYC.
  static constexpr bool high_speed = otg_detail::has_usbphyc(
    mcu::config::mcu_line, std::string_view{decltype(G)::name});
  static_assert(high_speed or
                  (otg_detail::gccfg_has<"pwrdwn", G> and
                   not otg_detail::hs_phy_only(mcu::config::mcu_family,
                                               mcu::config::mcu_line,
                                               std::string_view{
                                                 decltype(G)::name})),
                "hal: OTG with an integrated HS PHY: PHY setup not done");
  /// Newer cores: GCCFG.VBDEN turns VBUS sensing on; B-valid is overridden
  /// instead.
  static constexpr bool vbden = high_speed or otg_detail::gccfg_has<"vbden", G>;
  /// Register offsets.
  static constexpr std::uintptr_t gusbcfg = 0x00C, grstctl = 0x010,
                                  gintsts = 0x014, grxstsp = 0x020,
                                  grxfsiz = 0x024, dieptxf0 = 0x028,
                                  gccfg = 0x038, dieptxf1 = 0x104, dcfg = 0x800,
                                  dctl = 0x804, dsts = 0x808, daint = 0x818,
                                  pcgcctl = 0xE00;

  static constexpr auto diepctl(unsigned n) -> std::uintptr_t {
    return 0x900 + 0x20 * n;
  }

  static constexpr auto diepint(unsigned n) -> std::uintptr_t {
    return 0x908 + 0x20 * n;
  }

  static constexpr auto dieptsiz(unsigned n) -> std::uintptr_t {
    return 0x910 + 0x20 * n;
  }

  static constexpr auto dtxfsts(unsigned n) -> std::uintptr_t {
    return 0x918 + 0x20 * n;
  }

  static constexpr auto doepctl(unsigned n) -> std::uintptr_t {
    return 0xB00 + 0x20 * n;
  }

  static constexpr auto doepint(unsigned n) -> std::uintptr_t {
    return 0xB08 + 0x20 * n;
  }

  static constexpr auto doeptsiz(unsigned n) -> std::uintptr_t {
    return 0xB10 + 0x20 * n;
  }

  static constexpr auto fifo(unsigned n) -> std::uintptr_t {
    return 0x1000 + 0x1000 * n;
  }

  /// GINTSTS bits.
  static constexpr std::uint32_t rxflvl = 1U << 4, usbsusp = 1U << 11,
                                 usbrst = 1U << 12, enumdne = 1U << 13,
                                 iepint = 1U << 18, wkupint = 1U << 31,
                                 cleared_quietly = 0x0000'2C0AU;
  /// D/IEPCTL bits.
  static constexpr std::uint32_t epena = 1U << 31, epdis = 1U << 30,
                                 sd0pid = 1U << 28, snak = 1U << 27,
                                 cnak = 1U << 26, stall_bit = 1U << 21,
                                 usbaep = 1U << 15;
  static constexpr unsigned endpoints = 4, max_packet = high_speed ? 512 : 64;
  /// The FIFOs, in words.
  static constexpr std::uint32_t rx_words  = high_speed ? 512 : 128,
                                 tx0_words = 16,
                                 tx_words  = high_speed ? 128 : 48;

  /// Clock, core reset, a forced mode, no VBUS sensing; the host (otg_host_v1)
  /// begins with it too.
  /// @param mode GUSBCFG's FDMOD or FHMOD.
  static void start(std::uint32_t mode) {
    enable_clock<G>();
    if constexpr (high_speed) {
      usbphyc_v1<Mem>::enable_clocks();
    }
    wait_clear(grstctl, 0, 1U << 31); // AHBIDL
    if constexpr (high_speed) {
      wr(gccfg, 1U << 23); // PHYHSEN; PWRDWN on (the FS transceiver off)
      usbphyc_v1<Mem>::template start<otg_detail::hse<mcu::config::clocks>>();
      wr(gusbcfg, mode | 9U << 10); // UTMI, chosen before the reset
    }
    wr(grstctl, 1U); // CSRST
    wait_clear(grstctl, 1U, 0);
    if constexpr (high_speed) {
      wr(gusbcfg, mode | 9U << 10); // TRDT 9
    } else {
      wr(gusbcfg, mode | 6U << 10 | 1U << 6); // TRDT 6 (AHB > 32 MHz), PHYSEL
    }
    clock{}.delay(
      25 * mp_units::si::milli<mp_units::si::second>); // force mode takes 25 ms
    if constexpr (high_speed) {
      wr(gccfg, 1U << 23); // PHYHSEN, VBDEN off
    } else if constexpr (vbden) {
      wr(gccfg, 1U << 16); // PWRDWN off (transceiver on), VBDEN off
    } else {
      wr(gccfg, 1U << 16 | 1U << 21); // PWRDWN off, NOVBUSSENS
    }
    wr(pcgcctl, 0);
  }

  /// start() as a device, the FIFOs, disconnected (connect() pulls D+ up).
  static void init() {
    start(1U << 30); // FDMOD
    if constexpr (vbden) {
      wr(0, rd(0) | 1U << 6 | 1U << 7); // GOTGCTL BVALOEN, BVALOVAL
    }
    wr(dcfg, high_speed ? 0U : 3U); // DSPD
    wr(dctl, 1U << 1);              // SDIS: disconnected
    wr(grxfsiz, rx_words);
    wr(dieptxf0, tx0_words << 16 | rx_words);
    for (unsigned n = 1; n < endpoints; ++n) {
      wr(dieptxf1 + 4 * (n - 1),
         tx_words << 16 | (rx_words + tx0_words + tx_words * (n - 1)));
    }
    flush();
    wr(gintsts, ~0U);
  }

  /// The D+ pull-up (DCTL.SDIS clear).
  static void connect(bool on) {
    wr(dctl, on ? 0U : 1U << 1);
  }

  /// DCFG.DAD.
  static void set_address(std::uint8_t a) {
    wr(dcfg, (rd(dcfg) & ~0x7F0U) | (std::uint32_t{a} & 0x7FU) << 4);
  }

  /// What the host settled on (DSTS.ENUMSPD); valid from the first SETUP on.
  static auto speed() -> usb_speed
  requires high_speed
  {
    return (rd(dsts) >> 1 & 3U) == 0U ? usb_speed::high : usb_speed::full;
  }

  /// Opens one direction of ep (both for EP0, opened again on each reset).
  static void open(std::uint8_t ep, usb_ep_type type, std::uint16_t max) {
    auto const n = ep & 0x7FU;
    if (n >= endpoints) {
      return;
    }
    mps[n] = std::min<std::uint16_t>(max, n == 0 ? 64 : max_packet);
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
    auto const n   = ep & 0x7FU;
    auto       set = [on](std::uintptr_t a) {
      wr(a, on ? rd(a) | stall_bit
               : (rd(a) & ~stall_bit) |
                   (a == diepctl(0) or a == doepctl(0) ? 0 : sd0pid));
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
    wr(dieptsiz(n),
       1U << 19 | static_cast<std::uint32_t>(tx.size())); // one packet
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
    if constexpr (high_speed) {
      if ((s & enumdne) != 0) { // the speed is known: its turnaround time
        wr(gintsts, enumdne);
        wr(gusbcfg, (rd(gusbcfg) & ~(0xFU << 10)) |
                      (speed() == usb_speed::high ? 9U : 6U) << 10);
      }
    }
    if ((s & rxflvl) != 0) {
      auto const st     = rd(grxstsp);
      auto const n      = st & 0xFU;
      auto const bytes  = (st >> 4) & 0x7FFU;
      auto const status = (st >> 17) & 0xFU;
      if (status == 2 or status == 6) { // OUT data, SETUP data
        pop(n, bytes);
        return {status == 6 ? usb_event::setup : usb_event::out,
                static_cast<std::uint8_t>(n)};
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

  /// The register at off.
  static auto rd(std::uintptr_t off) -> std::uint32_t {
    return Mem::load(core + off);
  }

  /// Stores v in the register at off.
  static void wr(std::uintptr_t off, std::uint32_t v) {
    Mem::store(core + off, v);
  }

  /// All FIFOs empty.
  static void flush() {
    wr(grstctl, 0x10U << 6 | 1U << 5); // TXFFLSH, all FIFOs
    wait_clear(grstctl, 1U << 5, 0);
    wr(grstctl, 1U << 4); // RXFFLSH
    wait_clear(grstctl, 1U << 4, 0);
  }

private:
  static inline std::array<std::array<std::uint8_t, max_packet>, endpoints>
                                                     rx_buf{};
  static inline std::array<std::size_t, endpoints>   rx_len{};
  static inline std::array<std::uint16_t, endpoints> mps{64, 64, 64, 64};

  // Bits set to wait while (set), or clear to wait for (clear); a stuck
  // core gives up after a while rather than hang init().
  static void
    wait_clear(std::uintptr_t off, std::uint32_t set, std::uint32_t clear) {
    for (std::uint32_t i = 0; i < 100'000; ++i) {
      auto const v = rd(off);
      if ((v & set) == 0 and (v & clear) == clear) {
        return;
      }
    }
  }

  static void arm_out(unsigned n) {
    wr(doeptsiz(n), (n == 0 ? 3U << 29 : 0U) | 1U << 19 |
                      mps[n]); // STUPCNT 3 on EP0, one packet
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

/// @}
} // namespace erworks::hal::ip
