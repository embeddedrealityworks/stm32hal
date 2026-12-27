#pragma once

/// @defgroup usb_drd_v1 usb_drd_v1
/// @ingroup ip
/// USB DRD full-speed device (C0, G0, H5, U0, U3: CHEPnR, CNTR, ISTR, DADDR,
/// BCDR; the buffer table fixed at packet memory 0, 32-bit words): a polled
/// hal::usb_controller. The device half of the dual-role IP; CHEPnR's
/// low 16 bits are the device endpoint register of USB FS (usb_fs_v1).
///
/// The application provides the 48 MHz USB kernel clock (HSI48 with CRS
/// trimming on the USB SOF, or a PLL output) and sets nothing on the pins
/// (PA11/PA12 are the USB pins once the clock is on).
///
/// shortcut: 1 KB of packet memory assumed (G0B1, H5, U3 have 2 KB); the
/// memory's address on C0/G0/U0 (0x40009800) is from the reference manuals,
/// H5/U3's from the part data (USBSRAM). Isochronous double buffering isn't
/// done.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup usb_drd_v1
/// @{

/// @cond INTERNAL
namespace usb_drd_detail {
  /// The packet memory for a USB DRD at base (secure aliases 0x5... too); 0
  /// where not known.
  constexpr auto pma_of(std::uintptr_t base) -> std::uintptr_t {
    switch (base & 0x0FFF'FFFFU) {
    case 0x0001'6000U: // H5, U3: USBSRAM right after the registers
      return base + 0x400U;
    case 0x0000'5C00U: // C0, G0, U0
      return (base & 0xF000'0000U) | 0x0000'9800U;
    default:
      return 0;
    }
  }

  /// At least ns at HCLK (4 cycles a turn, more in truth).
  inline void wait_ns(std::uint32_t ns) {
    for (std::uint32_t volatile i =
           mcu::config::clocks::hclk_hz / 1'000'000 * (ns / 100) / 40 + 1;
         i != 0; i = i - 1) {}
  }
} // namespace usb_drd_detail

/// @endcond

/// USB DRD device controller.
/// @tparam G the instance (`mcu::usb`).
/// @tparam Mem endpoint register and packet memory access (mapped_words on the
/// chip).
template <auto G, typename Mem = mapped_words>
struct usb_drd_v1 {
  static constexpr std::uintptr_t base =
    detail::reg_address<"usb", "chep0r">(G); ///< CHEP0R.
  static constexpr std::uintptr_t pma =
    usb_drd_detail::pma_of(base); ///< Packet memory.
  static_assert(pma != 0,
                "hal: USB DRD packet memory address not known for this part");

  /// Clock on, out of power down and reset, no address.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"usb", "cntr">(G, cntr_usbrst); // PDWN off, still in reset
    usb_drd_detail::wait_ns(1000);                  // tSTARTUP
    detail::set_reg<"usb", "cntr">(G, 0);
    detail::set_reg<"usb", "istr">(G, 0);
    cursor() = table_end;
  }

  /// The D+ pull-up (BCDR.DPPU_DPD, bit 15).
  static void connect(bool on) {
    auto const bcdr = detail::get_reg<"usb", "bcdr">(G);
    detail::set_reg<"usb", "bcdr">(G,
                                   on ? bcdr | bcdr_dppu : bcdr & ~bcdr_dppu);
  }

  static void set_address(std::uint8_t a) {
    detail::set_reg<"usb", "daddr">(G, daddr_ef | (a & 0x7FU));
  }

  /// Opens one direction of ep (both for EP0, which also frees the packet
  /// memory: it's opened on reset). Ignored when the memory is full.
  static void open(std::uint8_t ep, usb_ep_type type, std::uint16_t max) {
    auto const n = static_cast<std::uint8_t>(ep & 0x7FU);
    if (n == 0) {
      cursor() = table_end;
    }
    bool const in   = (ep & 0x80U) != 0 or n == 0;
    bool const out  = (ep & 0x80U) == 0;
    auto const size = static_cast<std::uint16_t>((max + 3U) & ~3U);
    if (cursor() + (in ? size : 0) + (out ? rx_bytes(max) : 0) > pma_size) {
      return;
    }
    std::uint32_t want = 0, mask = 0;
    if (in) {
      Mem::store(pma + 8U * n, cursor()); // TXBD: address, count 0
      cursor() += size;
      want     |= stat_nak << 4U; // DTOG_TX 0
      mask     |= 0x0070U;
    }
    if (out) {
      Mem::store(pma + 8U * n + 4U, cursor() | rx_count_field(max)
                                                 << 16U); // RXBD
      cursor() += rx_bytes(max);
      want     |= stat_valid << 12U; // DTOG_RX 0
      mask     |= 0x7000U;
    }
    constexpr std::uint8_t types[] = {1, 2, 0,
                                      3}; // control, iso, bulk, interrupt
    ep_write(
      n, static_cast<std::uint32_t>(types[static_cast<int>(type)] << 9U) | n,
      mask, want, 0);
  }

  /// STALL or not; EP0 in both directions.
  static void stall(std::uint8_t ep, bool on) {
    auto const    n    = static_cast<std::uint8_t>(ep & 0x7FU);
    std::uint32_t want = 0, mask = 0;
    if ((ep & 0x80U) != 0 or n == 0) {
      want |= (on ? stat_stall : stat_nak) << 4U;
      mask |= 0x0030U;
    }
    if ((ep & 0x80U) == 0) {
      want |= (on ? stat_stall : stat_valid) << 12U;
      mask |= 0x3000U;
    }
    ep_write(n, chep(n) & rw_bits, mask, want, 0);
  }

  /// Copies tx into the IN buffer and arms it; false while the last packet
  /// is still waiting for the host.
  static auto write(std::uint8_t ep, std::span<std::uint8_t const> tx) -> bool {
    auto const n = static_cast<std::uint8_t>(ep & 0x7FU);
    if (((chep(n) >> 4U) & 3U) == stat_valid) {
      return false;
    }
    auto const txbd = Mem::load(pma + 8U * n);
    auto const a    = txbd & 0xFFFFU;
    for (std::size_t i = 0; i < tx.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 and i + k < tx.size(); ++k) {
        w |= std::uint32_t{tx[i + k]} << (8U * k);
      }
      Mem::store(pma + a + i, w);
    }
    Mem::store(pma + 8U * n, a | static_cast<std::uint32_t>(tx.size()) << 16U);
    ep_write(n, chep(n) & rw_bits, 0x0030U, stat_valid << 4U, 0);
    return true;
  }

  /// Copies the received packet (up to rx.size()) and re-arms the endpoint.
  static auto read(std::uint8_t ep, std::span<std::uint8_t> rx) -> std::size_t {
    // Erratum: the count may come up to 800 ns after VTRX.
    usb_drd_detail::wait_ns(800);
    auto const        n    = static_cast<std::uint8_t>(ep & 0x7FU);
    auto const        rxbd = Mem::load(pma + 8U * n + 4U);
    auto const        a    = rxbd & 0xFFFFU;
    std::size_t const count =
      std::min<std::size_t>((rxbd >> 16U) & 0x3FFU, rx.size());
    for (std::size_t i = 0; i < count; i += 4) {
      auto const w = Mem::load(pma + a + i);
      for (std::size_t k = 0; k < 4 and i + k < count; ++k) {
        rx[i + k] = static_cast<std::uint8_t>(w >> (8U * k));
      }
    }
    ep_write(n, chep(n) & rw_bits, 0x3000U, stat_valid << 12U, 0);
    return count;
  }

  /// One event: reset first, then transfers, then suspend/resume. Other
  /// flags (SOF, ESOF, ERR, PMAOVR...) are cleared and ignored.
  static auto poll() -> usb_event {
    auto const istr = detail::get_reg<"usb", "istr">(G);
    if ((istr & istr_reset) != 0) {
      clear_istr(istr_reset);
      return {usb_event::reset, 0};
    }
    if ((istr & istr_ctr) != 0) {
      auto const n = static_cast<std::uint8_t>(istr & 0xFU);
      auto const r = chep(n);
      if ((r & ep_vtrx) != 0) {
        ep_write(n, r & rw_bits, 0, 0, ep_vtrx);
        return {(r & ep_setup) != 0 ? usb_event::setup : usb_event::out, n};
      }
      ep_write(n, r & rw_bits, 0, 0, ep_vttx);
      return {usb_event::in, static_cast<std::uint8_t>(n | 0x80U)};
    }
    if ((istr & istr_susp) != 0) {
      clear_istr(istr_susp);
      return {usb_event::suspend, 0};
    }
    if ((istr & istr_wkup) != 0) {
      clear_istr(istr_wkup);
      return {usb_event::resume, 0};
    }
    if ((istr & istr_other) != 0) {
      clear_istr(istr & istr_other);
    }
    return {};
  }

  static constexpr std::uint16_t table_end =
    8 * 8; ///< The buffer table: 8 endpoints, TXBD and RXBD.
  static constexpr std::uint16_t pma_size = 1024; ///< Packet memory used.

  /// RXBD's BLSIZE/NUM_BLOCK (bits 31:26 there, 15:10 here) for a max
  /// packet: 2-byte blocks up to 62, 32-byte blocks above.
  static constexpr auto rx_count_field(std::uint16_t max) -> std::uint32_t {
    return max <= 62 ? ((max + 1U) / 2U) << 10U
                     : 0x8000U | (((max + 31U) / 32U - 1U) << 10U);
  }

private:
  static constexpr std::uint32_t cntr_usbrst = 1U << 0U;
  static constexpr std::uint32_t daddr_ef    = 1U << 7U;
  static constexpr std::uint32_t bcdr_dppu   = 1U << 15U;
  static constexpr std::uint32_t istr_ctr    = 1U << 15U;
  static constexpr std::uint32_t istr_reset  = 1U << 10U;
  static constexpr std::uint32_t istr_susp   = 1U << 11U;
  static constexpr std::uint32_t istr_wkup   = 1U << 12U;
  static constexpr std::uint32_t istr_other =
    0x63C0U; // PMAOVR, ERR, SOF, ESOF, L1REQ
  static constexpr std::uint32_t ep_vtrx    = 1U << 15U;
  static constexpr std::uint32_t ep_vttx    = 1U << 7U;
  static constexpr std::uint32_t ep_setup   = 1U << 11U;
  static constexpr std::uint32_t rw_bits    = 0x070FU; // UTYPE, EPKIND, EA
  static constexpr std::uint32_t stat_stall = 1, stat_nak = 2, stat_valid = 3;

  static auto chep(std::uint8_t n) -> std::uint32_t {
    return Mem::load(base + 4U * n);
  }

  /// One CHEPnR write: rw are the plain bits; the STAT/DTOG bits in mask are
  /// toggled to want (write-1-toggles); the VTRX/VTTX bits in clear go to 0,
  /// the other is written 1 (no change). The host-only upper half is 0.
  static void ep_write(std::uint8_t  n,
                       std::uint32_t rw,
                       std::uint32_t mask,
                       std::uint32_t want,
                       std::uint32_t clear) {
    auto const r = chep(n);
    Mem::store(base + 4U * n, (rw & rw_bits) | ((ep_vtrx | ep_vttx) & ~clear) |
                                ((r ^ want) & mask));
  }

  /// ISTR flags are cleared by writing 0; 1 leaves the others.
  static void clear_istr(std::uint32_t bits) {
    detail::set_reg<"usb", "istr">(G, ~bits & 0xFF80U);
  }

  static constexpr auto rx_bytes(std::uint16_t max) -> std::uint16_t {
    return max <= 62 ? static_cast<std::uint16_t>((max + 3U) & ~3U)
                     : static_cast<std::uint16_t>((max + 31U) / 32U * 32U);
  }

  static auto cursor() -> std::uint16_t & {
    static std::uint16_t c = table_end;
    return c;
  }
};

/// @}
} // namespace erworks::hal::ip
