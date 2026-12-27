#pragma once

/// @defgroup usb_fs_v1 usb_fs_v1
/// @ingroup ip
/// USB full-speed device (F0, F1, F3, G4, L0, L1, L4x2/L4x3, L5: EPnR, CNTR,
/// ISTR, DADDR, BTABLE and a packet memory): a polled hal::usb_controller. The
/// application sets the pins PA11/PA12 (F3: alternate 14, L4, L5: 10, the
/// others: nothing), the 48 MHz clock and, on L4 and L5, the USB supply (PWR
/// USV). Without a DPPU bit it re-enumerates by pulling D+ (PA12) low ~10 ms
/// before init().
///
/// The CPU sees the packet memory in one of two ways: 512 bytes with a gap
/// after every halfword (F1, F302/F303xB/C, F373, L1), or 1 KB without gaps
/// (the others).
///
/// shortcut: isochronous double buffering isn't done; L1's pull-up (SYSCFG
/// PMC) is the application's.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/usb.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup usb_fs_v1
/// @{

/// @cond INTERNAL
namespace usb_fs_detail {
  /// The packet memory as the CPU sees it.
  struct memory {
    unsigned      stride; ///< Bytes from one halfword to the next.
    std::uint16_t size;   ///< Bytes the endpoints can use.
  };

  /// @param family the part's (`mcu::config::mcu_family`).
  /// @param name its full name: STM32F303VCTX, the size letter at 10.
  constexpr auto memory_of(std::string_view family, std::string_view name)
    -> memory {
    char const flash = name[10];
    if (family == "f1" or family == "l1" or name.starts_with("STM32F373") or
        (family == "f3" and (flash == 'B' or flash == 'C'))) {
      return {4, 512};
    }
    // The CAN has the last 256 bytes on F0 and F3.
    return {2, static_cast<std::uint16_t>(
                 family == "f0" or family == "f3" ? 768 : 1024)};
  }
} // namespace usb_fs_detail

/// @endcond

/// USB FS device controller.
/// @tparam G the instance (`mcu::usb`, `mcu::usb_fs` or `mcu::usb_fs_device`).
/// @tparam Mem memory access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct usb_fs_v1 {
  /// The packet memory of this part.
  static constexpr auto memory =
    usb_fs_detail::memory_of(mcu::config::mcu_family, mcu::config::mcu_name);

  /// 48 MHz to run from, checked where the clocks are set: the reset clock is
  /// for builds that do not run.
  static_assert(not kernel_clock<G>.has_mux or kernel_clock<G>.hz != 0 or
                  not mcu::config::clocks::configured,
                "hal: no 48 MHz for USB: give a PLL output its 48 MHz, or use "
                "a part with HSI48");

  /// Clock on, out of power down and reset, no address.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"usb", "cntr">(G, cntr_fres); // PDWN off, still in reset
    for (std::uint32_t volatile i = 0; i < 200; i = i + 1) { // tSTARTUP, 1 us
    }
    detail::set_reg<"usb", "cntr">(G, 0);
    detail::set_reg<"usb", "istr">(G, 0);
    detail::set_reg<"usb", "btable">(G, 0);
    cursor() = table_end;
  }

  /// The D+ pull-up, where the chip has one (BCDR.DPPU); else the board's.
  static void connect(bool on) {
    if constexpr (detail::has_field<"usb", "bcdr", "dppu", G>) {
      detail::set<"usb", "bcdr">(G, detail::value<"dppu">{on ? 1U : 0U});
    }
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
    auto const size = static_cast<std::uint16_t>((max + 1U) & ~1U);
    if (cursor() + (in ? size : 0) + (out ? rx_bytes(max) : 0) > memory.size) {
      return;
    }
    std::uint32_t want = 0, mask = 0;
    if (in) {
      btable(n, 0, cursor());
      btable(n, 1, 0);
      cursor() += size;
      want     |= stat_nak << 4U; // DTOG_TX 0
      mask     |= 0x0070U;
    }
    if (out) {
      btable(n, 2, cursor());
      btable(n, 3, rx_count_field(max));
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
    ep_write(n, epr(n) & rw_bits, mask, want, 0);
  }

  /// Copies tx into the IN buffer and arms it; false while the last packet
  /// is still waiting for the host.
  static auto write(std::uint8_t ep, std::span<std::uint8_t const> tx) -> bool {
    auto const n = static_cast<std::uint8_t>(ep & 0x7FU);
    if (((epr(n) >> 4U) & 3U) == stat_valid) {
      return false;
    }
    std::uint16_t const a = btable(n, 0);
    for (std::size_t i = 0; i < tx.size(); i += 2) {
      auto const hi = i + 1 < tx.size() ? tx[i + 1] : std::uint8_t{0};
      pma(a + i, static_cast<std::uint16_t>(tx[i] | (hi << 8U)));
    }
    btable(n, 1, static_cast<std::uint16_t>(tx.size()));
    ep_write(n, epr(n) & rw_bits, 0x0030U, stat_valid << 4U, 0);
    return true;
  }

  /// Copies the received packet (up to rx.size()) and re-arms the endpoint.
  static auto read(std::uint8_t ep, std::span<std::uint8_t> rx) -> std::size_t {
    auto const          n = static_cast<std::uint8_t>(ep & 0x7FU);
    std::uint16_t const a = btable(n, 2);
    std::size_t const   count =
      std::min<std::size_t>(btable(n, 3) & 0x3FFU, rx.size());
    for (std::size_t i = 0; i < count; i += 2) {
      std::uint16_t const w = pma(a + i);
      rx[i]                 = static_cast<std::uint8_t>(w);
      if (i + 1 < count) {
        rx[i + 1] = static_cast<std::uint8_t>(w >> 8U);
      }
    }
    ep_write(n, epr(n) & rw_bits, 0x3000U, stat_valid << 12U, 0);
    return count;
  }

  /// One event: reset first, then transfers, then suspend/resume. Other
  /// flags (SOF, ESOF, ERR, PMAOVR) are cleared and ignored.
  static auto poll() -> usb_event {
    auto const istr = detail::get_reg<"usb", "istr">(G);
    if ((istr & istr_reset) != 0) {
      clear_istr(istr_reset);
      return {usb_event::reset, 0};
    }
    if ((istr & istr_ctr) != 0) {
      auto const n = static_cast<std::uint8_t>(istr & 0xFU);
      auto const r = epr(n);
      if ((r & epr_ctr_rx) != 0) {
        ep_write(n, r & rw_bits, 0, 0, epr_ctr_rx);
        return {(r & epr_setup) != 0 ? usb_event::setup : usb_event::out, n};
      }
      ep_write(n, r & rw_bits, 0, 0, epr_ctr_tx);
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

private:
  static constexpr std::uint32_t cntr_fres  = 1U << 0U;
  static constexpr std::uint32_t daddr_ef   = 1U << 7U;
  static constexpr std::uint32_t istr_ctr   = 1U << 15U;
  static constexpr std::uint32_t istr_reset = 1U << 10U;
  static constexpr std::uint32_t istr_susp  = 1U << 11U;
  static constexpr std::uint32_t istr_wkup  = 1U << 12U;
  static constexpr std::uint32_t istr_other = 0x6300U; // PMAOVR, ERR, SOF, ESOF
  static constexpr std::uint32_t epr_ctr_rx = 1U << 15U;
  static constexpr std::uint32_t epr_ctr_tx = 1U << 7U;
  static constexpr std::uint32_t epr_setup  = 1U << 11U;
  static constexpr std::uint32_t rw_bits    = 0x070FU; // EP_TYPE, EP_KIND, EA
  static constexpr std::uint32_t stat_stall = 1, stat_nak = 2, stat_valid = 3;
  static constexpr std::uint16_t table_end = 8 * 8; // BTABLE at 0, 8 endpoints

  static auto base() -> std::uintptr_t {
    return detail::reg_address<"usb", "ep0r">(G);
  }

  static auto epr(std::uint8_t n) -> std::uint32_t {
    return Mem::load(base() + 4U * n);
  }

  /// One EPnR write: rw are the plain bits; the STAT/DTOG bits in mask are
  /// toggled to want (write-1-toggles); the CTR bits in clear go to 0, the
  /// other CTR is written 1 (no change).
  static void ep_write(std::uint8_t  n,
                       std::uint32_t rw,
                       std::uint32_t mask,
                       std::uint32_t want,
                       std::uint32_t clear) {
    auto const r = epr(n);
    Mem::store(base() + 4U * n, (rw & rw_bits) |
                                  ((epr_ctr_rx | epr_ctr_tx) & ~clear) |
                                  ((r ^ want) & mask));
  }

  /// ISTR flags are cleared by writing 0; 1 leaves the others.
  static void clear_istr(std::uint32_t bits) {
    detail::set_reg<"usb", "istr">(G, ~bits & 0xFF00U);
  }

  /// The 16-bit packet memory word at local byte address a (even).
  static auto pma(std::uint32_t a) -> std::uint16_t {
    return Mem::load16(pma_at(a));
  }

  static void pma(std::uint32_t a, std::uint16_t v) {
    Mem::store16(pma_at(a), v);
  }

  static auto pma_at(std::uint32_t a) -> std::uintptr_t {
    return base() + 0x400U + a * memory.stride / 2;
  }

  /// Buffer table entry k of endpoint n: ADDR_TX, COUNT_TX, ADDR_RX, COUNT_RX.
  static auto btable(std::uint8_t n, unsigned k) -> std::uint16_t {
    return pma(8U * n + 2U * k);
  }

  static void btable(std::uint8_t n, unsigned k, std::uint16_t v) {
    pma(8U * n + 2U * k, v);
  }

  /// COUNT_RX's BL_SIZE/NUM_BLOCK for a max packet: 2-byte blocks up to 62,
  /// 32-byte blocks above.
  static constexpr auto rx_count_field(std::uint16_t max) -> std::uint16_t {
    return max <= 62 ? static_cast<std::uint16_t>(((max + 1U) / 2U) << 10U)
                     : static_cast<std::uint16_t>(
                         0x8000U | (((max + 31U) / 32U - 1U) << 10U));
  }

  static constexpr auto rx_bytes(std::uint16_t max) -> std::uint16_t {
    return max <= 62 ? static_cast<std::uint16_t>((max + 1U) & ~1U)
                     : static_cast<std::uint16_t>((max + 31U) / 32U * 32U);
  }

  static auto cursor() -> std::uint16_t & {
    static std::uint16_t c = table_end;
    return c;
  }
};

/// @}
} // namespace erworks::hal::ip
