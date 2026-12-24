#pragma once

/// @defgroup eth_v2 eth_v2
/// @ingroup ip
/// Ethernet QoS MAC (H5, H7): a polled hal::ethernet_mac and hal::mdio_bus,
/// the same shape as eth_v1: rings of 4 receive and 2 transmit descriptors
/// (normal format, tail pointers) with 1536-byte buffers in the driver; the
/// PHY autonegotiates and link() sets the MAC's speed and duplex. The MAC
/// strips the FCS (ACS, CST).
///
/// The application sets the pins and, before init(), MII or RMII (H7
/// SYSCFG_PMCR.EPIS, H5 SBS_PMCR.ETH_SEL_PHY); the PHY's reference clock
/// must run or the DMA reset never ends.
///
/// shortcut: H7's ETH DMA can't reach DTCM, and the data cache isn't
/// maintained: put the driver's buffers in D2 SRAM, non-cacheable (MPU),
/// with the linker script. One DMA channel, no checksum offload, PTP or
/// interrupts; N6's MAC (more queues) is refused.
#include <hal/platform/ip/eth_v1.hpp>

namespace erworks::hal::ip {
/// @addtogroup eth_v2
/// @{

/// @cond INTERNAL
namespace eth_detail {
  /// MACCR's address, by register prefix.
  template <auto G>
  constexpr auto qos_regs() -> std::uintptr_t {
    if constexpr (detail::has_reg<"eth", "eth_maccr", G>) {
      return detail::reg_address<"eth", "eth_maccr">(G);
    } else if constexpr (detail::has_reg<"eth", "maccr", G>) {
      return detail::reg_address<"eth", "maccr">(G);
    } else {
      return 0;
    }
  }
} // namespace eth_detail

/// @endcond

/// Ethernet QoS MAC, one DMA channel.
/// @tparam G the MAC instance (`mcu::eth`, or `mcu::ethernet_mac` on some H7
/// parts).
/// @tparam Phy the PHY's MDIO address (0 on Nucleo boards).
/// @tparam Mem register access (mapped_words on the chip).
template <auto G, std::uint8_t Phy = 0, typename Mem = mapped_words>
struct eth_v2 {
  static constexpr std::uintptr_t regs  = eth_detail::qos_regs<G>(); ///< MACCR.
  /// Offsets.
  static constexpr std::uintptr_t maccr = 0x000, macpfr = 0x008,
                                  macmdioar = 0x200, macmdiodr = 0x204,
                                  maca0hr = 0x300, maca0lr = 0x304,
                                  mtltxqomr = 0xD00, mtlrxqomr = 0xD30,
                                  dmamr = 0x1000, dmactxcr = 0x1104,
                                  dmacrxcr = 0x1108, dmactxdlar = 0x1114,
                                  dmacrxdlar = 0x111C, dmactxdtpr = 0x1120,
                                  dmacrxdtpr = 0x1128, dmactxrlr = 0x112C,
                                  dmacrxrlr = 0x1130, dmacsr = 0x1160;
  /// MACCR bits.
  static constexpr std::uint32_t  te = 1U << 1, re = 1U << 0, dm = 1U << 13,
                                  fes = 1U << 14, acs = 1U << 20, cst = 1U << 21;
  /// Descriptor word 3 bits.
  static constexpr std::uint32_t  own = 1U << 31, ioc = 1U << 30, fd = 1U << 29,
                                  ld = 1U << 28, buf1v = 1U << 24, es = 1U << 15;

  /// Normal descriptors: buffer, -, -/length, control and status.
  using descriptor = std::array<std::uint32_t volatile, 4>;
  alignas(
    32) static inline std::array<descriptor, eth_detail::rx_count> rx_ring{};
  alignas(
    32) static inline std::array<descriptor, eth_detail::tx_count> tx_ring{};
  alignas(32) static inline std::array<
    std::array<std::byte, eth_detail::buffer_bytes>,
    eth_detail::rx_count> rx_buf{};
  alignas(32) static inline std::array<
    std::array<std::byte, eth_detail::buffer_bytes>,
    eth_detail::tx_count> tx_buf{};
  static inline std::size_t rx_next = 0, tx_next = 0;

  /// Clocks, DMA reset, the address, MTL store-and-forward, the rings, MAC
  /// and DMA on; the PHY reset and set autonegotiating.
  /// @return Error::timeout (no PHY clock: the DMA reset hangs; no PHY
  /// answers).
  static auto init(mac_address const &a, milliseconds t) -> result<> {
    eth_detail::enable_clocks<G>();
    wr(dmamr, 1U); // SWR
    auto const expired = clock{}.deadline(t);
    while ((rd(dmamr) & 1U) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    wr(macmdioar, eth_detail::mdc_range(bus_hz<G>) << 8);
    wr(maca0hr, 1U << 31 | std::uint32_t{a[5]} << 8 | a[4]);
    wr(maca0lr, std::uint32_t{a[3]} << 24 | std::uint32_t{a[2]} << 16 |
                  std::uint32_t{a[1]} << 8 | a[0]);
    wr(macpfr, 0);                    // own address and broadcast
    wr(mtltxqomr, 2U << 2 | 1U << 1); // TXQEN, TSF
    wr(mtlrxqomr, 1U << 5);           // RSF
    for (std::size_t i = 0; i < tx_ring.size(); ++i) {
      tx_ring[i] = {};
    }
    for (std::size_t i = 0; i < rx_ring.size(); ++i) {
      give(i);
    }
    rx_next = tx_next = 0;
    wr(dmactxdlar, eth_detail::bus(tx_ring.data()));
    wr(dmactxrlr, eth_detail::tx_count - 1U);
    wr(dmacrxdlar, eth_detail::bus(rx_ring.data()));
    wr(dmacrxrlr, eth_detail::rx_count - 1U);
    wr(dmacrxdtpr, eth_detail::bus(&rx_ring.back()));
    wr(dmactxcr, 32U << 16); // TXPBL
    wr(dmacrxcr,
       32U << 16 | std::uint32_t{eth_detail::buffer_bytes} << 1); // RXPBL, RBSZ
    wr(maccr, cst | acs | te | re);
    wr(dmactxcr, rd(dmactxcr) | 1U); // ST
    wr(dmacrxcr, rd(dmacrxcr) | 1U); // SR
    return phy::start(t);
  }

  /// The PHY reports a link (and the MAC follows its mode).
  static auto link() -> bool {
    return phy::link();
  }

  /// One frame (destination address on, no FCS; up to 1536 bytes).
  /// @return Error::overrun (too long), Error::timeout (no free descriptor).
  static auto send(std::span<std::byte const> frame, milliseconds t)
    -> result<> {
    if (frame.size() > eth_detail::buffer_bytes) {
      return std::unexpected(Error::overrun);
    }
    auto      &d       = tx_ring[tx_next];
    auto const expired = clock{}.deadline(t);
    while ((d[3] & own) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    std::memcpy(tx_buf[tx_next].data(), frame.data(), frame.size());
    auto const n = static_cast<std::uint32_t>(frame.size());
    d[0]         = eth_detail::bus(tx_buf[tx_next].data());
    d[1]         = 0;
    d[2]         = n; // B1L
    d[3]         = own | fd | ld | n;
    tx_next      = (tx_next + 1) % tx_ring.size();
    wr(dmacsr, 1U << 2);                                // TBU
    wr(dmactxdtpr, eth_detail::bus(&tx_ring[tx_next])); // the tail: up to here
    return {};
  }

  /// The next frame received, up to rx.size() of it.
  /// @return its length; Error::timeout (none), Error::crc (a bad frame,
  /// dropped).
  static auto receive(std::span<std::byte> rx, milliseconds t)
    -> result<std::size_t> {
    auto      &d       = rx_ring[rx_next];
    auto const expired = clock{}.deadline(t);
    while ((d[3] & own) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    auto const        s  = d[3];
    bool const        ok = (s & (es | fd | ld)) == (fd | ld);
    std::size_t const n =
      ok ? std::min<std::size_t>(s & 0x7FFFU, rx.size()) : 0; // PL
    std::memcpy(rx.data(), rx_buf[rx_next].data(), n);
    give(rx_next);
    wr(dmacsr, 1U << 7); // RBU
    wr(dmacrxdtpr, eth_detail::bus(&rx_ring[rx_next]));
    rx_next = (rx_next + 1) % rx_ring.size();
    if (not ok) {
      return std::unexpected(Error::crc);
    }
    return n;
  }

  /// MDIO read.
  static auto read(std::uint8_t phy_address, std::uint8_t reg, milliseconds t)
    -> result<std::uint16_t> {
    if (auto r = mdio(phy_address, reg, 3U, t); not r) {
      return std::unexpected(r.error());
    }
    return static_cast<std::uint16_t>(rd(macmdiodr));
  }

  /// MDIO write.
  static auto write(std::uint8_t  phy_address,
                    std::uint8_t  reg,
                    std::uint16_t v,
                    milliseconds  t) -> result<> {
    wr(macmdiodr, v);
    return mdio(phy_address, reg, 1U, t);
  }

  /// @cond INTERNAL
  static void set_mode(eth_detail::mode m) {
    wr(maccr,
       (rd(maccr) & ~(fes | dm)) | (m.fast ? fes : 0U) | (m.full ? dm : 0U));
  }

  /// @endcond

private:
  using phy = eth_detail::phy<eth_v2, Phy>;

  static auto rd(std::uintptr_t o) -> std::uint32_t {
    return Mem::load(regs + o);
  }

  static void wr(std::uintptr_t o, std::uint32_t v) {
    Mem::store(regs + o, v);
  }

  /// Receive descriptor i back to the DMA.
  static void give(std::size_t i) {
    rx_ring[i][0] = eth_detail::bus(rx_buf[i].data());
    rx_ring[i][1] = 0;
    rx_ring[i][2] = 0;
    rx_ring[i][3] = own | ioc | buf1v;
  }

  /// GOC: 1 write, 3 read; CR kept.
  static auto
    mdio(std::uint8_t pa, std::uint8_t reg, std::uint32_t goc, milliseconds t)
      -> result<> {
    wr(macmdioar, std::uint32_t{pa & 0x1FU} << 21 |
                    std::uint32_t{reg & 0x1FU} << 16 |
                    (rd(macmdioar) & 0xF00U) | goc << 2 | 1U);
    auto const expired = clock{}.deadline(t);
    while ((rd(macmdioar) & 1U) != 0) { // MB
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
