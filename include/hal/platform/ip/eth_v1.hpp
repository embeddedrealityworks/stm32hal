#pragma once

/// @defgroup eth_v1 eth_v1
/// @ingroup ip
/// ETH MAC (F107, F2, F4, F7): a polled hal::ethernet_mac and hal::mdio_bus.
/// DMA through rings of 4 receive and 2 transmit descriptors with 1536-byte
/// buffers in the driver; the PHY (clause 22, address Phy) autonegotiates
/// and link() sets the MAC's speed and duplex from what it agreed.
///
/// The application sets the pins and, before init(), MII or RMII (F1
/// AFIO_MAPR.MII_RMII_SEL, F2/F4/F7 SYSCFG_PMC.MII_RMII_SEL); the PHY's
/// 25/50 MHz reference clock must run or the DMA reset never ends.
///
/// shortcut: the buffers sit wherever .bss goes and the data cache is not
/// maintained: on F7 with the D-cache on, put them in non-cacheable memory
/// (MPU) or add cache maintenance. No checksum offload, multicast filter,
/// PTP or interrupts.
#include <hal/ethernet.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup eth_v1
/// @{

/// @cond INTERNAL
namespace eth_detail {
  /// The MAC, TX and RX clock enables (F1/F2/F4/F7 ethmac*, H7 eth1*, H5 eth*).
  template <auto G>
  void enable_clocks() {
    enable_clock<G>();
    constexpr auto reg = detail::enable_reg<detail::enable_of<G>.reg>;
    if constexpr (detail::has_field<"rcc", reg, "ethmactxen", mcu::rcc>) {
      detail::set<"rcc", reg>(mcu::rcc, detail::value<"ethmactxen">{1},
                              detail::value<"ethmacrxen">{1});
    } else if constexpr (detail::has_field<"rcc", reg, "eth1txen", mcu::rcc>) {
      detail::set<"rcc", reg>(mcu::rcc, detail::value<"eth1txen">{1},
                              detail::value<"eth1rxen">{1});
    } else {
      detail::set<"rcc", reg>(mcu::rcc, detail::value<"ethtxen">{1},
                              detail::value<"ethrxen">{1});
    }
  }

  /// MDC = HCLK / divider, at most 2.5 MHz: the clock range code (CR).
  constexpr auto mdc_range(std::uint32_t hclk) -> std::uint32_t {
    if (hclk < 35'000'000) {
      return 2; // /16
    }
    if (hclk < 60'000'000) {
      return 3; // /26
    }
    if (hclk < 100'000'000) {
      return 0; // /42
    }
    if (hclk < 150'000'000) {
      return 1; // /62
    }
    if (hclk < 250'000'000) {
      return 4; // /102
    }
    return 5; // /124 (v2 only)
  }

  /// PHY registers (clause 22).
  inline constexpr std::uint8_t bmcr = 0, bmsr = 1, anar = 4, anlpar = 5;

  /// Speed and duplex both ends advertise, best first: 100 full, 100
  /// half, 10 full, 10 half.
  struct mode {
    bool fast = false, full = false;
  };

  constexpr auto agreed(std::uint16_t ours, std::uint16_t theirs) -> mode {
    auto const both = static_cast<std::uint16_t>(ours & theirs);
    if ((both & 1U << 8) != 0) {
      return {true, true};
    }
    if ((both & 1U << 7) != 0) {
      return {true, false};
    }
    return {false, (both & 1U << 6) != 0};
  }

  /// The PHY side both MACs share: reset, autonegotiation, link and mode.
  /// M gives read/write (mdio_bus) and set_mode(mode).
  template <typename M, std::uint8_t Phy>
  struct phy {
    static inline bool up = false; ///< The link was up at the last link().

    static auto start(milliseconds t) -> result<> {
      up = false;
      if (auto r = M::write(Phy, bmcr, 1U << 15, t); not r) { // reset
        return r;
      }
      auto const expired = clock{}.deadline(t);
      while (true) {
        auto const v = M::read(Phy, bmcr, t);
        if (not v) {
          return std::unexpected(v.error());
        }
        if ((*v & 1U << 15) == 0) {
          break;
        }
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return M::write(Phy, bmcr, 1U << 12 | 1U << 9,
                      t); // autonegotiate, restart
    }

    /// BMSR's link bit (latched low: the second read is now); on a new
    /// link the MAC takes the agreed mode.
    static auto link() -> bool {
      constexpr milliseconds t = 10 * mp_units::si::milli<mp_units::si::second>;
      static_cast<void>(M::read(Phy, bmsr, t));
      auto const s   = M::read(Phy, bmsr, t);
      bool const now = s and (*s & 1U << 2) != 0 and
                       (*s & 1U << 5) != 0; // link, autonegotiation done
      if (now and not up) {
        auto const a = M::read(Phy, anar, t);
        auto const p = M::read(Phy, anlpar, t);
        if (a and p) {
          M::set_mode(agreed(*a, *p));
        }
      }
      up = now;
      return now;
    }
  };

  inline constexpr std::size_t buffer_bytes = 1536, rx_count = 4, tx_count = 2;

  /// A 32-bit bus address of p (the DMA's view; truncated in host tests).
  inline auto bus(void const volatile *p) -> std::uint32_t {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
  }
} // namespace eth_detail

/// @endcond

/// ETH MAC with its DMA.
/// @tparam G the MAC instance (`mcu::ethernet_mac`).
/// @tparam Phy the PHY's MDIO address (0 on Nucleo/Discovery boards).
/// @tparam Mem register access (mapped_words on the chip).
template <auto G, std::uint8_t Phy = 0, typename Mem = mapped_words>
struct eth_v1 {
  static constexpr std::uintptr_t regs =
    detail::reg_address<"eth", "maccr">(G); ///< MACCR.
  /// Offsets.
  static constexpr std::uintptr_t maccr = 0x00, macffr = 0x04, macmiiar = 0x10,
                                  macmiidr = 0x14, maca0hr = 0x40,
                                  maca0lr = 0x44, dmabmr = 0x1000,
                                  dmatpdr = 0x1004, dmarpdr = 0x1008,
                                  dmardlar = 0x100C, dmatdlar = 0x1010,
                                  dmasr = 0x1014, dmaomr = 0x1018;
  /// MACCR bits.
  static constexpr std::uint32_t  te = 1U << 3, re = 1U << 2, dm = 1U << 11,
                                  fes = 1U << 14;
  /// Descriptor bits.
  static constexpr std::uint32_t  own = 1U << 31, tx_ic = 1U << 30,
                                  tx_ls = 1U << 29, tx_fs = 1U << 28,
                                  tx_ter = 1U << 21, rx_es = 1U << 15,
                                  rx_fs = 1U << 9, rx_ls = 1U << 8,
                                  rx_rer = 1U << 15;

  /// Normal descriptors: status, sizes, buffer, next.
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

  /// Clocks, DMA reset, the address, the rings, MAC and DMA on; the PHY
  /// reset and set autonegotiating.
  /// @return Error::timeout (no PHY clock: the DMA reset hangs; no PHY
  /// answers).
  static auto init(mac_address const &a, milliseconds t) -> result<> {
    eth_detail::enable_clocks<G>();
    wr(dmabmr, 1U); // SR
    auto const expired = clock{}.deadline(t);
    while ((rd(dmabmr) & 1U) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    wr(macmiiar, eth_detail::mdc_range(bus_hz<G>) << 2);
    wr(maca0hr, 1U << 31 | std::uint32_t{a[5]} << 8 | a[4]);
    wr(maca0lr, std::uint32_t{a[3]} << 24 | std::uint32_t{a[2]} << 16 |
                  std::uint32_t{a[1]} << 8 | a[0]);
    wr(macffr, 0); // own address and broadcast
    for (std::size_t i = 0; i < rx_ring.size(); ++i) {
      rx_ring[i][1] =
        (i + 1 == rx_ring.size() ? rx_rer : 0U) | eth_detail::buffer_bytes;
      rx_ring[i][2] = eth_detail::bus(rx_buf[i].data());
      rx_ring[i][0] = own;
    }
    for (std::size_t i = 0; i < tx_ring.size(); ++i) {
      tx_ring[i][0] = i + 1 == tx_ring.size() ? tx_ter : 0U;
      tx_ring[i][2] = eth_detail::bus(tx_buf[i].data());
    }
    rx_next = tx_next = 0;
    wr(dmabmr, 32U << 8 | 1U << 25); // PBL 32, AAB
    wr(dmardlar, eth_detail::bus(rx_ring.data()));
    wr(dmatdlar, eth_detail::bus(tx_ring.data()));
    wr(maccr, te | re);
    wr(dmaomr, 1U << 25 | 1U << 21 | 1U << 13 | 1U << 1); // RSF, TSF, ST, SR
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
    while ((d[0] & own) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    std::memcpy(tx_buf[tx_next].data(), frame.data(), frame.size());
    d[1]    = static_cast<std::uint32_t>(frame.size());
    d[0]    = (d[0] & tx_ter) | own | tx_ic | tx_ls | tx_fs;
    tx_next = (tx_next + 1) % tx_ring.size();
    wr(dmasr, 1U << 2); // TBUS
    wr(dmatpdr, 0);     // poll demand
    return {};
  }

  /// The next frame received (without FCS), up to rx.size() of it.
  /// @return its length; Error::timeout (none), Error::crc (a bad frame,
  /// dropped).
  static auto receive(std::span<std::byte> rx, milliseconds t)
    -> result<std::size_t> {
    auto      &d       = rx_ring[rx_next];
    auto const expired = clock{}.deadline(t);
    while ((d[0] & own) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    auto const        s   = d[0];
    std::size_t const fl  = (s >> 16) & 0x3FFFU; // FL, with the FCS
    std::size_t const len = fl >= 4 ? fl - 4U : 0U;
    bool const        ok  = (s & (rx_es | rx_fs | rx_ls)) == (rx_fs | rx_ls);
    std::size_t const n   = ok ? std::min(len, rx.size()) : 0;
    std::memcpy(rx.data(), rx_buf[rx_next].data(), n);
    d[0]    = own;
    rx_next = (rx_next + 1) % rx_ring.size();
    wr(dmasr, 1U << 7); // RBUS
    wr(dmarpdr, 0);
    if (not ok) {
      return std::unexpected(Error::crc);
    }
    return n;
  }

  /// MDIO read.
  static auto read(std::uint8_t phy_address, std::uint8_t reg, milliseconds t)
    -> result<std::uint16_t> {
    if (auto r = mdio(phy_address, reg, 0, t); not r) {
      return std::unexpected(r.error());
    }
    return static_cast<std::uint16_t>(rd(macmiidr));
  }

  /// MDIO write.
  static auto write(std::uint8_t  phy_address,
                    std::uint8_t  reg,
                    std::uint16_t v,
                    milliseconds  t) -> result<> {
    wr(macmiidr, v);
    return mdio(phy_address, reg, 1U << 1, t);
  }

  /// @cond INTERNAL
  static void set_mode(eth_detail::mode m) {
    wr(maccr,
       (rd(maccr) & ~(fes | dm)) | (m.fast ? fes : 0U) | (m.full ? dm : 0U));
  }

  /// @endcond

private:
  using phy = eth_detail::phy<eth_v1, Phy>;

  static auto rd(std::uintptr_t o) -> std::uint32_t {
    return Mem::load(regs + o);
  }

  static void wr(std::uintptr_t o, std::uint32_t v) {
    Mem::store(regs + o, v);
  }

  static auto
    mdio(std::uint8_t pa, std::uint8_t reg, std::uint32_t mw, milliseconds t)
      -> result<> {
    wr(macmiiar, std::uint32_t{pa & 0x1FU} << 11 |
                   std::uint32_t{reg & 0x1FU} << 6 | (rd(macmiiar) & 0x1CU) |
                   mw | 1U);
    auto const expired = clock{}.deadline(t);
    while ((rd(macmiiar) & 1U) != 0) { // MB
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
