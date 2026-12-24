#pragma once

/// @defgroup ucpd_v1 ucpd_v1
/// @ingroup ip
/// UCPD (G0, G4, L5, U5, H5, H7R/S, N6) as a polled hal::pd_sink: the Type-C
/// current the source advertises on CC, and one USB PD request for a fixed
/// supply. The UCPD codes BMC, ordered sets and CRC; the protocol layer is
/// here: every message received is acknowledged with GoodCRC as soon as it
/// ends (within tTransmit, 195 us, so the core must run while waiting),
/// ours are sent up to three times until the source's GoodCRC comes.
///
/// The UCPD kernel clock is HSI16 (G0, G4, L5, U5): the application keeps it
/// on (it is the reset clock on G0 and G4 only) and leaves the CC pins in
/// analog mode (G4's PB4 is NJTRST at reset). Dead-battery Rd is handed over
/// to the UCPD by init() through PWR, or on G0 SYSCFG.
///
/// shortcut: sink only, fixed supplies, SOP only, no extended messages; a
/// request nobody offers returns Error::denied without a contract (the source
/// keeps 5 V); the kernel clock is assumed 16 MHz unless given. Add PPS,
/// the source role and interrupts when a board needs them.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/usb_pd.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup ucpd_v1
/// @{

/// @cond INTERNAL
namespace ucpd_detail {
  /// A register's name in G's style: A ("cfg1", "tx_ordset"), B ("cfgr1",
  /// U5's UCPD2 style) or "ucpd_" + B (H5, U5, N6...).
  template <stdx::ct_string A, stdx::ct_string B, auto G>
  constexpr auto pick() {
    if constexpr (detail::has_reg<"ucpd", A, G>) {
      return A;
    } else if constexpr (detail::has_reg<"ucpd", B, G>) {
      return B;
    } else {
      return stdx::ct_string{"ucpd_"} + B;
    }
  }

  /// CFG1 for a kernel clock: ucpd_clk at most 12 MHz, a half-bit clock near
  /// 580 kHz (290 kbit/s), a transition window over 12 us, an inter-frame gap
  /// over 25 us; SOP and Hard Reset received.
  constexpr auto cfg1(std::uint32_t hz) -> std::uint32_t {
    std::uint32_t psc = 0;
    while ((hz >> psc) > 12'000'000U and psc < 7) {
      ++psc;
    }
    auto const clk  = hz >> psc;
    auto const div  = (clk + 290'000U) / 580'000U; // hbit_clk = clk / div
    auto const hbit = clk / (div == 0 ? 1 : div);
    auto const tw   = (hbit * 135U + 9'999'999U) / 10'000'000U; // 13.5 us
    auto const ifr  = (hbit * 29U + 999'999U) / 1'000'000U;     // 29 us
    if (div == 0 or div > 64 or tw == 0 or tw > 32 or ifr == 0 or ifr > 32) {
      return 0;
    }
    return 0x9U << 20 | psc << 17 | (tw - 1) << 11 | (ifr - 1) << 6 | (div - 1);
  }

  constexpr std::uint32_t ucpden = 1U << 31;
  /// CR: TXSEND, PHYRXEN, PHYCCSEL, ANAMODE (sink), CCENABLE (both).
  constexpr std::uint32_t txsend = 1U << 2, phyrxen = 1U << 5,
                          phyccsel = 1U << 6, sink = 1U << 9 | 3U << 10;
  /// SR flags (ICR clears the same bits).
  constexpr std::uint32_t txis = 1U << 0, txmsgdisc = 1U << 1,
                          txmsgsent = 1U << 2, txmsgabt = 1U << 3,
                          txund = 1U << 6, rxne = 1U << 8, rxorddet = 1U << 9,
                          rxhrstdet = 1U << 10, rxovr = 1U << 11,
                          rxmsgend = 1U << 12, rxerr = 1U << 13;
  constexpr std::uint32_t tx_done = txmsgdisc | txmsgsent | txmsgabt | txund;
  /// The SOP ordered set: Sync-1, Sync-1, Sync-1, Sync-2.
  constexpr std::uint32_t sop = 0x18U | 0x18U << 5 | 0x18U << 10 | 0x11U << 15;

  /// Message types: control (no data objects) and data.
  enum : std::uint8_t {
    good_crc       = 1,
    accept         = 3,
    reject         = 4,
    ps_rdy         = 6,
    get_source_cap = 7,
    wait           = 12, // control
    source_cap     = 1,
    request_msg    = 2, // data
  };

  /// A message header: type, sink and UFP, revision, id, data objects.
  constexpr auto
    header(std::uint8_t type, std::uint8_t rev, std::uint8_t id, std::size_t n)
      -> std::uint16_t {
    return static_cast<std::uint16_t>(type | rev << 6 | (id & 7U) << 9 |
                                      (n & 7U) << 12);
  }

  /// The fixed supply PDO offering mv at ma or more: its position (1 to 7), 0
  /// if none.
  constexpr auto find_fixed(std::span<std::uint32_t const> pdos,
                            std::uint32_t                  mv,
                            std::uint32_t ma) -> std::uint32_t {
    for (std::size_t i = 0; i < pdos.size(); ++i) {
      auto const p = pdos[i];
      if ((p >> 30) == 0 and (p >> 10 & 0x3FFU) * 50U == mv and
          (p & 0x3FFU) * 10U >= ma) {
        return static_cast<std::uint32_t>(i + 1);
      }
    }
    return 0;
  }

  /// A fixed supply request: position, no USB suspend, ma operating and max.
  constexpr auto rdo(std::uint32_t pos, std::uint32_t ma) -> std::uint32_t {
    auto const c = (ma + 9U) / 10U & 0x3FFU;
    return pos << 28 | 1U << 24 | c << 10 | c;
  }
} // namespace ucpd_detail

/// @endcond

/// UCPD port as a USB PD sink.
/// @tparam G the instance (`mcu::ucpd1`, H7R/S `mcu::ucpd`).
/// @tparam KernelHz the UCPD kernel clock (HSI16 where it's fixed).
template <auto G, std::uint32_t KernelHz = 16'000'000>
struct ucpd_v1 {
  static constexpr auto cfg1_r = ucpd_detail::pick<"cfg1", "cfgr1", G>();
  static constexpr auto cr_r   = ucpd_detail::pick<"cr", "cr", G>();
  static constexpr auto sr_r   = ucpd_detail::pick<"sr", "sr", G>();
  static constexpr auto icr_r  = ucpd_detail::pick<"icr", "icr", G>();
  static constexpr auto ord_r =
    ucpd_detail::pick<"tx_ordset", "tx_ordsetr", G>();
  static constexpr auto sz_r = ucpd_detail::pick<"tx_paysz", "tx_payszr", G>();
  static constexpr auto txdr_r = ucpd_detail::pick<"txdr", "txdr", G>();
  static constexpr auto rxdr_r = ucpd_detail::pick<"rxdr", "rxdr", G>();
  static_assert(detail::has_reg<"ucpd", cr_r, G>, "hal: not a UCPD instance");
  static constexpr std::uint32_t cfg1 = ucpd_detail::cfg1(KernelHz);
  static_assert(cfg1 != 0, "hal: UCPD kernel clock out of range");

  /// Clock, bit timing, sink on both CC lines, dead-battery Rd released.
  static void init() {
    enable_clock<G>();
    set<cfg1_r>(cfg1);
    set<cfg1_r>(cfg1 | ucpd_detail::ucpden);
    set<cr_r>(ucpd_detail::sink);
    dead_battery_off();
    tx_id    = 0;
    rev      = 1;
    contract = false;
  }

  /// The current advertised on the stronger CC line.
  static auto offer() -> type_c_current {
    auto const sr = get<sr_r>();
    auto const v  = std::max(sr >> 16 & 3U, sr >> 18 & 3U);
    return static_cast<type_c_current>(v);
  }

  /// Waits for the source's capabilities (asks again if a contract exists),
  /// requests the fixed supply at v with ma, and waits for PS_RDY.
  /// @return Error::denied (not offered, Reject or Wait), Error::bus (hard
  /// reset or a message not acknowledged), Error::timeout.
  static auto request(millivolts v, std::uint16_t ma, milliseconds t)
    -> result<> {
    using namespace ucpd_detail;
    auto const expired = clock{}.deadline(t);
    auto const sr      = get<sr_r>();
    set<cr_r>(sink | phyrxen |
              ((sr >> 18 & 3U) > (sr >> 16 & 3U) ? phyccsel : 0U));
    if (contract) {
      if (auto const r = send(header(get_source_cap, rev, tx_id, 0), {});
          not r) {
        return r;
      }
    }
    message m{};
    do {
      if (auto const r = receive(m, expired); not r) {
        return r;
      }
    } while (not is_data(m, source_cap));
    rev            = std::min<std::uint8_t>(m.header >> 6 & 3U, 2);
    auto const pos = find_fixed(
      std::span{m.obj}.first(count(m)),
      v.numerical_value_in(mp_units::si::milli<mp_units::si::volt>), ma);
    if (pos == 0) {
      return std::unexpected(Error::denied);
    }
    contract = false;
    std::array const rq{rdo(pos, ma)};
    if (auto const r = send(header(request_msg, rev, tx_id, 1), rq); not r) {
      return r;
    }
    bool accepted = false;
    while (true) {
      if (auto const r = receive(m, expired); not r) {
        return r;
      }
      if (is_control(m, accept)) {
        accepted = true;
      } else if (is_control(m, reject) or is_control(m, wait)) {
        return std::unexpected(Error::denied);
      } else if (accepted and is_control(m, ps_rdy)) {
        contract = true;
        return {};
      }
    }
  }

private:
  struct message {
    std::uint16_t                header;
    std::array<std::uint32_t, 8> obj; // 7 data objects and the CRC
  };

  static auto count(message const &m) -> std::size_t {
    return m.header >> 12 & 7U;
  }

  static auto is_control(message const &m, std::uint8_t type) -> bool {
    return count(m) == 0 and (m.header & 0x1FU) == type;
  }

  static auto is_data(message const &m, std::uint8_t type) -> bool {
    return count(m) != 0 and (m.header & 0x1FU) == type;
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"ucpd", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"ucpd", R>(G);
  }

  /// One read-modify-write setting F in P's register R, if P has it.
  template <auto P, stdx::ct_string K, stdx::ct_string R, stdx::ct_string F>
  static auto set_if() -> bool {
    if constexpr (detail::has_field<K, R, F, P>) {
      if constexpr (detail::has_enable<P>) {
        enable_clock<P>();
      }
      detail::set_reg<K, R>(P, detail::get_reg<K, R>(P) |
                                 detail::field_mask<K, R, F, P>);
      return true;
    } else {
      return false;
    }
  }

  /// UCPDx_DBDIS (PWR) or UCPDx_STROBE (G0's SYSCFG); nothing on N6.
  static void dead_battery_off() {
    constexpr bool second = std::string_view{decltype(G)::name} == "ucpd2";
    if constexpr (second) {
      static_cast<void>(
        set_if<mcu::exticr, "syscfg", "cfgr1", "ucpd2_strobe">());
    } else {
      static_cast<void>(
        set_if<mcu::pwr, "pwr", "pwr_cr3", "ucpd1_dbdis">() or
        set_if<mcu::pwr, "pwr", "cr3", "ucpd_dbdis">() or
        set_if<mcu::pwr, "pwr", "pwr_ucpdr", "ucpd_dbdis">() or
        set_if<mcu::exticr, "syscfg", "cfgr1", "ucpd1_strobe">());
    }
  }

  /// The next valid message into m, GoodCRC sent for it (a GoodCRC itself is
  /// returned unanswered).
  /// @return Error::bus on a hard reset, Error::timeout.
  static auto receive(message &m, auto const &expired) -> result<> {
    using namespace ucpd_detail;
    std::array<std::uint8_t, 2 + sizeof m.obj> b{};
    std::size_t                                n = 0;
    while (true) {
      auto const sr = get<sr_r>();
      if ((sr & rxhrstdet) != 0) {
        set<icr_r>(rxhrstdet);
        tx_id    = 0;
        contract = false;
        return std::unexpected(Error::bus);
      }
      if ((sr & rxne) != 0) {
        auto const byte = static_cast<std::uint8_t>(get<rxdr_r>());
        if (n < b.size()) {
          b[n++] = byte;
        }
      } else if ((sr & rxmsgend) != 0) {
        set<icr_r>(rxmsgend | rxorddet | rxovr);
        if ((sr & rxerr) == 0 and n >= 2) {
          m.header = static_cast<std::uint16_t>(b[0] | b[1] << 8);
          for (std::size_t i = 0; i < m.obj.size(); ++i) {
            m.obj[i] = std::uint32_t{b[2 + 4 * i]} |
                       std::uint32_t{b[3 + 4 * i]} << 8 |
                       std::uint32_t{b[4 + 4 * i]} << 16 |
                       std::uint32_t{b[5 + 4 * i]} << 24;
          }
          if (is_control(m, good_crc)) {
            return {};
          }
          if (transmit(header(good_crc, rev, m.header >> 9 & 7U, 0), {})) {
            return {};
          }
        }
        n = 0; // a bad CRC, or our GoodCRC lost: the source sends it again
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  /// One message out on SOP; true once the UCPD sent it.
  static auto transmit(std::uint16_t h, std::span<std::uint32_t const> obj)
    -> bool {
    using namespace ucpd_detail;
    std::array<std::uint8_t, 2 + 7 * 4> b{static_cast<std::uint8_t>(h),
                                          static_cast<std::uint8_t>(h >> 8)};
    for (std::size_t i = 0; i < obj.size() and i < 7; ++i) {
      for (std::size_t k = 0; k < 4; ++k) {
        b[2 + 4 * i + k] = static_cast<std::uint8_t>(obj[i] >> (8 * k));
      }
    }
    auto const n = 2 + 4 * std::min<std::size_t>(obj.size(), 7);
    set<ord_r>(sop);
    set<sz_r>(static_cast<std::uint32_t>(n));
    set<cr_r>(get<cr_r>() | txsend);
    std::size_t   i       = 0;
    auto const    expired = clock{}.deadline(2 * units::ms);
    std::uint32_t sr      = 0;
    while (((sr = get<sr_r>()) & tx_done) == 0) {
      if ((sr & txis) != 0 and i < n) {
        set<txdr_r>(b[i++]);
      }
      if (expired()) {
        return false;
      }
    }
    set<icr_r>(tx_done);
    return (sr & txmsgsent) != 0;
  }

  /// Our message, up to three times until the source's GoodCRC with its id.
  /// @return Error::bus if never acknowledged, or a hard reset.
  static auto send(std::uint16_t h, std::span<std::uint32_t const> obj)
    -> result<> {
    for (int attempt = 0; attempt < 3; ++attempt) {
      if (not transmit(h, obj)) {
        continue;
      }
      message    m{};
      auto const r =
        receive(m, clock{}.deadline(2 * units::ms)); // tReceive: 1.1 ms
      if (not r and r.error() == Error::bus) {
        return r;
      }
      if (r and is_control(m, ucpd_detail::good_crc) and
          (m.header >> 9 & 7U) == tx_id) {
        tx_id = static_cast<std::uint8_t>((tx_id + 1) & 7U);
        return {};
      }
    }
    return std::unexpected(Error::bus);
  }

  static inline std::uint8_t tx_id    = 0;
  static inline std::uint8_t rev      = 1; // PD 2.0 until the source says
  static inline bool         contract = false;
};

/// @}
} // namespace erworks::hal::ip
