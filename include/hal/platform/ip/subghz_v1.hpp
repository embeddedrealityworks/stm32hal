#pragma once

/// @defgroup subghz_v1 subghz_v1
/// @ingroup ip
/// STM32WL SUBGHZ radio in LoRa mode: a hal::packet_radio. The radio is an
/// SX126x core on SUBGHZSPI (the part data's spi3 at 0x5801'0000), its chip
/// select in PWR SUBGHZSPICR.NSS (SUBGHZSPI driven here, polled, as ST's
/// SUBGHZSPI_Init/_Transmit/_Receive: hal::spi would need its IRQ, missing
/// from WLE5's vector table though CMSIS has SUBGHZSPI_IRQn 44), BUSY in PWR
/// SR2.RFBUSYS, reset in RCC CSR.RFRST. Transport after ST's HAL
/// (HAL_SUBGHZ_Init, _ExecSetCmd, _ExecGetCmd, _ReadBuffer); commands after the
/// SX126x datasheet and ST's SubGHz_Phy (SUBGRF_Init, _SetRfFrequency,
/// _CalibrateImage, _SetTxParams).
///
/// Explicit header, coding rate 4/5, 8-symbol preamble, payload CRC on, the
/// public sync word 0x3444 (as hal::device::sx1276), so the two talk to each
/// other at the same SF and bandwidth.
///
/// shortcut: the IRQ status is read every millisecond or two (no radio
/// interrupt), LDO regulator only (no SMPS), no FSK/BPSK/LR-FHSS, CAD or
/// duty-cycled RX; add the SUBGHZ_Radio IRQ when the CPU should sleep while
/// it listens, SMPS when the board has its inductor.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/radio.hpp>
#include <hal/sender.hpp>

#include <stm32/mcu.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>
#include <async/then.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup subghz_v1
/// @{

/// Which power amplifier the board wires to its antenna (SetPaConfig).
enum class subghz_pa : std::uint8_t {
  low,  ///< LP PA, RFO_LP: -17 to +14 dBm.
  high, ///< HP PA, RFO_HP: -9 to +22 dBm.
};

/// The radio's TCXO supply on PB0-VDDTCXO (SetDio3AsTcxoCtrl), or a crystal.
enum class subghz_tcxo : std::int8_t {
  none = -1,
  v1_6,
  v1_7,
  v1_8,
  v2_2,
  v2_4,
  v2_7,
  v3_0,
  v3_3
};

/// A board without an RF switch to set (or one the application sets).
struct no_rf_switch {
  static void tx() {}

  static void rx() {}

  static void off() {}
};

/// The WL's SUBGHZ radio, LoRa: a hal::packet_radio.
/// @tparam Sf spreading factor, 7 to 12.
/// @tparam BwKhz bandwidth: 125, 250 or 500 kHz.
/// @tparam Pa the amplifier the board uses.
/// @tparam Tcxo the TCXO voltage (NUCLEO-WL55JC: 1.7 V), or none for a crystal.
/// @tparam Switch the board's RF switch: static tx(), rx(), off().
template <unsigned    Sf    = 7,
          unsigned    BwKhz = 125,
          subghz_pa   Pa    = subghz_pa::low,
          subghz_tcxo Tcxo  = subghz_tcxo::none,
          typename Switch   = no_rf_switch>
struct subghz_v1 {
  static_assert(
    Sf >= 7 and Sf <= 12,
    "subghz: spreading factor 7 to 12 (SF5/6 need implicit headers)");
  static_assert(BwKhz == 125 or BwKhz == 250 or BwKhz == 500,
                "subghz: bandwidth 125, 250 or 500 kHz");

  /// SUBGHZSPI: controller, software NSS, 8-bit frames, SCK at most 16 MHz.
  struct link {
    static constexpr auto          G  = mcu::spi3;
    static constexpr std::uint32_t br = [] { // SCK = PCLK3 / 2^(br + 1)
      std::uint32_t b = 0;
      while (b < 7 and (bus_hz<G> >> (b + 1)) > 16'000'000U) {
        ++b;
      }
      return b;
    }();
    static constexpr std::uint32_t cr1 =
      1U << 2 | br << 3 | 1U << 8 | 1U << 9; // MSTR, BR, SSI, SSM

    static void init() {
      enable_clock<G>();
      detail::set_reg<"spi", "cr1">(G, 0);
      detail::set_reg<"spi", "cr1">(G, cr1);
      detail::set_reg<"spi", "cr2">(G, 1U << 12 | 7U << 8); // FRXTH, DS 8 bits
      detail::set_reg<"spi", "cr1">(G, cr1 | 1U << 6);      // SPE
    }

    // Full duplex over the longer of tx and rx; a short tx is padded with 0xFF.
    static auto transfer(std::span<std::uint8_t const> tx,
                         std::span<std::uint8_t>       rx) -> result<> {
      for (std::size_t i = 0; i < std::max(tx.size(), rx.size()); ++i) {
        std::uint8_t const out = i < tx.size() ? tx[i] : 0xFFU;
        if (auto e = until([] {
              return (detail::get_reg<"spi", "sr">(G) & 1U << 1) != 0;
            });
            not e) { // TXE
          return e;
        }
        detail::set_reg8<"spi", "dr">(G, out);
        if (auto e = until([] {
              return (detail::get_reg<"spi", "sr">(G) & 1U) != 0;
            });
            not e) { // RXNE
          return e;
        }
        auto const in = detail::get_reg8<"spi", "dr">(G);
        if (i < rx.size()) {
          rx[i] = in;
        }
      }
      return {};
    }
  };

  /// Opcodes (SX126x datasheet, RM0453 table "Radio commands").
  enum op : std::uint8_t {
    clear_errors    = 0x07,
    set_irq         = 0x08,
    write_reg       = 0x0D,
    write_buf       = 0x0E,
    get_irq         = 0x12,
    get_rx_buf      = 0x13,
    get_pkt         = 0x14,
    read_reg        = 0x1D,
    read_buf        = 0x1E,
    clear_irq       = 0x02,
    set_standby     = 0x80,
    set_rx          = 0x82,
    set_tx          = 0x83,
    set_freq        = 0x86,
    set_type        = 0x8A,
    set_mod         = 0x8B,
    set_pkt         = 0x8C,
    set_tx_params   = 0x8E,
    set_base        = 0x8F,
    set_pa          = 0x95,
    set_regulator   = 0x96,
    set_tcxo        = 0x97,
    calibrate       = 0x89,
    calibrate_image = 0x98,
  };

  /// IRQ bits: TxDone, RxDone, CrcErr, Timeout.
  static constexpr std::uint16_t tx_done = 1U << 0, rx_done = 1U << 1,
                                 crc_error = 1U << 6, timeout = 1U << 9,
                                 irqs = tx_done | rx_done | crc_error | timeout;
  static constexpr std::uint8_t  bw   = BwKhz == 125   ? 0x04
                                        : BwKhz == 250 ? 0x05
                                                       : 0x06;
  static constexpr std::uint8_t  ldro =
    (1U << Sf) / BwKhz > 16 ? 1 : 0; ///< A symbol over 16 ms.

  /// RF_FREQ for a carrier: f x 2^25 / 32 MHz.
  static constexpr auto rf_freq(std::uint64_t f) -> std::uint32_t {
    return static_cast<std::uint32_t>((f << 25U) / 32'000'000U);
  }

  /// CalibrateImage's band for a carrier (SubGHz_Phy's table); none under 425
  /// MHz.
  static constexpr auto image_band(std::uint64_t f)
    -> std::array<std::uint8_t, 2> {
    return f > 900'000'000U   ? std::array<std::uint8_t, 2>{0xE1, 0xE9}
           : f > 850'000'000U ? std::array<std::uint8_t, 2>{0xD7, 0xDB}
           : f > 770'000'000U ? std::array<std::uint8_t, 2>{0xC1, 0xC5}
           : f > 460'000'000U ? std::array<std::uint8_t, 2>{0x75, 0x81}
           : f > 425'000'000U ? std::array<std::uint8_t, 2>{0x6B, 0x6F}
                              : std::array<std::uint8_t, 2>{};
  }

  /// Resets the radio, then standby, TCXO, LoRa, frequency, image
  /// calibration, PA and power, modem and packet settings, sync word, IRQs.
  /// @return a sender; fails with Error::denied for a frequency off 150-960 MHz
  /// or a power off the PA's range; Error::timeout if the radio stays busy.
  static auto init(radio_config const &c) -> async::sender auto {
    return result_of([c]() -> result<> {
      auto const f =
        std::uint64_t{c.frequency.numerical_value_in(mp_units::si::hertz)};
      constexpr int lo = Pa == subghz_pa::low ? -17 : -9,
                    hi = Pa == subghz_pa::low ? 14 : 22;
      if (f < 150'000'000U or f > 960'000'000U or c.power_dbm < lo or
          c.power_dbm > hi) {
        return std::unexpected(Error::denied);
      }
      link::init();
      detail::set<"rcc", "csr">(mcu::rcc, detail::value<"rfrst">{1});
      detail::set<"rcc", "csr">(mcu::rcc, detail::value<"rfrst">{0});
      if (auto e = until([] {
            return detail::get<"rcc", "csr", "rfrstf">(mcu::rcc) == 0;
          });
          not e) {
        return e;
      }
      nss(true);
      if (auto e = wake(); not e) {
        return e;
      }
      auto const r    = rf_freq(f);
      auto const band = image_band(f);
      auto const pa = Pa == subghz_pa::low
                        ? std::array<std::uint8_t, 4>{set_pa, 0x04, 0x00, 0x01}
                        : std::array<std::uint8_t, 4>{set_pa, 0x04, 0x07, 0x00};
      if (auto e = cmd(std::array<std::uint8_t, 2>{set_standby, 0x00});
          not e) { // STDBY_RC
        return e;
      }
      if constexpr (Tcxo != subghz_tcxo::none) {
        // 5 ms start-up in 15.625 us steps; then calibrate everything on the
        // TCXO, and drop the start-up error the radio flagged before the TCXO
        // ran.
        for (auto const &b : {
               std::array<std::uint8_t, 5>{
                                           set_tcxo, static_cast<std::uint8_t>(Tcxo), 0x00, 0x01, 0x40},
               {calibrate, 0x7F},
               {clear_errors, 0x00, 0x00}
        }) {
          if (auto e = cmd(std::span{b}.first(b[0] == set_tcxo    ? 5U
                                              : b[0] == calibrate ? 2U
                                                                  : 3U));
              not e) {
            return e;
          }
        }
      }
      for (auto const &b : {
             std::array<std::uint8_t, 7>{set_regulator, 0x00},
             {set_base, 0x00, 0x00},
             {set_type, 0x01},
             {set_freq, static_cast<std::uint8_t>(r >> 24),
                                         static_cast<std::uint8_t>(r >> 16),
                                         static_cast<std::uint8_t>(r >> 8), static_cast<std::uint8_t>(r)},
             {pa[0], pa[1], pa[2], pa[3], 0x01},
             {set_tx_params, static_cast<std::uint8_t>(c.power_dbm),
                                         0x04}, // 200 us ramp
             {set_mod, static_cast<std::uint8_t>(Sf), bw, 0x01, ldro},
             {write_reg, 0x07, 0x40, 0x34, 0x44}, // LoRa sync word: public
             {set_irq, irqs >> 8, irqs & 0xFF, irqs >> 8, irqs & 0xFF, 0x00,
                                         0x00}
      }) {
        if (auto e = cmd(std::span{b}.first(length(b[0]))); not e) {
          return e;
        }
      }
      if (band[0] != 0) {
        if (auto e = cmd(
              std::array<std::uint8_t, 3>{calibrate_image, band[0], band[1]});
            not e) {
          return e;
        }
      }
      return packet(255);
    });
  }

  /// Sends one packet (1 to 255 bytes).
  /// @return a sender that completes on TxDone, or fails with Error::denied for
  /// an empty or too long packet. tx must live until it completes.
  static auto send(std::span<std::byte const> tx) -> async::sender auto {
    return transfer(
             result_of([tx]() -> result<> {
               if (tx.empty() or tx.size() > 255) {
                 return std::unexpected(Error::denied);
               }
               std::array<std::uint8_t, 257> b{write_buf, 0x00};
               std::ranges::transform(tx, b.begin() + 2, [](std::byte x) {
                 return static_cast<std::uint8_t>(x);
               });
               return standby()
                 .and_then([&] {
                   return packet(static_cast<std::uint8_t>(tx.size()));
                 })
                 .and_then([&] {
                   return cmd(std::span{b}.first(tx.size() + 2));
                 })
                 .and_then([] {
                   return modulation_fix();
                 })
                 .and_then([] {
                   return cmd(
                     std::array<std::uint8_t, 3>{clear_irq, 0xFF, 0xFF});
                 })
                 .and_then([] {
                   Switch::tx();
                   return cmd(std::array<std::uint8_t, 4>{set_tx, 0, 0, 0});
                 });
             }),
             tx_done) |
           async::then([](std::uint16_t) {});
  }

  /// Listens until a packet arrives; up to rx.size() bytes of it are kept.
  /// @return a sender that completes with its length, or fails with Error::crc
  /// for a corrupt one. rx must live until then.
  static auto receive(std::span<std::byte> rx) -> async::sender auto {
    return transfer(result_of([] {
                      return standby()
                        .and_then([] {
                          return packet(255);
                        })
                        .and_then([] {
                          return cmd(
                            std::array<std::uint8_t, 3>{clear_irq, 0xFF, 0xFF});
                        })
                        .and_then([] {
                          Switch::rx();
                          return cmd(
                            std::array<std::uint8_t, 4>{set_rx, 0, 0, 0});
                        });
                    }),
                    rx_done) |
           async::let_value([rx](std::uint16_t flags) {
             return result_of([rx, flags]() -> result<std::size_t> {
               if ((flags & crc_error) != 0) {
                 return std::unexpected(Error::crc);
               }
               return read_packet(rx);
             });
           });
  }

  /// The last packet's RSSI in dBm.
  static auto rssi() -> std::int16_t {
    return last_rssi;
  }

private:
  static inline std::int16_t    last_rssi = 0;
  static constexpr milliseconds busy_timeout =
    20 * mp_units::si::milli<mp_units::si::second>;

  // Bytes of a fixed-length command in init's table, opcode included.
  static constexpr auto length(std::uint8_t o) -> std::size_t {
    switch (o) {
    case set_regulator:
    case set_type:
      return 2;
    case set_base:
    case set_tx_params:
      return 3;
    case set_freq:
    case set_pa:
    case set_mod:
    case write_reg:
      return 5;
    default:
      return 7; // set_irq
    }
  }

  static void nss(bool high) {
    detail::set<"pwr", "subghzspicr">(mcu::pwr,
                                      detail::value<"nss">{high ? 1U : 0U});
  }

  template <typename F>
  static auto until(F done) -> result<> {
    auto const expired = clock{}.deadline(busy_timeout);
    while (not done()) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

  static auto not_busy() -> result<> {
    return until([] {
      return detail::get<"pwr", "sr2", "rfbusys">(mcu::pwr) == 0;
    });
  }

  // The radio leaves sleep (where reset leaves it) on NSS low; BUSY falls once
  // it is up.
  static auto wake() -> result<> {
    nss(false);
    auto r = not_busy();
    nss(true);
    return r;
  }

  // One command: NSS low, the bytes, NSS high, then BUSY low (ExecSetCmd).
  static auto cmd(std::span<std::uint8_t const> b) -> result<> {
    if (auto e = not_busy(); not e) {
      return e;
    }
    nss(false);
    auto r = link::transfer(b, {});
    nss(true);
    return r.and_then([] {
      return not_busy();
    });
  }

  // Opcode, an argument for the buffer and register reads, the status byte,
  // then out (ExecGetCmd, ReadBuffer).
  static auto get(std::uint8_t                o,
                  std::optional<std::uint8_t> arg,
                  std::span<std::uint8_t>     out) -> result<> {
    if (auto e = not_busy(); not e) {
      return e;
    }
    std::array<std::uint8_t, 259> b{o};
    std::size_t const             head = arg ? 3U : 2U;
    if (arg) {
      b[1] = *arg;
    }
    nss(false);
    auto r = link::transfer(std::span{b}.first(head),
                            std::span{b}.first(head + out.size()));
    nss(true);
    std::copy_n(b.begin() + static_cast<std::ptrdiff_t>(head), out.size(),
                out.begin());
    return r.and_then([] {
      return not_busy();
    });
  }

  static auto standby() -> result<> {
    return cmd(std::array<std::uint8_t, 2>{set_standby, 0x00});
  }

  static auto packet(std::uint8_t n)
    -> result<> { // 8-symbol preamble, explicit header, CRC on, IQ standard
    return cmd(
      std::array<std::uint8_t, 7>{set_pkt, 0x00, 0x08, 0x00, n, 0x01, 0x00});
  }

  // SX126x datasheet 15.1: TX modulation quality; register 0x0889 bit 2 clear
  // at 500 kHz, set otherwise.
  static auto modulation_fix() -> result<> {
    std::array<std::uint8_t, 4> rd{read_reg, 0x08, 0x89, 0x00};
    std::array<std::uint8_t, 5> in{};
    if (auto e = not_busy(); not e) {
      return e;
    }
    nss(false);
    auto r = link::transfer(rd, in); // opcode, address, status, then the value
    nss(true);
    if (not r) {
      return r;
    }
    auto const v =
      static_cast<std::uint8_t>(BwKhz == 500 ? in[4] & ~0x04U : in[4] | 0x04U);
    return not_busy().and_then([&] {
      return cmd(std::array<std::uint8_t, 4>{write_reg, 0x08, 0x89, v});
    });
  }

  // Runs start, waits for flag (or Timeout), and completes with the IRQ status.
  // Back in standby after it, also when it is stopped.
  static auto transfer(async::sender auto start, std::uint16_t flag)
    -> async::sender auto {
    return with_cleanup(
      std::move(start) | async::seq(async::just(std::uint16_t{0})) |
        async::let_value([flag](std::uint16_t &flags) {
          return poll_until(result_of([] {
                              return irq_status();
                            }),
                            [flag, &flags](std::uint16_t f) {
                              flags = f;
                              return (f & (flag | timeout)) != 0;
                            }) |
                 async::seq(
                   result_of([flag, &flags]() -> result<std::uint16_t> {
                     static_cast<void>(
                       cmd(std::array<std::uint8_t, 3>{clear_irq, 0xFF, 0xFF}));
                     if ((flags & flag) == 0) {
                       return std::unexpected(Error::timeout);
                     }
                     return flags;
                   }));
        }),
      async::just_result_of([] {
        static_cast<void>(standby());
        Switch::off();
      }));
  }

  static auto irq_status() -> result<std::uint16_t> {
    std::array<std::uint8_t, 2> s{};
    return get(get_irq, {}, s).transform([&] {
      return static_cast<std::uint16_t>(s[0] << 8 | s[1]);
    });
  }

  // The packet in the radio's buffer: up to rx.size() bytes of it, and its
  // length.
  static auto read_packet(std::span<std::byte> rx) -> result<std::size_t> {
    std::array<std::uint8_t, 2>
      where{};                         // PayloadLengthRx, RxStartBufferPointer
    std::array<std::uint8_t, 3> pkt{}; // RssiPkt, SnrPkt, SignalRssiPkt
    if (auto e = get(get_rx_buf, {}, where).and_then([&] {
          return get(get_pkt, {}, pkt);
        });
        not e) {
      return std::unexpected(e.error());
    }
    last_rssi = static_cast<std::int16_t>(-pkt[0] / 2);
    std::array<std::uint8_t, 255> b{};
    auto const                    kept =
      std::span{b}.first(std::min<std::size_t>(where[0], rx.size()));
    if (auto e = get(read_buf, where[1], kept); not e) {
      return std::unexpected(e.error());
    }
    std::ranges::transform(kept, rx.begin(), [](std::uint8_t x) {
      return std::byte{x};
    });
    return std::size_t{where[0]};
  }
};

/// @}
} // namespace erworks::hal::ip
