#pragma once

/// @file
/// SDIO (F1 high-density, F2, F4): an SD card as a polled hal::block_device.
/// SDIOCLK is the 48 MHz PLL Q output (F2/F4); the card is identified at
/// 400 kHz, then runs 4-bit at 8 MHz. Pins: CK PC12, CMD PD2, D0-D3 PC8-PC11,
/// alternate function 12, pull-ups on CMD and D0-D3.
///
/// shortcut: polled FIFO at 8 MHz (no DMA, no hardware flow control: F4
/// errata) and one block per command (CMD17/CMD24); add DMA and CMD18/CMD25
/// when throughput matters.
#include <hal/block.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <span>

namespace erworks::hal::ip {

/// SDIO with an SD card.
/// @tparam G the instance (`mcu::sdio`).
/// @tparam Mem word access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct sdio_v1 {
  /// Register offsets.
  static constexpr std::uintptr_t power = 0x00, clkcr = 0x04, arg = 0x08, cmd = 0x0C, resp1 = 0x14,
                                  dtimer = 0x24, dlen = 0x28, dctrl = 0x2C, sta = 0x34, icr = 0x38,
                                  fifo = 0x80;
  /// STA bits.
  static constexpr std::uint32_t ccrcfail = 1U << 0, dcrcfail = 1U << 1, ctimeout = 1U << 2,
                                 dtimeout = 1U << 3, txunderr = 1U << 4, rxoverr = 1U << 5,
                                 cmdrend = 1U << 6, cmdsent = 1U << 7, dataend = 1U << 8,
                                 stbiterr = 1U << 9, txfifof = 1U << 16, rxdavl = 1U << 21;
  static constexpr std::uint32_t data_errors = dcrcfail | dtimeout | txunderr | rxoverr | stbiterr;
  /// CLKCR: CLKEN, 48 MHz / (div + 2); WIDBUS 4-bit.
  static constexpr std::uint32_t slow = 1U << 8 | 118U, fast = 1U << 8 | 1U << 11 | 4U;

  static inline std::uint32_t blocks = 0;     ///< 0 until init()
  static inline std::uint32_t rca    = 0;     ///< relative card address << 16
  static inline bool          sdhc   = false; ///< block, not byte, addresses

  /// Powers the bus, identifies the card, selects it and goes 4-bit.
  /// @return Error::absent (no card answers), Error::denied (an unusable
  /// card), Error::timeout, Error::crc.
  static auto init(milliseconds t) -> result<> {
    enable_clock<G>();
    blocks = 0;
    wr(power, 3U);
    wr(clkcr, slow);
    clock{}.delay(2 * mp_units::si::milli<mp_units::si::second>); // 74+ clocks before the first command
    if (auto r = command(0, 0, none); not r) {
      return std::unexpected(r.error());
    }
    auto const v2 = command(8, 0x1AAU, short_r).has_value(); // v1 cards don't answer
    if (v2 and (resp() & 0xFFFU) != 0x1AAU) {
      return std::unexpected(Error::denied);
    }
    auto const expired = clock{}.deadline(t);
    std::uint32_t  ocr = 0;
    do {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
      if (auto r = command(55, 0, short_r); not r) {
        return std::unexpected(r.error() == Error::timeout ? Error::absent : r.error());
      }
      if (auto r = command(41, 0x0030'0000U | (v2 ? 1U << 30 : 0U), r3); not r) { // 3.2-3.4 V
        return std::unexpected(r.error());
      }
      ocr = resp();
    } while ((ocr & 1U << 31) == 0);
    sdhc = (ocr & 1U << 30) != 0;
    std::array<std::uint32_t, 4> csd{};
    if (auto r = command(2, 0, long_r); not r) { // CID: not kept
      return r;
    }
    if (auto r = command(3, 0, short_r); not r) {
      return r;
    }
    rca = resp() & 0xFFFF'0000U;
    if (auto r = command(9, rca, long_r); not r) {
      return r;
    }
    for (std::size_t i = 0; i < 4; ++i) {
      csd[i] = rd(resp1 + 4 * i);
    }
    for (auto [c, a, kind] : {std::array<std::uint32_t, 3>{7, rca, short_r},
                              std::array<std::uint32_t, 3>{55, rca, short_r},
                              std::array<std::uint32_t, 3>{6, 2, short_r}, // ACMD6: 4-bit bus
                              std::array<std::uint32_t, 3>{16, block_size, short_r}}) {
      if (auto r = command(static_cast<std::uint8_t>(c), a, kind); not r) {
        return r;
      }
    }
    wr(clkcr, fast);
    blocks = capacity(csd);
    return {};
  }

  /// Blocks on the card; 0 before init().
  static auto block_count() -> std::uint32_t { return blocks; }

  /// Whole blocks from lba on.
  /// @return Error::crc, Error::timeout, Error::overrun, Error::bus.
  static auto read(std::uint32_t lba, std::span<std::byte> out, milliseconds t) -> result<> {
    for (std::size_t b = 0; b < out.size() / block_size; ++b) {
      auto const expired = clock{}.deadline(t);
      start_data(true, t);
      if (auto r = command(17, address(lba + static_cast<std::uint32_t>(b)), short_r); not r) {
        return finish(r);
      }
      std::size_t i = 0;
      while (true) {
        auto const s = rd(sta);
        if ((s & rxdavl) != 0 and i < block_size) {
          auto const w = rd(fifo);
          std::memcpy(&out[b * block_size + i], &w, 4);
          i += 4;
        } else if ((s & (data_errors | dataend)) != 0) {
          if (auto r = data_result(s); not r) {
            return finish(r);
          }
          if (i == block_size) {
            break;
          }
        } else if (expired()) {
          return finish(std::unexpected(Error::timeout));
        }
      }
      wr(icr, ~0U);
    }
    return {};
  }

  /// Whole blocks from lba on; returns once the card has programmed them.
  /// @return Error::crc, Error::timeout, Error::overrun, Error::bus,
  /// Error::denied (the card refused: write-protected, out of range).
  static auto write(std::uint32_t lba, std::span<std::byte const> in, milliseconds t) -> result<> {
    for (std::size_t b = 0; b < in.size() / block_size; ++b) {
      auto const expired = clock{}.deadline(t);
      if (auto r = command(24, address(lba + static_cast<std::uint32_t>(b)), short_r); not r) {
        return finish(r);
      }
      if ((resp() & 0xFDF9'8008U) != 0) { // R1 error bits
        return finish(std::unexpected(Error::denied));
      }
      start_data(false, t);
      std::size_t i = 0;
      while (true) {
        auto const s = rd(sta);
        if ((s & txfifof) == 0 and i < block_size) {
          std::uint32_t w = 0;
          std::memcpy(&w, &in[b * block_size + i], 4);
          wr(fifo, w);
          i += 4;
        } else if ((s & (data_errors | dataend)) != 0) {
          if (auto r = data_result(s); not r) {
            return finish(r);
          }
          break;
        } else if (expired()) {
          return finish(std::unexpected(Error::timeout));
        }
      }
      wr(icr, ~0U);
      // CMD13 until the card is back in "tran" and ready for data.
      while (true) {
        if (auto r = command(13, rca, short_r); not r) {
          return r;
        }
        if ((resp() & 0x1F00U) == 0x0900U) {
          break;
        }
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
    }
    return {};
  }

  /// Blocks from a CSD (RESP1 first): v2 C_SIZE, or v1 C_SIZE, C_SIZE_MULT, READ_BL_LEN.
  static constexpr auto capacity(std::array<std::uint32_t, 4> const &r) -> std::uint32_t {
    if ((r[0] >> 30) == 1U) {
      return (((r[1] & 0x3FU) << 16 | r[2] >> 16) + 1U) * 1024U;
    }
    std::uint32_t const read_bl_len = (r[1] >> 16) & 0xFU;
    std::uint32_t const c_size      = (r[1] & 0x3FFU) << 2 | r[2] >> 30;
    std::uint32_t const mult        = (r[2] >> 15) & 0x7U;
    return ((c_size + 1U) << (mult + 2U)) << read_bl_len >> 9U;
  }

private:
  // Response kinds: CMD.WAITRESP, and whether the CRC means anything.
  static constexpr std::uint32_t none = 0, short_r = 1, long_r = 3, r3 = 1 | 1U << 8;

  static auto base() -> std::uintptr_t { return detail::reg_address<"sdio", "power">(G); }
  static auto rd(std::uintptr_t off) -> std::uint32_t { return Mem::load(base() + off); }
  static void wr(std::uintptr_t off, std::uint32_t v) { Mem::store(base() + off, v); }
  static auto resp() -> std::uint32_t { return rd(resp1); }
  static auto address(std::uint32_t lba) -> std::uint32_t { return sdhc ? lba : lba * block_size; }

  // One command; R3 (the OCR) carries no CRC, so its CRC failure is the answer.
  static auto command(std::uint8_t index, std::uint32_t a, std::uint32_t kind) -> result<> {
    wr(icr, ccrcfail | ctimeout | cmdrend | cmdsent);
    wr(arg, a);
    wr(cmd, 1U << 10 | (kind & 3U) << 6 | index); // CPSMEN
    auto const done = (kind & 3U) == 0 ? cmdsent : cmdrend | ccrcfail | ctimeout;
    for (std::uint32_t i = 0; i < 1'000'000; ++i) { // the CPSM times out itself after 64 clocks
      auto const s = rd(sta);
      if ((s & done) == 0) {
        continue;
      }
      wr(icr, ccrcfail | ctimeout | cmdrend | cmdsent);
      if ((s & ctimeout) != 0) {
        return std::unexpected(Error::timeout);
      }
      if ((s & ccrcfail) != 0 and (kind & 1U << 8) == 0) {
        return std::unexpected(Error::crc);
      }
      return {};
    }
    return std::unexpected(Error::timeout);
  }

  static void start_data(bool from_card, milliseconds t) {
    wr(dtimer, t.numerical_value_in(mp_units::si::milli<mp_units::si::second>) * 8'000U); // 8 MHz bus clocks
    wr(dlen, block_size);
    wr(dctrl, 9U << 4 | (from_card ? 1U << 1 : 0U) | 1U); // 512-byte blocks, DTEN
  }
  static auto data_result(std::uint32_t s) -> result<> {
    if ((s & dcrcfail) != 0) {
      return std::unexpected(Error::crc);
    }
    if ((s & dtimeout) != 0) {
      return std::unexpected(Error::timeout);
    }
    if ((s & (txunderr | rxoverr)) != 0) {
      return std::unexpected(Error::overrun);
    }
    if ((s & stbiterr) != 0) {
      return std::unexpected(Error::bus);
    }
    return {};
  }
  // After an error: the data path off, flags cleared.
  static auto finish(result<> r) -> result<> {
    wr(dctrl, 0);
    wr(icr, ~0U);
    return r;
  }
};

} // namespace erworks::hal::ip
