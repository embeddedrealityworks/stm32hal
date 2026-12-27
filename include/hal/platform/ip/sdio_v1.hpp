#pragma once

/// @defgroup sdio_v1 sdio_v1
/// @ingroup ip
/// SDIO (F1 high-density, F2, F4, L1, L4), SDMMC v1 (F7) and SDMMC v2 (L4+,
/// L5, U5, H5, H7, U3, N6): an SD card as a polled hal::block_device. Same
/// register offsets; v2 encodes CMD, CLKCR and the data start differently
/// and its FIFO is read without IDMA. The card is identified at 400 kHz or
/// below, then runs 4-bit at 8 MHz or below. Pins (F4): CK PC12, CMD PD2,
/// D0-D3 PC8-PC11, alternate function 12, pull-ups on CMD and D0-D3.
///
/// The kernel clock is 48 MHz on v1 (the PLL Q output on F2/F4) and on L4+,
/// L5, U5 (the reset choice, the 48 MHz clock); the application turns it on.
/// Elsewhere (H5, H7: PLL1 Q at reset; U3, N6) it's KernelHz, given.
///
/// Each block holds the CPU while it moves (about 130 us, plus the card's
/// access time); the waits for the card to start up and to program leave it
/// free. A card may stay busy for ever, so give every operation a timeout.
///
/// shortcut: polled FIFO at 8 MHz (no DMA, no hardware flow control: F4
/// errata) and one block per command (CMD17/CMD24); add DMA and CMD18/CMD25
/// when throughput matters.
#include <hal/block.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/just_result_of.hpp>
#include <async/sequence.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <functional>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup sdio_v1
/// @{

/// @cond INTERNAL
namespace sd_detail {
  /// POWER's address (offset 0), under the layout's group and prefix.
  template <auto G>
  constexpr auto base() -> std::uintptr_t {
    if constexpr (detail::has_reg<"sdio", "power", G>) {
      return detail::reg_address<"sdio", "power">(G);
    } else if constexpr (detail::has_reg<"sdmmc", "power", G>) {
      return detail::reg_address<"sdmmc", "power">(G);
    } else if constexpr (detail::has_reg<"sdmmc", "sdmmc_power", G>) {
      return detail::reg_address<"sdmmc", "sdmmc_power">(G);
    } else if constexpr (detail::has_reg<"sdmmc", "sdmmc1_power", G>) {
      return detail::reg_address<"sdmmc", "sdmmc1_power">(G);
    } else {
      return 0;
    }
  }

  /// v1 has FIFOCNT; v2 doesn't.
  template <auto G>
  constexpr bool v1 = detail::has_reg<"sdio", "fifocnt", G> or
                      detail::has_reg<"sdmmc", "fifocnt", G>;
  /// The kernel clock: as selected (H5, H7, L4, L5), or a known 48 MHz; 0
  /// where not known.
  template <auto G>
  constexpr std::uint32_t kernel_hz = [] {
    if constexpr (kernel_clock<G>.has_mux) {
      return kernel_clock<G>.hz;
    } else {
      return v1<G> or mcu::config::mcu_family == std::string_view{"u5"}
               ? 48'000'000U
               : 0U;
    }
  }();

  /// v2 CLKCR.CLKDIV for at most hz from kernel k (SDMMC_CK = k / 2 div).
  constexpr auto v2_div(std::uint32_t k, std::uint32_t hz) -> std::uint32_t {
    return (k + 2 * hz - 1) / (2 * hz);
  }
} // namespace sd_detail

/// @endcond

/// SDIO or SDMMC with an SD card.
/// @tparam G the instance (`mcu::sdio`, `mcu::sdmmc1`...).
/// @tparam Mem word access (mapped_words on the chip).
/// @tparam KernelHz SDIOCLK/SDMMCCLK.
template <auto G,
          typename Mem           = mapped_words,
          std::uint32_t KernelHz = sd_detail::kernel_hz<G>>
struct sdio_v1 {
  static constexpr std::uintptr_t base = sd_detail::base<G>(); ///< POWER.
  static constexpr bool v2 = not sd_detail::v1<G>; ///< SDMMC v2 encoding.
  static_assert(base != 0, "hal: not an SDIO/SDMMC instance");
  static_assert(KernelHz != 0,
                "hal: give the SDMMC kernel clock: hal::sd_card<G, hz>");
  static_assert(kernel_clock<G>.hz == 0 or kernel_clock<G>.hz == KernelHz,
                "hal: the SDMMC kernel clock given is not the one selected");
  /// Register offsets.
  static constexpr std::uintptr_t power = 0x00, clkcr = 0x04, arg = 0x08,
                                  cmd = 0x0C, resp1 = 0x14, dtimer = 0x24,
                                  dlen = 0x28, dctrl = 0x2C, sta = 0x34,
                                  icr = 0x38, fifo = 0x80;
  /// STA bits.
  static constexpr std::uint32_t  ccrcfail = 1U << 0, dcrcfail = 1U << 1,
                                  ctimeout = 1U << 2, dtimeout = 1U << 3,
                                  txunderr = 1U << 4, rxoverr = 1U << 5,
                                  cmdrend = 1U << 6, cmdsent = 1U << 7,
                                  dataend = 1U << 8, stbiterr = 1U << 9,
                                  txfifof = 1U << 16, rxfifoe = 1U << 19;
  /// v2's bit 9 is DHOLD: no start bit error there.
  static constexpr std::uint32_t  data_errors =
    dcrcfail | dtimeout | txunderr | rxoverr | (v2 ? 0U : stbiterr);
  /// CLKCR. v1: CLKEN, 48 MHz / (div + 2); WIDBUS 4-bit at bit 11.
  /// v2: kernel / (2 div); WIDBUS 4-bit at bit 14; HWFC_EN.
  static constexpr std::uint32_t slow =
    v2 ? sd_detail::v2_div(KernelHz, 400'000) : 1U << 8 | 118U;
  static constexpr std::uint32_t fast =
    v2 ? 1U << 17 | 1U << 14 | sd_detail::v2_div(KernelHz, 8'000'000)
       : 1U << 8 | 1U << 11 | 4U;
  /// The data clock: 8 MHz on v1, at most that on v2.
  static constexpr std::uint32_t data_hz =
    v2 ? KernelHz / (2 * (fast & 0x3FFU)) : 8'000'000U;

  static inline std::uint32_t blocks = 0;     ///< 0 until init()
  static inline std::uint32_t rca    = 0;     ///< relative card address << 16
  static inline bool          sdhc   = false; ///< block, not byte, addresses

  /// Powers the bus, identifies the card, selects it and goes 4-bit.
  /// @return a sender; fails with Error::absent (no card answers),
  /// Error::denied (an unusable card), Error::timeout, Error::crc.
  static auto init() -> async::sender auto {
    using namespace units;
    return async::just_result_of([] {
             enable_clock<G>();
             blocks = 0;
             wr(power, 3U);
             wr(clkcr, slow);
           }) |
           async::seq(delay(2 * ms)) | // 74+ clocks before the first command
           async::seq(result_of([] {
             return go_idle();
           })) |
           async::seq(poll_until(result_of([] {
                                   return started();
                                 }),
                                 std::identity{})) |
           async::seq(result_of([] {
             return select();
           }));
  }

  /// Blocks on the card; 0 before init().
  static auto block_count() -> std::uint32_t {
    return blocks;
  }

  /// Whole blocks from lba on.
  /// @return a sender; fails with Error::crc, Error::timeout, Error::overrun,
  /// Error::bus.
  static auto read(std::uint32_t lba, std::span<std::byte> out) -> async::sender
    auto {
    return result_of([lba, out]() -> result<> {
      for (std::size_t b = 0; b < out.size() / block_size; ++b) {
        auto const expired = clock{}.deadline(data_limit);
        start_data(true);
        if (auto r = command(17, address(lba + static_cast<std::uint32_t>(b)),
                             short_r | trans);
            not r) {
          return finish(r);
        }
        std::size_t i = 0;
        while (true) {
          auto const s = rd(sta);
          if ((s & rxfifoe) == 0 and i < block_size) {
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
    });
  }

  /// Whole blocks from lba on. in must live until it completes.
  /// @return a sender that completes once the card has programmed them; fails
  /// with Error::crc, Error::timeout, Error::overrun, Error::bus, Error::denied
  /// (the card refused: write-protected, out of range).
  static auto write(std::uint32_t lba, std::span<std::byte const> in)
    -> async::sender auto {
    struct state {
      std::uint32_t              lba;
      std::span<std::byte const> left;
    };

    return repeat_while(
      state{lba, in},
      [](state const &s) {
        return s.left.size() >= block_size;
      },
      [](state &s) {
        auto const at    = s.lba++;
        auto const block = s.left.first(block_size);
        s.left           = s.left.subspan(block_size);
        return result_of([at, block] {
                 return send_block(at, block);
               }) |
               async::seq(poll_until(result_of([] {
                                       return ready_for_data();
                                     }),
                                     std::identity{}));
      });
  }

  /// Blocks from a CSD (RESP1 first): v2 C_SIZE, or v1 C_SIZE, C_SIZE_MULT,
  /// READ_BL_LEN.
  static constexpr auto capacity(std::array<std::uint32_t, 4> const &r)
    -> std::uint32_t {
    if ((r[0] >> 30) == 1U) {
      return (((r[1] & 0x3FU) << 16 | r[2] >> 16) + 1U) * 1024U;
    }
    std::uint32_t const read_bl_len = (r[1] >> 16) & 0xFU;
    std::uint32_t const c_size      = (r[1] & 0x3FFU) << 2 | r[2] >> 30;
    std::uint32_t const mult        = (r[2] >> 15) & 0x7U;
    return ((c_size + 1U) << (mult + 2U)) << read_bl_len >> 9U;
  }

private:
  /// The longest the card may take before and while a block moves (SD spec: 100
  /// ms to read, 250 ms to write).
  static constexpr milliseconds data_limit =
    250 * mp_units::si::milli<mp_units::si::second>;

  static inline bool v2_card = false; ///< Answers CMD8.

  static auto go_idle() -> result<> {
    if (auto r = command(0, 0, none); not r) {
      return r;
    }
    v2_card = command(8, 0x1AAU, short_r).has_value(); // v1 cards don't answer
    if (v2_card and (resp() & 0xFFFU) != 0x1AAU) {
      return std::unexpected(Error::denied);
    }
    return {};
  }

  /// ACMD41: true once the card has started.
  static auto started() -> result<bool> {
    if (auto r = command(55, 0, short_r); not r) {
      return std::unexpected(r.error() == Error::timeout ? Error::absent
                                                         : r.error());
    }
    if (auto r = command(41, 0x0030'0000U | (v2_card ? 1U << 30 : 0U), r3);
        not r) { // 3.2-3.4 V
      return std::unexpected(r.error());
    }
    sdhc = (resp() & 1U << 30) != 0;
    return (resp() & 1U << 31) != 0;
  }

  static auto select() -> result<> {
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
    for (auto [c, a, kind] : {
           std::array<std::uint32_t, 3>{ 7,        rca, short_r},
           std::array<std::uint32_t, 3>{55,        rca, short_r},
           std::array<std::uint32_t, 3>{ 6,          2, short_r}, // ACMD6: 4-bit bus
           std::array<std::uint32_t, 3>{16, block_size, short_r}
    }) {
      if (auto r = command(static_cast<std::uint8_t>(c), a, kind); not r) {
        return r;
      }
    }
    wr(clkcr, fast);
    blocks = capacity(csd);
    return {};
  }

  static auto send_block(std::uint32_t lba, std::span<std::byte const> in)
    -> result<> {
    auto const expired = clock{}.deadline(data_limit);
    if constexpr (v2) {
      start_data(false); // the DPSM waits for the command's CMDTRANS
    }
    if (auto r = command(24, address(lba), short_r | trans); not r) {
      return finish(r);
    }
    if ((resp() & 0xFDF9'8008U) != 0) { // R1 error bits
      return finish(std::unexpected(Error::denied));
    }
    if constexpr (not v2) {
      start_data(false);
    }
    std::size_t i = 0;
    while (true) {
      auto const s = rd(sta);
      if ((s & txfifof) == 0 and i < block_size) {
        std::uint32_t w = 0;
        std::memcpy(&w, &in[i], 4);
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
    return {};
  }

  /// CMD13: the card is back in "tran" and ready for data.
  static auto ready_for_data() -> result<bool> {
    return command(13, rca, short_r).transform([] {
      return (resp() & 0x1F00U) == 0x0900U;
    });
  }

  // Response kinds: CMD.WAITRESP, whether the CRC means anything, and a data
  // command (v2 CMDTRANS).
  static constexpr std::uint32_t none = 0, short_r = 1, long_r = 3,
                                 r3 = 1 | 1U << 8, trans = 1U << 9;

  static auto rd(std::uintptr_t off) -> std::uint32_t {
    return Mem::load(base + off);
  }

  static void wr(std::uintptr_t off, std::uint32_t v) {
    Mem::store(base + off, v);
  }

  static auto resp() -> std::uint32_t {
    return rd(resp1);
  }

  static auto address(std::uint32_t lba) -> std::uint32_t {
    return sdhc ? lba : lba * block_size;
  }

  // One command; R3 (the OCR) carries no CRC, so its CRC failure is the answer.
  static auto command(std::uint8_t index, std::uint32_t a, std::uint32_t kind)
    -> result<> {
    wr(icr, ccrcfail | ctimeout | cmdrend | cmdsent);
    wr(arg, a);
    if constexpr (v2) { // CPSMEN, WAITRESP, CMDTRANS
      wr(cmd, 1U << 12 | (kind & 3U) << 8 |
                ((kind & trans) != 0 ? 1U << 6 : 0U) | index);
    } else {
      wr(cmd, 1U << 10 | (kind & 3U) << 6 | index); // CPSMEN
    }
    auto const done =
      (kind & 3U) == 0 ? cmdsent : cmdrend | ccrcfail | ctimeout;
    for (std::uint32_t i = 0; i < 1'000'000;
         ++i) { // the CPSM times out itself after 64 clocks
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

  static void start_data(bool from_card) {
    wr(dtimer, data_limit.numerical_value_in(
                 mp_units::si::milli<mp_units::si::second>) *
                 (data_hz / 1000U)); // bus clocks
    wr(dlen, block_size);
    wr(dctrl, 9U << 4 | (from_card ? 1U << 1 : 0U) |
                (v2 ? 0U : 1U)); // 512-byte blocks; DTEN on v1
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

/// @}
} // namespace erworks::hal::ip
