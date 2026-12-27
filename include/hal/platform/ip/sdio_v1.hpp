#pragma once

/// @defgroup sdio_v1 sdio_v1
/// @ingroup ip
/// SDIO (F1 high-density, F2, F4, L1, L4), SDMMC v1 (F7) and SDMMC v2 (L4+,
/// L5, U5, H5, H7, U3, N6): an SD card as a polled hal::block_device. Same
/// register offsets; v2 encodes CMD, CLKCR and the data start differently
/// and has a DMA of its own. The card is identified at 400 kHz or below, then
/// runs 4-bit at 8 MHz or below, with a Dma at 25 MHz or below. Pins (F4): CK
/// PC12, CMD PD2, D0-D3 PC8-PC11, alternate function 12, pull-ups on CMD and
/// D0-D3.
///
/// The kernel clock is HCLK on F1, 48 MHz on the other v1 (the PLL Q output on
/// F2/F4) and on L4+,
/// L5, U5 (the reset choice, the 48 MHz clock); the application turns it on.
/// Elsewhere (H5, H7: PLL1 Q at reset; U3, N6) it's KernelHz, given.
///
/// Without a Dma each block is a command of its own and holds the CPU while it
/// moves (about 130 us, plus the card's access time). With one a whole span is
/// one command, and the CPU is free until the interrupt at its end: the card is
/// then a cib component with an irq for hal::interrupts. A span that isn't
/// word aligned still goes block by block, polled, at 8 MHz.
///
/// The waits for the card to start up and to program leave the CPU free. A
/// card may stay busy for ever, so give every operation a timeout.
///
/// With a Dma on F7 and H7: the Cortex-M7's data cache isn't handled here, so
/// with it on clean the span before write() and invalidate it around read()
/// (alignas(32)), or keep it in uncached memory. H7's SDMMC1 reaches only the
/// AXI SRAM, neither SDMMC the DTCM.
///
/// shortcut: no hardware flow control on v1 (F4 errata), and no 50 MHz mode
/// (CMD6); add it when 12 MB/s is too slow.
#include <hal/block.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp> // no_dma
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/units.hpp>

#include <async/concepts.hpp>
#include <async/just_result_of.hpp>
#include <async/sequence.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <functional>
#include <span>
#include <string_view>
#include <type_traits>

namespace erworks::hal {
/// @ingroup sdio_v1
/// hal::sd_card's Dma on SDMMC v2: the SDMMC's own.
struct sd_idma {};
} // namespace erworks::hal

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

  /// v1 has FIFOCNT; v2 doesn't, though the SVDs of L4R and L4S (v2) list it.
  template <auto G>
  constexpr bool v1 =
    (detail::has_reg<"sdio", "fifocnt", G> or
     detail::has_reg<"sdmmc", "fifocnt", G>) and
    not std::string_view{mcu::config::mcu_line}.starts_with("l4r") and
    not std::string_view{mcu::config::mcu_line}.starts_with("l4s");
  /// The kernel clock: as selected (H5, H7, L4, L5), or a known 48 MHz; 0
  /// where not known.
  template <auto G>
  constexpr std::uint32_t kernel_hz = [] {
    if constexpr (kernel_clock<G>.has_mux) {
      return kernel_clock<G>.hz;
    } else {
      if (mcu::config::mcu_family == std::string_view{"f1"}) {
        return static_cast<std::uint32_t>(mcu::config::clocks::hclk_hz);
      }
      return v1<G> or mcu::config::mcu_family == std::string_view{"u5"}
               ? 48'000'000U
               : 0U;
    }
  }();

  /// v1 CLKCR.CLKDIV for at most hz from kernel k (SDIO_CK = k / (div + 2)).
  constexpr auto v1_div(std::uint32_t k, std::uint32_t hz) -> std::uint32_t {
    return std::max((k + hz - 1) / hz, 2U) - 2U;
  }

  /// v2 CLKCR.CLKDIV for at most hz from kernel k (SDMMC_CK = k / 2 div).
  constexpr auto v2_div(std::uint32_t k, std::uint32_t hz) -> std::uint32_t {
    return (k + 2 * hz - 1) / (2 * hz);
  }

  /// CLKCR for data at hz or below: 4-bit, CLKEN (v1), HWFC_EN (v2).
  constexpr auto clock_bits(bool v2, std::uint32_t k, std::uint32_t hz)
    -> std::uint32_t {
    return v2 ? 1U << 17 | 1U << 14 | v2_div(k, hz)
              : 1U << 8 | 1U << 11 | v1_div(k, hz);
  }

  // The ISR step, out of the class: instantiated once the card type is
  // complete.
  template <typename Sd>
  void on_irq_of() {
    Sd::on_irq();
  }

  struct no_irq {};

  // The interrupt, its flow and cib config, with a Dma.
  template <typename Sd, auto G>
  struct with_irq {
    static constexpr auto name = decltype(G)::name;

    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {
    };

    static constexpr std::size_t irq_priority = 8; // Mid-range of 0 to 15.
    using irq = interrupt::irq<name,
                               device_irq<name>,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;
    static constexpr auto irq_step =
      flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>(
        [] {
          on_irq_of<Sd>();
        });
    constexpr static auto config =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));
  };
} // namespace sd_detail

/// @endcond

/// SDIO or SDMMC with an SD card.
/// @tparam G the instance (`mcu::sdio`, `mcu::sdmmc1`...).
/// @tparam Mem word access (mapped_words on the chip).
/// @tparam KernelHz SDIOCLK/SDMMCCLK.
/// @tparam Dma no_dma, a hal::dma (v1) or sd_idma (v2).
template <auto G,
          typename Mem           = mapped_words,
          std::uint32_t KernelHz = sd_detail::kernel_hz<G>,
          typename Dma           = no_dma>
struct sdio_v1 :
  std::conditional_t<std::is_same_v<Dma, no_dma>,
                     sd_detail::no_irq,
                     sd_detail::with_irq<sdio_v1<G, Mem, KernelHz, Dma>, G>> {
  static constexpr std::uintptr_t base = sd_detail::base<G>(); ///< POWER.
  static constexpr bool v2 = not sd_detail::v1<G>; ///< SDMMC v2 encoding.
  static constexpr bool with_dma =
    not std::is_same_v<Dma, no_dma>;                            ///< Not polled.
  static constexpr bool own_dma = std::is_same_v<Dma, sd_idma>; ///< v2's.
  static_assert(not with_dma or own_dma == v2,
                "hal: this SD host's Dma is hal::sd_idma on SDMMC v2 (L4+, L5, "
                "H5, H7, U3, U5, N6), else a hal::dma channel");
  static_assert(base != 0, "hal: not an SDIO/SDMMC instance");
  static_assert(KernelHz != 0,
                "hal: give the SDMMC kernel clock: hal::sd_card<G, hz>");
  static_assert(kernel_clock<G>.hz == 0 or kernel_clock<G>.hz == KernelHz,
                "hal: the SDMMC kernel clock given is not the one selected");
  /// Register offsets.
  static constexpr std::uintptr_t power = 0x00, clkcr = 0x04, arg = 0x08,
                                  cmd = 0x0C, resp1 = 0x14, dtimer = 0x24,
                                  dlen = 0x28, dctrl = 0x2C, sta = 0x34,
                                  icr = 0x38, mask = 0x3C, idmactrl = 0x50,
                                  idmabase = 0x58, fifo = 0x80;
  /// STA bits.
  static constexpr std::uint32_t  ccrcfail = 1U << 0, dcrcfail = 1U << 1,
                                  ctimeout = 1U << 2, dtimeout = 1U << 3,
                                  txunderr = 1U << 4, rxoverr = 1U << 5,
                                  cmdrend = 1U << 6, cmdsent = 1U << 7,
                                  dataend = 1U << 8, stbiterr = 1U << 9,
                                  txfifof = 1U << 16, rxfifoe = 1U << 19,
                                  idmate = 1U << 27; ///< v2: IDMA bus error.
  /// v2's bit 9 is DHOLD: no start bit error there.
  static constexpr std::uint32_t  data_errors =
    dcrcfail | dtimeout | txunderr | rxoverr | (v2 ? 0U : stbiterr);
  /// CLKCR. v1: CLKEN, 48 MHz / (div + 2); WIDBUS 4-bit at bit 11.
  /// v2: kernel / (2 div); WIDBUS 4-bit at bit 14; HWFC_EN.
  static constexpr std::uint32_t slow =
    v2 ? sd_detail::v2_div(KernelHz, 400'000)
       : 1U << 8 | sd_detail::v1_div(KernelHz, 400'000);
  static_assert(v2 or sd_detail::v1_div(KernelHz, 400'000) <= 0xFF,
                "hal: SDIO clock too fast for a 400 kHz card clock");
  /// CLKCR for the polled FIFO: 8 MHz at most.
  static constexpr std::uint32_t fast =
    sd_detail::clock_bits(v2, KernelHz, 8'000'000);
  /// CLKCR for the DMA: 25 MHz, a card's default speed, at most.
  static constexpr std::uint32_t fastest =
    sd_detail::clock_bits(v2, KernelHz, 25'000'000);
  /// The most blocks one command moves: DLEN has 25 bits, a DMA channel counts
  /// 65535 words; a stream lets the SDIO count.
  static constexpr std::uint32_t max_blocks =
    v2 or requires { Dma::burst_bits; } ? 0xFFFFU : 511U;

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
             if constexpr (with_dma and not own_dma) {
               Dma::init();
             }
             blocks = 0;
             wr(mask, 0U);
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
    if constexpr (with_dma) {
      struct state {
        std::uint32_t        lba;
        std::span<std::byte> left;
      };

      return repeat_while(
        state{lba, out},
        [](state const &s) {
          return s.left.size() >= block_size;
        },
        [](state &s) {
          auto const part = next(s.left);
          auto const at   = s.lba;
          s.lba  += static_cast<std::uint32_t>(part.size() / block_size);
          s.left  = s.left.subspan(part.size());
          return detail::finish_on<trigger>(
            [at, part] {
              if (aligned(part)) {
                begin(at, part, true);
              } else {
                wr(clkcr, fast);
                detail::finish<trigger>(receive_block(at, part));
              }
            },
            abort);
        });
    } else {
      return result_of([lba, out]() -> result<> {
        for (std::size_t b = 0; b < out.size() / block_size; ++b) {
          if (auto r = receive_block(lba + static_cast<std::uint32_t>(b),
                                     out.subspan(b * block_size, block_size));
              not r) {
            return r;
          }
        }
        return {};
      });
    }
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
        auto const part  = next(s.left);
        auto const at    = s.lba;
        s.lba           += static_cast<std::uint32_t>(part.size() / block_size);
        s.left           = s.left.subspan(part.size());
        return send(at, part) | async::seq(poll_until(result_of([] {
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

  /// With a Dma: the end of the data, or an error.
  static void on_irq()
  requires with_dma
  {
    auto const s = rd(sta);
    if (rd(mask) == 0 or (s & (data_errors | dataend)) == 0) {
      return;
    }
    wr(mask, 0);
    auto r = data_result(s);
    if constexpr (own_dma) {
      if (r and (s & idmate) != 0) {
        r = std::unexpected(Error::bus);
      }
    } else if (r and receiving) {
      // The channel is still taking the last words from the FIFO.
      r = detail::poll([&r]() -> result<bool> {
        auto const end = Dma::finished();
        if (end and not *end) {
          return std::unexpected(end->error());
        }
        return end.has_value();
      });
    }
    if (r and several) {
      data_off();
      r = command(12, 0, short_r | stops);
    }
    if (r) {
      data_off();
    } else {
      halt();
    }
    detail::finish<trigger>(r);
  }

private:
  static constexpr auto trigger   = decltype(G)::name + stdx::ct_string{"_sd"};
  static inline bool    receiving = false; ///< The transfer is a read.
  static inline bool    several   = false; ///< It ends with CMD12.

  /// SDIO_CK with CLKCR c.
  static constexpr auto data_hz(std::uint32_t c) -> std::uint32_t {
    return v2 ? KernelHz / (2 * (c & 0x3FFU)) : KernelHz / ((c & 0xFFU) + 2U);
  }

  static auto aligned(std::span<std::byte const> s) -> bool {
    return reinterpret_cast<std::uintptr_t>(s.data()) % 4 == 0;
  }

  /// What the next command moves.
  template <typename T>
  static auto next(std::span<T> left) -> std::span<T> {
    auto const most = with_dma and aligned(left) ? max_blocks : 1U;
    return left.first(std::min<std::size_t>(left.size() / block_size, most) *
                      block_size);
  }

  static auto send(std::uint32_t lba, std::span<std::byte const> part)
    -> async::sender auto {
    if constexpr (with_dma) {
      return detail::finish_on<trigger>(
        [lba, part] {
          if (aligned(part)) {
            begin(lba, part, false);
          } else {
            wr(clkcr, fast);
            detail::finish<trigger>(send_block(lba, part));
          }
        },
        abort);
    } else {
      return result_of([lba, part] {
        return send_block(lba, part);
      });
    }
  }

  /// Starts one command's transfer; on_irq() ends it.
  static void
    begin(std::uint32_t lba, std::span<std::byte const> part, bool from_card)
  requires with_dma
  {
    receiving = from_card;
    several   = part.size() > block_size;
    wr(clkcr, fastest);
    wr(icr, ~0U);
    if (v2 or from_card) { // v2: the DPSM waits for the command's CMDTRANS
      start_dma(part, from_card);
    }
    auto r = command(
      static_cast<std::uint8_t>((from_card ? 17U : 24U) + (several ? 1U : 0U)),
      address(lba), short_r | trans);
    if (r and (resp() & r1_errors) != 0) {
      r = std::unexpected(Error::denied);
    }
    if (not r) {
      halt();
      detail::finish<trigger>(r);
      return;
    }
    if (not v2 and not from_card) {
      start_dma(part, from_card);
    }
    wr(mask, data_errors | dataend);
  }

  static void start_dma(std::span<std::byte const> part, bool from_card) {
    if constexpr (own_dma) {
      wr(idmabase, static_cast<std::uint32_t>(
                     reinterpret_cast<std::uintptr_t>(part.data())));
      wr(idmactrl, 1U); // one buffer
      std::atomic_signal_fence(std::memory_order_seq_cst);
      start_data(from_card, fastest, part.size());
    } else {
      constexpr std::uint32_t extra = [] {
        if constexpr (requires { Dma::burst_bits; }) {
          return Dma::burst_bits;
        } else {
          return 3U << 12U; // PL: very high
        }
      }();
      if constexpr (requires { Dma::use_fifo(); }) {
        Dma::use_fifo();
      }
      Dma::template start<4>(
        from_card ? DmaDir::to_memory : DmaDir::to_peripheral,
        static_cast<std::uint32_t>(base + fifo), part.data(),
        static_cast<std::uint16_t>(
          std::min<std::size_t>(part.size() / 4, 0xFFFF)),
        extra);
      start_data(from_card, fastest, part.size(), 1U << 3); // DMAEN
    }
  }

  /// The data path and the DMA off.
  static void data_off() {
    wr(dctrl, 0);
    if constexpr (own_dma) {
      wr(idmactrl, 0);
      std::atomic_signal_fence(std::memory_order_seq_cst);
    } else {
      Dma::stop();
    }
    wr(icr, ~0U);
  }

  /// Ends a transfer that failed: the card may still be sending or listening.
  static void halt() {
    if constexpr (v2) {
      wr(dctrl, 1U << 13); // FIFORST
    }
    static_cast<void>(command(12, 0, short_r | stops));
    // Had it stopped by itself, CMD12 was illegal: reading the status clears
    // that, or the next command's answer would show it.
    static_cast<void>(command(13, rca, short_r));
    data_off();
  }

  /// A transfer stopped (a timeout): its span is free again.
  static void abort() {
    wr(mask, 0);
    halt();
  }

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
    wr(clkcr, fast); // a transfer with the DMA picks its own
    blocks = capacity(csd);
    return {};
  }

  static auto receive_block(std::uint32_t lba, std::span<std::byte> out)
    -> result<> {
    auto const expired = clock{}.deadline(data_limit);
    start_data(true);
    if (auto r = command(17, address(lba), short_r | trans); not r) {
      return finish(r);
    }
    std::size_t i = 0;
    while (true) {
      auto const s = rd(sta);
      if ((s & rxfifoe) == 0 and i < block_size) {
        auto const w = rd(fifo);
        std::memcpy(&out[i], &w, 4);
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
    if ((resp() & r1_errors) != 0) {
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

  static constexpr std::uint32_t r1_errors = 0xFDF9'8008U;

  // Response kinds: CMD.WAITRESP, whether the CRC means anything, a data
  // command (v2 CMDTRANS), one that ends the data (v2 CMDSTOP).
  static constexpr std::uint32_t none = 0, short_r = 1, long_r = 3,
                                 r3 = 1 | 1U << 8, trans = 1U << 9,
                                 stops = 1U << 10;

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
                ((kind & trans) != 0 ? 1U << 6 : 0U) |
                ((kind & stops) != 0 ? 1U << 7 : 0U) | index);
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

  static void start_data(bool          from_card,
                         std::uint32_t clk   = fast,
                         std::size_t   bytes = block_size,
                         std::uint32_t extra = 0) {
    wr(dtimer, data_limit.numerical_value_in(
                 mp_units::si::milli<mp_units::si::second>) *
                 (data_hz(clk) / 1000U)); // bus clocks
    wr(dlen, static_cast<std::uint32_t>(bytes));
    wr(dctrl, 9U << 4 | (from_card ? 1U << 1 : 0U) | (v2 ? 0U : 1U) |
                extra); // 512-byte blocks; DTEN on v1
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
