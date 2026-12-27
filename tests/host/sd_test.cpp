// SDIO/SDMMC (v1 or v2 encoding, by the part) against a model of an SD card
// behind its registers: each CMD store answers at once; data blocks flow
// through the FIFO word by word, or the test plays the DMA and the interrupt.
#include <hal/platform/dma.hpp>
#include <hal/platform/sd.hpp>

#include "kernel_clock.hpp"
#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
#include <string_view>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

struct model;

namespace {
struct card {
  bool present = true, v2 = true, sdhc = true, write_protect = false,
       bad_crc    = false;
  int  busy_polls = 2;                        // ACMD41 answers busy this often
  std::vector<std::uint32_t> cmds, args, raw; // raw: CMD register values
  std::deque<std::uint32_t>  rx;              // words for the host to read
  std::vector<std::uint32_t> tx;              // words the host wrote
  std::uint32_t              last_cmd = 0;
};

card                                    c;
std::map<std::uintptr_t, std::uint32_t> mem;
std::uintptr_t                          base = 0;
using sd = hal::ip::sdio_v1<mcu::HOST_INSTANCE, ::model, 48'000'000>;
constexpr std::uint32_t data_words = 128;

// The Dma for this SD host, and how its channel shows the last word is moved.
template <bool V2>
struct pick {
  using type = hal::sd_idma;
};
#if defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                      \
  defined(HOST_FAMILY_F7)
template <>
struct pick<false> {
  using type = hal::dma<mcu::dma2, 3, 4>;
};
#elif defined(HOST_FAMILY_F1) || defined(HOST_FAMILY_L1) ||                    \
  defined(HOST_FAMILY_L4)
template <>
struct pick<false> {
  using type = hal::
    dma<mcu::dma2, 4, hal::detail::has_reg<"dma", "cselr", mcu::dma2> ? 7 : 0>;
};
#endif
using dma_t = pick<sd::v2>::type;
using fast_sd =
  hal::ip::sdio_v1<mcu::HOST_INSTANCE, ::model, 48'000'000, dma_t>;

auto r(std::uintptr_t off) -> std::uint32_t & {
  return mem[base + off];
}

void answer(std::uint32_t index, std::uint32_t arg, std::uint32_t wait) {
  c.cmds.push_back(index);
  c.args.push_back(arg);
  auto &s = r(sd::sta);
  if (wait == 0) {
    s |= sd::cmdsent;
    return;
  }
  if (not c.present or (index == 8 and not c.v2)) {
    s |= sd::ctimeout;
    return;
  }
  std::uint32_t r1 = 0x900; // tran, ready for data
  switch (index) {
  case 8:
    r1 = 0x1AA;
    break;
  case 41:
    r1  = (c.busy_polls-- > 0 ? 0U : 1U << 31) | (c.sdhc ? 1U << 30 : 0U) |
          0xFF'8000U;
    s  |= sd::ccrcfail; // R3 has no CRC
    r(sd::resp1) = r1;
    return;
  case 3:
    r1 = 0x1234'0000U;
    break;
  case 9: // CSD v2, C_SIZE 0x3B37 (a 7.4 GB card); v1: C_SIZE 0xF1D, MULT 7,
          // READ_BL_LEN 9
    if (c.sdhc) {
      r(sd::resp1) = 0x400E'0032U;
      r(0x18)      = 0x5B59'0000U;
      r(0x1C)      = 0x3B37'7F80U;
      r(0x20)      = 0x0A40'4000U;
    } else {
      r(sd::resp1) = 0x002F'0032U;
      r(0x18)      = 0x5F59'83C7U;
      r(0x1C)      = 0x6DB7'FF9FU;
      r(0x20)      = 0x9640'0000U;
    }
    s |= sd::cmdrend;
    return;
  case 17:
    for (std::uint32_t i = 0; i < data_words; ++i) {
      c.rx.push_back(arg * 1000 + i);
    }
    break;
  case 18:
    s            |= sd::cmdrend; // the data goes straight to memory
    r(sd::resp1)  = r1;
    return;
  case 24:
  case 25:
    r1 = c.write_protect ? 1U << 26 | 0x900U : 0x900U;
    break;
  default:
    break;
  }
  r(sd::resp1)  = r1;
  s            |= sd::cmdrend;
}
} // namespace

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    auto const off = a - base;
    if (off == sd::fifo) {
      auto const v = c.rx.front();
      c.rx.pop_front();
      if (c.rx.empty()) {
        r(sd::sta) |= c.bad_crc ? sd::dcrcfail : sd::dataend;
      }
      return v;
    }
    if (off == sd::sta) {
      r(sd::sta) =
        c.rx.empty() ? r(sd::sta) | sd::rxfifoe : r(sd::sta) & ~sd::rxfifoe;
    }
    return mem[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    auto const off = a - base;
    if (off == sd::icr) {
      r(sd::sta) &= ~v;
    } else if (off == sd::cmd) {
      c.raw.push_back(v);
      answer(v & 0x3FU, r(sd::arg), (v >> (sd::v2 ? 8 : 6)) & 3U);
    } else if (off == sd::fifo) {
      c.tx.push_back(v);
      if (c.tx.size() % data_words == 0) {
        r(sd::sta) |= sd::dataend;
      }
    } else {
      mem[a] = v;
    }
  }
};

namespace {
void fresh() {
  mock::reset();
  hsi48_runs();
  mem.clear();
  c    = {};
  base = sd::base;
}
} // namespace

static_assert(hal::block_device<sd>);
static_assert(
  std::is_base_of_v<
    hal::ip::sdio_v1<mcu::HOST_INSTANCE, hal::ip::mapped_words, 48'000'000>,
    hal::sd_card<mcu::HOST_INSTANCE, 48'000'000>>);
static_assert(hal::block_device<fast_sd>);
// Which SD host the part has, by its reference manual.
constexpr std::string_view family = mcu::config::mcu_family;
constexpr std::string_view chip   = mcu::config::mcu_line;
static_assert(sd::v2 == not(family.starts_with("f") or family == "l1" or
                            (family == "l4" and not chip.starts_with("l4p") and
                             not chip.starts_with("l4q") and
                             not chip.starts_with("l4r") and
                             not chip.starts_with("l4s"))));
// A DMA channel (F1, L1, L4) counts words, 65535 at most.
static_assert(fast_sd::max_blocks == (family == "f1" or family == "l1" or
                                          (family == "l4" and not sd::v2)
                                        ? 511U
                                        : 65535U));
// v1 SDIO_CK = kernel / (div + 2): F1's kernel clock is HCLK, up to 72 MHz.
static_assert(hal::ip::sd_detail::v1_div(48'000'000, 400'000) == 118);
static_assert(hal::ip::sd_detail::v1_div(72'000'000, 400'000) == 178);
static_assert(hal::ip::sd_detail::v1_div(48'000'000, 25'000'000) == 0);
static_assert(hal::ip::sd_detail::v1_div(72'000'000, 25'000'000) == 1);
static_assert(hal::ip::sd_detail::v1_div(8'000'000, 25'000'000) == 0);
// v2 SDMMC_CK = kernel / 2 div: 400 kHz and 8 MHz from 48 MHz, at most from 200
// MHz.
static_assert(hal::ip::sd_detail::v2_div(48'000'000, 400'000) == 60);
static_assert(hal::ip::sd_detail::v2_div(48'000'000, 8'000'000) == 3);
static_assert(hal::ip::sd_detail::v2_div(200'000'000, 8'000'000) == 13);
constexpr std::uint32_t dten =
  sd::v2 ? 0U : 1U; // v2 starts data from the command (CMDTRANS)

namespace {
// With a Dma: what the transfer was set up with.
template <typename Dma>
void check_dma(void const *buffer, bool to_card, std::uint32_t blocks) {
  auto const at =
    static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(buffer));
  expect(r(sd::dlen) == blocks * 512U);
  if constexpr (std::is_same_v<Dma, hal::sd_idma>) {
    expect(r(0x58) == at and r(0x50) == 1U); // IDMABASE0, IDMACTRL
    expect(r(sd::dctrl) == (9U << 4 | (to_card ? 0U : 2U)));
  } else {
    // DTEN, DMAEN
    expect(r(sd::dctrl) == (9U << 4 | (to_card ? 0U : 2U) | 1U << 3 | 1U));
    if constexpr (requires { Dma::m0ar; }) {
      expect(
        mock::regs[hal::detail::reg_address<"dma", Dma::m0ar>(Dma::instance)] ==
        at);
      // CHSEL 4, PBURST 4 beats, PL 3, words, MINC, DIR, PFCTRL, EN; the FIFO.
      expect(
        mock::regs[hal::detail::reg_address<"dma", "s3cr">(Dma::instance)] ==
        (4U << 25 | 1U << 21 | 3U << 16 | 2U << 13 | 2U << 11 | 1U << 10 |
         (to_card ? 1U << 6 : 0U) | 1U << 5 | 1U));
      expect(
        mock::regs[hal::detail::reg_address<"dma", "s3fcr">(Dma::instance)] ==
        7U);
    } else {
      expect(
        mock::regs[hal::detail::reg_address<"dma", Dma::cmar>(Dma::instance)] ==
        at);
      expect(mock::regs[hal::detail::reg_address<"dma", Dma::cndtr>(
               Dma::instance)] == blocks * 128U);
      // PL 3, words, MINC, DIR, EN.
      expect(
        mock::regs[hal::detail::reg_address<"dma", "ccr4">(Dma::instance)] ==
        (3U << 12 | 2U << 10 | 2U << 8 | 1U << 7 | (to_card ? 1U << 4 : 0U) |
         1U));
    }
  }
}

// The DMA has moved everything, and the SD host says what it saw.
template <typename Dma>
void end(std::uint32_t status) {
  if constexpr (requires { Dma::m0ar; }) {
    mock::regs[hal::detail::reg_address<"dma", "lisr">(Dma::instance)] =
      1U << 27; // TCIF3
  } else if constexpr (requires { Dma::cmar; }) {
    mock::regs[hal::detail::reg_address<"dma", "isr">(Dma::instance)] =
      1U << 13; // TCIF4
  }
  r(sd::sta) |= status;
  fast_sd::on_irq();
}

// Off after a transfer, whatever its end.
template <typename Dma = dma_t>
void check_off() {
  expect(r(sd::mask) == 0U and r(sd::dctrl) == 0U);
  if constexpr (sd::v2) {
    expect(r(0x50) == 0U);
  } else {
    expect(not Dma::running());
  }
}

void tick(outcome const &out) {
  for (int i = 0; i < 100 and out.pending(); ++i) {
    hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    hal::clock::run_timers();
  }
}

void fast_card() {
  fresh();
  expect(wait_for(fast_sd::init(), 1000 * erworks::hal::units::ms).has_value());
  c.cmds.clear();
  c.args.clear();
  c.raw.clear();
}

using list                             = std::vector<std::uint32_t>;
constexpr std::uint32_t errors_and_end = 0x13AU | (sd::v2 ? 0U : 1U << 9);
} // namespace

auto main() -> int {
  using namespace erworks::hal::units;
  "init an SDHC card: identify, select, 4-bit, fast clock"_test = [] {
    fresh();
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    expect(c.cmds == std::vector<std::uint32_t>{0, 8, 55, 41, 55, 41, 55, 41, 2,
                                                3, 9, 7, 55, 6, 16});
    expect(c.args[3] == (0x0030'0000U | 1U << 30)); // HCS asked
    expect(c.args[11] == 0x1234'0000U and c.args[13] == 2U);
    expect(sd::sdhc and sd::block_count() == (0x3B37U + 1) * 1024U);
    expect(r(sd::clkcr) == sd::fast);
  };

  "a v1 card: no CMD8 answer, no HCS, byte addresses, v1 CSD"_test = [] {
    fresh();
    c.v2   = false;
    c.sdhc = false;
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    expect(c.args[3] == 0x0030'0000U);
    expect(not sd::sdhc and sd::block_count() == ((0xF1DU + 1) << 9) << 9 >> 9);
    std::array<std::byte, 512> b{};
    expect(wait_for(sd::read(3, b), 100 * ms).has_value());
    expect(c.args.back() == 3U * 512U);
  };

  "no card: absent"_test = [] {
    fresh();
    c.present    = false;
    auto const e = wait_for(sd::init(), 1000 * ms);
    expect(not e.has_value() and e.error() == hal::Error::absent);
    expect(sd::block_count() == 0U);
  };

  "read two blocks: one CMD17 each, words in order"_test = [] {
    fresh();
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    std::array<std::byte, 1024> b{};
    expect(wait_for(sd::read(5, b), 100 * ms).has_value());
    std::uint32_t w0 = 0, w1 = 0, last = 0;
    std::memcpy(&w0, &b[0], 4);
    std::memcpy(&w1, &b[512], 4);
    std::memcpy(&last, &b[1020], 4);
    expect(w0 == 5000U and w1 == 6000U and last == 6127U);
    expect(r(sd::dctrl) == (9U << 4 | 1U << 1 | dten));
    auto const cmd17 = c.raw.back();
    expect(sd::v2 ? cmd17 == (1U << 12 | 1U << 8 | 1U << 6 | 17U)
                  : cmd17 == (1U << 10 | 1U << 6 | 17U));
  };

  "a data CRC error is reported and the data path stopped"_test = [] {
    fresh();
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    c.bad_crc = true;
    std::array<std::byte, 512> b{};
    auto const                 e = wait_for(sd::read(0, b), 100 * ms);
    expect(not e.has_value() and e.error() == hal::Error::crc);
    expect(r(sd::dctrl) == 0U);
  };

  "write: CMD24, 128 words, then CMD13 until ready"_test = [] {
    fresh();
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    std::array<std::byte, 512> b{};
    for (std::size_t i = 0; i < b.size(); ++i) {
      b[i] = static_cast<std::byte>(i);
    }
    expect(wait_for(sd::write(9, b), 100 * ms).has_value());
    expect(c.tx.size() == 128U and c.tx[0] == 0x0302'0100U and
           c.tx[127] == 0xFFFE'FDFCU);
    expect(c.cmds.back() == 13U and c.args[c.args.size() - 2] == 9U);
    expect(r(sd::dctrl) == (9U << 4 | dten));
  };

  "a write-protected card refuses"_test = [] {
    fresh();
    expect(wait_for(sd::init(), 1000 * ms).has_value());
    c.write_protect = true;
    std::array<std::byte, 512> b{};
    auto const                 e = wait_for(sd::write(0, b), 100 * ms);
    expect(not e.has_value() and e.error() == hal::Error::denied);
    expect(c.tx.empty());
  };

  "DMA read: one CMD18, the end from the interrupt, CMD12"_test = [] {
    fast_card();
    alignas(4) static std::array<std::byte, 2048> b{};
    outcome                                       out;
    start(fast_sd::read(5, b), out);
    expect(c.cmds == list{18} and c.args == list{5});
    check_dma<dma_t>(b.data(), false, 4);
    expect(r(sd::clkcr) == fast_sd::fastest and
           fast_sd::fastest == (sd::v2 ? 1U << 17 | 1U << 14 | 1U
                                       : 1U << 8 | 1U << 11)); // 24 MHz
    // DCRCFAIL, DTIMEOUT, TXUNDERR, RXOVERR, DATAEND (v1: STBITERR).
    expect(r(sd::mask) == errors_and_end);
    fast_sd::on_irq(); // someone else's
    expect(out.pending());
    end<dma_t>(sd::dataend);
    expect(out.ok() and c.cmds == list{18, 12});
    if constexpr (sd::v2) { // CPSMEN, CMDSTOP
      expect(c.raw.back() == (1U << 12 | 1U << 8 | 1U << 7 | 12U));
    }
    check_off();
  };

  "DMA read: one block needs no CMD12"_test = [] {
    fast_card();
    alignas(4) static std::array<std::byte, 512> b{};
    outcome                                      out;
    start(fast_sd::read(7, b), out);
    check_dma<dma_t>(b.data(), false, 1);
    end<dma_t>(sd::dataend);
    expect(out.ok() and c.cmds == list{17});
    check_off();
  };

  "DMA write: CMD25, CMD12, then CMD13 until ready"_test = [] {
    fast_card();
    alignas(4) static std::array<std::byte, 1024> b{};
    outcome                                       out;
    start(fast_sd::write(9, b), out);
    expect(c.cmds == list{25} and c.args == list{9});
    check_dma<dma_t>(b.data(), true, 2);
    end<dma_t>(sd::dataend);
    tick(out);
    expect(out.ok() and c.cmds == list{25, 12, 13});
    check_off();
  };

  "DMA: a long span in as many commands as it takes"_test = [] {
    fast_card();
    constexpr std::size_t                                 blocks = 600;
    alignas(4) static std::array<std::byte, blocks * 512> b{};
    outcome                                               out;
    start(fast_sd::read(0, b), out);
    end<dma_t>(sd::dataend);
    if constexpr (fast_sd::max_blocks < blocks) {
      expect(out.pending() and c.cmds == list{18, 12, 18} and
             c.args.back() == 511U);
      check_dma<dma_t>(b.data() + 511 * 512, false, 89);
      end<dma_t>(sd::dataend);
    }
    expect(out.ok());
  };

  "DMA: errors stop the card and the channel"_test = [] {
    for (auto const &[flag, error] : {
           std::pair{sd::dcrcfail,     hal::Error::crc},
           std::pair{sd::dtimeout, hal::Error::timeout},
           std::pair{ sd::rxoverr, hal::Error::overrun}
    }) {
      fast_card();
      alignas(4) static std::array<std::byte, 1024> b{};
      outcome                                       out;
      start(fast_sd::read(0, b), out);
      end<dma_t>(flag);
      expect(out.error == error);
      expect(c.cmds == list{18, 12, 13}); // 13 clears an illegal CMD12
      check_off();
    }
  };

  "DMA: a write-protected card, before any data"_test = [] {
    fast_card();
    c.write_protect = true;
    alignas(4) static std::array<std::byte, 512> b{};
    outcome                                      out;
    start(fast_sd::write(0, b), out);
    expect(out.error == hal::Error::denied);
    check_off();
  };

  "DMA: stopped, the span is free and the next read works"_test = [] {
    fast_card();
    alignas(4) static std::array<std::byte, 1024> b{};
    outcome                                       out;
    stoppable                                     op{fast_sd::read(0, b), out};
    op.stop();
    expect(out.stopped);
    check_off();
    outcome next;
    start(fast_sd::read(0, b), next);
    end<dma_t>(sd::dataend);
    expect(next.ok());
  };

  "DMA: an unaligned span goes through the FIFO, a block at a time"_test = [] {
    fast_card();
    alignas(4) static std::array<std::byte, 1025> b{};
    expect(wait_for(fast_sd::read(5, std::span{b}.subspan(1)), 100 * ms)
             .has_value());
    std::uint32_t last = 0;
    std::memcpy(&last, &b[1021], 4);
    expect(last == 6127U and c.cmds == list{17, 17});
    expect(r(sd::clkcr) == sd::fast);
    expect(wait_for(fast_sd::write(9, std::span<std::byte const>{b}.subspan(1)),
                    100 * ms)
             .has_value());
    expect(c.tx.size() == 256U);
  };
}
