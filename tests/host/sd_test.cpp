// SDIO/SDMMC (v1 or v2 encoding, by the part) against a model of an SD card
// behind its registers: each CMD store answers at once; data blocks flow
// through the FIFO word by word.
#include <hal/platform/sd.hpp>

#include "kernel_clock.hpp"
#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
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
  case 24:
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
// v2 SDMMC_CK = kernel / 2 div: 400 kHz and 8 MHz from 48 MHz, at most from 200
// MHz.
static_assert(hal::ip::sd_detail::v2_div(48'000'000, 400'000) == 60);
static_assert(hal::ip::sd_detail::v2_div(48'000'000, 8'000'000) == 3);
static_assert(hal::ip::sd_detail::v2_div(200'000'000, 8'000'000) == 13);
constexpr std::uint32_t dten =
  sd::v2 ? 0U : 1U; // v2 starts data from the command (CMDTRANS)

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
}
