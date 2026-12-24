// JPEG decode against a model of the codec: it takes DIR words, and once
// the end-of-image marker has come in, sets the header registers and
// offers a known MCU stream at DOR until EOCF. Checks the bytes fed (in
// order, the last word zero-padded), the stream read out, the header
// values, a short output buffer and a file with no end. jpeg_rgb565 is
// checked on its own: block layout, chroma subsampling, JFIF colour, clipping.
#include <hal/platform/jpeg.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using codec      = hal::jpeg<G>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "jpeg", R>;
}

auto y_conf_addr() -> std::uintptr_t {
  if constexpr (d::has_reg<"jpeg", "confr4", G>) {
    return addr<"confr4">();
  } else {
    return addr<"confrn1">();
  }
}

std::vector<std::uint8_t>  fed;
std::deque<std::uint32_t>  pending;
std::vector<std::uint32_t> stream; // what the model decodes to
bool                       started = false, done = false;

void status() {
  std::uint32_t sr = codec::ifnff;
  if (not pending.empty()) {
    sr                        |= codec::ofnef;
    mock::regs[addr<"dor">()]  = pending.front();
  }
  if (done) {
    sr |= codec::eocf | codec::hpdf;
  }
  mock::regs[addr<"sr">()] = sr;
}

void model() {
  mock::reset();
  fed.clear();
  pending.clear();
  started = done                   = false;
  mock::on_store[addr<"confr0">()] = [](std::uint32_t &v) {
    started = (v & 1U) != 0;
    status();
  };
  mock::on_store[addr<"dir">()] = [](std::uint32_t &v) {
    expect(started);
    for (int k = 0; k < 4; ++k) {
      fed.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
    }
    for (std::size_t k = 1; k < fed.size() and not done; ++k) {
      if (fed[k - 1] == 0xFF and fed[k] == 0xD9) { // EOI
        done                          = true;
        mock::regs[addr<"confr1">()] |= 40U << 16 | 2U; // 40 rows, 3 components
        mock::regs[addr<"confr3">()]  = 24U << 16;      // 24 columns
        mock::regs[y_conf_addr()]     = 3U << 4;        // 4:2:0
        pending.assign(stream.begin(), stream.end());
      }
    }
    status();
  };
  mock::on_load[addr<"dor">()] = [](std::uint32_t &) {
    pending.pop_front();
    status();
  };
}

// A file: SOI, some bytes, EOI, length not a multiple of 4.
constexpr std::array<std::byte, 9> file{
  std::byte{0xFF}, std::byte{0xD8}, std::byte{1},
  std::byte{2},    std::byte{3},    std::byte{4},
  std::byte{5},    std::byte{0xFF}, std::byte{0xD9}};

auto px(std::uint8_t y) {
  return hal::rgb565::from(y, y, y);
}
} // namespace

int main() {
  "decode feeds the file and drains the MCU stream"_test = [] {
    stream = {0x0403'0201U, 0x0807'0605U, 0xDEAD'BEEFU};
    model();
    std::array<std::byte, 16> out{};
    auto const                r = codec::decode(file, out);
    expect(r.has_value());
    expect(fed.size() == 12U);
    for (std::size_t k = 0; k < fed.size(); ++k) {
      expect(fed[k] ==
             (k < file.size() ? std::to_integer<std::uint8_t>(file[k]) : 0U))
        << "byte" << k;
    }
    expect(r->bytes == 12U);
    expect(out[0] == std::byte{1} and out[7] == std::byte{8} and
           out[8] == std::byte{0xEF} and out[11] == std::byte{0xDE});
    expect(r->width == 24 and r->height == 40 and r->colours == 3 and
           r->mcu_w == 16 and r->mcu_h == 16);
    expect((mock::regs[addr<"confr1">()] & (codec::de | codec::hdr)) ==
           (codec::de | codec::hdr));
    expect((mock::regs[addr<"confr0">()] & 1U) == 0U); // stopped
  };

  "the clock is on (H7: AHB3ENR.JPGDECEN; F7: AHB2ENR bit 1, missing from the part data)"_test =
    [] {
      model();
      std::array<std::byte, 16> out{};
      stream = {};
      expect(codec::decode(file, out).has_value());
      []<auto R = mcu::rcc> { // R dependent, so the branch for another family
                              // is not compiled
        if constexpr (d::has_field<"rcc", "ahb3enr", "jpgdecen", R>) {
          expect(
            (mock::regs[d::clk::reg_address<decltype(R), "rcc", "ahb3enr">] &
             1U << 5) != 0U); // H7
        } else if constexpr (not d::has_enable<G>) {
          expect(
            (mock::regs[d::clk::reg_address<decltype(R), "rcc", "ahb2enr">] &
             2U) != 0U); // F7
        }
      }();
    };

  "a short output buffer is an overrun, a file with no end a timeout"_test =
    [] {
      stream = {1U, 2U, 3U};
      model();
      std::array<std::byte, 8> small{};
      expect(codec::decode(file, small).error() == hal::Error::overrun);
      model();
      std::array<std::byte, 16> out{};
      expect(codec::decode(std::span{file}.first(4), out).error() ==
             hal::Error::timeout);
      expect((mock::regs[addr<"confr0">()] & 1U) == 0U);
    };

  "grey 8x8 MCUs land in raster order, clipped"_test = [] {
    // 12x9 image: 2x2 MCUs, each byte its MCU number * 10 + row.
    hal::jpeg_info const   i{.width = 12, .height = 9, .colours = 1};
    std::vector<std::byte> m(4 * 64);
    for (std::size_t k = 0; k < m.size(); ++k) {
      m[k] = static_cast<std::byte>((k / 64) * 10 + (k % 64) / 8);
    }
    std::array<hal::rgb565, 16 * 9> buf{};
    expect(hal::jpeg_rgb565(i, m, {buf.data(), 16, 16, 9}).has_value());
    expect(buf[0] == px(0) and buf[7 * 16] == px(7) and buf[8] == px(10) and
           buf[8 * 16 + 11] == px(30));
    expect(buf[12] == hal::rgb565{}); // past the image width: untouched
    expect(
      hal::jpeg_rgb565(i, std::span{m}.first(3 * 64), {buf.data(), 16, 16, 9})
        .error() == hal::Error::denied);
  };

  "4:2:0 places four Y blocks and shares chroma over 2x2"_test = [] {
    hal::jpeg_info const i{
      .width = 16, .height = 16, .colours = 3, .mcu_w = 16, .mcu_h = 16};
    std::vector<std::byte> m(6 * 64, std::byte{128});
    for (std::size_t b = 0; b < 4; ++b) {
      m[b * 64] =
        static_cast<std::byte>(40 * (b + 1)); // each Y block's top-left
    }
    m[4 * 64 + 9] =
      std::byte{128 + 50}; // Cb at chroma (1, 1): pixels (2-3, 2-3)
    m[5 * 64 + 9] = std::byte{128 - 30}; // Cr
    std::array<hal::rgb565, 16 * 16> buf{};
    expect(hal::jpeg_rgb565(i, m, {buf.data(), 16, 16, 16}).has_value());
    expect(buf[0] == px(40) and buf[8] == px(80) and buf[8 * 16] == px(120) and
           buf[8 * 16 + 8] == px(160));
    // Y 128, Cb +50, Cr -30: R 128 - 42.06, G 128 + 4.22, B 128 + 88.6 (JFIF).
    for (auto const p : {2 * 16 + 2, 2 * 16 + 3, 3 * 16 + 2, 3 * 16 + 3}) {
      expect(buf[p] == hal::rgb565::from(85, 132, 216)) << p;
    }
    expect(buf[2 * 16 + 4] == px(128));
  };

  "4:2:2 halves chroma across only; CMYK is refused"_test = [] {
    hal::jpeg_info const i{
      .width = 16, .height = 8, .colours = 3, .mcu_w = 16, .mcu_h = 8};
    std::vector<std::byte> m(4 * 64, std::byte{128});
    m[2 * 64 + 8 + 1] = std::byte{255}; // Cb at chroma (1, 1): pixels (2-3, 1)
    std::array<hal::rgb565, 16 * 8> buf{};
    expect(hal::jpeg_rgb565(i, m, {buf.data(), 16, 16, 8}).has_value());
    expect(buf[16 + 2] == buf[16 + 3] and buf[16 + 2] != px(128) and
           buf[2 * 16 + 2] == px(128));
    expect(hal::jpeg_rgb565({.width = 8, .height = 8, .colours = 4}, m,
                            {buf.data(), 16, 16, 8})
             .error() == hal::Error::denied);
  };
}
