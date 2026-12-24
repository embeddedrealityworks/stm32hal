// DMA2D against a model that runs the transfer it was programmed for on the
// real buffers (global, so the upper half of their 64-bit host address is
// one; OMAR/FGMAR/BGMAR hold the lower): R2M fills with OCOLR, M2M copies FG,
// M2M blend mixes FG (alpha replaced by FGPFCCR.ALPHA) over BG, each over NLR
// lines with the offsets. So the modes, which surface is which layer, the start
// addresses and the strides are checked by the pixels that come out.
#include <hal/platform/dma2d.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using gpu        = hal::dma2d<G>;
static_assert(hal::blitter<gpu>);

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(G), "dma2d", R>];
}

auto ocolr() -> std::uint32_t & {
  if constexpr (d::has_reg<"dma2d", "ocolr", G>) {
    return reg<"ocolr">();
  } else {
    return reg<"ocolr_rgb565">();
  }
}

std::uint16_t anchor = 0; // a global: the buffers' upper address half

auto px(std::uint32_t a) -> std::uint16_t * {
  auto const hi =
    reinterpret_cast<std::uintptr_t>(&anchor) & ~std::uintptr_t{0xFFFF'FFFFU};
  return reinterpret_cast<std::uint16_t *>(hi | a);
}

// Per channel: (f * a + b * (255 - a)) / 255.
auto mix(std::uint16_t f, std::uint16_t b, std::uint32_t a) -> std::uint16_t {
  auto const ch = [&](int sh, std::uint32_t m) {
    return (((f >> sh & m) * a + (b >> sh & m) * (255U - a)) / 255U) << sh;
  };
  return static_cast<std::uint16_t>(ch(11, 0x1F) | ch(5, 0x3F) | ch(0, 0x1F));
}

bool fail = false; // the model reports a transfer error

void model() {
  mock::reset();
  fail = false;
  mock::on_store[d::clk::reg_address<decltype(G), "dma2d", "cr">] =
    [](std::uint32_t &v) {
      if ((v & 1U) == 0) {
        return;
      }
      auto const mode = v >> 16 & 7U;
      auto const w = reg<"nlr">() >> 16, h = reg<"nlr">() & 0xFFFFU;
      auto      *o = px(reg<"omar">()), *f = px(reg<"fgmar">()),
           *b      = px(reg<"bgmar">());
      auto const a = reg<"fgpfccr">() >> 24;
      expect(reg<"opfccr">() == 2U and
             (mode == 3U or (reg<"fgpfccr">() & 0xFU) == 2U));
      for (std::uint32_t y = 0; y < h; ++y) {
        for (std::uint32_t x = 0; x < w; ++x) {
          auto const i = y * (w + reg<"oor">()) + x,
                     j = y * (w + reg<"fgor">()) + x,
                     k = y * (w + reg<"bgor">()) + x;
          o[i]         = mode == 3U   ? static_cast<std::uint16_t>(ocolr())
                         : mode == 0U ? f[j]
                                      : mix(f[j], b[k], a);
        }
      }
      v            &= ~1U; // START clears at the end
      reg<"isr">()  = fail ? 1U : 2U;
    };
}

// A 10x6 surface with stride 12, each pixel its own index.
struct canvas {
  std::array<std::uint16_t, 12 * 6> p{};

  void reset() {
    for (std::size_t i = 0; i < p.size(); ++i) {
      p[i] = static_cast<std::uint16_t>(i);
    }
  }

  auto s() -> hal::surface<hal::rgb565> {
    return {reinterpret_cast<hal::rgb565 *>(p.data()), 12, 10, 6};
  }

  auto at(int x, int y) const -> std::uint16_t {
    return p[static_cast<std::size_t>(y * 12 + x)];
  }
};

canvas c, src, dst; // globals, see px()
} // namespace

int main() {
  "fill paints exactly the rectangle"_test = [] {
    model();
    c.reset();
    expect(
      gpu::fill(c.s(), {2, 1, 3, 2}, hal::rgb565{0xF800}, 10 * ms).has_value());
    for (int y = 0; y < 6; ++y) {
      for (int x = 0; x < 12; ++x) {
        bool const in = x >= 2 and x < 5 and y >= 1 and y < 3;
        expect(c.at(x, y) ==
               (in ? 0xF800U : static_cast<unsigned>(y * 12 + x)));
      }
    }
  };

  "copy moves src's rectangle to dst at the point"_test = [] {
    model();
    src.reset();
    dst.reset();
    dst.p.fill(0);
    expect(
      gpu::copy(src.s(), {1, 2, 4, 3}, dst.s(), {5, 0}, 10 * ms).has_value());
    expect(dst.at(5, 0) == src.at(1, 2) and dst.at(8, 2) == src.at(4, 4) and
           dst.at(4, 0) == 0U and dst.at(9, 0) == 0U and dst.at(5, 3) == 0U);
  };

  "blend mixes src over dst by alpha"_test = [] {
    model();
    src.reset();
    dst.reset();
    src.p.fill(0xFFFF);
    dst.p.fill(0x0000);
    expect(gpu::blend(src.s(), {0, 0, 2, 2}, dst.s(), {3, 3}, 128, 10 * ms)
             .has_value());
    expect(dst.at(3, 3) == mix(0xFFFF, 0, 128) and
           dst.at(4, 4) == mix(0xFFFF, 0, 128) and dst.at(5, 3) == 0U);
    expect((reg<"fgpfccr">() >> 16 & 3U) == 1U); // the source's alpha replaced
  };

  "the clock is on (F429/F439: AHB1ENR bit 23, missing from the part data)"_test =
    [] {
      model();
      c.reset();
      expect(
        gpu::fill(c.s(), {0, 0, 1, 1}, hal::rgb565{1}, 10 * ms).has_value());
      if constexpr (not d::has_enable<G>) {
        expect((mock::regs[d::clk::reg_address<decltype(mcu::rcc), "rcc",
                                               "ahb1enr">] &
                1U << 23) != 0);
      }
    };

  "outside a surface is refused; a DMA2D error is Error::bus"_test = [] {
    model();
    c.reset();
    auto const before = c.p;
    auto       e      = gpu::fill(c.s(), {8, 0, 3, 1}, hal::rgb565{1}, 10 * ms);
    expect(not e.has_value() and e.error() == hal::Error::denied and
           c.p == before);
    e = gpu::copy(c.s(), {0, 0, 2, 2}, c.s(), {-1, 0}, 10 * ms);
    expect(not e.has_value() and e.error() == hal::Error::denied);
    fail = true;
    e    = gpu::fill(c.s(), {0, 0, 1, 1}, hal::rgb565{1}, 10 * ms);
    expect(not e.has_value() and e.error() == hal::Error::bus);
  };
}
