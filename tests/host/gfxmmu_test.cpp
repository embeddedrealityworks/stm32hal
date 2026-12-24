// GFXMMU against a model of its translation: the LUT the driver writes,
// read back as the hardware does (LO sign-extended, bytes on L4/U5, blocks
// on H7R/S/N6), must send every visible virtual byte to its place in the
// packed physical buffer, and the rest nowhere.
#include <hal/platform/gfxmmu.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <optional>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

std::map<std::uintptr_t, std::uint32_t> lut;

struct words {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return lut[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    lut[a] = v;
  }
};

using mmu = hal::ip::gfxmmu_v1<G, words>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "gfxmmu", R>;
}

// Byte offset in the packed buffer of virtual (y, x), or none if not visible.
auto translate(std::uint32_t y, std::uint32_t x)
  -> std::optional<std::int32_t> {
  auto const l = lut[addr<"cr">() + 0x1000U + 8U * y];
  auto const h = lut[addr<"cr">() + 0x1000U + 8U * y + 4U];
  auto const b = x / 16U;
  if ((l & 1U) == 0 or b < (l >> 8 & 0xFFU) or b > (l >> 16 & 0xFFU)) {
    return std::nullopt;
  }
  auto const lo =
    mmu::newer
      ? static_cast<std::int32_t>(h << 14) >> 14         // LO[17:0], blocks
      : (static_cast<std::int32_t>(h << 10) >> 10) / 16; // LO[21:4], bytes
  return (lo + static_cast<std::int32_t>(b)) * 16 +
         static_cast<std::int32_t>(x % 16U);
}

// A small circle-ish shape: 4 lines, widest in the middle, starting past 0.
constexpr std::array<hal::ip::gfxmmu_line, 4> shape{
  {{3, 4}, {1, 6}, {0, 7}, {2, 5}}
};
} // namespace

int main() {
  "init packs the visible blocks one line after another"_test = [] {
    mock::reset();
    lut.clear();
    expect(mmu::init(shape, 0xABCDU).has_value());
    expect(mock::regs[addr<"dvr">()] == 0xABCDU);
    auto const cr = mock::regs[addr<"cr">()];
    expect(
      cr ==
      (mmu::newer
         ? 1U << 15
         : 0U)); // ATE (translation on, 16-byte blocks), or 256 blocks a line
    expect(mmu::bytes(shape) == (2U + 6 + 8 + 4) * 16);
    std::int32_t next = 0;
    for (std::uint32_t y = 0; y < shape.size(); ++y) {
      for (std::uint32_t x = 0; x < mmu::line_bytes; ++x) {
        auto const p    = translate(y, x);
        bool const seen = x / 16 >= shape[y].first and x / 16 <= shape[y].last;
        expect(p.has_value() == seen);
        if (p) {
          expect(*p == next) << "y" << y << "x" << x;
          ++next;
        }
      }
    }
    expect(next == static_cast<std::int32_t>(mmu::bytes(shape)));
    expect(not translate(4, 0).has_value() and
           not translate(1023, 0).has_value()); // lines past the span off
  };

  "re-init turns off lines left from a longer table"_test = [] {
    mock::reset();
    lut.clear();
    expect(mmu::init(shape).has_value());
    expect(mmu::init(std::span{shape}.first(1)).has_value());
    expect(translate(0, 3 * 16).has_value() and
           not translate(1, 16).has_value());
  };

  "bad tables and buffers are denied"_test = [] {
    mock::reset();
    lut.clear();
    std::array<hal::ip::gfxmmu_line, 1> const back{{{5, 4}}};
    expect(mmu::init(back).error() == hal::Error::denied);
    expect(lut.empty()); // nothing written
    alignas(16) static std::array<std::uint8_t, 64> buf{};
    expect(mmu::buffer(1, buf.data()).has_value());
    expect(
      mock::regs[addr<"b1cr">()] ==
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(buf.data())));
    expect(mmu::buffer(0, buf.data() + 4).error() == hal::Error::denied);
    expect(mmu::buffer(4, buf.data()).error() == hal::Error::denied);
  };

  "virtual buffers are 4 MiB apart"_test = [] {
    expect(mmu::address(1) - mmu::address(0) == 0x40'0000U);
    expect(mmu::address(0) == (mmu::newer ? 0x2500'0000U : 0x2400'0000U));
  };
}
