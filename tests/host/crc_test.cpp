// The CRC unit on mock registers: reset, words in little-endian order, a
// short tail padded with 0xFF.
#include <hal/platform/crc.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto cu = mcu::crc;
using crc         = hal::crc<cu>;

template <stdx::ct_string R>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == d::clk::reg_address<decltype(cu), "crc", R>) {
      v.push_back(a.value);
    }
  }
  return v;
}
} // namespace

static_assert(hal::crc_unit<crc>);

auto main() -> int {
  "reset, then words LSB first, tail padded"_test = [] {
    mock::reset();
    crc::reset();
    expect(stores<"cr">() == std::vector<std::uint32_t>{1});
    std::array const in{std::byte{0x78}, std::byte{0x56}, std::byte{0x34},
                        std::byte{0x12}, std::byte{0xAA}};
    mock::regs[d::clk::reg_address<decltype(cu), "crc", "dr">] = 0;
    static_cast<void>(crc::feed(in));
    expect(stores<"dr">() ==
           std::vector<std::uint32_t>{0x1234'5678, 0xFFFF'FFAA});
  };
}
