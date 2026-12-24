// Segment LCD on mock registers: the PS/DIV plan, FCR then CR then LCDEN
// with the waits, set() into the RAM layout the part has, update() through
// UDR and UDD.
#include <hal/platform/lcd.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

// 32768 / (2^4 x 17 x 4) = 30 Hz; 1/8 duty at 60 Hz still fits.
static_assert(hal::ip::lcd_divider(32768, 4, 30).hz == 30);
static_assert(hal::ip::lcd_divider(32768, 8, 60).hz >= 55);

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using glass      = hal::lcd<G, {.coms = 4, .bias = 3, .frame_hz = 30}>;
static_assert(hal::segment_display<glass>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "lcd", R>;
}

void attach() {
  mock::reset();
  mock::on_load[addr<"sr">()] = [](std::uint32_t &v) {
    v |= 1U << 5 | 1U << 4 | 1U; // FCRSF, RDY, ENS
    if ((v & 1U << 2) != 0) {
      v = (v & ~(1U << 2)) | 1U << 3; // UDR done: UDD
    }
  };
}
} // namespace

auto main() -> int {
  "init: FCR, CR 1/4 duty 1/3 bias, LCDEN"_test = [] {
    attach();
    expect(glass::init(10 * ms).has_value());
    expect(mock::regs[addr<"fcr">()] ==
           (4U << 22 | 1U << 18 | 4U << 10 | 4U << 4));
    expect(mock::regs[addr<"cr">()] == (2U << 5 | 3U << 2 | 1U));
  };

  "set: COM words in the part's layout"_test = [] {
    attach();
    glass::set(1, 0x0000'0ABC'1234'5678ULL);
    glass::set(4, 1); // past coms: nothing
    expect(mock::regs[addr<glass::ram<1, 0>>()] == 0x1234'5678U);
    if constexpr (glass::words == 2) {
      expect(mock::regs[addr<glass::ram<1, 1>>()] == 0x0ABCU);
    }
  };

  "update: UDR, wait UDD, clear it"_test = [] {
    attach();
    expect(glass::update(20 * ms).has_value());
    expect(mock::regs[addr<"clr">()] == 1U << 3);
  };

  "init: no step-up converter, timeout"_test = [] {
    mock::reset();
    mock::on_load[addr<"sr">()] = [](std::uint32_t &v) {
      v |= 1U << 5 | 1U;
    }; // no RDY
    expect(glass::init(10 * ms).error() == hal::Error::timeout);
  };
}
