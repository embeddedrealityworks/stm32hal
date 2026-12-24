// CRS on mock registers: CEN off, CFGR to USB SOF sync at 48 MHz, then
// AUTOTRIMEN and CEN; synced() reads SYNCOKF and clears it.
#include <hal/platform/crs.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using crs        = hal::crs<G>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "crs", R>;
}
} // namespace

auto main() -> int {
  "init: USB SOF, 48 MHz reload, trimming on"_test = [] {
    mock::reset();
    mock::regs[addr<"cr">()] = 0x40U << 8; // a TRIM value
    crs::init();
    expect(mock::regs[addr<"cfgr">()] == 0x2022'BB7FU);
    expect(mock::regs[addr<"cr">()] == (0x40U << 8 | 1U << 6 | 1U << 5))
      << "TRIM kept, AUTOTRIMEN, CEN";
  };

  "synced: SYNCOKF once"_test = [] {
    mock::reset();
    mock::on_store[addr<"icr">()] = [](std::uint32_t &v) {
      mock::regs[addr<"isr">()] &= ~v;
    };
    mock::regs[addr<"isr">()] = 1U;
    expect(crs::synced());
    expect(not crs::synced());
  };
}
