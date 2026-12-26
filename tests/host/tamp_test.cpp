// TAMP backup registers on mock registers: init lifts PWR DBP (wherever the
// part keeps it); read and write by number, nothing past the last.
#include <hal/platform/tamp.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using bkp        = hal::tamp<G>;
static_assert(hal::backup_registers<bkp>);
static_assert(bkp::count >= 5 and bkp::count <= 32);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "tamp", R>;
}
} // namespace

auto main() -> int {
  "init: DBP"_test = [] {
    mock::reset();
    bkp::init();
    constexpr auto bit =
      std::string_view{hal::ip::dbp_reg}.starts_with("dbp") ? 1U : 1U << 8;
    expect((mock::regs[d::clk::reg_address<decltype(mcu::pwr), "pwr",
                                           hal::ip::dbp_reg>] &
            bit) != 0U);
  };

  "read and write by number"_test = [] {
    mock::reset();
    bkp::write(0, 0x1234'5678);
    bkp::write(bkp::count - 1, 0xCAFE);
    expect(mock::regs[addr<"bkp0r">()] == 0x1234'5678U);
    expect(bkp::read(bkp::count - 1) == 0xCAFEU);
    bkp::write(bkp::count, 1); // past the last: nothing
    expect(bkp::read(bkp::count) == 0U);
  };
}
