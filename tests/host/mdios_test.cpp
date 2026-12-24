// MDIOS on mock registers: the port address and EN, DOUTRn and DINRn by
// register number, and the written and read flags handed out once each
// (CWRFR and CRDFR clear what they're given, as the hardware does).
#include <hal/platform/mdios.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using mdio       = hal::mdios<G>;
static_assert(hal::mdio_target<mdio>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "mdios", mdio::pre + R>;
}

void attach() {
  mock::reset();
  mock::on_store[addr<"cwrfr">()] = [](std::uint32_t &v) {
    mock::regs[addr<"wrfr">()] &= ~v;
  };
  mock::on_store[addr<"crdfr">()] = [](std::uint32_t &v) {
    mock::regs[addr<"rdfr">()] &= ~v;
  };
  mdio::init(3);
}
} // namespace

auto main() -> int {
  "init: port 3, on"_test = [] {
    attach();
    expect(mock::regs[addr<"cr">()] == (3U << 8 | 1U));
    expect(mock::regs[addr<"clrfr">()] == 7U);
  };

  "set and get: DOUTRn and DINRn by number"_test = [] {
    attach();
    mdio::set(0, 0x1234);
    mdio::set(31, 0xBEEF);
    expect(mock::regs[addr<"doutr0">()] == 0x1234U and
           mock::regs[addr<"doutr31">()] == 0xBEEFU);
    mock::regs[addr<"dinr17">()] = 0x00AB;
    expect(mdio::get(17) == 0x00AB);
    mdio::set(40, 1); // past 31: nothing
    expect(mdio::get(40) == 0);
  };

  "written and fetched: the flags once, then cleared"_test = [] {
    attach();
    mock::regs[addr<"wrfr">()] = 1U << 0 | 1U << 4;
    mock::regs[addr<"rdfr">()] = 1U << 1;
    expect(mdio::written() == (1U << 0 | 1U << 4));
    expect(mdio::written() == 0U);
    expect(mdio::fetched() == 1U << 1);
    expect(mdio::fetched() == 0U);
  };
}
