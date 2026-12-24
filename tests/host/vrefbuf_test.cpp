// VREFBUF on mock registers: init() writes VRS and ENVR at the reference
// manuals' bits (VRS[6:4] or [5:4], one bit at 2) and waits for VRR;
// without VRR it times out; off() leaves only HIZ.
#include <hal/platform/vrefbuf.hpp>

#include <boost/ut.hpp>

#include <bit>
#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using vref       = hal::vrefbuf<G, {.scale = 1}>;
static_assert(hal::voltage_reference<vref>);

auto csr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "vrefbuf", vref::csr>;
}

constexpr auto vrs_at = std::popcount(vref::mask<"vrs">) > 1 ? 4 : 2;
} // namespace

auto main() -> int {
  "init: VRS 1 and ENVR, ready on VRR"_test = [] {
    mock::reset();
    mock::on_load[csr()] = [](std::uint32_t &v) {
      v |= 1U << 3;
    }; // VRR
    expect(vref::init().has_value());
    expect((mock::regs[csr()] & ~(1U << 3)) == (1U << vrs_at | 1U));
  };

  "init: no VRR, timeout"_test = [] {
    mock::reset();
    auto const r = vref::init();
    expect(not r.has_value() and r.error() == hal::Error::timeout);
  };

  "off: HIZ only"_test = [] {
    mock::reset();
    mock::regs[csr()] = 0x11;
    vref::off();
    expect(mock::regs[csr()] == 1U << 1);
  };
}
