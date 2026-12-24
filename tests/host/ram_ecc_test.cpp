// SRAM error checking on mock registers. RAMCFG (SRAM 2; N6's AXISRAM1):
// the key sequence and ECCE/PCE with ALE, status from ISR with the
// latched address, ICR, erase with its key. RAMECC (monitor 1): ECCELEN,
// SR flags with FAR, SR cleared.
#include <hal/platform/ram_ecc.hpp>
#include <hal/units.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G  = mcu::HOST_INSTANCE;
// H7 names its RAMECC block ramcfg on some parts: the layout decides.
constexpr bool h7 = d::has_field<"ramecc", "m1cr", "eccelen", G> or
                    d::has_field<"ramecc", "ramecc_m1cr", "eccelen", G>;

template <stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), P, R>;
}

template <auto GG = G>
void check_ramecc() {
  using m = hal::ramecc<GG, 1>;
  static_assert(hal::ecc_monitor<m>);
  mock::reset();
  m::init();
  expect(mock::regs[addr<"ramecc", m::template reg<"cr">>()] == 1U << 5)
    << "ECCELEN";
  expect(m::status() == hal::ecc_status{}) << "nothing";
  mock::regs[addr<"ramecc", m::template reg<"sr">>()]  = 1U << 2; // DEBWDF
  mock::regs[addr<"ramecc", m::template reg<"far">>()] = 0x2400'0010;
  expect(m::status() == hal::ecc_status{false, true, 0x2400'0010});
  m::clear();
  expect(mock::regs[addr<"ramecc", m::template reg<"sr">>()] == 0U);
}

template <auto GG = G>
void check_ramcfg() {
  constexpr unsigned N =
    d::has_reg<"ramcfg", "m2cr", GG> or d::has_reg<"ramcfg", "ram2cr", GG> ? 2
                                                                           : 1;
  using s = hal::ramcfg<GG, N>;
  static_assert(hal::ecc_monitor<s>);
  mock::reset();
  if constexpr (s::parity and not s::pce) { // WBA: parity by option byte
    s::init();
    expect(mock::regs[addr<"ramcfg", s::template reg<"cr">>()] == 1U << 4)
      << "ALE only";
    mock::regs[addr<"ramcfg", s::template reg<"isr">>()]  = 1U << 1;
    mock::regs[addr<"ramcfg", s::template reg<"pear">>()] = 0x2000'4000;
    expect(s::status() == hal::ecc_status{false, true, 0x2000'4000});
  } else if constexpr (s::ecc or s::parity) {
    constexpr auto key = [] {
      if constexpr (s::ecc) {
        return s::template reg<"ecckeyr">;
      } else {
        return s::template reg<"parkeyr">;
      }
    }();
    std::vector<std::uint32_t> keys;
    mock::on_store[addr<"ramcfg", key>()] = [&](std::uint32_t &v) {
      keys.push_back(v);
    };
    s::init();
    expect(keys == std::vector<std::uint32_t>{0xAE, 0x75});
    expect((mock::regs[addr<"ramcfg", s::template reg<"cr">>()] & 1U) == 1U)
      << "ECCE/PCE";
    mock::regs[addr<"ramcfg", s::template reg<"isr">>()] = 1U << 1;
    constexpr auto far                                   = [] {
      if constexpr (s::ecc) {
        return s::template reg<"dear">;
      } else {
        return s::template reg<"pear">;
      }
    }();
    mock::regs[addr<"ramcfg", far>()] = 0x2000'4000;
    expect(s::status() == hal::ecc_status{false, true, 0x2000'4000});
    s::clear();
    expect(mock::regs[addr<"ramcfg", s::template reg<"icr">>()] != 0U);
  } else {
    s::init();
    expect(s::status() == hal::ecc_status{}) << "no checking";
  }
  std::vector<std::uint32_t> keys;
  mock::on_store[addr<"ramcfg", s::erkey>()] = [&](std::uint32_t &v) {
    keys.push_back(v);
  };
  mock::regs[addr<"ramcfg", s::template reg<"isr">>()] = 0;
  expect(s::erase(1 * ms).has_value());
  expect(keys == std::vector<std::uint32_t>{0xCA, 0x53});
  expect((mock::regs[addr<"ramcfg", s::template reg<"cr">>()] & 1U << 8) != 0U)
    << "SRAMER";
}

template <auto GG = G>
void check_sram1() {
  using s = hal::ramcfg<GG, 1>;
  mock::reset();
  s::init();
  if constexpr (not s::ecc and not s::parity) {
    expect(s::status() == hal::ecc_status{}) << "SRAM1: erase only";
  }
}
} // namespace

auto main() -> int {
  "the part's SRAM checking"_test = [] {
    if constexpr (h7) {
      check_ramecc();
    } else {
      check_ramcfg();
      check_sram1();
    }
  };
}
