// RNG on mock registers: init sets RNGEN keeping the reset configuration;
// next() reads DR on DRDY, gives Error::bus on a clock error, and on a seed
// error also clears SEIS and restarts the conditioning (CONDRST pulse or
// RNGEN off and on).
#include <hal/platform/rng.hpp>

#include "kernel_clock.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using rng        = hal::rng<G>;
static_assert(hal::random_source<rng>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "rng", R>;
}

std::vector<std::uint32_t> cr_writes;

void attach() {
  mock::reset();
  hsi48_runs();
  cr_writes.clear();
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    cr_writes.push_back(v);
  };
}
} // namespace

auto main() -> int {
  "init: RNGEN, the rest kept"_test = [] {
    attach();
    mock::regs[addr<"cr">()] = 0x0080'0D00;
    rng::init();
    expect(mock::regs[addr<"cr">()] == (0x0080'0D00U | 1U << 2));
    expect(kernel_clock_selected<G>());
  };

  "next: DR once ready"_test = [] {
    attach();
    mock::regs[addr<"sr">()] = 1U; // DRDY
    mock::regs[addr<"dr">()] = 0xDEAD'BEEF;
    auto r                   = rng::next(1 * ms);
    expect(r.has_value() and *r == 0xDEAD'BEEFU);
  };

  "next: clock error is a bus error"_test = [] {
    attach();
    mock::regs[addr<"sr">()] = 1U << 1; // CECS
    expect(rng::next(1 * ms).error() == hal::Error::bus);
  };

  "next: seed error recovers the conditioning"_test = [] {
    attach();
    mock::regs[addr<"cr">()] = 1U << 2;
    mock::regs[addr<"sr">()] = 1U << 2 | 1U << 6; // SECS, SEIS
    expect(rng::next(1 * ms).error() == hal::Error::bus);
    expect((mock::regs[addr<"sr">()] & 1U << 6) == 0U) << "SEIS cleared";
    expect(cr_writes.size() == 2U);
    if constexpr (rng::condrst) {
      expect(cr_writes[0] == (1U << 2 | 1U << 30) and cr_writes[1] == 1U << 2)
        << "CONDRST pulse";
    } else {
      expect(cr_writes[0] == 0U and cr_writes[1] == 1U << 2)
        << "RNGEN off and on";
    }
  };

  "next: nothing, timeout"_test = [] {
    attach();
    expect(rng::next(1 * ms).error() == hal::Error::timeout);
  };
}
