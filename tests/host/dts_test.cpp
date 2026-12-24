// DTS on mock registers: the factory formula, init (TS1_EN, TS1_RDY) and a
// software-started measurement read through DR, T0VALR1 and RAMPVALR.
#include <hal/platform/dts.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

// 100 MHz x 15 / 2000 = 750 kHz; Fmt0 7000 x 100 Hz at 30 °C; 2000 Hz/°C: 55
// °C.
static_assert(*hal::ip::dts_millicelsius(100'000'000, 15, 2000, 7000, 2000) ==
              55000);
static_assert(
  *hal::ip::dts_millicelsius(100'000'000, 15, 2000, 1U << 16 | 8000, 2000) ==
  105'000); // T0 130 °C, 50 kHz below
static_assert(not hal::ip::dts_millicelsius(100'000'000, 15, 0, 7000, 2000));

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using dts        = hal::dts<G>;
static_assert(hal::temperature_sensor<dts>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "dts", R>;
}
} // namespace

auto main() -> int {
  "init and measure"_test = [] {
    mock::reset();
    mock::on_load[addr<"sr">()] = [](std::uint32_t &v) {
      v |= 1U << 15 | 1U;
    }; // RDY, ITEF
    expect(dts::init().has_value());
    expect(mock::regs[addr<"cfgr1">()] == (15U << 16 | 1U));
    // Fmeas = Fmt0 exactly: T0.
    auto const pclk                = hal::bus_hz<G>;
    mock::regs[addr<"t0valr1">()]  = 7000;
    mock::regs[addr<"rampvalr">()] = 2000;
    mock::regs[addr<"dr">()] =
      static_cast<std::uint32_t>(std::uint64_t{pclk} * 15 / 700'000);
    auto t = wait_for(dts::temperature(), 1 * ms);
    expect(t.has_value());
    auto const mc = t->numerical_value_in(t->unit);
    expect(mc > 29000 and mc < 31000) << mc;
    expect((mock::regs[addr<"cfgr1">()] & 1U << 4) != 0U) << "TS1_START";
  };

  "measure: nothing, timeout"_test = [] {
    mock::reset();
    expect(wait_for(dts::temperature(), 1 * ms).error() == hal::Error::timeout);
  };
}
