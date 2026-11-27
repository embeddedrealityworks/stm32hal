// DAC on mock registers: init enables the channels without a trigger, a
// write lands in the 12-bit right-aligned holding register.
#include <hal/platform/dac.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace {
using dac_t = hal::dac<mcu::dac>;
constexpr dac_t dac{};

auto addr(auto reg) { return mock::address(mcu::dac, reg); }
} // namespace

auto main() -> int {
  "init enables both channels, buffered, untriggered"_test = [] {
    mock::reset();
    dac_t::init();
    expect(mock::regs[addr("cr"_r)] == ((1U << 16U) | 1U)); // EN2, EN1
  };

  "one channel only"_test = [] {
    mock::reset();
    hal::dac<mcu::dac, {.channel2 = false}>::init();
    expect(mock::regs[addr("cr"_r)] == 1U);
  };

  "write goes to the channel's register"_test = [] {
    mock::reset();
    expect(dac.write(0, 0x123, 1 * ms).has_value());
    expect(dac.write(1, 0xFFFF, 1 * ms).has_value()); // 12 bits kept
    expect(mock::regs[addr("dhr12r1"_r)] == 0x123U);
    expect(mock::regs[addr("dhr12r2"_r)] == 0xFFFU);
  };

  "write_millivolts at 3300 mV full scale"_test = [] {
    mock::reset();
    expect(dac.write_millivolts(0, 1650 * mV, 1 * ms).has_value());
    expect(mock::regs[addr("dhr12r1"_r)] == 2048U);
  };
}
