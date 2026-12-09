// DAC on mock registers: init enables the channels without a trigger, a
// write lands in the 12-bit right-aligned holding register.
#include <hal/platform/dac.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace {
using dac_t = hal::dac<mcu::dac>;
constexpr dac_t dac{};

// A register's address: names are "cr" or "dac_cr" depending on the part.
template <stdx::ct_string R, typename G = decltype(mcu::dac)>
constexpr auto addr = hal::detail::clk::reg_address<G, "dac", R>;

// Channel 2, in a template so a one-channel part never names DHR12R2.
template <typename D, typename G = decltype(mcu::dac)>
void check_channel2(D d) {
  if constexpr (D::two_channels) {
    expect(d.write(1, 0xFFFF, 1 * ms).has_value()); // 12 bits kept
    expect(mock::regs[addr<"dhr12r2", G>] == 0xFFFU);
  } else {
    expect(d.write(1, 0xFFFF, 1 * ms).error() == hal::Error::absent);
  }
}
} // namespace

auto main() -> int {
  "init enables both channels, buffered, untriggered"_test = [] {
    mock::reset();
    dac_t::init();
    expect(mock::regs[addr<"cr">] == ((dac_t::two_channels ? 1U << 16U : 0U) | 1U)); // EN2, EN1
  };

  "one channel only"_test = [] {
    mock::reset();
    hal::dac<mcu::dac, {.channel2 = false}>::init();
    expect(mock::regs[addr<"cr">] == 1U);
  };

  "write goes to the channel's register"_test = [] {
    mock::reset();
    expect(dac.write(0, 0x123, 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 0x123U);
    check_channel2(dac);
  };

  "write_millivolts at 3300 mV full scale"_test = [] {
    mock::reset();
    expect(dac.write_millivolts(0, 1650 * mV, 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 2048U);
  };
}
