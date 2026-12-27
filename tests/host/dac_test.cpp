// DAC on mock registers: init enables the channels without a trigger (and
// on G4, H5, U3, U5 sets HFSEL for the AHB clock and waits for DACxRDY), a
// write lands in the 12-bit right-aligned holding register.
#include <hal/platform/dac.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

struct dac_t : hal::dac<G> {
  using group = decltype(G);
};

constexpr dac_t dac{};

// ST's headers have no EN2 for these lines, their SVDs do.
constexpr std::string_view line = mcu::config::mcu_line;
static_assert(dac_t::channels == 1 or
              not(line == "l053" or line == "l451" or line == "l452"));

// A register's address: names are "cr" or "dac_cr" depending on the part.
template <stdx::ct_string R, typename GT = decltype(G)>
constexpr auto addr = hal::detail::clk::reg_address<GT, "dac", R>;

// SR's DACxRDY set at once where the part has them.
template <typename D = dac_t>
void ready() {
  if constexpr (D::ready_flags) {
    mock::on_load[addr<"sr", typename D::group>] = [](std::uint32_t &v) {
      v |= 1U << 11 | 1U << 27;
    };
  }
}

// Channel 2, in a template so a one-channel part never names DHR12R2.
template <typename D, typename GT = decltype(G)>
void check_channel2(D d) {
  if constexpr (D::two_channels) {
    expect(wait_for(d.write(1, 0xFFFF), 1 * ms).has_value()); // 12 bits kept
    expect(mock::regs[addr<"dhr12r2", GT>] == 0xFFFU);
  } else {
    expect(wait_for(d.write(1, 0xFFFF), 1 * ms).error() == hal::Error::absent);
  }
}

// MCR, in a template so a part without one never names it.
template <typename D = dac_t>
void check_hfsel() {
  if constexpr (D::hfsel) {
    constexpr auto hz = mcu::config::clocks::hclk_hz;
    mock::reset();
    ready();
    D::init();
    constexpr auto mode =
      D::internal ? 3U | 3U << 16 : 0U; // G4 DAC3/DAC4: on-chip only
    expect(mock::regs[addr<"mcr", typename D::group>] ==
           ((hz > 160'000'000  ? 2U << 14
             : hz > 80'000'000 ? 1U << 14
                               : 0U) |
            mode));
  }
}
} // namespace

auto main() -> int {
  "init enables both channels, buffered, untriggered"_test = [] {
    mock::reset();
    ready();
    dac_t::init();
    expect(mock::regs[addr<"cr">] ==
           ((dac_t::two_channels ? 1U << 16U : 0U) | 1U)); // EN2, EN1
  };

  "HFSEL from the AHB clock, MODEx"_test = [] {
    check_hfsel();
  };

  "one channel only"_test = [] {
    mock::reset();
    ready();
    hal::dac<G, {.channel2 = false}>::init();
    expect(mock::regs[addr<"cr">] == 1U);
  };

  "write goes to the channel's register"_test = [] {
    mock::reset();
    expect(wait_for(dac.write(0, 0x123), 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 0x123U);
    check_channel2(dac);
  };

  "write_millivolts at 3300 mV full scale"_test = [] {
    mock::reset();
    expect(wait_for(dac.write_millivolts(0, 1650 * mV), 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 2048U);
  };
}
