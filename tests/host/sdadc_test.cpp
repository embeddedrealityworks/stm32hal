// SDADC on mock registers: init powers the analog part (PWR ENSDx), sets
// SDPRE for at most 6 MHz, REFV, ADON, and single-ended offset mode in INIT
// mode; a conversion starts the injected group on one channel and turns
// the signed result into 0 to 65535.
#include <hal/platform/sdadc.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using sd = hal::sdadc<G, {.ref = hal::SdadcRef::vddsd, .vref = 3300 * mV}>;
static_assert(hal::adc_device<sd>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "sdadc", R>;
}

template <stdx::ct_string R>
auto pwr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(mcu::pwr), "pwr", R>;
}

// The converter: INITRDY follows INIT, JSWSTART ends a conversion of value at
// once.
std::int16_t value = 0;

void attach() {
  mock::reset();
  mock::on_store[addr<"cr1">()] = [](std::uint32_t &v) {
    mock::regs[addr<"isr">()] =
      (mock::regs[addr<"isr">()] & ~(1U << 31)) | (v & 1U << 31);
  };
  mock::on_store[addr<"cr2">()] = [](std::uint32_t &v) {
    if ((v & 1U << 15) != 0) {
      v                            &= ~(1U << 15);
      mock::regs[addr<"isr">()]    |= 1U << 1; // JEOCF
      mock::regs[addr<"jdatar">()]  = static_cast<std::uint16_t>(value);
    }
  };
}
} // namespace

auto main() -> int {
  "init: power, clock, reference, single-ended offset"_test = [] {
    attach();
    expect(sd::init().has_value());
    expect((mock::regs[pwr<"cr">()] & 1U << 9) != 0) << "ENSD1";
    expect(mock::regs[addr<"cr1">()] == 3U << 8) << "REFV VDDSD, out of INIT";
    expect(mock::regs[addr<"cr2">()] == 1U) << "ADON";
    expect(mock::regs[addr<"conf0r">()] == 1U << 26) << "SE0 offset, gain 1";
    expect(sd::sdpre.hz <= 6'000'000U and sd::sdpre.hz >= 500'000U);
  };

  "init: never stable, timeout"_test = [] {
    attach();
    mock::regs[addr<"isr">()] = 1U << 15; // STABIP stays
    expect(sd::init().error() == hal::Error::timeout);
  };

  "convert: channel 4, signed to unsigned"_test = [] {
    attach();
    value  = 0;
    auto r = sd{}.convert(4, 1 * ms);
    expect(r.has_value() and *r == 0x8000U) << "mid scale";
    expect(mock::regs[addr<"jchgr">()] == 1U << 4);
    value = -32768;
    expect(*sd{}.convert(0, 1 * ms) == 0U);
    value = 32767;
    expect(*sd{}.convert(8, 1 * ms) == 0xFFFFU);
    expect(sd{}.convert(9, 1 * ms).error() == hal::Error::denied);
  };

  "read_millivolts: mid scale is half the reference"_test = [] {
    attach();
    value  = 0;
    auto r = sd{}.read_millivolts(1, 1 * ms);
    expect(r.has_value() and *r == 1650 * mV);
  };
}
