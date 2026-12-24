// hal::internal_sensors' arithmetic on a fake ADC and a fake system memory.
#include <hal/platform/internal_sensors.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <cstring>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace mp_units::si::unit_symbols;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto                 at = hal::detail::internal_at;
std::array<std::uint8_t, 0x20> rom{};

struct fake_rom {
  static auto at(std::uintptr_t a) -> void const * {
    return rom.data() + (a - ::at.ts_cal1 + 4);
  }
};

void cal(std::uintptr_t a, std::uint16_t v) {
  std::memcpy(&rom[a - at.ts_cal1 + 4], &v, 2);
}

std::uint16_t vref_code = 0, ts_code = 0;

struct fake_adc {
  static auto convert(unsigned ch, hal::milliseconds)
    -> hal::result<std::uint16_t> {
    if (ch == at.vrefint) {
      return vref_code;
    }
    if (ch == at.temperature) {
      return ts_code;
    }
    return std::unexpected(hal::Error::bus);
  }
};

using chip = hal::internal_sensors<fake_adc, fake_rom>;

auto mc(hal::result<hal::millicelsius> r) -> std::int32_t {
  return r ? r->numerical_value_in(r->unit) : -999'999;
}

auto mv(hal::result<hal::millivolts> r) -> std::uint32_t {
  return r ? r->numerical_value_in(mV) : 0;
}

template <typename C>
void readings() {
  if constexpr (C::calibrated) {
    cal(at.vrefint_cal, 1500);
    cal(at.ts_cal1, 940);
    cal(at.ts_cal2, 1200);
    vref_code = 1500; // as at calibration: VDDA 3.3 V
    ts_code   = 1005;
    expect(mv(wait_for(C::supply(), 1 * ms)) == 3300U);
    expect(mc(wait_for(C::temperature(), 1 * ms)) ==
           50000);    // 30 + 65 x 80 / 260
    vref_code = 1650; // VDDA 3.0 V: the code scaled back to 3.3 V
    ts_code   = 1100;
    expect(mv(wait_for(C::supply(), 1 * ms)) == 3000U);
    expect(mc(wait_for(C::temperature(), 1 * ms)) ==
           48461);        // 30 + 60 x 80 / 260
    cal(at.ts_cal2, 900); // erased or bad calibration
    expect(not wait_for(C::temperature(), 1 * ms));
  } else {
    vref_code = 1365; // 1.2 V x 4096 / 1365: VDDA 3.6 V
    ts_code   = 1500; // 1.318 V
    expect(mv(wait_for(C::supply(), 1 * ms)) == 3600U);
    expect(mc(wait_for(C::temperature(), 1 * ms)) ==
           50963); // 25 + (1430 - 1318.36) / 4.3
    vref_code = 1489;
    ts_code   = 1820; // VDDA 3.301 V: 1.4667 V, below 25 °C
    expect(mc(wait_for(C::temperature(), 1 * ms)) == 16454);
  }
  vref_code = 0;
  expect(not wait_for(C::supply(), 1 * ms) and
         not wait_for(C::temperature(), 1 * ms));
}
} // namespace

static_assert(hal::adc_internal<chip>);
// The channels, per RM: F1 TS 16 / VREFINT 17, F303 16 / 18, F411 18 / 17.
static_assert(mcu::config::stm32_mcu != "stm32f103" or
              (at.temperature == 16 and at.vrefint == 17));
static_assert(mcu::config::stm32_mcu != "stm32f303" or
              (at.temperature == 16 and at.vrefint == 18));
static_assert(mcu::config::stm32_mcu != "stm32f411" or
              (at.temperature == 18 and at.vrefint == 17));

auto main() -> int {
  "temperature and supply from their codes"_test = [] {
    readings<chip>();
  };
}
