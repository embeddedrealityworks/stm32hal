#pragma once

/// @defgroup internal_sensors Internal sensors
/// The chip's own temperature and its supply (VDDA), through an ADC's
/// internal channels: a hal::adc_internal.
///
/// @code
/// // init() turns the sensors on
/// using adc  = hal::adc<mcu::adc1>;
/// using chip = hal::internal_sensors<adc>;
/// auto t     = chip::temperature(); // a sender of millicelsius
/// auto v     = chip::supply();      // a sender of millivolts
/// @endcode
///
/// F3 and F4 use ST's factory calibration in system memory (TS_CAL1 at
/// 30 °C, TS_CAL2 at 110 °C, VREFINT_CAL, all at VDDA 3.3 V): about ±1 °C.
/// F1 has none: the datasheet's typical V25 1.43 V, slope 4.3 mV/°C and
/// VREFINT 1.20 V, so its temperature is good for trends, off by up to
/// ±10 °C. On F3 the sensor is on ADC1 only. Each call converts VREFINT, and
/// temperature() the sensor too: two long-sampled conversions, ~40 us.
#include <hal/adc.hpp>
#include <hal/platform/chip.hpp> // mapped_rom
#include <hal/sender.hpp>
#include <hal/sensor.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <cstring>
#include <string_view>

namespace erworks::hal {
/// @addtogroup internal_sensors
/// @{

namespace detail {
  /// A family's internal channels and calibration (RM, datasheet).
  struct internal_channels {
    unsigned       temperature = 0, vrefint = 0;
    std::uintptr_t vrefint_cal = 0, ts_cal1 = 0,
                   ts_cal2 = 0; ///< 0: no calibration.
  };

  inline constexpr internal_channels internal_at = [] {
    constexpr std::string_view f   = mcu::config::mcu_family;
    constexpr std::string_view mcu = mcu::config::stm32_mcu;
    if (f == "f1") {
      return internal_channels{16, 17};
    }
    if (f == "f3") {
      return internal_channels{16, 18, 0x1FFF'F7BAU, 0x1FFF'F7B8U,
                               0x1FFF'F7C2U};
    }
    if (f == "f4") { // the first F4s have the sensor on 16, later ones on 18
                     // (shared with VBAT)
      bool const early = mcu == "stm32f405" or mcu == "stm32f407" or
                         mcu == "stm32f415" or mcu == "stm32f417";
      return internal_channels{early ? 16U : 18U, 17, 0x1FFF'7A2AU,
                               0x1FFF'7A2CU, 0x1FFF'7A2EU};
    }
    return internal_channels{}; // not known yet: internal_sensors refuses
  }();
} // namespace detail

/// Temperature and supply from Adc's internal channels: a hal::adc_internal.
/// @tparam Adc an initialised hal::adc of the instance with the sensors.
/// @tparam Rom where system memory (the calibration) is read.
template <typename Adc, typename Rom = mapped_rom>
struct internal_sensors {
  static constexpr auto at = detail::internal_at;
  static_assert(
    sizeof(Rom) > 0 and at.vrefint != 0,
    "hal: internal channels not known for this family yet (F1, F3, F4)");
  static constexpr bool calibrated = at.vrefint_cal != 0;

  /// VDDA from VREFINT.
  /// @return a sender of millivolts; fails with Error::bus for a VREFINT
  /// reading of 0; the ADC's error.
  static auto supply() -> async::sender auto {
    return result_of([] -> result<millivolts> {
      auto const v = vdda();
      if (not v) {
        return std::unexpected(v.error());
      }
      return *v * mp_units::si::milli<mp_units::si::volt>;
    });
  }

  /// The die temperature.
  /// @return a sender of millicelsius; fails with Error::bus for a bad reading
  /// or calibration; the ADC's error.
  static auto temperature() -> async::sender auto {
    return result_of([] -> result<millicelsius> {
      auto const v = vdda();
      if (not v) {
        return std::unexpected(v.error());
      }
      auto const raw = Adc::convert(at.temperature, conversion_limit);
      if (not raw) {
        return std::unexpected(raw.error());
      }
      auto const mc = millicelsius_from(*raw, *v);
      if (not mc) {
        return std::unexpected(mc.error());
      }
      return mp_units::delta<mp_units::si::milli<mp_units::si::degree_Celsius>>(
        *mc);
    });
  }

  /// VDDA in mV from a VREFINT code.
  static auto vdda_from(std::uint32_t raw_vrefint) -> result<std::uint32_t> {
    if (raw_vrefint == 0) {
      return std::unexpected(Error::bus);
    }
    if constexpr (calibrated) {
      return 3300U * rom16(at.vrefint_cal) / raw_vrefint;
    } else {
      return 1200U * 4096U / raw_vrefint;
    }
  }

  /// Millidegrees from a sensor code at VDDA vdda_mv.
  static auto millicelsius_from(std::uint32_t raw, std::uint32_t vdda_mv)
    -> result<std::int32_t> {
    if constexpr (calibrated) {
      auto const c1 = static_cast<std::int32_t>(rom16(at.ts_cal1));
      auto const c2 = static_cast<std::int32_t>(rom16(at.ts_cal2));
      if (c2 <= c1) {
        return std::unexpected(Error::bus);
      }
      auto const at_3v3 = static_cast<std::int32_t>(
        raw * vdda_mv / 3300U); // the code at the calibration's VDDA
      return 30000 + (at_3v3 - c1) * 80000 / (c2 - c1);
    } else {
      auto const sense_uv =
        static_cast<std::int32_t>(std::uint64_t{raw} * vdda_mv * 1000U / 4096U);
      return 25000 +
             (1'430'000 - sense_uv) * 10 / 43; // 4.3 mV/°C: uV x 1000 / 4300
    }
  }

private:
  static auto rom16(std::uintptr_t a) -> std::uint32_t {
    std::uint16_t v = 0;
    std::memcpy(&v, Rom::at(a), sizeof(v));
    return v;
  }

  /// Far more than a long-sampled conversion takes.
  static constexpr milliseconds conversion_limit =
    2 * mp_units::si::milli<mp_units::si::second>;

  static auto vdda() -> result<std::uint32_t> {
    auto const raw = Adc::convert(at.vrefint, conversion_limit);
    if (not raw) {
      return std::unexpected(raw.error());
    }
    return vdda_from(*raw);
  }
};

/// @}
} // namespace erworks::hal
