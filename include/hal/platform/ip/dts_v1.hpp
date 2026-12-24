#pragma once

/// @defgroup dts_v1 dts_v1
/// @ingroup ip
/// The digital temperature sensor (H5, H7R/S) as a hal::temperature_sensor:
/// the sensor's frequency counted against the APB clock (REFCLK_SEL 0) over
/// 15 sensor cycles, started by software (TS1_START), and turned into
/// T = T0 + (Fmeas - Fmt0) / RAMP_COEFF from the factory values in T0VALR1
/// (Fmt0 in 100 Hz, T0 30 or 130 °C) and RAMPVALR (Hz per °C).
///
/// shortcut: no LSE reference, thresholds, interrupts or hardware
/// triggers. N6's DTS is another IP (PVT). Add them with the first app.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/sensor.hpp>

#include <stm32/mcu.hpp>

#include <async/concepts.hpp>
#include <async/just_result_of.hpp>
#include <async/sequence.hpp>

#include <cstdint>
#include <functional>

namespace erworks::hal::ip {
/// @addtogroup dts_v1
/// @{

/// T in millidegrees from the count and the factory values.
/// @param pclk_hz the reference (APB) clock
/// @param mfreq DR.TS1_MFREQ, PCLK cycles over smp sensor cycles
/// @param t0valr T0VALR1: FMT0 [15:0] in 100 Hz, T0 [17:16] (0: 30 °C, 1: 130
/// °C)
/// @param ramp RAMPVALR: Hz per °C
/// @return millidegrees, Error::bus for a zero count or ramp
constexpr auto dts_millicelsius(std::uint32_t pclk_hz,
                                std::uint32_t smp,
                                std::uint32_t mfreq,
                                std::uint32_t t0valr,
                                std::uint32_t ramp) -> result<std::int32_t> {
  if (mfreq == 0 or ramp == 0) {
    return std::unexpected(Error::bus);
  }
  auto const fmeas =
    static_cast<std::int64_t>(std::uint64_t{pclk_hz} * smp / mfreq);
  auto const fmt0 = static_cast<std::int64_t>(t0valr & 0xFFFFU) * 100;
  auto const t0   = ((t0valr >> 16) & 3U) == 1 ? 130 : 30;
  return static_cast<std::int32_t>(
    t0 * 1000 + (fmeas - fmt0) * 1000 / static_cast<std::int64_t>(ramp));
}

/// DTS.
/// @tparam G the instance (`mcu::dts`).
template <auto G>
struct dts_v1 {
  static_assert(detail::has_reg<"dts", "cfgr1", G>,
                "hal: not a DTS with CFGR1 (N6's is another IP)");

  static constexpr std::uint32_t smp = 15;
  static constexpr std::uint32_t en = 1U, start = 1U << 4, itef = 1U,
                                 rdy = 1U << 15;

  /// Clock, sampling time, sensor on and ready.
  /// @return Error::timeout when TS1_RDY doesn't come.
  static auto init() -> result<> {
    enable_clock<G>();
    set<"cfgr1">(smp << 16);
    set<"cfgr1">(smp << 16 | en);
    return detail::poll([] -> result<bool> {
      return (get<"sr">() & rdy) != 0;
    });
  }

  /// One measurement.
  /// @return a sender that completes with the temperature, or fails with
  /// Error::bus for a bad count.
  static auto temperature() -> async::sender auto {
    return async::just_result_of([] {
             set<"icifr">(itef);
             set<"cfgr1">(smp << 16 | en);
             set<"cfgr1">(smp << 16 | en | start);
           }) |
           async::seq(poll_until(async::just_result_of([] {
                                   return (get<"sr">() & itef) != 0;
                                 }),
                                 std::identity{})) |
           async::seq(result_of([] {
             return dts_millicelsius(bus_hz<G>, smp, get<"dr">() & 0xFFFFU,
                                     get<"t0valr1">(),
                                     get<"rampvalr">() & 0xFFFFU)
               .transform([](std::int32_t mc) -> millicelsius {
                 return mp_units::delta<
                   mp_units::si::milli<mp_units::si::degree_Celsius>>(mc);
               });
           }));
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"dts", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"dts", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
