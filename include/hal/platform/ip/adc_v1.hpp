#pragma once

// ADC with SR/CR1/CR2/SQR (F1, F2, F4), 12 bits, one software-started
// conversion at a time, timeouts on hal::clock. F1 calibrates at init and
// has its prescaler in RCC CFGR; F2/F4 have it in the ADC common block.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {

struct adc_config {
  millivolts vref = 3300 * mp_units::si::milli<mp_units::si::volt>; // VREF+
};

namespace ip {

template <auto G, adc_config C>
struct adc_v1 : adc_base {
  static constexpr unsigned   bits       = 12;
  static constexpr millivolts full_scale = C.vref;

  static constexpr bool f1 = detail::has_field<"adc", "cr2", "cal", G>;

  // ADCCLK limit: 14 MHz on F1, 36 MHz on F2/F4 (VDDA 2.4 V and up).
  static constexpr std::uint32_t pclk  = bus_hz<G>;
  static constexpr std::uint32_t limit = f1 ? 14'000'000 : 36'000'000;
  // Prescaler code 0 to 3: PCLK2 / 2, 4, 6, 8.
  static constexpr std::uint32_t adcpre = [] {
    std::uint32_t code = 0;
    while (code < 3 and pclk / (2 * (code + 1)) > limit) {
      ++code;
    }
    return code;
  }();
  static_assert(pclk / (2 * (adcpre + 1)) <= limit,
                "hal: APB2 too fast for the ADC prescaler");
  static constexpr std::uint32_t adcclk = pclk / (2 * (adcpre + 1));

  // shortcut: the longest sample time on every channel (F1 239.5 cycles, F4
  // 480: about 20 us a conversion), fine for any source impedance; add a
  // sample time to adc_config when a fast scan needs it.
  static constexpr std::uint32_t smpr2 = 0x3FFF'FFFF; // channels 0 to 9
  static constexpr std::uint32_t smpr1 = f1 ? 0x00FF'FFFF : 0x07FF'FFFF;

  static constexpr std::uint32_t stab_polls =
    3 * (mcu::config::clocks::hclk_hz / 1'000'000);

  // Calibration (F1) can time out.
  static auto init() -> result<> {
    enable_clock<G>();
    if constexpr (f1) {
      detail::set<"rcc", "cfgr">(mcu::rcc, detail::value<"adcpre">{adcpre});
    } else {
      static_assert(detail::group<mcu::adc_common>,
                    "hal: no ADC common block (prescaler) on this part");
      detail::set<"adc", "ccr">(mcu::adc_common,
                                detail::value<"adcpre">{adcpre});
    }
    detail::set_reg<"adc", "smpr2">(G, smpr2);
    detail::set_reg<"adc", "smpr1">(G, smpr1);
    detail::set<"adc", "cr2">(G, detail::value<"adon">{1});
    // tSTAB (1 us F1, 3 us F4): an SR read takes a cycle or more.
    for (std::uint32_t i = 0; i < stab_polls; ++i) {
      static_cast<void>(detail::get_reg<"adc", "sr">(G));
    }
    if constexpr (f1) {
      // Writing CR2 with ADON set starts a conversion only when no other bit
      // changes, so these writes do not.
      auto const expired =
        clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>);
      detail::set<"adc", "cr2">(G, detail::value<"rstcal">{1});
      while (detail::get<"adc", "cr2", "rstcal">(G) != 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      detail::set<"adc", "cr2">(G, detail::value<"cal">{1});
      while (detail::get<"adc", "cr2", "cal">(G) != 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      // Regular group started by SWSTART (EXTSEL 7).
      detail::set<"adc", "cr2">(G, detail::value<"extsel">{7},
                                detail::value<"exttrig">{1});
    }
    return {};
  }

  // Channel 0 to 17 (F1) or 18 (F4); 16 and up are internal (temperature,
  // VREFINT, VBAT) and need their enable bit.
  static auto convert(unsigned channel, milliseconds timeout)
    -> result<std::uint16_t> {
    auto const expired = clock{}.deadline(timeout);
    detail::set_reg<"adc", "sqr3">(G, channel & 0x1FU); // one conversion: SQ1
    detail::set<"adc", "cr2">(G, detail::value<"swstart">{1});
    while (detail::get<"adc", "sr", "eoc">(G) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    // Reading DR clears EOC.
    return static_cast<std::uint16_t>(detail::get_reg<"adc", "dr">(G) &
                                      0xFFFFU);
  }
};

} // namespace ip
} // namespace erworks::hal
