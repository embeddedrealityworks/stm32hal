#pragma once

/// @file
/// ADC with SR/CR1/CR2/SQR (F1, F2, F4), 12 bits, one software-started
/// conversion at a time, timeouts on hal::clock. F1 calibrates at init and
/// has its prescaler in RCC CFGR; F2/F4 have it in the ADC common block.
/// With a DMA channel, scan() converts up to 16 channels in one sequence.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal {

/// ADC settings.
struct adc_config {
  millivolts vref = 3300 * mp_units::si::milli<mp_units::si::volt>; ///< VREF+, the full-scale voltage.
};

namespace ip {

/// ADC v1 (F1, F2, F4): hal::adc_device with an optional DMA scan.
/// @tparam G the instance.
/// @tparam C its configuration.
/// @tparam Dma a DMA channel for scan(), or no_dma.
template <auto G, adc_config C, typename Dma = no_dma>
struct adc_v1 : adc_base {
  static constexpr unsigned   bits       = 12;     ///< Resolution.
  static constexpr millivolts full_scale = C.vref; ///< The voltage of code 2^bits: VREF+.

  /// The F1 variant: calibration bits, prescaler in RCC.
  static constexpr bool f1 = detail::has_field<"adc", "cr2", "cal", G>;

  /// ADCCLK limit: 14 MHz on F1, 36 MHz on F2/F4 (VDDA 2.4 V and up).
  /// The APB2 clock feeding the prescaler.
  static constexpr std::uint32_t pclk  = bus_hz<G>;
  static constexpr std::uint32_t limit = f1 ? 14'000'000 : 36'000'000; ///< ADCCLK maximum.
  /// Prescaler code 0 to 3: PCLK2 / 2, 4, 6, 8.
  static constexpr std::uint32_t adcpre = [] {
    std::uint32_t code = 0;
    while (code < 3 and pclk / (2 * (code + 1)) > limit) {
      ++code;
    }
    return code;
  }();
  static_assert(pclk / (2 * (adcpre + 1)) <= limit,
                "hal: APB2 too fast for the ADC prescaler");
  /// The ADC clock.
  static constexpr std::uint32_t adcclk = pclk / (2 * (adcpre + 1));

  // shortcut: the longest sample time on every channel (F1 239.5 cycles, F4
  // 480: about 20 us a conversion), fine for any source impedance; add a
  // sample time to adc_config when a fast scan needs it.
  static constexpr std::uint32_t smpr2 = 0x3FFF'FFFF;                    ///< Channels 0 to 9: longest.
  static constexpr std::uint32_t smpr1 = f1 ? 0x00FF'FFFF : 0x07FF'FFFF; ///< Channels 10 and up: longest.

  /// SR reads that outlast tSTAB (3 us at most).
  static constexpr std::uint32_t stab_polls =
    3 * (mcu::config::clocks::hclk_hz / 1'000'000);

  /// Clock, prescaler, sample times, power on, internal channels on; F1 also
  /// calibrates and selects SWSTART.
  /// @return nothing, or Error::timeout when the calibration never ends (F1).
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
    if constexpr (not std::is_same_v<Dma, no_dma>) {
      Dma::init();
    }
    detail::set_reg<"adc", "smpr2">(G, smpr2);
    detail::set_reg<"adc", "smpr1">(G, smpr1);
    detail::set<"adc", "cr2">(G, detail::value<"adon">{1});
    // shortcut: the temperature sensor and VREFINT (channels 16, 17) always
    // on, a few uA; enable them on demand if that matters.
    if constexpr (f1) {
      detail::set<"adc", "cr2">(G, detail::value<"tsvrefe">{1});
    } else {
      detail::set<"adc", "ccr">(mcu::adc_common, detail::value<"tsvrefe">{1});
    }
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

  /// One software-started conversion.
  /// @param channel 0 to 17 (F1) or 18 (F4); 16 and up are internal
  /// (temperature, VREFINT, VBAT).
  /// @param timeout for the conversion.
  /// @return the 12-bit code, or Error::timeout.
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

  /// One conversion of each channel in order, moved by the DMA channel.
  /// F1: ADC1 only (ADC2 has no DMA request).
  /// @param channels 1 to 16 channel numbers.
  /// @param out the codes, the same size as channels.
  /// @param timeout for the whole sequence.
  /// @return nothing, Error::bus for bad sizes or a DMA transfer error,
  /// Error::timeout.
  static auto scan(std::span<std::uint8_t const> channels,
                   std::span<std::uint16_t> out, milliseconds timeout)
    -> result<>
    requires(not std::is_same_v<Dma, no_dma>)
  {
    auto const n = static_cast<std::uint32_t>(channels.size());
    if (n == 0 or n > 16 or out.size() != channels.size()) {
      return std::unexpected(Error::bus);
    }
    // SQ1-6 in SQR3, SQ7-12 in SQR2, SQ13-16 and the length L in SQR1.
    std::uint32_t sqr[3] = {(n - 1U) << 20U, 0, 0};
    for (std::uint32_t i = 0; i < n; ++i) {
      sqr[2 - i / 6] |= (channels[i] & 0x1FU) << (5U * (i % 6));
    }
    detail::set_reg<"adc", "sqr1">(G, sqr[0]);
    detail::set_reg<"adc", "sqr2">(G, sqr[1]);
    detail::set_reg<"adc", "sqr3">(G, sqr[2]);
    Dma::template start<2>(DmaDir::to_memory, detail::reg_address<"adc", "dr">(G),
                           out.data(), static_cast<std::uint16_t>(n));
    detail::set<"adc", "cr1">(G, detail::value<"scan">{1});
    detail::set<"adc", "cr2">(G, detail::value<"dma">{1});
    detail::set<"adc", "cr2">(G, detail::value<"swstart">{1});
    auto const r = Dma::wait(timeout);
    // Back to single conversions (convert() sets SQ1 only); F4 needs DMA
    // cleared before the next scan anyway.
    detail::set<"adc", "cr2">(G, detail::value<"dma">{0});
    detail::set<"adc", "cr1">(G, detail::value<"scan">{0});
    detail::set_reg<"adc", "sqr1">(G, 0);
    return r;
  }
};

} // namespace ip
} // namespace erworks::hal
