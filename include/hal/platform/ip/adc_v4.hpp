#pragma once

/// @defgroup adc_v4 adc_v4
/// @ingroup ip
/// ADC with CONF/CTRL/SEQ_1/DS_DATAOUT (WB05, WB06, WB07, WB09, WL3x): one
/// software-started conversion at a time through the down-sampler at ratio
/// 1 and 12 bits (DS_CONF at reset). The channel is the input code SEQ0
/// takes (the reference manual's ADC input table: VINP0-3, VINM0-3, the
/// battery, the temperature sensor); every single-ended input on the 3.6 V
/// range (SWITCH SE_VIN_x = 3).
///
/// shortcut: raw codes; ST's factory gain and offset (in the engineering
/// flash, applied through COMP_x) are not loaded. Load them when a reading
/// must be accurate. The 3.6 V range code is from ST's LL drivers, not yet
/// checked on a part.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/adc_v1.hpp> // adc_config
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup adc_v4
/// @{

/// ADC v4: hal::adc_device.
/// @tparam G the instance (`mcu::adc`).
/// @tparam C its configuration.
template <auto G, adc_config C>
struct adc_v4 : adc_base {
  static constexpr unsigned   bits       = 12;
  static constexpr millivolts full_scale = C.vref;
  /// CTRL: ADC_ON_OFF 0, START_CONV 1, ADC_LDO_ENA 5 (WB06/07, WL3x).
  static constexpr std::uint32_t
                                 on         = 1U << 0,
                                 start_conv = 1U << 1,
                                 ldo = detail::has_field<"adc", "ctrl", "adc_ldo_ena", G> ? 1U << 5 : 0U;
  static constexpr std::uint32_t eoc = 1U
                                       << 0; ///< IRQ_STATUS, write 1 to clear.

  /// Clock on, inputs on the 3.6 V range, single conversions, the ADC on.
  /// @return always success.
  static auto init() -> result<> {
    enable_clock<G>(); // ADCDIGEN
    if constexpr (detail::has_field<"rcc", "apb1enr", "adcanaen", mcu::rcc>) {
      detail::set<"rcc", "apb1enr">(mcu::rcc, detail::value<"adcanaen">{1});
    }
    detail::set_reg<"adc", "switch">(G, 0xFFFFU);
    detail::set_reg<"adc", "conf">(
      G, 0); // one conversion: SEQ_LEN 0, not continuous
    detail::set_reg<"adc", "ctrl">(G, on | ldo);
    return {};
  }

  /// One software-started conversion.
  /// @param channel the SEQ input code, 0 to 15.
  /// @param timeout for the conversion.
  /// @return the code, or Error::timeout.
  static auto convert(unsigned channel, milliseconds timeout)
    -> result<std::uint16_t> {
    auto const expired = clock{}.deadline(timeout);
    detail::set_reg<"adc", "seq_1">(G, channel & 0xFU);
    detail::set_reg<"adc", "irq_status">(G, eoc);
    detail::set_reg<"adc", "ctrl">(G, on | ldo | start_conv);
    while ((detail::get_reg<"adc", "irq_status">(G) & eoc) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"adc", "irq_status">(G, eoc);
    return static_cast<std::uint16_t>(detail::get_reg<"adc", "ds_dataout">(G) &
                                      0xFFFFU);
  }
};

/// @}
} // namespace erworks::hal::ip
