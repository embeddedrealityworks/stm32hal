#pragma once

/// @defgroup gpio_v2 gpio_v2
/// @ingroup ip
/// MODER/OTYPER/OSPEEDR/PUPDR/AFR ports (F2, F4 and later families).
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/gpio_speed.hpp>

#include <stm32/common/fieldtypes.hpp>

namespace erworks::hal::ip {
/// @addtogroup gpio_v2
/// @{

/// GPIO v2 pin setup (MODER/OTYPER/OSPEEDR/PUPDR/AFR), behind hal::pin.
/// Whole-register read-modify-writes: the layout (2 bits a pin, 1 for
/// OTYPER, 4 for AFR) is the same on every family, the field names are not
/// (`moder5`, `mode5`; `afrl5`, `afsel5`).
/// @tparam Port the port instance.
/// @tparam N the pin, 0 to 15.
template <auto Port, unsigned N>
struct gpio_v2 {

  /// Writes pin N's Width-bit field in R, at bit Shift.
  template <stdx::ct_string R, unsigned Width, unsigned Shift = N * Width>
  static void put(std::uint32_t v) {
    constexpr std::uint32_t mask = ((1U << Width) - 1U) << Shift;
    detail::set_reg<"gpio", R>(Port, (detail::get_reg<"gpio", R>(Port) & ~mask) |
                                       ((v << Shift) & mask));
  }

  /// Writes MODER.
  static void mode(stm32::common::gpio_mode m) {
    put<"moder", 2>(static_cast<std::uint32_t>(m));
  }

  /// Writes PUPDR.
  static void pull(Pull p) { put<"pupdr", 2>(static_cast<std::uint32_t>(p)); }

  /// Writes OTYPER and OSPEEDR.
  static void drive(Drive d, Speed s) {
    put<"otyper", 1>(static_cast<std::uint32_t>(d));
    if constexpr (detail::has_reg<"gpio", "ospeedr", Port>) {
      put<"ospeedr", 2>(static_cast<std::uint32_t>(s));
    } else {
      put<"ospeeder", 2>(static_cast<std::uint32_t>(s)); // L1's SVD spelling
    }
  }

  /// General-purpose output.
  static void output(Drive d, Speed s) {
    drive(d, s);
    pull(Pull::none);
    mode(stm32::common::gpio_mode::OUTPUT);
  }

  /// Input with bias.
  static void input(Pull p) {
    pull(p);
    mode(stm32::common::gpio_mode::INPUT);
  }

  /// Alternate function af (AFRL/AFRH).
  static void alternate(unsigned af, Drive d, Speed s, Pull p) {
    if constexpr (N < 8) {
      put<"afrl", 4>(af);
    } else {
      put<"afrh", 4, (N - 8) * 4>(af);
    }
    drive(d, s);
    pull(p);
    mode(stm32::common::gpio_mode::ALTERNATE);
  }

  /// Analog mode.
  static void analog() {
    pull(Pull::none);
    mode(stm32::common::gpio_mode::ANALOG);
  }
};

/// @}
} // namespace erworks::hal::ip
