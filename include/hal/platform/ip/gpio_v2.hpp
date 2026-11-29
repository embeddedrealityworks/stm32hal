#pragma once

/// @file
/// MODER/OTYPER/OSPEEDR/PUPDR/AFR ports (F2, F4 and later families).
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>

#include <stm32/common/fieldtypes.hpp>

namespace erworks::hal::ip {

/// GPIO v2 pin setup (MODER/OTYPER/OSPEEDR/PUPDR/AFR), behind hal::pin.
/// @tparam Port the port instance.
/// @tparam N the pin, 0 to 15.
template <auto Port, unsigned N>
struct gpio_v2 {

  /// Writes MODER.
  static void mode(stm32::common::gpio_mode m) {
    detail::set<"gpio", "moder">(Port,
                                 detail::value<detail::indexed<"moder", N>>{
                                   static_cast<std::uint32_t>(m)});
  }

  /// Writes PUPDR.
  static void pull(Pull p) {
    detail::set<"gpio", "pupdr">(Port,
                                 detail::value<detail::indexed<"pupdr", N>>{
                                   static_cast<std::uint32_t>(p)});
  }

  /// Writes OTYPER and OSPEEDR.
  static void drive(Drive d, Speed s) {
    detail::set<"gpio", "otyper">(Port, detail::value<detail::indexed<"ot", N>>{
                                          static_cast<std::uint32_t>(d)});
    detail::set<"gpio", "ospeedr">(Port,
                                   detail::value<detail::indexed<"ospeedr", N>>{
                                     static_cast<std::uint32_t>(s)});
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
      detail::set<"gpio", "afrl">(
        Port, detail::value<detail::indexed<"afrl", N>>{af});
    } else {
      detail::set<"gpio", "afrh">(
        Port, detail::value<detail::indexed<"afrh", N>>{af});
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

} // namespace erworks::hal::ip
