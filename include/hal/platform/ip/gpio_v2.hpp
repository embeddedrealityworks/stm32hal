#pragma once

// MODER/OTYPER/OSPEEDR/PUPDR/AFR ports (F2, F4 and later families).
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>

#include <stm32/common/fieldtypes.hpp>

namespace erworks::hal::ip {

template <auto Port, unsigned N>
struct gpio_v2 {

  static void mode(stm32::common::gpio_mode m) {
    detail::set<"gpio", "moder">(Port,
                                 detail::value<detail::indexed<"moder", N>>{
                                   static_cast<std::uint32_t>(m)});
  }

  static void pull(Pull p) {
    detail::set<"gpio", "pupdr">(Port,
                                 detail::value<detail::indexed<"pupdr", N>>{
                                   static_cast<std::uint32_t>(p)});
  }

  static void drive(Drive d, Speed s) {
    detail::set<"gpio", "otyper">(Port, detail::value<detail::indexed<"ot", N>>{
                                          static_cast<std::uint32_t>(d)});
    detail::set<"gpio", "ospeedr">(Port,
                                   detail::value<detail::indexed<"ospeedr", N>>{
                                     static_cast<std::uint32_t>(s)});
  }

  static void output(Drive d, Speed s) {
    drive(d, s);
    pull(Pull::none);
    mode(stm32::common::gpio_mode::OUTPUT);
  }

  static void input(Pull p) {
    pull(p);
    mode(stm32::common::gpio_mode::INPUT);
  }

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

  static void analog() {
    pull(Pull::none);
    mode(stm32::common::gpio_mode::ANALOG);
  }
};

} // namespace erworks::hal::ip
