#pragma once

// stm32 implementation of <hal/gpio.hpp>, picked by the registers the
// instance has.
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/gpio_f1.hpp>
#include <hal/platform/ip/gpio_v2.hpp>
#include <hal/platform/rcc.hpp>

#include <concepts>

namespace erworks::hal {

template <auto Port, unsigned N>
struct pin : pin_base {
  static_assert(N < 16, "hal: GPIO pins are 0 to 15");

  using impl = decltype([] {
    if constexpr (detail::has_reg<"gpio", "moder", Port>) {
      return ip::gpio_v2<Port, N>{};
    } else if constexpr (detail::has_reg<"gpio", "crl", Port>) {
      return ip::gpio_f1<Port, N>{};
    } else {
      static_assert(detail::group<Port>, "hal: GPIO port not on this part");
      static_assert(!detail::group<Port>, "hal: GPIO IP not implemented");
    }
  }());

  void output(Drive d = Drive::push_pull, Speed s = Speed::low) const {
    enable_clock<Port>();
    impl::output(d, s);
  }

  void input(Pull p = Pull::none) const {
    enable_clock<Port>();
    impl::input(p);
  }

  // F4: af is the AF number from the datasheet. F1 has none (pass 0); remap
  // through AFIO MAPR, and configure inputs such as RX or MISO with input().
  // shortcut: AF/remap passed by hand, generate from the machine file or part data later
  void alternate(unsigned af,
                 Drive    d = Drive::push_pull,
                 Speed    s = Speed::high,
                 Pull     p = Pull::none) const {
    enable_clock<Port>();
    impl::alternate(af, d, s, p);
  }

  // A peripheral input (USART RX, SPI MISO): alternate(af) on v2 ports; F1
  // has no input AF, so a plain input() there.
  void alternate_input(unsigned af, Pull p = Pull::none) const {
    enable_clock<Port>();
    if constexpr (std::same_as<impl, ip::gpio_f1<Port, N>>) {
      impl::input(p);
    } else {
      impl::alternate(af, Drive::push_pull, Speed::high, p);
    }
  }

  void analog() const {
    enable_clock<Port>();
    impl::analog();
  }

  void write(bool high) const {
    if (high) {
      detail::set<"gpio", "bsrr">(Port,
                                  detail::value<detail::indexed<"bs", N>>{1});
    } else {
      detail::set<"gpio", "bsrr">(Port,
                                  detail::value<detail::indexed<"br", N>>{1});
    }
  }

  // output_pin: the level written, from ODR.
  [[nodiscard]] auto driven() const -> bool {
    return detail::get<"gpio", "odr", detail::indexed<"odr", N>>(Port) != 0;
  }

  // input_pin: the level on the pin, from IDR.
  [[nodiscard]] auto read() const -> bool {
    return detail::get<"gpio", "idr", detail::indexed<"idr", N>>(Port) != 0;
  }
};

} // namespace erworks::hal
