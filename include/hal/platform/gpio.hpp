#pragma once

/// @defgroup gpio GPIO
/// stm32 implementation of <hal/gpio.hpp>, picked by the registers the
/// port has (GPIO v2 MODER, or F1 CRL/CRH).
/// @code
/// constexpr hal::pin<mcu::gpioa, 5> led{};
/// led.output({.initial = hal::Level::high});
/// led.toggle();
/// @endcode
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/gpio_f1.hpp>
#include <hal/platform/ip/gpio_v2.hpp>
#include <hal/platform/rcc.hpp>

#include <concepts>

namespace erworks::hal {
/// @addtogroup gpio
/// @{

/// One GPIO pin: setup (each call turns the port clock on), and read(),
/// write() and toggle() from hal::gpio. Edges: hal::pin_irq (exti.hpp).
/// @tparam Port the port instance (`mcu::gpioa`...).
/// @tparam N the pin number, 0 to 15.
template <auto Port, unsigned N>
struct pin : gpio {
  static_assert(N < 16, "hal: GPIO pins are 0 to 15");

  /// @cond INTERNAL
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
  /// @endcond

  /// A general-purpose output.
  /// @param c push-pull or open drain, and the level it starts at.
  /// @param s slew rate.
  void output(gpio_output_config c = {}, Speed s = Speed::low) const {
    enable_clock<Port>();
    write_impl(c.initial);
    impl::output(c.drive, s);
  }

  /// A general-purpose input.
  /// @param p bias.
  void input(Pull p = Pull::none) const {
    enable_clock<Port>();
    impl::input(p);
  }

  /// A peripheral output (or bidirectional) function.
  /// F4: af is the AF number from the datasheet. F1 has none (pass 0); remap
  /// through AFIO MAPR, and configure inputs such as RX or MISO with input().
  /// shortcut: AF/remap passed by hand, generate from the machine file or part
  /// data later
  /// @param af the alternate function number (ignored on F1).
  /// @param d push-pull or open drain.
  /// @param s slew rate.
  /// @param p bias.
  void alternate(unsigned af,
                 Drive    d = Drive::push_pull,
                 Speed    s = Speed::high,
                 Pull     p = Pull::none) const {
    enable_clock<Port>();
    impl::alternate(af, d, s, p);
  }

  /// A peripheral input (USART RX, SPI MISO): alternate(af) on v2 ports; F1
  /// has no input AF, so a plain input() there.
  /// @param af the alternate function number (ignored on F1).
  /// @param p bias.
  void alternate_input(unsigned af, Pull p = Pull::none) const {
    enable_clock<Port>();
    if constexpr (std::same_as<impl, ip::gpio_f1<Port, N>>) {
      impl::input(p);
    } else {
      impl::alternate(af, Drive::push_pull, Speed::high, p);
    }
  }

  /// Analog mode, for ADC, DAC and comparator pins: the digital input is off.
  void analog() const {
    enable_clock<Port>();
    impl::analog();
  }

  /// hal::gpio_output_driver: drives the pin, atomically through BSRR.
  /// @param level the level.
  void write_impl(Level level) const {
    detail::set_reg<"gpio", "bsrr">(Port,
                                    1U << (level == Level::high ? N : N + 16));
  }

  /// hal::gpio_output_driver: the level written, from ODR.
  [[nodiscard]] auto driven_impl() const -> Level {
    return level(detail::get_reg<"gpio", "odr">(Port));
  }

  /// hal::gpio_input_driver: the level on the pin, from IDR.
  [[nodiscard]] auto read_impl() const -> Level {
    return level(detail::get_reg<"gpio", "idr">(Port));
  }

private:
  static auto level(std::uint32_t port) -> Level {
    return ((port >> N) & 1U) != 0 ? Level::high : Level::low;
  }
};

/// @}
} // namespace erworks::hal
