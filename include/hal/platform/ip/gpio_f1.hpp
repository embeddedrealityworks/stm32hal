#pragma once

/// @defgroup gpio_f1 gpio_f1
/// @ingroup ip
/// F1 CRL/CRH ports: MODE is input or output speed, CNF the kind; ODR picks
/// pull-up or pull-down for a pulled input.
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/gpio_speed.hpp>

#include <stm32/common/fieldtypes.hpp>

namespace erworks::hal::ip {
/// @addtogroup gpio_f1
/// @{

/// F1 pin setup (CRL/CRH), behind hal::pin.
/// @tparam Port the port instance.
/// @tparam N the pin, 0 to 15.
template <auto Port, unsigned N>
struct gpio_f1 {
  /// The pin's configuration register name: CRL for pins 0-7, CRH for 8-15.
  static constexpr auto reg = [] {
    if constexpr (N < 8) {
      return stdx::ct_string{"crl"};
    } else {
      return stdx::ct_string{"crh"};
    }
  }();

  /// MODE field values.
  using mode_t = stm32::common::gpio_f1_mode;
  /// CNF field values.
  using cnf_t  = stm32::common::gpio_f1_cnf;

  /// Writes the pin's MODE and CNF in one read-modify-write.
  static void set(mode_t m, cnf_t c) {
    detail::set<"gpio", reg>(
      Port,
      detail::value<detail::indexed<"mode", N>>{static_cast<std::uint32_t>(m)},
      detail::value<detail::indexed<"cnf", N>>{static_cast<std::uint32_t>(c)});
  }

  /// The output MODE for a slew rate (2, 10 or 50 MHz).
  static constexpr auto out_mode(Speed s) -> mode_t {
    switch (s) {
    case Speed::low:
      return mode_t::OUTPUT_2MHZ;
    case Speed::medium:
      return mode_t::OUTPUT_10MHZ;
    default:
      return mode_t::OUTPUT_50MHZ;
    }
  }

  /// General-purpose output.
  static void output(Drive d, Speed s) {
    set(out_mode(s),
        d == Drive::push_pull ? cnf_t::PUSH_PULL : cnf_t::OPEN_DRAIN);
  }

  /// Input: floating, or pulled through ODR.
  static void input(Pull p) {
    if (p == Pull::none) {
      set(mode_t::INPUT, cnf_t::FLOATING);
      return;
    }
    detail::set<"gpio", "odr">(
      Port, detail::value<detail::indexed<"odr", N>>{p == Pull::up ? 1U : 0U});
    set(mode_t::INPUT, cnf_t::PULL);
  }

  /// Alternate function output; F1 has no AF number (remap through AFIO).
  static void alternate(unsigned /*af*/, Drive d, Speed s, Pull /*p*/) {
    set(out_mode(s),
        d == Drive::push_pull ? cnf_t::AF_PUSH_PULL : cnf_t::AF_OPEN_DRAIN);
  }

  /// Analog input.
  static void analog() {
    set(mode_t::INPUT, cnf_t::ANALOG);
  }
};

/// @}
} // namespace erworks::hal::ip
