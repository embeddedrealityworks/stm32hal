#pragma once

// F1 CRL/CRH ports: MODE is input or output speed, CNF the kind; ODR picks
// pull-up or pull-down for a pulled input.
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>

#include <stm32/common/fieldtypes.hpp>

namespace erworks::hal::ip {

template <auto Port, unsigned N>
struct gpio_f1 {
  static constexpr auto reg = [] {
    if constexpr (N < 8) {
      return stdx::ct_string{"crl"};
    } else {
      return stdx::ct_string{"crh"};
    }
  }();

  using mode_t = stm32::common::gpio_f1_mode;
  using cnf_t  = stm32::common::gpio_f1_cnf;

  static void set(mode_t m, cnf_t c) {
    detail::set<"gpio", reg>(
      Port,
      detail::value<detail::indexed<"mode", N>>{static_cast<std::uint32_t>(m)},
      detail::value<detail::indexed<"cnf", N>>{static_cast<std::uint32_t>(c)});
  }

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

  static void output(Drive d, Speed s) {
    set(out_mode(s),
        d == Drive::push_pull ? cnf_t::PUSH_PULL : cnf_t::OPEN_DRAIN);
  }

  static void input(Pull p) {
    if (p == Pull::none) {
      set(mode_t::INPUT, cnf_t::FLOATING);
      return;
    }
    detail::set<"gpio", "odr">(
      Port, detail::value<detail::indexed<"odr", N>>{p == Pull::up ? 1U : 0U});
    set(mode_t::INPUT, cnf_t::PULL);
  }

  static void alternate(unsigned /*af*/, Drive d, Speed s, Pull /*p*/) {
    set(out_mode(s),
        d == Drive::push_pull ? cnf_t::AF_PUSH_PULL : cnf_t::AF_OPEN_DRAIN);
  }

  static void analog() {
    set(mode_t::INPUT, cnf_t::ANALOG);
  }
};

} // namespace erworks::hal::ip
