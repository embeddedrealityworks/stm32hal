#pragma once

/// @defgroup timer Timer
/// Timers in their roles, picked by the registers the instance has (TIMx
/// with CCMR: ip/tim_v1.hpp, every family; basic timers only as periodic).
/// Channels are 1 to 4; the app sets the pins (alternate function) and calls
/// init() or start().
///
/// @code
/// using led = hal::pwm<mcu::tim2, {.frequency = 1'000 * Hz}>;
/// led::init();  led::duty(1, 250);                   // CH1 at 25 %
/// using knob = hal::encoder<mcu::tim4, {.filter = 6}>;
/// knob::init(); auto n = knob::count();
/// using fan = hal::capture<mcu::tim3, 1>;            // period, high time
/// fan::init(); auto p = fan::read(100 * ms);
/// using tick = hal::periodic<mcu::tim3, 100 * Hz>;   // also an ADC trigger
/// tick::start(); tick::wait(20 * ms);
/// @endcode
#include <hal/platform/ip/hrtim_v1.hpp>
#include <hal/platform/ip/lptim_v1.hpp>
#include <hal/platform/ip/tim_v1.hpp>

namespace erworks::hal {
/// @addtogroup timer
/// @{

namespace detail {
  template <auto G>
  constexpr void check_timer() {
    static_assert(group<G>, "hal: timer not on this part");
    static_assert(has_reg<"tim", ip::ccmr<G, '1'>, G>,
                  "hal: this timer has no capture/compare channels (TIM6/7) or "
                  "its IP is not implemented");
  }

  /// periodic needs only the counter, so basic timers (TIM6/7/18) do too.
  template <auto G>
  constexpr void check_counter() {
    static_assert(group<G>, "hal: timer not on this part");
    static_assert(has_reg<"tim", "psc", G> and has_reg<"tim", "arr", G>,
                  "hal: timer IP not implemented");
  }
} // namespace detail

/// PWM on channels 1 to 4 (ip::pwm_v1), a hal::pwm_output.
/// @tparam G the timer instance.
/// @tparam C frequency, polarity.
template <auto G, pwm_config C = pwm_config{}>
struct pwm : ip::pwm_v1<G, C> {
  static_assert((detail::check_timer<G>(), true));
};

namespace detail {
  template <auto G, complementary_config C>
  auto select_bridge() {
    if constexpr (hrtim_unit<G> != '\0') {
      return ip::hrtim_bridge_v1<G, C>{};
    } else {
      check_timer<G>();
      return ip::bridge_v1<G, C>{};
    }
  }
} // namespace detail

/// Complementary PWM with dead time (ip::bridge_v1 on an advanced TIM,
/// ip::hrtim_bridge_v1 on an HRTIM timing unit), a hal::complementary_pwm.
/// @tparam G an advanced timer, or `mcu::hrtim_tima`...
/// @tparam C frequency, dead time.
template <auto G, complementary_config C = complementary_config{}>
struct bridge : decltype(detail::select_bridge<G, C>()) {};

/// A quadrature encoder on channels 1 and 2 (ip::encoder_v1), a
/// hal::quadrature_encoder.
/// @tparam G the timer instance.
/// @tparam C direction, filter.
template <auto G, encoder_config C = encoder_config{}>
struct encoder : ip::encoder_v1<G, C> {
  static_assert((detail::check_timer<G>(), true));
};

/// Period and high time of a signal on channel 1 or 2 (ip::capture_v1), a
/// hal::pulse_capture.
/// @tparam G the timer instance.
/// @tparam Channel the pin's channel.
template <auto G, unsigned Channel>
struct capture : ip::capture_v1<G, Channel> {
  static_assert((detail::check_timer<G>(), true));
};

/// One pulse on channel 1 (ip::pulse_out_v1), a hal::one_pulse.
/// @tparam G the timer instance.
template <auto G>
struct pulse_out : ip::pulse_out_v1<G> {
  static_assert((detail::check_timer<G>(), true));
};

/// An update event at Rate, also on TRGO (ip::periodic_v1), or an LPTIM's
/// ARR match (ip::lptim_periodic_v1): a hal::periodic_timer.
/// @tparam G the timer instance.
/// @tparam Rate updates per second.
template <auto G, hertz Rate>
struct periodic : decltype([] {
  if constexpr (detail::has_reg<"lptim", "cfgr", G> and
                (detail::has_reg<"lptim", "icr", G> or
                 detail::has_reg<"lptim", "icr_output", G>)) {
    return ip::lptim_periodic_v1<G, Rate>{}; // LPTIM
  } else {
    static_assert((detail::check_counter<G>(), true));
    return ip::periodic_v1<G, Rate>{};
  }
}()) {};

/// @}
} // namespace erworks::hal
