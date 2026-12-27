#pragma once

/// @defgroup tim_v1 tim_v1
/// @ingroup ip
/// General-purpose and advanced timers (TIMx with CCMR/CCER, F1, F3, F4: the
/// same register names): one timer instance in one role. PWM, complementary
/// PWM with dead time, quadrature encoder, input capture, one pulse, and a
/// periodic update
/// event that also triggers ADCs (TRGO). Channels are 1 to 4, as the
/// datasheets name them; the pins are the app's (alternate function).
///
/// Encoder, capture and one pulse count to the timer's width, 32 bits on most
/// TIM2 and TIM5.
///
/// shortcut: PWM and periodic use 16 bits of a 32-bit timer, so a rate is a few
/// ppm off at worst; widen when that matters.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/timer.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup tim_v1
/// @{

namespace detail {
  /// G's highest count: 32 bits, as ST's IS_TIM_32B_COUNTER_INSTANCE has it, or
  /// 16. The SVDs don't tell.
  template <auto G>
  constexpr std::uint32_t tim_max = [] {
    constexpr std::string_view n{decltype(G)::name};
    constexpr std::string_view f = mcu::config::mcu_family;
    constexpr std::string_view l = mcu::config::mcu_line;
    bool const h7rs              = l.starts_with("h7r") or l.starts_with("h7s");
    bool const both = f == "f2" or f == "f3" or f == "f4" or f == "f7" or
                      f == "g4" or f == "h5" or f == "h7" or f == "l4" or
                      f == "l5"; // F3's TIM5: F37x
    bool const wide = (n == "tim2" and (both or f == "f0" or f == "g0")) or
                      (n == "tim5" and (both or f == "l1")) or
                      ((n == "tim3" or n == "tim4") and h7rs) or
                      ((n == "tim23" or n == "tim24") and f == "h7");
    return wide ? 0xFFFF'FFFFU : 0xFFFFU;
  }();

  /// A prescaler and auto-reload: the counter runs at clk / (psc + 1) and
  /// wraps after arr + 1 counts.
  struct tim_div {
    std::uint32_t psc = 0; ///< PSC.
    std::uint32_t arr = 0; ///< ARR.
  };

  /// The smallest prescaler that fits the period in 16 bits, so the most
  /// steps per period.
  /// @param clk the timer clock.
  /// @param hz the update rate.
  /// @return PSC and ARR; arr 0 when the rate is out of reach.
  constexpr auto tim_divider(std::uint32_t clk, std::uint32_t hz) -> tim_div {
    if (hz == 0 or hz > clk) {
      return {};
    }
    auto const ticks = std::uint64_t{clk} / hz; // per period, before PSC
    auto const psc   = (ticks + 0xFFFF) / 0x10000 -
                       1; // ticks / (psc + 1) <= 65536; < 2^16 for 32-bit clk
    return {static_cast<std::uint32_t>(psc),
            static_cast<std::uint32_t>(ticks / (psc + 1) - 1)};
  }

  /// BDTR.DTG for at least ns of dead time at clk (CKD = 0): four ranges of
  /// coarser steps (RM: DTG[7:5] = 0xx, 10x, 110, 111).
  /// @param clk the timer clock.
  /// @param ns the dead time.
  /// @return DTG; 0xFF (the longest) when ns is beyond reach.
  constexpr auto tim_dead_time(std::uint32_t clk, std::uint32_t ns)
    -> std::uint8_t {
    auto const t = (std::uint64_t{ns} * clk + 999'999'999) /
                   1'000'000'000; // ticks, rounded up
    if (t <= 127) {
      return static_cast<std::uint8_t>(t);
    }
    if (t <= (64 + 63) * 2) {
      return static_cast<std::uint8_t>(0x80 | ((t + 1) / 2 - 64));
    }
    if (t <= (32 + 31) * 8) {
      return static_cast<std::uint8_t>(0xC0 | ((t + 7) / 8 - 32));
    }
    if (t <= (32 + 31) * 16) {
      return static_cast<std::uint8_t>(0xE0 | ((t + 15) / 16 - 32));
    }
    return 0xFF;
  }

  /// Bits used below, by position (RM, TIMx registers).
  namespace tim {
    inline constexpr std::uint32_t cen = 1U << 0U, opm = 1U << 3U,
                                   arpe = 1U << 7U; // CR1
    inline constexpr std::uint32_t pwm1 = 6U << 4U, pwm2 = 7U << 4U,
                                   ocpe = 1U << 3U; // CCMR, channel 1 (<< 8: 2)
    inline constexpr std::uint32_t moe  = 1U << 15U;              // BDTR
    inline constexpr std::uint32_t ug = 1U << 0U, uif = 1U << 0U; // EGR, SR
    inline constexpr std::uint32_t mms_update = 2U << 4U;         // CR2
  } // namespace tim

  /// CCRx of channel 1 to 4.
  template <auto G>
  void tim_ccr(unsigned channel, std::uint32_t v) {
    switch (channel) {
    case 1:
      set_reg<"tim", "ccr1">(G, v);
      break;
    case 2:
      set_reg<"tim", "ccr2">(G, v);
      break;
    case 3:
      set_reg<"tim", "ccr3">(G, v);
      break;
    case 4:
      set_reg<"tim", "ccr4">(G, v);
      break;
    default:
      break;
    }
  }
} // namespace detail

namespace ip {
  /// @addtogroup tim_v1
  /// @{

  /// CCMR1/CCMR2 as the SVD names them: ccmr1_output (with ccmr1_input at the
  /// same address), or plain ccmr1 (C0, G4, H5, U5...). Written whole, so the
  /// view doesn't matter.
  template <auto G, char N>
  constexpr auto ccmr = [] {
    constexpr char out[]   = {'c', 'c', 'm', 'r', N,   '_', 'o',
                              'u', 't', 'p', 'u', 't', 0};
    constexpr char in[]    = {'c', 'c', 'm', 'r', N,   '_',
                              'i', 'n', 'p', 'u', 't', 0};
    constexpr char plain[] = {'c', 'c', 'm', 'r', N, 0};
    if constexpr (detail::has_reg<"tim", stdx::ct_string<13>{out, 12}, G>) {
      return stdx::ct_string<13>{out, 12};
    } else if constexpr (detail::has_reg<"tim", stdx::ct_string<12>{in, 11},
                                         G>) {
      return stdx::ct_string<12>{in, 11}; // H7R/S: its SVD says ccmr3_output
    } else {
      return stdx::ct_string<6>{plain, 5};
    }
  }();

  /// What every role shares: the clock and whether G is an advanced timer.
  /// @tparam G the timer instance.
  template <auto G>
  struct tim_v1 {
    static constexpr std::uint32_t clk = timer_hz<G>; ///< The timer clock.
    static constexpr bool          advanced =
      detail::has_reg<"tim", "bdtr", G>; ///< TIM1/8/20: BDTR, complementary
                                         ///< outputs.
  };

  /// PWM on channels 1 to 4 at C.frequency (hal::pwm_output): mode 1,
  /// preloaded, all four outputs on, at least 1000 steps a period.
  /// @tparam G the timer instance.
  /// @tparam C frequency, polarity.
  template <auto G, pwm_config C>
  struct pwm_v1 : tim_v1<G> {
    static constexpr auto div =
      detail::tim_divider(tim_v1<G>::clk, hz<C.frequency>); ///< PSC, ARR.
    static_assert(div.arr + 1 >= 1000,
                  "hal: PWM frequency too high for 1000 steps a period");

    /// Clock, period, mode 1 on all channels at 0 %, outputs on (MOE on an
    /// advanced timer), counting.
    static void init() {
      start(C.inverted ? 0x2222U : 0U, detail::tim::moe);
    }

    /// Channel 1 to 4 high for permille / 1000 of the period (from the next
    /// period on); over 1000 is 1000.
    /// @param channel 1 to 4.
    /// @param permille 0 to 1000.
    static void duty(unsigned channel, std::uint16_t permille) {
      auto const p = permille > 1000 ? 1000U : permille;
      detail::tim_ccr<G>(channel, (div.arr + 1) * p / 1000);
    }

  protected:
    /// The setup init() and the complementary role share.
    /// @param polarity CCxP/CCxNP bits for CCER.
    /// @param bdtr BDTR on advanced timers (MOE, DTG).
    static void start(std::uint32_t polarity, std::uint32_t bdtr) {
      using namespace detail::tim;
      enable_clock<G>();
      detail::set_reg<"tim", "cr1">(G, 0);
      detail::set_reg<"tim", "psc">(G, div.psc);
      detail::set_reg<"tim", "arr">(G, div.arr);
      for (unsigned ch = 1; ch <= 4; ++ch) {
        detail::tim_ccr<G>(ch, 0);
      }
      constexpr auto both = (pwm1 | ocpe) | (pwm1 | ocpe) << 8U;
      detail::set_reg<"tim", ccmr<G, '1'>>(G, both);
      detail::set_reg<"tim", ccmr<G, '2'>>(G, both);
      detail::set_reg<"tim", "ccer">(G, 0x1111U | polarity); // CC1E-CC4E
      if constexpr (tim_v1<G>::advanced) {
        detail::set_reg<"tim", "bdtr">(G, bdtr);
      }
      detail::set_reg<"tim", "egr">(G, ug); // load PSC and the preloads
      detail::set_reg<"tim", "cr1">(G, arpe | cen);
    }
  };

  /// Complementary PWM with dead time (hal::complementary_pwm): channels 1 to
  /// 3 drive CHx and CHxN, both off for C.dead_time_ns at each edge; outputs
  /// stay off until outputs(true).
  /// @tparam G an advanced timer (TIM1, TIM8, TIM20).
  /// @tparam C frequency, dead time.
  template <auto G, complementary_config C>
  struct bridge_v1 : pwm_v1<G, pwm_config{.frequency = C.frequency}> {
    static_assert(
      tim_v1<G>::advanced,
      "hal: complementary PWM needs an advanced timer (TIM1, TIM8, TIM20)");
    /// BDTR.DTG for the dead time.
    static constexpr std::uint8_t dtg =
      detail::tim_dead_time(tim_v1<G>::clk, C.dead_time_ns);

    /// As pwm init() plus CC1NE-CC3NE and the dead time; MOE off.
    static void init() {
      pwm_v1<G, pwm_config{.frequency = C.frequency}>::start(0x0444U, dtg);
    }

    /// The master output enable: every output on, or all at their idle level.
    /// @param on MOE.
    static void outputs(bool on) {
      detail::set_reg<"tim", "bdtr">(G, dtg | (on ? detail::tim::moe : 0U));
    }
  };

  /// A quadrature encoder on channels 1 and 2 (hal::quadrature_encoder): both
  /// edges of both inputs count, 4 a cycle.
  /// @tparam G the timer instance.
  /// @tparam C direction, input filter.
  template <auto G, encoder_config C>
  struct encoder_v1 : tim_v1<G> {
    static_assert(C.filter <= 15, "hal: encoder filter is 0 to 15");

    /// Clock, encoder mode 3, inputs TI1/TI2 filtered, counting from 0.
    static void init() {
      enable_clock<G>();
      detail::set_reg<"tim", "cr1">(G, 0);
      detail::set_reg<"tim", "smcr">(G, 3); // SMS: both inputs, both edges
      detail::set_reg<"tim", ccmr<G, '1'>>(G, 1U | C.filter << 4U | 1U << 8U |
                                                C.filter << 12U);
      detail::set_reg<"tim", "ccer">(
        G, C.inverted ? 2U : 0U); // CC1P: count the other way
      detail::set_reg<"tim", "arr">(G, detail::tim_max<G>);
      detail::set_reg<"tim", "cnt">(G, 0);
      detail::set_reg<"tim", "cr1">(G, detail::tim::cen);
    }

    /// Counts since init() or reset(), signed; wraps past +-32767, or
    /// past 32 bits on a 32-bit timer.
    /// @return the count.
    static auto count() -> std::int32_t {
      auto const n = detail::get_reg<"tim", "cnt">(G);
      if constexpr (detail::tim_max<G> == 0xFFFFU) {
        return static_cast<std::int16_t>(n & 0xFFFFU);
      } else {
        return static_cast<std::int32_t>(n);
      }
    }

    /// Back to 0.
    static void reset() {
      detail::set_reg<"tim", "cnt">(G, 0);
    }
  };

  /// Period and high time of the signal on channel 1 or 2 (hal::pulse_capture),
  /// in the timer's PWM input mode: both channels capture that one pin, one at
  /// its rising edge, which also restarts the count, the other at its falling
  /// edge. In microseconds, periods up to 65 ms, or 71 minutes on
  /// a 32-bit timer; a signal that is slower or stands still reads as
  /// Error::timeout.
  /// @tparam G the timer instance.
  /// @tparam Channel the pin's channel, 1 or 2; the other one is in use too.
  template <auto G, unsigned Channel>
  struct capture_v1 : tim_v1<G> {
    static_assert(Channel == 1 or Channel == 2,
                  "hal: capture on channel 1 or 2 (PWM input mode)");
    static_assert(detail::has_reg<"tim", "smcr", G> and
                    detail::has_reg<"tim", "ccr2", G>,
                  "hal: capture needs a timer with two channels and a slave "
                  "mode (not TIM10, 11, 13, 14, 16, 17)");
    static_assert(tim_v1<G>::clk % 1'000'000 == 0,
                  "hal: capture counts microseconds: timer clock a whole MHz");

    /// Clock at 1 MHz, both captures, reset mode, counting.
    static void init() {
      using namespace detail::tim;
      constexpr bool first = Channel == 1;
      enable_clock<G>();
      detail::set_reg<"tim", "cr1">(G, 0);
      detail::set_reg<"tim", "smcr">(G, 0);
      detail::set_reg<"tim", "ccer">(G, 0); // CCxS changes only while off
      detail::set_reg<"tim", "psc">(G, tim_v1<G>::clk / 1'000'000 - 1);
      detail::set_reg<"tim", "arr">(G, detail::tim_max<G>);
      // CC1S, CC2S: 1 its own pin, 2 the other channel's.
      detail::set_reg<"tim", ccmr<G, '1'>>(G, first ? 1U | 2U << 8U
                                                    : 2U | 1U << 8U);
      // CC1E, CC2E, and CCxP (falling) for the one that takes the width.
      detail::set_reg<"tim", "ccer">(G, 0x11U | (first ? 1U << 5U : 1U << 1U));
      // TS: TI1FP1 or TI2FP2; SMS: reset mode.
      detail::set_reg<"tim", "smcr">(G, (first ? 5U : 6U) << 4U | 4U);
      detail::set_reg<"tim", "egr">(G, ug); // load PSC
      detail::set_reg<"tim", "sr">(G, 0);
      synced = false;
      detail::set_reg<"tim", "cr1">(G, urs | cen);
    }

    /// The last full period since the last read(), or the next one. Called late
    /// in a changing signal, the width may already be the next pulse's.
    /// @param timeout how long to wait; after init() or a pause in the signal
    /// it takes two rising edges.
    /// @return the period and the high time, to 1 us; or Error::timeout.
    static auto read(milliseconds timeout) -> result<pulse> {
      constexpr std::uint32_t rising  = 1U << Channel; // CCxIF
      auto const              expired = clock{}.deadline(timeout);
      while (true) {
        auto const status = detail::get_reg<"tim", "sr">(G);
        if ((status & detail::tim::uif) != 0) {
          // It counted past the end: the next edge ends no period we know.
          synced = false;
          detail::set_reg<"tim", "sr">(G, ~(detail::tim::uif | rising));
        } else if ((status & rising) != 0) {
          detail::set_reg<"tim", "sr">(G, ~rising); // rc_w0
          auto const first =
            detail::get_reg<"tim", "ccr1">(G) & detail::tim_max<G>;
          auto const second =
            detail::get_reg<"tim", "ccr2">(G) & detail::tim_max<G>;
          if (synced) {
            // The count restarts just after the capture: one short.
            return Channel == 1 ? pulse{first + 1, second + 1}
                                : pulse{second + 1, first + 1};
          }
          synced = true;
        }
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
    }

  private:
    static constexpr std::uint32_t urs = 1U << 2U; // CR1: UIF on overflow only
    static inline bool synced = false; ///< The count began at a rising edge.
  };

  /// One pulse on channel 1 (hal::one_pulse): fire() makes one high pulse of
  /// the width given to init(), in microseconds.
  /// @tparam G the timer instance.
  template <auto G>
  struct pulse_out_v1 : tim_v1<G> {
    static_assert(
      tim_v1<G>::clk % 1'000'000 == 0,
      "hal: one pulse counts microseconds: timer clock a whole MHz");

    /// Clock at 1 MHz, one pulse mode, PWM mode 2 from count 1 to width.
    /// @param width_us 1 to 65535, or to 2^32 - 1 on a 32-bit timer.
    static void init(std::uint32_t width_us) {
      using namespace detail::tim;
      enable_clock<G>();
      detail::set_reg<"tim", "cr1">(G, 0);
      detail::set_reg<"tim", "psc">(G, tim_v1<G>::clk / 1'000'000 - 1);
      detail::set_reg<"tim", "arr">(
        G, width_us > detail::tim_max<G> ? detail::tim_max<G> : width_us);
      detail::set_reg<"tim", "ccr1">(G, 1);
      detail::set_reg<"tim", ccmr<G, '1'>>(G, pwm2 | ocpe);
      detail::set_reg<"tim", "ccer">(G, 1U);
      if constexpr (tim_v1<G>::advanced) {
        detail::set_reg<"tim", "bdtr">(G, moe);
      }
      detail::set_reg<"tim", "egr">(G, ug);
      detail::set_reg<"tim", "sr">(G, 0);
      detail::set_reg<"tim", "cr1">(G, opm);
    }

    /// One pulse; the counter stops itself at the end.
    static void fire() {
      detail::set_reg<"tim", "cr1">(G, detail::tim::opm | detail::tim::cen);
    }
  };

  /// An update event at Rate (hal::periodic_timer), also on TRGO so an ADC
  /// can scan on it.
  /// @tparam G the timer instance.
  /// @tparam Rate updates per second.
  template <auto G, hertz Rate>
  struct periodic_v1 : tim_v1<G> {
    static constexpr auto div =
      detail::tim_divider(tim_v1<G>::clk, hz<Rate>); ///< PSC, ARR.
    static_assert(div.arr != 0, "hal: periodic rate out of the timer's reach");

    /// Clock, period, TRGO on update, counting.
    static void start() {
      using namespace detail::tim;
      enable_clock<G>();
      detail::set_reg<"tim", "cr1">(G, 0);
      detail::set_reg<"tim", "psc">(G, div.psc);
      detail::set_reg<"tim", "arr">(G, div.arr);
      detail::set_reg<"tim", "cr2">(G, mms_update);
      detail::set_reg<"tim", "egr">(G, ug);
      detail::set_reg<"tim", "sr">(G, 0); // UG set UIF
      detail::set_reg<"tim", "cr1">(G, cen);
    }

    /// The counter stopped.
    static void stop() {
      detail::set_reg<"tim", "cr1">(G, 0);
    }

    /// Until the next update event.
    /// @param timeout how long to wait.
    /// @return nothing, or Error::timeout.
    static auto wait(milliseconds timeout) -> result<> {
      auto const expired = clock{}.deadline(timeout);
      while ((detail::get_reg<"tim", "sr">(G) & detail::tim::uif) == 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      detail::set_reg<"tim", "sr">(
        G, ~detail::tim::uif); // rc_w0: 1s leave the others
      return {};
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
