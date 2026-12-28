#pragma once

/// @defgroup tamp Tamper
/// TAMP's backup registers (ip::tamp_v1), hal::backup_registers:
///
/// @code
/// using bkp = hal::tamp<mcu::tamp>;
/// bkp::init();                    // PWR DBP, TAMP clock
/// bkp::write(0, 0xC0FFEE);        // kept on VBAT
/// @endcode
///
/// and tamper pins, on BKP (F1), the RTC or TAMP:
///
/// @code
/// // a case switch to ground that opens; list lid as a component, lid::irq in
/// // hal::interrupts
/// using lid = hal::tamper<mcu::rtc, 1, {.active_high = true, .samples = 8}>;
/// rtc::init(2000 * ms);
/// lid::enable();
/// if (lid::take()) { ... } // opened while the device was off
/// cib::extend<hal::tamper_detected<1>>([] { ... })
/// @endcode
#include <hal/platform/ip/tamp_v1.hpp>
#include <hal/platform/ip/tamper_v1.hpp>
#include <hal/power.hpp>

namespace erworks::hal {
/// @addtogroup tamp
/// @{

/// TAMP's backup registers.
/// @tparam G the instance (`mcu::tamp`).
template <auto G>
struct tamp : ip::tamp_v1<G> {};

namespace detail {
  template <auto G, unsigned N, tamper_config C>
  auto select_tamper() {
    if constexpr (has_reg<"bkp", "csr", G>) {
      return ip::tamper_bkp<G, N, C>{};
    } else if constexpr (has_reg<"rtc", "tafcr", G> or
                         has_reg<"rtc", "tampcr", G>) {
      return ip::tamper_rtc<G, N, C>{};
    } else if constexpr (has_reg<"tamp", "cr1", G>) {
      return ip::tamper_tamp<G, N, C>{};
    } else {
      static_assert(group<G>, "hal: no tamper pins on this part");
      static_assert(!group<G>, "hal: this instance has no tamper pins: use "
                               "mcu::tamp where the part has it");
    }
  }
} // namespace detail

/// A tamper pin, a hal::tamper_input: polled with take() or wait(), or a cib
/// component calling hal::tamper_detected<N>. Its GPIO needs no setup.
/// @tparam G the instance (`mcu::tamp`, or without it `mcu::rtc`; F1
/// `mcu::bkp`).
/// @tparam N the pin: RTC_TAMP1, TAMP_IN1...
/// @tparam C what counts as tampering.
template <auto G, unsigned N = 1, tamper_config C = tamper_config{}>
struct tamper :
  ip::event_irq<decltype(detail::select_tamper<G, N, C>()),
                stdx::ct_string{"tamper"} + detail::num<N>,
                tamper_detected<N>> {};

/// @}
} // namespace erworks::hal
