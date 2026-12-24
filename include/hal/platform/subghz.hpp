#pragma once

/// @defgroup subghz Sub-GHz radio
/// The STM32WL's SUBGHZ radio, LoRa (ip::subghz_v1): a hal::packet_radio.
///
/// @code
/// // the board's FE_CTRL pins
/// struct rf_switch {
///   static void tx();
///   static void rx();
///   static void off();
/// };
///
/// using radio = hal::subghz<7, 125, hal::subghz_pa::high,
///                           hal::subghz_tcxo::v1_7, rf_switch>;
/// radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 14}); // a sender
/// radio::send(packet) | hal::timeout_after(1000 * ms);
/// @endcode
#include <hal/platform/ip/subghz_v1.hpp>

namespace erworks::hal {
/// @addtogroup subghz
/// @{

/// SUBGHZ radio (WL): spreading factor, bandwidth (kHz), PA, TCXO, RF switch.
template <unsigned        Sf    = 7,
          unsigned        BwKhz = 125,
          ip::subghz_pa   Pa    = ip::subghz_pa::low,
          ip::subghz_tcxo Tcxo  = ip::subghz_tcxo::none,
          typename Switch       = ip::no_rf_switch>
struct subghz : ip::subghz_v1<Sf, BwKhz, Pa, Tcxo, Switch> {};

using ip::no_rf_switch;
using ip::subghz_pa;
using ip::subghz_tcxo;

static_assert(packet_radio<subghz<>>);

/// @}
} // namespace erworks::hal
