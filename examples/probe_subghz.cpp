// M27 probe, the WL's SUBGHZ radio in LoRa mode (built on WL when spi3 is set).
#include "probe.hpp"

#include <hal/platform/subghz.hpp>

#include <array>
#include <cstddef>

void probe_subghz() {
  using radio = hal::subghz<7, 125, hal::subghz_pa::high, hal::subghz_tcxo::v1_7>;
  constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
  std::array<std::byte, 16> buf{};
  sink = radio::init({.frequency = 868'100'000 * mp_units::si::hertz, .power_dbm = 14}, 10 * ms).has_value() and
         radio::send(std::span{buf}.first(4), 100 * ms).has_value() and radio::receive(buf, 100 * ms).has_value() and
         radio::rssi() < 0;
}
