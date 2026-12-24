// M27 probe, the WL's SUBGHZ radio in LoRa mode (built on WL when spi3 is set).
#include "probe.hpp"

#include <hal/platform/subghz.hpp>

#include <async/sequence.hpp>

#include <array>
#include <cstddef>
#include <span>

void probe_subghz() {
  using radio =
    hal::subghz<7, 125, hal::subghz_pa::high, hal::subghz_tcxo::v1_7>;
  static std::array<std::byte, 16> buf{};
  start(radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 14}) |
        async::seq(radio::send(std::span{buf}.first(4))) |
        async::seq(radio::receive(buf)) | hal::timeout_after(100 * ms));
  sink = radio::rssi() < 0;
}
