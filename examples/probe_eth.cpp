// M25 probe, Ethernet MAC and MDIO (built when PROBE_ETH is set).
#include "probe.hpp"

#include <hal/platform/ethernet.hpp>

#include <array>
#include <cstddef>

void probe_eth() {
  using namespace hal::units;
  using eth = hal::eth<mcu::PROBE_ETH>;
  static_assert(hal::ethernet_mac<eth> and hal::mdio_bus<eth>);
  sink = eth::init({0x02, 0, 0, 0, 0, 1}, 100 * ms).has_value();
  sink = eth::link();
  std::array<std::byte, 64> f{};
  sink = eth::send(f, 10 * ms).has_value();
  sink = eth::receive(f, 10 * ms).has_value();
  sink = eth::read(0, 1, 10 * ms).has_value();
}
