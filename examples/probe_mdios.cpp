// M25 probe, MDIOS as an MDIO target (built when PROBE_MDIOS is set).
#include "probe.hpp"

#include <hal/platform/mdios.hpp>

void probe_mdios() {
  using mdio = hal::mdios<mcu::PROBE_MDIOS>;
  static_assert(hal::mdio_target<mdio>);
  mdio::init(3);
  mdio::set(1, 0x7809);
  sink = mdio::get(0) != 0;
  sink = mdio::written() != 0 or mdio::fetched() != 0;
}
