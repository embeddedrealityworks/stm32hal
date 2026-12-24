// M26 probe, SRAM error checking: RAMCFG, or RAMECC on H7 (built when
// PROBE_RAM_ECC is set).
#include "probe.hpp"

#include <hal/platform/ram_ecc.hpp>

template <auto G>
void ram_ecc() {
  if constexpr (hal::detail::has_field<"ramecc", "m1cr", "eccelen", G> or
                hal::detail::has_field<"ramecc", "ramecc_m1cr", "eccelen", G>) {
    using m = hal::ramecc<G, 1>;
    m::init();
    sink = m::status().uncorrected;
    m::clear();
  } else {
    using s = hal::ramcfg<G, 1>;
    static_assert(hal::ecc_monitor<s>);
    s::init();
    sink = s::status().uncorrected;
    s::clear();
  }
}

void probe_ram_ecc() {
  ram_ecc<mcu::PROBE_RAM_ECC>();
}
