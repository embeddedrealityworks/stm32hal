// M24 probe, DMA: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_DMA is set).
#include "probe.hpp"

#include <hal/platform/dma.hpp>

#include <array>
#include <cstdint>

void probe_dma() {
  using dma = hal::dma<mcu::PROBE_DMA, 1>;
  init<dma>();
  sink = dma::wait(1 * ms).has_value();
}
