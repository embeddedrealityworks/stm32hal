// M25 probe, FSMC/FMC memory banks (built when PROBE_FMC is set).
#include "probe.hpp"

#include <hal/platform/memory.hpp>

namespace {
constexpr hal::memory_config sram{
  .width = 16, .address_setup = 10, .data_setup = 50};

// SDRAM where the FMC has it (a template, so other parts never instantiate it).
template <auto G>
void probe_sdram() {
  if constexpr (hal::ip::fmc_detail::has_sdram<G>) {
    using namespace hal::units;
    using sd =
      hal::sdram_bank<G, 1,
                      hal::memory_config{.kind       = hal::MemoryKind::sdram,
                                         .data_setup = 15,
                                         .bus_turnaround = 15}>;
    static_assert(hal::memory_bank<sd>);
    sink = sd::init(100 * ms).has_value();
    sink = sd::base() != nullptr;
  }
}
} // namespace

void probe_fmc() {
  using namespace hal::units;
  using bank = hal::sram_bank<mcu::PROBE_FMC, 1, sram>;
  static_assert(hal::memory_bank<bank>);
  sink = bank::init(10 * ms).has_value();
  sink = bank::base() != nullptr;
  probe_sdram<mcu::PROBE_FMC>();
}
