// M25 probe, quad/octal SPI (built when PROBE_QSPI is set).
#include "probe.hpp"

#include <hal/platform/dma.hpp>
#include <hal/platform/qspi.hpp>

#include <array>
#include <cstdint>

void probe_qspi() {
  using namespace hal::units;
  using q = hal::qspi<mcu::PROBE_QSPI>;
  static_assert(hal::qspi_bus<q>);
  using L = hal::QspiLines;
  sink    = q::init().has_value();
  std::array<std::uint8_t, 4> id{};
  sink =
    q::transfer({.instruction = 0x9F, .data_lines = L::single}, {}, id, 10 * ms)
      .has_value();
  sink = q::map({.instruction   = 0xEB,
                 .address_lines = L::quad,
                 .dummy_cycles  = 6,
                 .data_lines    = L::quad})
           .has_value();
  sink = q::base() != nullptr;
#ifdef PROBE_QSPI_DMA
  using fast = hal::qspi<mcu::PROBE_QSPI, {}, PROBE_QSPI_DMA>;
  static_assert(hal::qspi_stream_bus<fast> and sizeof(fast::irq) > 0);
  start(fast::write({.instruction = 0x06}));
  start(fast::read({.instruction   = 0x6B,
                    .address_lines = L::single,
                    .dummy_cycles  = 8,
                    .data_lines    = L::quad},
                   id));
  fast::on_irq();
#endif
}
