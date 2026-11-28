#pragma once

// A DMA channel (F1/F3) or stream (F4), picked by the registers the
// instance has; drivers take one as a parameter and use it for their bulk
// transfers:
//
//   using spi2_t = hal::spi<mcu::spi2, {}, hal::dma<mcu::dma1, 5>>;     // F1
//   using spi2_t = hal::spi<mcu::spi2, {}, hal::dma<mcu::dma1, 4, 0>>;  // F4
//
// N is the channel (1 to 7) or the stream (0 to 7) and Request the stream's
// channel select (F4 only), from the reference manual's request table.
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/ip/dma_v2.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, unsigned N, unsigned Request>
  auto select_dma() {
    if constexpr (has_reg<"dma", "ccr1", G>) {
      static_assert(Request == 0, "hal: DMA channels have no request select");
      return ip::dma_v1<G, N>{};
    } else if constexpr (has_reg<"dma", "s0cr", G>) {
      return ip::dma_v2<G, N, Request>{};
    } else {
      static_assert(group<G>, "hal: DMA not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: DMA IP (DMAMUX, GPDMA) not implemented yet");
    }
  }
} // namespace detail

template <auto G, unsigned N, unsigned Request = 0>
struct dma : decltype(detail::select_dma<G, N, Request>()) {};

} // namespace erworks::hal
