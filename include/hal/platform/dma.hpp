#pragma once

/// @defgroup dma DMA
/// A DMA channel (F1/F3...; BDMA), stream (F4, H7), GPDMA/LPDMA/HPDMA
/// channel or MDMA channel, picked by the registers the instance has; drivers take one as a parameter and use it for their bulk
/// transfers:
///
/// @code
/// using spi2_t = hal::spi_controller<mcu::spi2, {}, hal::dma<mcu::dma1, 5>>;     // F1
/// using spi2_t = hal::spi_controller<mcu::spi2, {}, hal::dma<mcu::dma1, 4, 0>>;  // F4
/// @endcode
///
/// N is the channel (1 to 8; BDMA, GPDMA, MDMA from 0) or the stream (0 to
/// 7). Request, from the reference manual's request table: the stream's
/// CHSEL (F2/F4/F7), the DMAMUX request (with dmamux in stm32_peripherals),
/// the CSELR value (L0, L4), GPDMA's REQSEL or MDMA's TSEL; 0 where fixed.
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/ip/dma_v2.hpp>
#include <hal/platform/ip/dma_v3.hpp>
#include <hal/platform/ip/mdma_v1.hpp>

namespace erworks::hal {
/// @addtogroup dma
/// @{

namespace detail {
  template <auto G, unsigned N, unsigned Request>
  auto select_dma() {
    if constexpr (has_reg<"dma", "ccr1", G> or has_reg<"dma", "ccr0", G>) { // and BDMA
      return ip::dma_v1<G, N, Request>{};
    } else if constexpr (has_reg<"dma", "s0cr", G>) {
      return ip::dma_v2<G, N, Request>{};
    } else if constexpr (has_reg<"gpdma", "c0tr2", G>) { // GPDMA, LPDMA, HPDMA
      return ip::dma_v3<G, N, Request>{};
    } else if constexpr (has_reg<"mdma", "c0tbr", G>) {
      return ip::mdma_v1<G, N, Request>{};
    } else {
      static_assert(group<G>, "hal: DMA not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: DMA IP not implemented yet");
    }
  }
} // namespace detail

/// A DMA channel (ip::dma_v1), stream (ip::dma_v2), GPDMA channel
/// (ip::dma_v3) or MDMA channel (ip::mdma_v1), for a driver's Dma parameter.
/// @tparam G the controller (`mcu::dma1`...).
/// @tparam N channel 1 to 7, or stream 0 to 7.
/// @tparam Request CHSEL, DMAMUX request, CSELR, REQSEL or TSEL.
template <auto G, unsigned N, unsigned Request = 0>
struct dma : decltype(detail::select_dma<G, N, Request>()) {};

/// @}
} // namespace erworks::hal
