#pragma once

/// @defgroup dma_route dma_route
/// @ingroup ip
/// Which peripheral request a DMA channel or stream serves, on the parts
/// where that is not fixed: DMAMUX (C0, G0, G4, H7, L4+, L5, U0, WB, WL),
/// whose channel 0 follows DMA1's first channel and DMA2's after all of
/// DMA1's (H7: DMA1 streams on 0-7, DMA2 on 8-15, BDMA on DMAMUX2), or
/// CSELR (L0, L4 without DMAMUX), four bits per channel. Request is the
/// DMAMUX request number or the CSELR value, from the reference manual.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup dma_route
/// @{

namespace dma_detail {
  template <auto G>
  constexpr bool named(std::string_view n) {
    return std::string_view{decltype(G)::name}.ends_with(n);
  }

  template <auto G>
  constexpr bool bdma =
    std::string_view{decltype(G)::name}.find("bdma") != std::string_view::npos;
  /// DMA1's channels (CCR1..) or streams (S0CR..): where DMA2's start on the
  /// mux.
  template <unsigned I = 1>
  constexpr unsigned dma1_channels = [] {
    if constexpr (I <= 8 and detail::has_reg<"dma", detail::indexed<"ccr", I>,
                                             mcu::dma1>) {
      return dma1_channels<I + 1>;
    } else {
      return I - 1;
    }
  }();
  inline constexpr bool streams = detail::has_reg<"dma", "s0cr", mcu::dma1>;
} // namespace dma_detail

/// Routes Request to channel or stream Index (0-based) of controller G.
template <auto G, unsigned Index, unsigned Request>
void dma_route() {
  using namespace dma_detail;
  if constexpr (bdma<G>) {
    if constexpr (detail::group<mcu::dma_mux2>) {
      if constexpr (detail::has_enable<mcu::dma_mux2>) {
        enable_clock<mcu::dma_mux2>();
      } // else on the BDMA's clock
      detail::set_reg<"dmamux", detail::indexed<"c", Index> +
                                  stdx::ct_string{"cr"}>(mcu::dma_mux2,
                                                         Request);
    } else {
      static_assert(Request == 0,
                    "hal: no DMAMUX2 on this part: Request must be 0");
    }
  } else if constexpr (detail::group<mcu::dma_mux>) {
    constexpr unsigned ch =
      Index + (named<G>("dma2") ? (streams ? 8U : dma1_channels<>) : 0U);
    if constexpr (detail::has_enable<mcu::dma_mux>) {
      enable_clock<mcu::dma_mux>(); // G4, L4+: own clock bit
    }
    detail::set_reg<"dmamux", detail::indexed<"c", ch> + stdx::ct_string{"cr"}>(
      mcu::dma_mux, Request);
  } else if constexpr (detail::has_reg<"dma", "cselr", G>) {
    constexpr unsigned shift = 4 * Index;
    detail::set_reg<"dma", "cselr">(
      G, (detail::get_reg<"dma", "cselr">(G) & ~(0xFU << shift)) | Request
                                                                     << shift);
  } else {
    static_assert(Request == 0,
                  "hal: this part's DMA requests are fixed: Request must be 0");
  }
}

/// @}
} // namespace erworks::hal::ip
