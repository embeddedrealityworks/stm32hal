#pragma once

/// @defgroup pdm_in pdm_in
/// @ingroup ip
/// What DFSDM and MDF/ADF share as a PDM microphone input: the clock plan
/// (the microphone clock from the kernel clock through a divider, and the
/// sinc4 decimation down to the rate) and the stream (a circular DMA from
/// the filter's data register into two halves, the DMA interrupt handing
/// the half just filled to Handler::consume), as for SPDIFRX.
///
/// Frames are mono int32_t: the 24-bit filter output in bits 31:8. The low
/// byte holds what the data register has there (DFSDM: the channel and
/// RPEND; MDF: 0), below the 24-bit resolution.
#include <hal/audio.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/units.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup pdm_in
/// @{

/// A microphone clock and decimation for one rate.
struct pdm_plan {
  std::uint32_t div;      ///< Kernel clock / microphone clock.
  std::uint32_t osr;      ///< Microphone clock / rate (the sinc4 decimation).
  std::uint32_t clock_hz; ///< The microphone clock.
  std::uint32_t rate_hz;  ///< The rate made.
};

/// The divider and decimation nearest the rate with the microphone clock
/// within 1 to 3.25 MHz (PDM microphones' usual range); Ok(div) says which
/// dividers the IP can make. A plan with rate_hz 0: none found.
template <typename Ok>
constexpr auto pdm_search(std::uint32_t kernel_hz,
                          std::uint32_t rate,
                          std::uint32_t max_div,
                          std::uint32_t max_osr,
                          Ok            ok) -> pdm_plan {
  pdm_plan      best{0, 0, 0, 0};
  std::uint32_t best_err = ~0U;
  for (std::uint32_t div = 1; div <= max_div; ++div) {
    std::uint32_t const clk = kernel_hz / div;
    if (clk < 1'000'000 or clk > 3'250'000 or not ok(div)) {
      continue;
    }
    for (std::uint32_t osr = 16; osr <= max_osr; ++osr) {
      std::uint32_t const r   = clk / osr;
      std::uint32_t const err = r > rate ? r - rate : rate - r;
      if (err < best_err) {
        best_err = err;
        best     = {div, osr, clk, r};
      }
    }
  }
  return best;
}

/// The right shift that brings a sinc4 output (osr^4 at full scale) into 24
/// signed bits.
constexpr auto sinc4_shift(std::uint32_t osr) -> std::uint32_t {
  std::uint64_t const g = std::uint64_t{osr} * osr * osr * osr;
  auto const          w = static_cast<std::uint32_t>(std::bit_width(g));
  return w > 23 ? w - 23 : 0;
}

/// The stream half of a PDM input: buffer, DMA interrupt, cib component.
/// @tparam G the instance.
/// @tparam C the port settings: 1 channel, 24 or 32 bits.
/// @tparam Handler a stream_sink of audio_frame<C>.
/// @tparam Dma the filter's DMA channel.
template <auto G, audio_config C, typename Handler, typename Dma>
struct pdm_stream {
  static constexpr audio_config settings =
    C;                               ///< The port settings (hal::audio_port).
  using frame_type = audio_frame<C>; ///< What Handler::consume takes.

  static_assert(
    stream_sink<Handler, frame_type>,
    "hal: Handler needs static void consume(std::span<frame_type const>)");
  static_assert(
    requires { Dma::irq_name; },
    "hal: a PDM input needs a DMA channel (hal::dma)");
  static_assert(
    C.channels == 1 and (C.bits == 24 or C.bits == 32),
    "hal: a PDM input gives 24-bit mono (one microphone, one filter)");

  /// The two halves the DMA fills round.
  alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
  static constexpr auto items = 2 * C.frames; ///< Samples in buffer.
  static_assert(items <= 0xFFFF,
                "hal: PDM buffer over 65535 samples (frames too large)");

  static constexpr auto name = decltype(G)::name; ///< The instance name.

  /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_in"},
                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority =
    4; ///< Above the mid-range: a late half is overwritten.

  /// The DMA channel's interrupt, for hal::interrupts.
  using irq = interrupt::irq<Dma::irq_name,
                             device_irq<Dma::irq_name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// What the interrupt does: hand over the half the DMA has just filled.
  static void on_half() {
    if (auto const h = Dma::take_half(); h >= 0) {
      Handler::consume(
        std::span<frame_type const>{buffer.data() + h * C.frames, C.frames});
    }
  }

  /// irq_flow's step: on_half().
  static constexpr auto on_irq =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_half"}>([] {
      on_half();
    });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

protected:
  /// The circular DMA from the data register at address.
  static void start_dma(std::uint32_t address) {
    Dma::init();
    Dma::template start_circular<4>(DmaDir::to_memory, address, buffer.data(),
                                    static_cast<std::uint16_t>(items));
  }
};

/// @}
} // namespace erworks::hal::ip
