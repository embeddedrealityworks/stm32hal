#pragma once

/// @defgroup dac_wave_v1 dac_wave_v1
/// @ingroup ip
/// Waveforms on the dac_v1 DAC (F1, F2, F3, F4), paced by TIM6 and fed by a
/// circular DMA buffer.
#include <hal/dac.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dac_v1.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/ip/tim_v1.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup dac_wave_v1
/// @{

/// Waveforms (hal::dac_stream) on F1, F2, F3 and F4: each TIM6 update (TRGO)
/// puts out one frame of a circular buffer and has the DMA fetch the next;
/// Handler::render fills the halves. With two channels both change at once.
///
/// shortcut: the others need their TSEL codes and DMAMUX requests looked up.
/// @tparam G the instance.
/// @tparam C channels, rate, samples per half.
/// @tparam Handler a stream_source of frame_type; codes are 0 to 4095.
/// @tparam Dma DAC channel 1's DMA, for two channels too: F1 and F3
/// hal::dma<mcu::dma2, 3>, F2 and F4 hal::dma<mcu::dma1, 5, 7>.
template <auto G, dac_wave_config C, typename Handler, typename Dma>
struct dac_wave_v1 {
  static constexpr dac_wave_config settings =
    C; ///< The waveform settings (hal::dac_stream).
  using frame_type =
    frame<std::uint16_t,
          C.channels>; ///< One sample's codes, channel 1 first.
  /// Paces the samples: its TRGO is TSEL's trigger 0.
  using trigger = periodic_v1<mcu::tim6, C.rate>;

  static_assert(
    [] {
      constexpr std::string_view f = mcu::config::mcu_family;
      return f == "f1" or f == "f2" or f == "f3" or f == "f4";
    }(),
    "hal: DAC stream of this family not implemented yet (F1, F2, F3, F4)");
  static_assert(C.channels == 1 or C.channels == 2,
                "hal: DAC stream of 1 or 2 channels");
  static_assert(C.channels == 1 or dac_v1<G, dac_config{}>::two_channels,
                "hal: this DAC has one channel");
  static_assert(hz<C.rate> <= 1'000'000,
                "hal: the DAC makes 1 million samples a second at most");
  static_assert(
    requires { Dma::irq_name; },
    "hal: DAC stream needs a DMA channel or stream (hal::dma<...>)");
  static_assert(stream_source<Handler, frame_type>,
                "hal: Handler needs static void render(std::span<frame_type>)");
  static_assert(C.frames >= 1 and C.frames <= 0x7FFF,
                "hal: DAC stream of 1 to 32767 samples a half");

  /// The two halves the DMA plays round, frame by frame.
  alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};

  /// @cond INTERNAL
  static constexpr bool          has_sr   = detail::has_reg<"dac", "sr", G>;
  static constexpr std::uint32_t underrun = 1U << 13; // DMAUDR1
  // EN, TEN, DMAEN of channel 1; channel 2's are 16 up, and its TSEL is
  // cleared: trigger 0. Channel 1's DMA feeds both.
  static constexpr std::uint32_t dmaen = 1U << 12, ten = 1U << 2, en = 1U,
                                 select = 7U << 3;
  static constexpr std::uint32_t both   = C.channels == 2 ? 0x10001U : 1U;
  /// @endcond

  /// Both halves rendered, then the DAC, the DMA and the timer. The first
  /// frame is out two periods later. A DAC channel that is not in the stream
  /// goes on as it was.
  static void start() {
    enable_clock<G>();
    stop();
    if constexpr (has_sr) { // an old underrun would hold up the DMA
      detail::set_reg<"dac", "sr">(G, underrun);
    }
    Dma::init();
    fill(0);
    fill(1);
    if constexpr (C.channels == 2) { // both codes in one word
      Dma::template start_circular<4>(DmaDir::to_peripheral,
                                      detail::reg_address<"dac", "dhr12rd">(G),
                                      buffer.data(), 2 * C.frames);
    } else {
      Dma::template start_circular<2>(DmaDir::to_peripheral,
                                      detail::reg_address<"dac", "dhr12r1">(G),
                                      buffer.data(), 2 * C.frames);
    }
    auto const cr = detail::get_reg<"dac", "cr">(G) & ~(select * both);
    detail::set_reg<"dac", "cr">(G, cr | (en | ten) * both | dmaen);
    trigger::start();
  }

  /// The timer, the DMA and the trigger off: the output stays at the last
  /// code and follows hal::dac's write() again.
  static void stop() {
    trigger::stop();
    detail::set_reg<"dac", "cr">(G, detail::get_reg<"dac", "cr">(G) &
                                      ~(ten * both | dmaen));
    Dma::stop();
  }

  /// Whether it plays; not after a DMA error, or an underrun: the DMA was
  /// too late with a sample, and the DAC asks for no more until start().
  static auto running() -> bool {
    if constexpr (has_sr) {
      if ((detail::get_reg<"dac", "sr">(G) & underrun) != 0) {
        return false;
      }
    }
    return Dma::running();
  }

  /// Renders half h (0 or 1).
  static void fill(int h) {
    Handler::render(
      std::span<frame_type>{buffer.data() + h * C.frames, C.frames});
  }

  /// What the interrupt does: render the half the DMA has just left.
  static void on_half() {
    if (auto const h = Dma::take_half(); h >= 0) {
      fill(h);
    }
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "dac".

  /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_wave"},
                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority =
    4; ///< Above the mid-range: a late half is a click.

  /// The DMA's interrupt, for hal::interrupts.
  using irq = interrupt::irq<Dma::irq_name,
                             device_irq<Dma::irq_name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step: on_half().
  static constexpr auto on_irq =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_half"}>([] {
      on_half();
    });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));
};

/// @}
} // namespace erworks::hal::ip
