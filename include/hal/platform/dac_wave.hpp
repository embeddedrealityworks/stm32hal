#pragma once

/// @addtogroup dac
/// Waveforms: <hal/platform/dac_wave.hpp>, apart from the DAC's own header as
/// not every part has their timer, TIM6.
#include <hal/platform/ip/dac_wave_v1.hpp>

namespace erworks::hal {
/// @addtogroup dac
/// @{

/// A waveform on the DAC, paced by TIM6 (ip::dac_wave_v1, F1 to F4, G4, L4): a
/// hal::dac_stream and a cib component; list its irq in hal::interrupts. The
/// application sets the pins (analog()).
/// @code
/// struct tone {
///   static void render(std::span<hal::frame<std::uint16_t, 1>> half);
/// };
/// using wave = hal::dac_wave<mcu::dac, {.rate = 48000 * Hz}, tone,
///                            hal::dma<mcu::dma2, 3>>; // F3
/// wave::start();
/// @endcode
/// @tparam G the instance (`mcu::dac`).
/// @tparam C channels, rate, samples per half.
/// @tparam Handler a stream_source of its frame_type.
/// @tparam Dma DAC channel 1's DMA (F1, F3: `hal::dma<mcu::dma2, 3>`; F2, F4:
/// `hal::dma<mcu::dma1, 5, 7>`; L4: `hal::dma<mcu::dma1, 3, 6>`; G4 and L4+:
/// any channel with its DMAMUX request).
template <auto G, dac_wave_config C, typename Handler, typename Dma>
struct dac_wave : decltype([] {
  static_assert(detail::group<G>, "hal: DAC not on this part");
  static_assert(detail::has_reg<"dac", "dhr12r1", G>,
                "hal: DAC stream on this DAC IP not implemented yet");
  return ip::dac_wave_v1<G, C, Handler, Dma>{};
}()) {};

/// @}
} // namespace erworks::hal
