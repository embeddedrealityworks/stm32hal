#pragma once

/// @file
/// Audio out, picked by the registers the instance has: SPI in I2S mode
/// (ip::i2s_out_v1, F2/F4/F7) or SAI (ip::sai_out_v1, with its kernel clock
/// as KernelHz). A hal::audio_port and a cib component:
///
/// @code
/// using out = hal::audio_out<mcu::spi2, {.rate = 48'000 * Hz, .bits = 24, .mclk = false},
///                            sine, hal::dma<mcu::dma1, 4, 0>>;
/// cib::components<hal::system, out, hal::interrupts<out::irq>, app>
/// @endcode
#include <hal/platform/ip/i2s_v1.hpp>
#include <hal/platform/ip/sai_v1.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, audio_config C, typename Handler, typename Dma, std::uint32_t KernelHz>
  auto select_audio_out() {
    if constexpr (has_reg<"spi", "i2scfgr", G>) {
      static_assert(KernelHz == 0, "hal: I2S takes its clock from PLLI2S; leave KernelHz 0");
      return ip::i2s_out_v1<G, C, Handler, Dma>{};
    } else if constexpr (has_sai<G>) {
      return ip::sai_out_v1<G, C, Handler, Dma, KernelHz>{};
    } else {
      static_assert(group<G>, "hal: audio port not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: audio IP not implemented yet");
    }
  }
} // namespace detail

/// An audio output (ip::i2s_out_v1 on SPI-I2S, ip::sai_out_v1 on SAI) whose halves Handler renders.
/// @tparam G the instance (`mcu::spi2`, `mcu::sai1`...).
/// @tparam C the port settings.
/// @tparam Handler a stream_source of audio_frame<C>.
/// @tparam Dma the instance's TX DMA stream, from the request table.
/// @tparam KernelHz SAI: its kernel clock, set up by the application; I2S: 0.
template <auto G, audio_config C, typename Handler, typename Dma, std::uint32_t KernelHz = 0>
struct audio_out : decltype(detail::select_audio_out<G, C, Handler, Dma, KernelHz>()) {};

} // namespace erworks::hal
