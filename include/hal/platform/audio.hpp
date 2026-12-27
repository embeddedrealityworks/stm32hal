#pragma once

/// @defgroup audio Audio
/// Audio out, picked by the registers the instance has: SPI in I2S mode
/// (ip::i2s_out_v1, F2/F4/F7) or SAI (ip::sai_out_v1, with its kernel clock
/// as KernelHz); audio in from S/PDIF (ip::spdifrx_in_v1) or a PDM
/// microphone (ip::dfsdm_in_v1, ip::mdf_in_v1 on MDF and ADF). Each a
/// hal::audio_port and a cib component:
///
/// @code
/// using out =
///   hal::audio_out<mcu::spi2, {.rate = 48000 * Hz, .bits = 24, .mclk = false},
///                  sine, hal::dma<mcu::dma1, 4, 0>>;
/// cib::components<hal::system, out, hal::interrupts<out::irq>, app>
/// @endcode
#include <hal/platform/ip/dfsdm_v1.hpp>
#include <hal/platform/ip/i2s_v1.hpp>
#include <hal/platform/ip/mdf_v1.hpp>
#include <hal/platform/ip/sai_v1.hpp>
#include <hal/platform/ip/spdifrx_v1.hpp>

namespace erworks::hal {
/// @addtogroup audio
/// @{

namespace detail {
  template <auto         G,
            audio_config C,
            typename Handler,
            typename Dma,
            std::uint32_t KernelHz>
  auto select_audio_out() {
    if constexpr (has_reg<"spi", "i2scfgr", G>) {
      static_assert(KernelHz == 0,
                    "hal: I2S takes its clock from PLLI2S; leave KernelHz 0");
      return ip::i2s_out_v1<G, C, Handler, Dma>{};
    } else if constexpr (has_sai<G>) {
      // Without a KernelHz: what stm32_kernel_clocks gives it.
      return ip::sai_out_v1<G, C, Handler, Dma,
                            KernelHz != 0 ? KernelHz : kernel_clock<G>.hz>{};
    } else {
      static_assert(group<G>, "hal: audio port not on this part");
      static_assert(!group<G>, "hal: audio IP not implemented yet");
    }
  }

  template <auto G, audio_config C, typename Handler, typename Dma>
  auto select_audio_in() {
    if constexpr (has_spdifrx<G>) {
      return ip::spdifrx_in_v1<G, C, Handler, Dma>{};
    } else if constexpr (has_dfsdm<G>) {
      return ip::dfsdm_in_v1<G, C, Handler, Dma>{};
    } else if constexpr (has_mdf<G>) {
      return ip::mdf_in_v1<G, C, Handler, Dma>{};
    } else {
      static_assert(group<G>, "hal: audio port not on this part");
      static_assert(
        !group<G>,
        "hal: audio input IP not implemented yet (SPDIFRX, DFSDM, MDF, ADF)");
    }
  }
} // namespace detail

/// An audio output (ip::i2s_out_v1 on SPI-I2S, ip::sai_out_v1 on SAI) whose
/// halves Handler renders.
/// @tparam G the instance (`mcu::spi2`, `mcu::sai1`...).
/// @tparam C the port settings.
/// @tparam Handler a stream_source of audio_frame<C>.
/// @tparam Dma the instance's TX DMA stream, from the request table.
/// @tparam KernelHz SAI: its kernel clock where the application sets it up; 0:
/// as stm32_kernel_clocks has it. I2S: 0.
template <auto         G,
          audio_config C,
          typename Handler,
          typename Dma,
          std::uint32_t KernelHz = 0>
struct audio_out :
  decltype(detail::select_audio_out<G, C, Handler, Dma, KernelHz>()) {};

/// An audio input (ip::spdifrx_in_v1 on SPDIFRX, ip::dfsdm_in_v1 on DFSDM,
/// ip::mdf_in_v1 on MDF and ADF) whose halves Handler consumes.
/// @tparam G the instance (`mcu::spdifrx`, `mcu::dfsdm1`, `mcu::adf1`...).
/// @tparam C the port settings.
/// @tparam Handler a stream_sink of audio_frame<C>.
/// @tparam Dma the instance's RX DMA stream, from the request table.
template <auto G, audio_config C, typename Handler, typename Dma>
struct audio_in : decltype(detail::select_audio_in<G, C, Handler, Dma>()) {};

/// @}
} // namespace erworks::hal
