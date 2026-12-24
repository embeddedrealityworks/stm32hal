#pragma once

/// @defgroup camera Camera
/// Camera ports (hal::camera_port): DCMI or PSSI by circular DMA
/// (ip::dcmi_v1), DCMIPP pipe 0 by its own bus master (ip::dcmipp_v1):
///
/// @code
/// struct viewer {
///   static void consume(std::span<hal::frame<std::uint16_t, 320> const> rows);
/// };
///
/// // F4: DMA2 stream 1 channel 1
/// using cam = hal::camera<mcu::dcmi, {.width = 320, .height = 240}, viewer,
///                         hal::dma<mcu::dma2, 1, 1>>;
/// // N6
/// using cam = hal::camera<mcu::dcmipp, {.width = 320, .height = 240}, viewer>;
/// // consume() from the interrupt, half a frame (DCMIPP: a frame) at a time
/// cam::start();
/// @endcode
///
/// The sensor (OV7670, OV2640) is set up over I2C (SCCB) by the application.
#include <hal/platform/ip/dcmi_v1.hpp>
#include <hal/platform/ip/dcmipp_v1.hpp>

#include <type_traits>

namespace erworks::hal {
/// @addtogroup camera
/// @{

namespace detail {
  template <auto G, camera_config C, typename Handler, typename Dma>
  auto select_camera() {
    if constexpr (has_reg<"dcmipp", "prcr", G>) {
      static_assert(std::is_same_v<Dma, no_dma>,
                    "hal: DCMIPP writes memory itself: no DMA channel");
      return ip::dcmipp_v1<G, C, Handler>{};
    } else {
      return ip::dcmi_v1<G, C, Handler, Dma>{};
    }
  }
} // namespace detail

/// A camera port.
/// @tparam G the instance (`mcu::dcmi`, `mcu::pssi`, `mcu::dcmipp`).
/// @tparam C the capture settings.
/// @tparam Handler a stream_sink of RGB565 rows.
/// @tparam Dma DCMI and PSSI: the DMA channel (hal::dma); DCMIPP: none.
template <auto G, camera_config C, typename Handler, typename Dma = no_dma>
struct camera : decltype(detail::select_camera<G, C, Handler, Dma>()) {};

/// @}
} // namespace erworks::hal
