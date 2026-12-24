#pragma once

/// @defgroup dcmi_v1 dcmi_v1
/// @ingroup ip
/// DCMI or PSSI as a hal::camera_port: 8-bit parallel RGB565 frames by
/// circular DMA from DR into one frame buffer, after ST's HAL
/// (HAL_DCMI_Init, _Start_DMA; HAL_PSSI_Init, _Receive_DMA). The DMA
/// interrupt hands the half (the top or bottom rows) it has just filled to
/// Handler::consume, while the other half fills.
///
/// - DCMI: hardware sync, continuous capture, every frame, every byte;
///   PCKPOL, HSPOL, VSPOL from the settings; ENABLE, then CAPTURE.
/// - PSSI: receive, 8-bit, DE only (the sensor's HREF on PSSI_DE, valid at
///   the level opposite hsync_high), CKPOL from the settings, DMAEN, ENABLE.
///   PSSI has no frame sync: it takes data as it comes, so the first half
///   may start mid-frame.
///
/// running() turns false on an overrun (or a DCMI sync error) or when the
/// DMA stops; start() again.
///
/// shortcut: 8-bit RGB565 only, no JPEG, crop, embedded sync, frame-rate
/// division or snapshot; a frame of 65535 words at most (one DMA run).
#include <hal/camera.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup dcmi_v1
/// @{

/// DCMI or PSSI capture.
/// @tparam G the instance (`mcu::dcmi`, `mcu::pssi`).
/// @tparam C the settings: width, height (even), polarities.
/// @tparam Handler a stream_sink of rows (frame<std::uint16_t, C.width>).
/// @tparam Dma the instance's DMA channel, from the request table.
template <auto G, camera_config C, typename Handler, typename Dma>
struct dcmi_v1 {
  static constexpr camera_config settings =
    C; ///< The capture settings (hal::camera_port).
  using frame_type = hal::frame<std::uint16_t, C.width>; ///< One RGB565 row.

  /// PSSI (CR.OUTEN), else DCMI.
  static constexpr bool pssi = detail::has_field<"pssi", "cr", "outen", G>;
  static constexpr auto P =
    pssi ? stdx::ct_string{"pssi"} : stdx::ct_string{"dcmi"};

  static_assert(
    stream_sink<Handler, frame_type>,
    "hal: Handler needs static void consume(std::span<frame_type const>)");
  static_assert(
    requires { Dma::irq_name; },
    "hal: the camera port needs a DMA channel (hal::dma)");
  static_assert(not C.jpeg, "hal: JPEG capture not implemented");
  static_assert(C.height % 2 == 0, "hal: an even number of rows (two halves)");

  /// The frame the DMA fills round, row by row.
  alignas(4) static inline std::array<frame_type, C.height> buffer{};
  static constexpr std::size_t words =
    std::size_t{C.width} * C.height / 2; ///< 32-bit DR reads a frame.
  static_assert(words <= 0xFFFF, "hal: frame over 65535 words (one DMA run)");

  /// CR: DCMI ENABLE, polarities (continuous, hardware sync, 8-bit); PSSI
  /// ENABLE, DMAEN, DE only, DEPOL, CKPOL (receive, 8-bit).
  static constexpr std::uint32_t cr =
    pssi ? (1U << 14 | 1U << 30 | 2U << 18 | (C.hsync_high ? 0U : 1U << 6) |
            (C.pclk_rising ? 1U << 5 : 0U))
         : (1U << 14 | (C.pclk_rising ? 1U << 5 : 0U) |
            (C.hsync_high ? 1U << 6 : 0U) | (C.vsync_high ? 1U << 7 : 0U));
  /// RIS: overrun, and DCMI's sync error.
  static constexpr std::uint32_t lost = pssi ? 1U << 1 : (1U << 1 | 1U << 2);

  /// Clock, the circular DMA from DR, then capture.
  static void start() {
    enable_clock<G>();
    set<"cr">(0);
    Dma::init();
    Dma::template start_circular<4>(
      DmaDir::to_memory, detail::reg_address<P, "dr">(G), buffer.data(),
      static_cast<std::uint16_t>(words));
    set<"icr">(pssi ? 1U << 1 : 0x1FU);
    set<"cr">(cr);
    if constexpr (not pssi) {
      set<"cr">(cr | 1U); // CAPTURE
    }
  }

  /// Capture and the DMA off.
  static void stop() {
    set<"cr">(0);
    Dma::stop();
  }

  /// Whether frames are coming: the DMA moving and no overrun or sync error.
  static auto running() -> bool {
    return Dma::running() and (detail::get_reg<P, "ris">(G) & lost) == 0;
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "dcmi".

  /// The DMA interrupt's flow. Unlogged: it runs every half frame.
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

  /// What the interrupt does: hand over the rows the DMA has just filled.
  static void on_half() {
    if (auto const h = Dma::take_half(); h >= 0) {
      Handler::consume(std::span<frame_type const>{
        buffer.data() + h * (C.height / 2), C.height / 2});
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

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<P, R>(G, v);
  }
};

/// @}
} // namespace erworks::hal::ip
