#pragma once

/// @defgroup dcmipp_v1 dcmipp_v1
/// @ingroup ip
/// DCMIPP (H7R/S, N6) as a hal::camera_port: the parallel input, pipe 0
/// dumping 8-bit RGB565 frames by its own bus master into two frame buffers
/// in turn, after ST's HAL (HAL_DCMIPP_PARALLEL_SetConfig,
/// _PIPE_DoubleBufferStart): PRCR format RGB565, polarities, hardware sync,
/// ENABLE; CMCR parallel input; P0FCTCR continuous, P0PPM0AR1/AR2, P0PPCR
/// DBM, the frame and overrun interrupts, P0FSCR PIPEN, then CPTREQ. The
/// frame-end interrupt hands the frame just written to Handler::consume
/// while the next one fills the other buffer: its "halves" are whole frames.
///
/// running() turns false on a pipe overrun or a bus error; start() again.
///
/// shortcut: parallel input, pipe 0 dump only (no CSI-2, crop, decimation
/// or pipes 1-2 and their ISP), 8-bit RGB565.
#include <hal/camera.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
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
/// @addtogroup dcmipp_v1
/// @{

/// The DCMIPP interrupt's name; a template, so parts without one never look it
/// up.
template <auto>
constexpr auto irq_of = stdx::ct_string{"dcmipp"};

/// DCMIPP pipe 0 capture.
/// @tparam G the instance (`mcu::dcmipp`).
/// @tparam C the settings: width, height, polarities.
/// @tparam Handler a stream_sink of rows (frame<std::uint16_t, C.width>).
template <auto G, camera_config C, typename Handler>
struct dcmipp_v1 {
  static constexpr camera_config settings =
    C; ///< The capture settings (hal::camera_port).
  using frame_type = hal::frame<std::uint16_t, C.width>; ///< One RGB565 row.

  static_assert(
    stream_sink<Handler, frame_type>,
    "hal: Handler needs static void consume(std::span<frame_type const>)");
  static_assert(not C.jpeg, "hal: JPEG capture not implemented");

  /// Two frames, written in turn (16-byte aligned, as the pipe needs).
  alignas(16) static inline std::array<frame_type, 2 * C.height> buffer{};

  /// PRCR: FORMAT RGB565, ENABLE, polarities (hardware sync, 8-bit).
  static constexpr std::uint32_t prcr =
    0x22U << 16 | 1U << 14 | (C.pclk_rising ? 1U << 5 : 0U) |
    (C.hsync_high ? 1U << 6 : 0U) | (C.vsync_high ? 1U << 7 : 0U);
  /// CMSR2/CMIER/CMFCR: pipe 0 frame end, pipe 0 overrun, AXI transfer error.
  static constexpr std::uint32_t frame = 1U << 9, ovr = 1U << 15, axi = 1U << 5;

  /// Clock, the parallel input, pipe 0 into both buffers, capture.
  static void start() {
    enable_clock<G>();
    set<"p0fscr">(0);
    set<"prcr">(prcr);
    set<"cmcr">(get<"cmcr">() & ~1U);              // INSEL: parallel
    set<"p0fctcr">(get<"p0fctcr">() & ~(1U << 2)); // CPTMODE continuous
    set<"p0ppm0ar1">(addr(0));
    set<"p0ppm0ar2">(addr(1));
    set<"p0ppcr">(get<"p0ppcr">() | 1U << 16); // DBM
    set<"cmfcr">(frame | ovr | axi);
    set<"cmier">(get<"cmier">() | frame | ovr | axi);
    next = 0;
    set<"p0fscr">(get<"p0fscr">() | 1U << 31);  // PIPEN
    set<"p0fctcr">(get<"p0fctcr">() | 1U << 3); // CPTREQ
  }

  /// Capture off.
  static void stop() {
    set<"p0fctcr">(get<"p0fctcr">() & ~(1U << 3));
    set<"p0fscr">(get<"p0fscr">() & ~(1U << 31));
    set<"cmier">(get<"cmier">() & ~(frame | ovr | axi));
  }

  /// Whether frames are coming: capture requested, no overrun or bus error.
  static auto running() -> bool {
    return (get<"p0fctcr">() & 1U << 3) != 0 and
           (get<"cmsr2">() & (ovr | axi)) == 0;
  }

  static constexpr auto name = decltype(G)::name; ///< "dcmipp".

  /// The DCMIPP interrupt's flow. Unlogged: it runs every frame.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_in"},
                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 4; ///< Above the mid-range.

  /// The DCMIPP interrupt, for hal::interrupts.
  static constexpr auto irq_name = irq_of<G>;
  using irq                      = interrupt::irq<irq_name,
                                                  device_irq<irq_name>,
                                                  irq_priority,
                                                  interrupt::no_field_t,
                                                  interrupt::policies<>,
                                                  irq_flow>;

  /// What the interrupt does: hand over the frame just written; an
  /// overrun or bus error stops capture (running() false).
  static void on_frame() {
    auto const sr = get<"cmsr2">();
    if ((sr & (ovr | axi)) != 0) {
      set<"cmier">(get<"cmier">() &
                   ~(frame | ovr | axi)); // left for running() to see
      return;
    }
    if ((sr & frame) != 0) {
      set<"cmfcr">(frame);
      Handler::consume(
        std::span<frame_type const>{buffer.data() + next * C.height, C.height});
      next ^= 1U;
    }
  }

  /// irq_flow's step: on_frame().
  static constexpr auto on_irq =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_frame"}>(
      [] {
        on_frame();
      });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

private:
  static inline unsigned next = 0; // the buffer the pipe finishes next

  static auto addr(unsigned n) -> std::uint32_t {
    return static_cast<std::uint32_t>(
      reinterpret_cast<std::uintptr_t>(buffer.data() + n * C.height));
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"dcmipp", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"dcmipp", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
