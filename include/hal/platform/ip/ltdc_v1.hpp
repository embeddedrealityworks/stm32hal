#pragma once

/// @defgroup ltdc_v1 ltdc_v1
/// @ingroup ip
/// LTDC as a hal::framebuffer_display: one layer, full screen, RGB565, after
/// ST's HAL (HAL_LTDC_Init, LTDC_SetConfig):
///
/// init(): GCR polarities; SSCR, BPCR, AWCR, TWCR from the panel timing
/// (each accumulated, minus one); black background; layer 1 window, pixel
/// format, constant alpha 255 (BF1 4, BF2 5), line length (+3 on F4, F7, H5,
/// U5; +7 on H7, H7R/S and N6, which fetch 64 bits), line count; IMR; LTDCEN.
/// show(fb): CFBAR, LEN, SRCR.VBR: the layer moves to fb at the next
/// vertical blank; vsync(t) waits for VBR to clear.
///
/// N6's LTDC numbers its formats differently (RGB565 = 4) and has per-layer
/// reload registers; left at reset (GRMSK 0) a layer follows SRCR as above.
///
/// shortcut: the pixel clock (PLLSAI R, PLL3 R) and the panel pins are the
/// application's; one layer, RGB565 only (hal::rgb888 is R,G,B in memory,
/// the LTDC's RGB888 B,G,R), no CLUT, colour keying, dithering or
/// interrupts. Add the second layer for overlays.
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup ltdc_v1
/// @{

/// A panel's timing, in pixel clocks and lines, as its datasheet gives it.
struct ltdc_timing {
  std::uint16_t width, height; ///< Active area.
  std::uint16_t hsync, hbp,
    hfp; ///< Horizontal sync width, back and front porch.
  std::uint16_t vsync, vbp,
    vfp;                      ///< Vertical sync height, back and front porch.
  bool hs_high       = false; ///< HSYNC active high.
  bool vs_high       = false; ///< VSYNC active high.
  bool de_high       = false; ///< DE active high.
  bool pclk_inverted = false; ///< Inverted pixel clock.
};

/// LTDC, layer 1.
/// @tparam G the instance (`mcu::ltdc`).
/// @tparam T the panel timing.
template <auto G, ltdc_timing T>
struct ltdc_v1 {
  using pixel                           = rgb565;
  static constexpr std::uint16_t width  = T.width;
  static constexpr std::uint16_t height = T.height;

  static constexpr bool n6 =
    detail::has_reg<"ltdc", "l1rcr", G>;                ///< The newer LTDC.
  static constexpr std::uint32_t format = n6 ? 4U : 2U; ///< RGB565.
  static constexpr std::uint32_t fetch_pad =
    std::string_view{mcu::config::mcu_family}.starts_with("h7") or n6 ? 7U : 3U;

  static constexpr std::uint32_t ltdcen = 1U, len = 1U, imr = 1U, vbr = 1U << 1;

  /// Timing, layer 1 set up (off until the first show), controller on.
  static void init() {
    enable_clock<G>();
    constexpr std::uint32_t ahbp = T.hsync + T.hbp - 1U,
                            avbp = T.vsync + T.vbp - 1U;
    set<"gcr">((T.hs_high ? 1U << 31 : 0U) | (T.vs_high ? 1U << 30 : 0U) |
               (T.de_high ? 1U << 29 : 0U) | (T.pclk_inverted ? 1U << 28 : 0U));
    set<"sscr">(std::uint32_t{T.hsync - 1U} << 16 | (T.vsync - 1U));
    set<"bpcr">(ahbp << 16 | avbp);
    set<"awcr">((ahbp + T.width) << 16 | (avbp + T.height));
    set<"twcr">((ahbp + T.width + T.hfp) << 16 | (avbp + T.height + T.vfp));
    set<"bccr">(0);
    set<"l1whpcr">((ahbp + T.width) << 16 | (ahbp + 1U));
    set<"l1wvpcr">((avbp + T.height) << 16 | (avbp + 1U));
    set<"l1pfcr">(format);
    set<"l1cacr">(255);
    set<"l1dccr">(0);
    set<"l1bfcr">(4U << 8 | 5U);
    set<"l1cfblr">(std::uint32_t{T.width * 2U} << 16 |
                   (T.width * 2U + fetch_pad));
    set<"l1cfblnr">(T.height);
    set<"l1cr">(0);
    set<"srcr">(imr);
    set<"gcr">(get<"gcr">() | ltdcen);
  }

  /// Layer 1 shows fb from the next vertical blank; fb holds width * height
  /// pixels, row by row (a smaller one is not shown).
  static void show(std::span<pixel const> fb) {
    if (fb.size() < std::size_t{width} * height) {
      return;
    }
    set<"l1cfbar">(
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(fb.data())));
    set<"l1cr">(len);
    set<"srcr">(vbr);
  }

  /// Waits for the reload show() asked for (at once if none is pending).
  /// @return Error::timeout: no vertical blank (pixel clock off?).
  static auto vsync(milliseconds) -> result<> {
    return detail::poll([] -> result<bool> {
      return (get<"srcr">() & vbr) == 0;
    });
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"ltdc", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"ltdc", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
