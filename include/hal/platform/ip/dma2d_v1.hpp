#pragma once

/// @defgroup dma2d_v1 dma2d_v1
/// @ingroup ip
/// DMA2D as a hal::blitter on RGB565 surfaces, polled, after ST's HAL
/// (HAL_DMA2D_Init, _Start, _BlendingStart):
///
/// - fill: register to memory (MODE 3), OCOLR the colour.
/// - copy: memory to memory (MODE 0), the source as foreground.
/// - blend: memory to memory with blending (MODE 2): the source as
///   foreground with its alpha replaced by `alpha` (AM 1), the destination
///   as background and output.
///
/// Each: OPFCCR RGB565, OMAR at the destination pixel, OOR/FGOR/BGOR the
/// strides minus the width, NLR width and rows, START; done when START
/// clears, TEIF or CEIF an error. A rectangle outside either surface is
/// refused before anything moves.
///
/// shortcut: RGB565 only, polled, no CLUT, format conversion, line-watermark
/// interrupt or N6's extra stages. On F7/H7 with the D-cache on, clean what
/// the CPU drew and invalidate what DMA2D wrote (or keep frame buffers
/// non-cacheable).
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup dma2d_v1
/// @{

/// DMA2D.
/// @tparam G the instance (`mcu::dma2d`).
template <auto G>
struct dma2d_v1 {
  using pixel = rgb565;

  static constexpr std::uint32_t start = 1U, m2m = 0U, m2m_blend = 2U << 16,
                                 r2m = 3U << 16, rgb565_cm = 2U;
  static constexpr std::uint32_t teif = 1U, tcif = 1U << 1, ceif = 1U << 5;

  /// r of dst in colour c.
  /// @return Error::denied: r outside dst; Error::bus: a DMA2D error;
  /// Error::timeout.
  static auto fill(surface<pixel> dst, rect r, pixel c, milliseconds)
    -> result<> {
    if (not inside(dst, r)) {
      return std::unexpected(Error::denied);
    }
    if (r.width == 0 or r.height == 0) {
      return {};
    }
    clock();
    set<"cr">(r2m);
    set<"opfccr">(rgb565_cm);
    if constexpr (detail::has_reg<"dma2d", "ocolr", G>) {
      set<"ocolr">(c.v);
    } else {
      set<"ocolr_rgb565">(c.v);
    }
    out(dst, {r.x, r.y}, r);
    return run();
  }

  /// r of src to dst, its top left at `at`.
  /// @return Error::denied: outside either surface; Error::bus; Error::timeout.
  static auto
    copy(surface<pixel> src, rect r, surface<pixel> dst, point at, milliseconds)
      -> result<> {
    if (not inside(src, r) or
        not inside(dst, {at.x, at.y, r.width, r.height})) {
      return std::unexpected(Error::denied);
    }
    if (r.width == 0 or r.height == 0) {
      return {};
    }
    clock();
    set<"cr">(m2m);
    layer<"fg">(src, r, rgb565_cm);
    set<"opfccr">(rgb565_cm);
    out(dst, at, r);
    return run();
  }

  /// r of src over dst at `at`, src weighted alpha/255 and dst the rest.
  /// @return Error::denied: outside either surface; Error::bus; Error::timeout.
  static auto blend(surface<pixel> src,
                    rect           r,
                    surface<pixel> dst,
                    point          at,
                    std::uint8_t   alpha,
                    milliseconds) -> result<> {
    rect const d{at.x, at.y, r.width, r.height};
    if (not inside(src, r) or not inside(dst, d)) {
      return std::unexpected(Error::denied);
    }
    if (r.width == 0 or r.height == 0) {
      return {};
    }
    clock();
    set<"cr">(m2m_blend);
    layer<"fg">(src, r,
                rgb565_cm | 1U << 16 |
                  std::uint32_t{alpha} << 24); // AM 1: replace alpha
    layer<"bg">(dst, d, rgb565_cm);
    set<"opfccr">(rgb565_cm);
    out(dst, at, r);
    return run();
  }

private:
  static void clock() {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } else {
      // F429/F439: the part data lacks AHB1ENR.DMA2DEN; RM0090 has it at
      // bit 23.
      static_assert(std::string_view{mcu::config::mcu_family} == "f4",
                    "hal: no DMA2D clock enable");
      detail::set_reg<"rcc", "ahb1enr">(
        mcu::rcc, detail::get_reg<"rcc", "ahb1enr">(mcu::rcc) | 1U << 23);
    }
  }

  static constexpr auto inside(surface<pixel> const &s, rect r) -> bool {
    return s.data != nullptr and r.x >= 0 and r.y >= 0 and
           r.x + r.width <= s.width and r.y + r.height <= s.height and
           s.width <= s.stride;
  }

  static auto addr(surface<pixel> const &s, std::int16_t x, std::int16_t y)
    -> std::uint32_t {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(
      s.data + static_cast<std::size_t>(y) * s.stride +
      static_cast<std::size_t>(x)));
  }

  template <stdx::ct_string L>
  static void layer(surface<pixel> const &s, rect r, std::uint32_t pfccr) {
    set<L + stdx::ct_string{"mar"}>(addr(s, r.x, r.y));
    set<L + stdx::ct_string{"or"}>(s.stride - r.width);
    set<L + stdx::ct_string{"pfccr"}>(pfccr);
  }

  static void out(surface<pixel> const &dst, point at, rect r) {
    set<"omar">(addr(dst, at.x, at.y));
    set<"oor">(dst.stride - r.width);
    set<"nlr">(std::uint32_t{r.width} << 16 | r.height);
  }

  static auto run() -> result<> {
    set<"ifcr">(teif | tcif | ceif);
    set<"cr">(get<"cr">() | start);
    auto const r   = detail::poll([] -> result<bool> {
      return (get<"cr">() & start) == 0;
    });
    auto const isr = get<"isr">();
    set<"ifcr">(teif | tcif | ceif);
    if (not r) {
      set<"cr">(get<"cr">() | 1U << 2); // ABORT
      return r;
    }
    if ((isr & (teif | ceif)) != 0) {
      return std::unexpected(Error::bus);
    }
    return {};
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"dma2d", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"dma2d", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
