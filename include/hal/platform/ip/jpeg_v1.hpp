#pragma once

/// @defgroup jpeg_v1 jpeg_v1
/// @ingroup ip
/// JPEG codec, decoding, polled, after ST's HAL (HAL_JPEG_Init, _Decode,
/// _GetInfo): JCEN, FIFOs flushed, flags cleared, CONFR1 DE and HDR (the
/// header parsed by the codec, its tables loaded from the stream), START;
/// the file fed word by word to DIR while the input FIFO is not full (the
/// last word padded with zeros), DOR drained while the output FIFO is not
/// empty, done at EOCF with the output FIFO empty. The image's size, colour
/// space and sampling are read from CONFR1/3/4-6 afterwards.
///
/// The output is the codec's MCU stream: 8x8 blocks of 64 bytes, per MCU
/// the Y blocks (1, 2 or 4) then Cb and Cr (none for grey). jpeg_rgb565()
/// turns it into pixels (JFIF YCbCr to RGB in 16-bit fixed point).
///
/// shortcut: decoding only (no encoder Huffman/quantisation tables), polled
/// (no DMA/MDMA or interrupts), the whole output in one buffer, streams that
/// carry their own Huffman tables (not header-less Motion-JPEG frames), and
/// jpeg_rgb565 for grey, 4:4:4, 4:2:2 and 4:2:0 YCbCr only (no CMYK).
#include <hal/display.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup jpeg_v1
/// @{

/// What the codec found in the header.
struct jpeg_info {
  std::uint16_t width   = 0; ///< Pixels.
  std::uint16_t height  = 0; ///< Pixels.
  std::uint8_t  colours = 1; ///< Components: 1 grey, 3 YCbCr, 4 CMYK.
  std::uint8_t  mcu_w   = 8; ///< MCU width: 8, or 16 with 4:2:2 and 4:2:0.
  std::uint8_t  mcu_h   = 8; ///< MCU height: 8, or 16 with 4:2:0.
  std::size_t   bytes   = 0; ///< MCU stream bytes written.
};

/// JPEG codec.
/// @tparam G the instance (`mcu::jpeg`).
template <auto G>
struct jpeg_v1 {
  static constexpr std::uint32_t jcen = 1U, iff = 1U << 13, off = 1U << 14;
  static constexpr std::uint32_t ifnff = 1U << 2, oftf = 1U << 3,
                                 ofnef = 1U << 4, eocf = 1U << 5,
                                 hpdf = 1U << 6;
  static constexpr std::uint32_t de = 1U << 3, hdr = 1U << 8;

  /// Decodes the JPEG file `in` into its MCU stream in `out`.
  /// @return the header's values and the bytes written; Error::overrun: out
  ///   too small; Error::timeout: the codec stopped (no end of image);
  ///   Error::denied: a two-component image.
  static auto decode(std::span<std::byte const> in, std::span<std::byte> out)
    -> result<jpeg_info> {
    clock();
    set<"cr">(jcen);
    set<"confr0">(0);
    set<"cr">(jcen | iff | off);
    set<"cfr">(eocf | hpdf);
    set<"confr1">(de | hdr);
    set<"confr0">(1); // START
    std::size_t i = 0, o = 0;
    for (std::uint32_t idle = 0;;) {
      auto const sr       = get<"sr">();
      bool       progress = false;
      if (i < in.size() and (sr & ifnff) != 0) {
        std::uint32_t w = 0;
        for (std::size_t k = 0; k < 4 and i + k < in.size(); ++k) {
          w |= std::uint32_t{std::to_integer<std::uint8_t>(in[i + k])}
               << (8 * k);
        }
        set<"dir">(w);
        i        += 4;
        progress  = true;
      }
      if ((sr & ofnef) != 0) {
        if (o + 4 > out.size()) {
          stop();
          return std::unexpected(Error::overrun);
        }
        auto const w = get<"dor">();
        for (std::size_t k = 0; k < 4; ++k) {
          out[o + k] = static_cast<std::byte>(w >> (8 * k));
        }
        o        += 4;
        progress  = true;
      }
      if ((get<"sr">() & (eocf | oftf | ofnef)) == eocf) {
        break;
      }
      idle = progress ? 0 : idle + 1;
      if (idle > detail::poll_limit) {
        stop();
        return std::unexpected(Error::timeout);
      }
    }
    stop();
    return info(o);
  }

private:
  template <auto R = mcu::rcc> // dependent, so another family's branch is not
                               // compiled
  static void clock() {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } else if constexpr (detail::has_field<"rcc", "ahb3enr", "jpgdecen",
                                           R>) { // H7's name for it
      detail::set_reg<"rcc", "ahb3enr">(
        R, detail::get_reg<"rcc", "ahb3enr">(R) |
             detail::field_mask<"rcc", "ahb3enr", "jpgdecen", R>);
    } else {
      // F7: the part data lacks AHB2ENR.JPEGEN; CMSIS has it at bit 1.
      static_assert(std::string_view{mcu::config::mcu_family} == "f7",
                    "hal: no JPEG clock enable");
      detail::set_reg<"rcc", "ahb2enr">(
        R, detail::get_reg<"rcc", "ahb2enr">(R) | 1U << 1);
    }
  }

  static void stop() {
    set<"confr0">(0);
    set<"cfr">(eocf | hpdf);
  }

  static auto info(std::size_t bytes) -> result<jpeg_info> {
    auto const c1 = get<"confr1">();
    jpeg_info  r{.width   = static_cast<std::uint16_t>(get<"confr3">() >> 16),
                 .height  = static_cast<std::uint16_t>(c1 >> 16),
                 .colours = static_cast<std::uint8_t>((c1 & 3U) + 1U),
                 .bytes   = bytes};
    if (r.colours == 2) {
      return std::unexpected(Error::denied);
    }
    if (r.colours > 1) {
      // Y's blocks per MCU, less one (HAL_JPEG_GetInfo): 0 4:4:4, 1 4:2:2, 3
      // 4:2:0.
      auto const nb = (y_conf() >> 4) & 0xFU;
      r.mcu_w       = nb == 1 or nb == 3 ? 16 : 8;
      r.mcu_h       = nb == 3 ? 16 : 8;
    }
    return r;
  }

  static auto y_conf() -> std::uint32_t {
    if constexpr (detail::has_reg<"jpeg", "confr4", G>) {
      return get<"confr4">();
    } else {
      return get<"confrn1">(); // H7's name for it
    }
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"jpeg", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"jpeg", R>(G);
  }
};

/// The MCU stream of `i` as pixels in dst, clipped to it.
/// @return Error::denied: CMYK, or mcus shorter than the image needs.
inline auto jpeg_rgb565(jpeg_info const           &i,
                        std::span<std::byte const> mcus,
                        surface<rgb565>            dst) -> result<> {
  if (i.colours > 3) {
    return std::unexpected(Error::denied);
  }
  std::size_t const ny     = (i.mcu_w / 8U) * (i.mcu_h / 8U),
                    per    = 64U * (i.colours == 1 ? 1U : ny + 2U);
  std::size_t const across = (i.width + i.mcu_w - 1U) / i.mcu_w,
                    down   = (i.height + i.mcu_h - 1U) / i.mcu_h;
  if (mcus.size() < across * down * per) {
    return std::unexpected(Error::denied);
  }
  auto const at = [&](std::size_t m, std::size_t blk, std::size_t x,
                      std::size_t y) {
    return std::int32_t{
      std::to_integer<std::uint8_t>(mcus[m * per + blk * 64U + y * 8U + x])};
  };
  auto const clamp = [](std::int32_t v) {
    return static_cast<std::uint8_t>(std::clamp(v, 0, 255));
  };
  std::size_t const w = std::min<std::size_t>(i.width, dst.width),
                    h = std::min<std::size_t>(i.height, dst.height);
  for (std::size_t py = 0; py < h; ++py) {
    for (std::size_t px = 0; px < w; ++px) {
      std::size_t const  m = (py / i.mcu_h) * across + px / i.mcu_w,
                         x = px % i.mcu_w, y = py % i.mcu_h;
      std::int32_t const Y =
        at(m, (y / 8U) * (i.mcu_w / 8U) + x / 8U, x % 8U, y % 8U);
      rgb565 c = rgb565::from(clamp(Y), clamp(Y), clamp(Y));
      if (i.colours == 3) {
        std::size_t const  cx = x * 8U / i.mcu_w,
                           cy = y * 8U /
                                i.mcu_h; // chroma subsampled across the MCU
        std::int32_t const cb = at(m, ny, cx, cy) - 128,
                           cr = at(m, ny + 1U, cx, cy) - 128;
        // JFIF: 1.402, 0.344136, 0.714136, 1.772 in 16.16.
        c = rgb565::from(clamp(Y + ((91881 * cr) >> 16)),
                         clamp(Y - ((22554 * cb + 46802 * cr) >> 16)),
                         clamp(Y + ((116'130 * cb) >> 16)));
      }
      dst.data[py * dst.stride + px] = c;
    }
  }
  return {};
}

/// @}
} // namespace erworks::hal::ip
