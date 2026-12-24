#pragma once

/// @defgroup gfxmmu_v1 gfxmmu_v1
/// @ingroup ip
/// GFXMMU, after ST's HAL (HAL_GFXMMU_Init, _ConfigLutLine, _ModifyBuffers):
/// up to four virtual frame buffers of 1024 lines, 4096 bytes (256 blocks of
/// 16 bytes) apart, whose visible blocks are packed one line after another in
/// physical memory, as for a round display.
///
/// - init(lines): CR 256 blocks per line, 16-byte blocks (ATE on the newer
///   unit: H7R/S, N6), DVR, and the LUT: line y enabled with its first and
///   last visible block, LO the offset of its block 0 in the packed buffer
///   (bytes on L4/U5, blocks on H7R/S/N6); lines past the span off.
/// - buffer(n, physical): BxCR.
/// - address(n): where virtual buffer n reads and writes.
///
/// shortcut: 256 blocks of 16 bytes only (no 192-block mode, no 12-byte
/// blocks or packing), non-secure alias only, no cache/prefetch (U5), no
/// interrupts. LTDC must be given the 4096-byte pitch to scan the virtual
/// buffer: ltdc_v1 uses width * 2, so pair it with DMA2D (stride 2048) only.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup gfxmmu_v1
/// @{

/// One virtual line's visible blocks (16 bytes each), first to last inclusive.
struct gfxmmu_line {
  std::uint8_t first;
  std::uint8_t last;
};

/// GFXMMU.
/// @tparam G the instance (`mcu::gfxmmu`).
/// @tparam Mem LUT access (mapped_words on the chip).
template <auto G, typename Mem = mapped_words>
struct gfxmmu_v1 {
  /// The newer unit (H7R/S, N6): address translation enable, LO in blocks.
  static constexpr bool newer = detail::has_field<"gfxmmu", "cr", "ate", G>;
  static constexpr std::uint32_t  block = 16, line_bytes = 4096,
                                  lines_max = 1024;
  static constexpr std::uintptr_t virtual_base =
    newer ? 0x2500'0000U
          : 0x2400'0000U; // CMSIS GFXMMU_VIRTUAL_BUFFER0_BASE(_NS)

  /// Where virtual buffer n (0-3) is read and written.
  static constexpr auto address(unsigned n) -> std::uintptr_t {
    return virtual_base + n * 0x40'0000U;
  }

  /// Physical bytes the packed lines take.
  static constexpr auto bytes(std::span<gfxmmu_line const> lines)
    -> std::size_t {
    std::size_t n = 0;
    for (auto const l : lines) {
      n += (l.last - l.first + 1U) * block;
    }
    return n;
  }

  /// Translation for every buffer: line y shows blocks lines[y].first-last;
  /// reads outside them (and past the span) return `fill`.
  /// @return Error::denied: more than 1024 lines, or a line with first > last.
  static auto init(std::span<gfxmmu_line const> lines, std::uint32_t fill = 0)
    -> result<> {
    if (lines.size() > lines_max) {
      return std::unexpected(Error::denied);
    }
    for (auto const l : lines) {
      if (l.first > l.last) {
        return std::unexpected(Error::denied);
      }
    }
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    if constexpr (newer) {
      set<"cr">(detail::field_mask<"gfxmmu", "cr", "ate", G>);
    } else {
      set<"cr">(0);
    }
    set<"dvr">(fill);
    std::int32_t used = 0; // blocks already packed
    for (std::uint32_t y = 0; y < lines_max; ++y) {
      std::uint32_t lo = 0, en = 0;
      if (y < lines.size()) {
        auto const l   = lines[y];
        auto const off = used - std::int32_t{l.first};
        lo    = newer ? static_cast<std::uint32_t>(off) & 0x3FFFFU
                      : static_cast<std::uint32_t>(off * std::int32_t{block}) &
                          0x3F'FFF0U;
        en    = 1U | std::uint32_t{l.first} << 8 | std::uint32_t{l.last} << 16;
        used += l.last - l.first + 1;
      }
      Mem::store(lut + 8U * y, en);
      Mem::store(lut + 8U * y + 4U, lo);
    }
    return {};
  }

  /// Virtual buffer n's lines packed from `physical`.
  /// @return Error::denied: n > 3 or physical not 16-byte aligned.
  static auto buffer(unsigned n, void const *physical) -> result<> {
    auto const a = reinterpret_cast<std::uintptr_t>(physical);
    if (n > 3 or a % block != 0) {
      return std::unexpected(Error::denied);
    }
    auto const v = static_cast<std::uint32_t>(a);
    switch (n) {
    case 0:
      set<"b0cr">(v);
      break;
    case 1:
      set<"b1cr">(v);
      break;
    case 2:
      set<"b2cr">(v);
      break;
    default:
      set<"b3cr">(v);
      break;
    }
    return {};
  }

private:
  static constexpr std::uintptr_t lut =
    detail::reg_address<"gfxmmu", "cr">(G) + 0x1000U;

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"gfxmmu", R>(G, v);
  }
};

/// @}
} // namespace erworks::hal::ip
