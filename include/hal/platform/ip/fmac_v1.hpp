#pragma once

/// @defgroup fmac_v1 fmac_v1
/// @ingroup ip
/// FMAC (G4, H5, H7, U5) as a FIR hal::filter_unit, q1.15, polled: load()
/// puts the N taps (1 to 120) in X2 at 0, and sets X1 (N + 8 at N) and Y (8
/// after X1); run() resets the pointers, preloads X1 with N - 1 zeros (so
/// out[i] comes from in[0..i]), starts the FIR (gain 0) and feeds X1 while
/// it has room, reading Y as it fills, then stops.
///
/// shortcut: FIR only (no IIR), no DMA, interrupts, gain or clipping
/// (CLIPEN off: overflow wraps), state not kept between runs. Add them with
/// the first app.
#include <hal/error.hpp>
#include <hal/math.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup fmac_v1
/// @{

/// FMAC as a FIR filter.
/// @tparam G the instance (`mcu::fmac`).
template <auto G>
struct fmac_v1 {
  static_assert(detail::has_reg<"fmac", "param", G>, "hal: not an FMAC");

  static constexpr std::size_t   max_taps = 120; ///< 2N + 16 of the 256 words.
  static constexpr std::uint32_t start = 1U << 31, reset = 1U << 16,
                                 x1full = 1U << 1, yempty = 1U;
  static constexpr std::uint32_t load_x1 = 1, load_x2 = 2,
                                 fir = 8; ///< PARAM.FUNC

  /// The taps into X2, the buffers laid out.
  /// @return Error::denied for no taps or more than max_taps.
  static auto load(std::span<std::int16_t const> taps) -> result<> {
    if (taps.empty() or taps.size() > max_taps) {
      return std::unexpected(Error::denied);
    }
    enable_clock<G>();
    n = static_cast<std::uint32_t>(taps.size());
    set<"cr">(reset);
    set<"x2bufcfg">(n << 8);                 // X2 at 0, N
    set<"x1bufcfg">((n + 8) << 8 | n);       // X1 at N, N + 8, FULL_WM 0
    set<"ybufcfg">(8U << 8 | (2 * n + 8));   // Y after X1, 8, EMPTY_WM 0
    set<"param">(start | load_x2 << 24 | n); // P = N taps, Q = 0
    for (auto t : taps) {
      put(t);
    }
    return {};
  }

  /// out[i] = sum of taps[k] x in[i - k] (in before 0: zero).
  /// @return Error::denied for sizes that differ or no load(), Error::timeout.
  static auto run(std::span<std::int16_t const> in,
                  std::span<std::int16_t>       out,
                  milliseconds) -> result<> {
    if (n == 0 or in.size() != out.size()) {
      return std::unexpected(Error::denied);
    }
    set<"cr">(reset);
    if (n > 1) {
      set<"param">(start | load_x1 << 24 | (n - 1));
      for (std::uint32_t i = 0; i + 1 < n; ++i) {
        put(0);
      }
    }
    set<"param">(start | fir << 24 | n); // R (gain) 0
    std::size_t w = 0, r = 0;
    auto const  done = detail::poll([&] -> result<bool> {
      auto const sr = get<"sr">();
      if (w < in.size() and (sr & x1full) == 0) {
        put(in[w++]);
      }
      if ((sr & yempty) == 0) {
        out[r++] = static_cast<std::int16_t>(get<"rdata">());
      }
      return r == out.size();
    });
    set<"cr">(reset); // START off
    return done;
  }

private:
  static inline std::uint32_t n = 0; ///< Taps loaded.

  static void put(std::int16_t v) {
    set<"wdata">(static_cast<std::uint16_t>(v));
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"fmac", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"fmac", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
