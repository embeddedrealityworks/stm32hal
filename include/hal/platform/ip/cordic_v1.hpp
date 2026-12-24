#pragma once

/// @defgroup cordic_v1 cordic_v1
/// @ingroup ip
/// CORDIC (G4, H5, H7, U5) as a hal::cordic_unit: q1.31 arguments and
/// results (ARGSIZE, RESSIZE 0), precision 6 (24 iterations, about 2^-19),
/// in zero-overhead mode: CSR, the arguments to WDATA, the results read from
/// RDATA, which stalls the bus until they are ready.
///
/// sqrt() takes 0.75 to 1 at SCALE 1 (the argument halved, the result
/// doubled), the rest at SCALE 0; below 0.027 it is inaccurate, negatives
/// give 0.
///
/// shortcut: no DMA, interrupts, 16-bit packing or the other functions
/// (cos/sin alone, modulus, hyperbolic, ln). Add them with the first app.
#include <hal/math.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup cordic_v1
/// @{

/// CORDIC.
/// @tparam G the instance (`mcu::cordic`).
template <auto G>
struct cordic_v1 {
  static_assert(detail::has_reg<"cordic", "csr", G>, "hal: not a CORDIC");

  /// CSR for FUNC, SCALE, two arguments (NARGS) and nres results.
  static constexpr auto
    csr(std::uint32_t func, std::uint32_t scale, bool two_args, bool two_res)
      -> std::uint32_t {
    return (two_args ? 1U << 20 : 0U) | (two_res ? 1U << 19 : 0U) | scale << 8 |
           6U << 4 | func;
  }

  /// Clock on.
  static void init() {
    enable_clock<G>();
  }

  /// {sin, cos} of angle (q1.31 of pi), modulus 1.
  static auto sin_cos(std::int32_t angle) -> std::array<std::int32_t, 2> {
    put(csr(1, 0, true, true)); // SINE: RES1 sin, RES2 cos
    write(angle);
    write(0x7FFF'FFFF); // modulus 1
    auto const s = read();
    return {s, read()};
  }

  /// atan2(y, x), q1.31 of pi.
  static auto atan2(std::int32_t y, std::int32_t x) -> std::int32_t {
    put(csr(2, 0, true, false)); // PHASE: ARG1 x, ARG2 y
    write(x);
    write(y);
    return read();
  }

  /// The square root of v (q1.31, 0 to 1).
  static auto sqrt(std::int32_t v) -> std::int32_t {
    if (v <= 0) {
      return 0;
    }
    if (v < 0x6000'0000) { // < 0.75
      put(csr(9, 0, false, false));
      write(v);
      return read();
    }
    put(csr(9, 1, false, false));
    write(v / 2);
    auto const r = static_cast<std::int64_t>(read()) * 2;
    return r > 0x7FFF'FFFF ? 0x7FFF'FFFF : static_cast<std::int32_t>(r);
  }

private:
  static void put(std::uint32_t v) {
    detail::set_reg<"cordic", "csr">(G, v);
  }

  static void write(std::int32_t v) {
    detail::set_reg<"cordic", "wdata">(G, static_cast<std::uint32_t>(v));
  }

  static auto read() -> std::int32_t {
    return static_cast<std::int32_t>(detail::get_reg<"cordic", "rdata">(G));
  }
};

/// @}
} // namespace erworks::hal::ip
