#pragma once

/// @defgroup rng_v1 rng_v1
/// @ingroup ip
/// RNG (every family with one but WB0x and WL3x) as a hal::random_source: RNGEN
/// on with the reset configuration (on U5, H5, L5, WL, N6 the reset CONFIGx and
/// NISTC); next() waits for DRDY and reads DR. A seed or clock error returns
/// Error::bus; a seed error also restarts the conditioning (CONDRST where CR
/// has it, else RNGEN off and on), so a later next() goes on.
///
/// The RNG kernel clock (48 MHz domain: CK48, HSI48 or PLLQ) is the clock
/// tree's; a missing one shows as the clock error (CECS).
///
/// shortcut: no interrupt, no CONFIGx other than reset; the first word after
/// a seed error is not dropped. Add them with the first app that needs them.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/rng.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup rng_v1
/// @{

/// RNG.
/// @tparam G the instance (`mcu::rng`).
template <auto G>
struct rng_v1 {
  static_assert(
    detail::has_field<"rng", "cr", "rngen", G>,
    "hal: not an RNG with CR.RNGEN (WB0x's and WL3x's are another IP)");

  static constexpr bool condrst = detail::has_field<"rng", "cr", "condrst", G>;
  static constexpr std::uint32_t rngen = 1U << 2;
  static constexpr std::uint32_t drdy = 1U << 0, cecs = 1U << 1, secs = 1U << 2,
                                 seis = 1U << 6;

  /// Clock and generator on.
  static void init() {
    enable_clock<G>();
    set<"cr">(get<"cr">() | rngen);
  }

  /// The next random word.
  /// @return the word, Error::bus on a seed or clock error, Error::timeout.
  static auto next(milliseconds) -> result<std::uint32_t> {
    std::uint32_t sr = 0;
    auto const    r  = detail::poll([&] -> result<bool> {
      sr = get<"sr">();
      return (sr & (drdy | cecs | secs)) != 0;
    });
    if (!r) {
      return std::unexpected(r.error());
    }
    if ((sr & secs) != 0) {
      recover();
      return std::unexpected(Error::bus);
    }
    if ((sr & cecs) != 0) {
      return std::unexpected(Error::bus);
    }
    return get<"dr">();
  }

private:
  /// After a seed error: SEIS cleared, the conditioning restarted.
  static void recover() {
    set<"sr">(get<"sr">() & ~seis);
    auto const cr = get<"cr">();
    if constexpr (condrst) {
      set<"cr">(cr | 1U << 30);
      set<"cr">(cr & ~(1U << 30));
    } else {
      set<"cr">(cr & ~rngen);
      set<"cr">(cr | rngen);
    }
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"rng", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"rng", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
