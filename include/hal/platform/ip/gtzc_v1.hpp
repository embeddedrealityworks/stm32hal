#pragma once

/// @defgroup gtzc_v1 gtzc_v1
/// @ingroup ip
/// GTZC TZSC: a peripheral's secure and privileged attributes (H5, L5, U3,
/// U5, WBA). The attribute is the TZSC SECCFGRn/PRIVCFGRn field named after
/// the peripheral ("usart2sec", "octospi1_regsec"), found at compile time
/// from the name given (`secure<"usart2">`): the peripheral need not be
/// enabled.
///
/// Secure attributes only take with TrustZone on (TZEN) and from the secure
/// side (the secure TZSC alias); without that the write is ignored, so each
/// call reads back and gives Error::denied when the bit did not stick.
/// Privileged attributes work with TrustZone off too.
///
/// shortcut: peripherals only; no MPCBB (SRAM block security), MPCWM
/// (external-memory watermarks), TZIC illegal-access flags or the lock;
/// add them with a secure/non-secure firmware split.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup gtzc_v1
/// @{

/// TZSC.
/// @tparam G the instance (`mcu::gtzc1_tzsc`, U5's `mcu::gtzc2_tzsc`).
template <auto G>
struct gtzc_v1 {
  /// Register R in this part's naming: L5 and U5 have a "tzsc_" prefix.
  template <stdx::ct_string R>
  static constexpr auto name = [] {
    if constexpr (detail::has_reg<"tzsc", R, G>) {
      return R;
    } else {
      return stdx::ct_string{"tzsc_"} + R;
    }
  }();

  /// Peripheral P (its name, "usart2") secure (true) or non-secure.
  /// @return Error::denied: not taken (TrustZone off, or written from the
  /// non-secure side).
  template <stdx::ct_string P>
  static auto secure(bool on) -> result<> {
    return put<"seccfgr", attr<P, "seccfgr", "sec">()>(on);
  }

  /// Peripheral P privileged-only (true) or open to unprivileged code.
  /// @return Error::denied: not taken (non-secure code on a secure peripheral).
  template <stdx::ct_string P>
  static auto privileged(bool on) -> result<> {
    return put<"privcfgr", attr<P, "privcfgr", "priv">()>(on);
  }

private:
  /// The register (1-3, 0: none) holding field F.
  template <stdx::ct_string R, stdx::ct_string F>
  static constexpr unsigned reg_of =
    detail::has_field<"tzsc", name<R + detail::num<1>>, F, G>   ? 1
    : detail::has_field<"tzsc", name<R + detail::num<2>>, F, G> ? 2
    : detail::has_field<"tzsc", name<R + detail::num<3>>, F, G> ? 3
                                                                : 0;

  template <unsigned N, stdx::ct_string F>
  struct where {
    static constexpr unsigned        n = N;
    static constexpr stdx::ct_string f = F;
  };

  /// P's field: "<name><S>", else "<name>_reg<S>" (OCTOSPI, FSMC, caches).
  template <stdx::ct_string P, stdx::ct_string R, stdx::ct_string S>
  static constexpr auto attr() {
    constexpr auto plain = P + S;
    constexpr auto reg   = P + stdx::ct_string{"_reg"} + S;
    if constexpr (reg_of<R, plain> != 0) {
      return where<reg_of<R, plain>, plain>{};
    } else {
      static_assert(reg_of<R, reg> != 0, "hal: this TZSC has no attribute for "
                                         "the peripheral (U5: try gtzc2_tzsc)");
      return where<reg_of<R, reg>, reg>{};
    }
  }

  template <stdx::ct_string R, auto W>
  static auto put(bool on) -> result<> {
    using w                     = decltype(W);
    constexpr auto          reg = name<R + detail::num<w::n>>;
    constexpr std::uint32_t m   = detail::field_mask<"tzsc", reg, w::f, G>;
    auto const              v   = detail::get_reg<"tzsc", reg>(G);
    detail::set_reg<"tzsc", reg>(G, on ? v | m : v & ~m);
    if (((detail::get_reg<"tzsc", reg>(G) & m) != 0) != on) {
      return std::unexpected(Error::denied);
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
