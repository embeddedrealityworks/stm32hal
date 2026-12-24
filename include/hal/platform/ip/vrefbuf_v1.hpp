#pragma once

/// @defgroup vrefbuf_v1 vrefbuf_v1
/// @ingroup ip
/// VREFBUF (G0, G4, H5, H7, L4, L5, N6, U0, U3, U5, WB, WL) as a
/// hal::voltage_reference: CSR's ENVR on and HIZ off drive VREF+ at the VRS
/// scale (1 to 3 bits, the voltages per family in the reference manual);
/// VRR says ready. CSR is csr or vrefbuf_csr; WB's sits in SYSCFG.
///
/// shortcut: factory trim (CCR) kept; no hold mode (ENVR and HIZ both set).
/// Add a config field when an app needs one.
#include <hal/analog.hpp>
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <bit>
#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup vrefbuf_v1
/// @{

/// VREFBUF.
/// @tparam G the instance (`mcu::vrefbuf`, `mcu::syscfg_vrefbuf` on WB).
/// @tparam C its settings.
template <auto G, vref_config C = {}>
struct vrefbuf_v1 {
  /// CSR, vrefbuf_csr on WB.
  static constexpr auto csr = [] {
    if constexpr (detail::has_reg<"vrefbuf", "vrefbuf_csr", G>) {
      return stdx::ct_string{"vrefbuf_csr"};
    } else {
      return stdx::ct_string{"csr"};
    }
  }();
  static_assert(detail::has_field<"vrefbuf", csr, "envr", G>,
                "hal: not a VREFBUF instance");

  template <stdx::ct_string F>
  static constexpr auto mask = detail::field_mask<"vrefbuf", csr, F, G>;
  static_assert(((std::uint32_t{C.scale} << std::countr_zero(mask<"vrs">)) &
                 ~mask<"vrs">) == 0,
                "hal: VRS scale out of this part's range");

  /// Clock, then VREF+ driven at the scale; Error::timeout if VRR never sets
  /// (no capacitor on VREF+, or VDDA too low for the scale).
  static auto init() -> result<> {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>(); // WB: SYSCFG always clocked
    }
    set(std::uint32_t{C.scale} << std::countr_zero(mask<"vrs">) | mask<"envr">);
    return detail::poll([] -> result<bool> {
      return (get() & mask<"vrr">) != 0;
    });
  }

  /// Buffer off, VREF+ high impedance: an external reference drives it.
  static void off() {
    set(mask<"hiz">);
  }

private:
  static void set(std::uint32_t v) {
    detail::set_reg<"vrefbuf", csr>(G, v);
  }

  static auto get() -> std::uint32_t {
    return detail::get_reg<"vrefbuf", csr>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
