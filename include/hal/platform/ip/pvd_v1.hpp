#pragma once

/// @defgroup pvd_v1 pvd_v1
/// @ingroup ip
/// The supply voltage detector (PVDE, PLS and PVDO in PWR's CR/CSR,
/// CR1/CSR1, CR2/SR2 or VMCR/VMSR), on EXTI line 16: PVDO rises when VDD falls
/// under the level.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/exti.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/power.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup pvd_v1
/// @{

/// Supply monitor settings.
struct pvd_config {
  /// 0 to 7, the lowest to the highest: the datasheet's VPVD0 to VPVD7 (F4:
  /// 2.0 V to 2.9 V, F1: 2.2 V to 2.9 V). On G0, G4, H5, H7, L0, L1, L4 and L5
  /// level 7 compares the PVD_IN pin instead.
  std::uint8_t level = 6;
};

namespace ip {
  /// PVD v1: a hal::supply_monitor.
  /// @tparam G the instance (`mcu::pwr`).
  /// @tparam C its level.
  template <auto G, pvd_config C>
  struct pvd_v1 {
    static_assert(C.level <= 7, "hal: the PVD's level is 0 to 7");

    /// PWR's register with one of these fields, the first of the names.
    template <stdx::ct_string F, stdx::ct_string R, stdx::ct_string... Rs>
    static constexpr auto reg_with() {
      if constexpr (detail::has_field<"pwr", R, F, G>) {
        return R;
      } else if constexpr (sizeof...(Rs) != 0) {
        return reg_with<F, Rs...>();
      } else {
        static_assert(sizeof...(Rs) != 0,
                      "hal: this part has no supply voltage detector (PVD)");
      }
    }

    static constexpr auto cr =
      reg_with<"pvde", "cr", "cr1", "cr2", "vmcr">(); ///< PVDE, PLS.
    static constexpr auto sr =
      reg_with<"pvdo", "csr", "csr1", "sr1", "sr2", "vmsr">(); ///< PVDO.
    static constexpr std::uint32_t line = 1U << 16;            ///< EXTI.

    /// Its level, on, and its EXTI line, which also wakes stop mode. A supply
    /// already low makes no edge: see low().
    static void enable() {
      using detail::value;
      if constexpr (detail::has_enable<G>) {
        enable_clock<G>();
      }
      if constexpr (detail::has_field<"pwr", cr, "pls", G>) {
        detail::set<"pwr", cr>(G, value<"pls">{C.level});
      } else if constexpr (detail::has_field<"pwr", cr, "pvdls", G>) { // G4
        detail::set<"pwr", cr>(G, value<"pvdls">{C.level});
      } else { // G0
        detail::set<"pwr", cr>(G, value<"pvdrt">{C.level},
                               value<"pvdft">{C.level});
      }
      detail::set<"pwr", cr>(G, value<"pvde">{1});
      detail::exti_rising(line);
    }

    /// Off, its line masked.
    static void disable() {
      auto const imr =
        detail::get_reg<"exti", detail::exti_reg<"imr">>(mcu::exti);
      detail::set_reg<"exti", detail::exti_reg<"imr">>(mcu::exti, imr & ~line);
      detail::set<"pwr", cr>(G, detail::value<"pvde">{0});
    }

    /// The supply is under the level now.
    static auto low() -> bool {
      return detail::get<"pwr", sr, "pvdo">(G) != 0;
    }

    /// Whether it fell under the level since the last call.
    static auto take() -> bool {
      constexpr auto pending = [] {
        if constexpr (detail::split_pending) {
          return stdx::ct_string{"rpr1"};
        } else {
          return detail::exti_reg<"pr">;
        }
      }();
      if ((detail::get_reg<"exti", pending>(mcu::exti) & line) == 0U) {
        return false;
      }
      detail::exti_clear(line);
      return true;
    }

    static constexpr irq_num_t number = device_irq<"pvd">; ///< Its exception.
  };
} // namespace ip

/// @}
} // namespace erworks::hal
