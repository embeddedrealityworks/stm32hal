#pragma once

/// @defgroup opamp_v1 opamp_v1
/// @ingroup ip
/// OPAMPx as a hal::analog_opamp, found by name on each layout:
/// - VM_SEL picks the mode (F3, G4, H5, H7): 3 follower, 2 PGA, 0 the VINM0
///   pin; PGA_GAIN's low bits 0 to 3 give x2 to x16, non-inverting.
/// - OPAMODE picks it (L4, L5, U0, U3, U5): 3 follower, 2 PGA, 0 standalone;
///   VM_SEL 2 (not connected) in follower and PGA where it is two bits wide.
/// - L1: OPAxPD powers the op-amp up; its pins are fixed, no PGA or follower.
/// VP_SEL takes the plus selection. Factory trimming stays (USERTRIM 0).
///
/// shortcut: no user trimming or calibration, high-speed or low-power mode,
/// timer-controlled mux (F3 TCM_EN) or PGA with the minus pin for filtering;
/// gains x32 and x64 (G4) are refused. Add them as config fields when needed.
#include <hal/analog.hpp>
#include <hal/platform/detail/names.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <bit>
#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup opamp_v1
/// @{

/// Op-amp N of instance G.
/// @tparam G the instance (`mcu::opamp`, `mcu::opamp1` on H5,
/// `mcu::syscfg_comp_opamp` on F3).
/// @tparam N the op-amp, from 1.
/// @tparam C its settings.
template <auto G, unsigned N, opamp_config C = {}>
struct opamp_v1 {
  static constexpr auto n = detail::num<N>;

  template <stdx::ct_string F, stdx::ct_string R>
  static constexpr bool has_in = detail::has_field<"opamp", R, F, G>;

  // L1's shared CSR: OPAxPD per op-amp.
  static constexpr auto pd = stdx::ct_string{"opa"} + n + stdx::ct_string{"pd"};

  /// The op-amp's register: opamp<n>_csr, U3/U5's opamp2_crs, or one CSR (U0,
  /// L1).
  static constexpr auto reg = [] {
    constexpr auto csr = stdx::ct_string{"opamp"} + n + stdx::ct_string{"_csr"};
    constexpr auto crs = stdx::ct_string{"opamp"} + n + stdx::ct_string{"_crs"};
    if constexpr (detail::has_reg<"opamp", csr, G>) {
      return csr;
    } else if constexpr (detail::has_reg<"opamp", crs, G>) {
      return crs;
    } else {
      return stdx::ct_string{"csr"};
    }
  }();

  template <stdx::ct_string F>
  static constexpr bool has = has_in<F, reg>;

  template <std::size_t K>
  static constexpr bool none(stdx::ct_string<K> const &s) {
    return std::string_view{s}.empty();
  }

  /// The first of the fields reg has, or "" for none.
  template <stdx::ct_string A, stdx::ct_string... Rest>
  static constexpr auto first() {
    if constexpr (has<A>) {
      return A;
    } else if constexpr (sizeof...(Rest) > 0) {
      return first<Rest...>();
    } else {
      return stdx::ct_string{""};
    }
  }

  static constexpr bool l1 = has<pd>;
  static constexpr auto en =
    first<stdx::ct_string{"opaen"},
          stdx::ct_string{"opamp"} + n + stdx::ct_string{"en"},
          stdx::ct_string{"opamp"} + n + stdx::ct_string{"_en"}>();
  static constexpr bool opamode = has<"opamode">;

  /// The part has op-amp N (U0's single CSR is op-amp 1's).
  static constexpr bool exists =
    l1 or (not none(en) and (std::string_view{reg} != "csr" or N == 1));

  template <stdx::ct_string F>
  static constexpr auto mask = detail::field_mask<"opamp", reg, F, G>;
  template <stdx::ct_string F>
  static constexpr auto width = std::popcount(mask<F>);

  static constexpr std::uint32_t gain_code = C.gain == 2    ? 0
                                             : C.gain == 4  ? 1
                                             : C.gain == 8  ? 2
                                             : C.gain == 16 ? 3
                                                            : 99;
  static constexpr std::uint32_t mode_code = C.mode == OpampMode::follower ? 3
                                             : C.mode == OpampMode::pga    ? 2
                                                                           : 0;

  struct bits {
    std::uint32_t mask;
    std::uint32_t value;
  };

  /// The fields init() writes, and their values.
  static constexpr auto settings = [] {
    bits b{0, 0};
    auto add = [&]<stdx::ct_string F>(std::uint32_t v) {
      b.mask  |= mask<F>;
      b.value |= v << std::countr_zero(mask<F>);
    };
    if constexpr (not exists) {
      // nothing: init() refuses
    } else if constexpr (l1) {
      add.template operator()<pd>(0);
    } else {
      add.template operator()<en>(1);
      if constexpr (opamode) {
        add.template operator()<"opamode">(mode_code);
        if constexpr (has<"vm_sel"> and width<"vm_sel"> >= 2) {
          add.template operator()<"vm_sel">(C.mode == OpampMode::external ? 0
                                                                          : 2);
        }
      } else {
        add.template operator()<"vm_sel">(mode_code);
      }
      add.template operator()<"pga_gain">(C.mode == OpampMode::pga ? gain_code
                                                                   : 0);
      if constexpr (has<"vp_sel">) {
        add.template operator()<"vp_sel">(C.plus);
      }
    }
    return b;
  }();

  static constexpr bool plus_fits = [] {
    if constexpr (has<"vp_sel">) {
      return (std::uint32_t{C.plus} >> width<"vp_sel">) == 0;
    } else {
      return C.plus == 0;
    }
  }();

  /// Clock, then the op-amp on in its mode.
  static void init() {
    static_assert(exists, "hal: the part has no op-amp N");
    static_assert(plus_fits, "hal: plus selection out of this op-amp's range");
    static_assert(C.mode != OpampMode::pga or gain_code != 99,
                  "hal: PGA gain is 2, 4, 8 or 16");
    static_assert(not l1 or C.mode == OpampMode::external,
                  "hal: L1's op-amps have fixed pins: external mode only");
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    detail::set_reg<"opamp", reg>(
      G, (detail::get_reg<"opamp", reg>(G) & ~settings.mask) | settings.value);
  }
};

/// @}
} // namespace erworks::hal::ip
