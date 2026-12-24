#pragma once

/// @defgroup comp_v1 comp_v1
/// @ingroup ip
/// COMPx as a hal::analog_comparator, on every layout the parts have, found
/// by name: a CSR per comparator (comp<n>_csr: F3, G0, L0, L4, L5, U0, U3,
/// U5, WB, WBA, WL; G4's comp_c<n>csr), CFGR<n> with the output in SR (H5,
/// H7), or one CSR shared by both (F0, L1; WL3x's single comparator). Field
/// names carry the comparator's prefix on some (comp1_en, comp2en, com2_en,
/// cmp1en) and none on others.
///
/// init() is a read-modify-write of EN, the minus and plus selections and
/// the polarity only: the other comparator of a shared CSR keeps its bits.
///
/// shortcut: no hysteresis, blanking, power mode, window mode, scaler or
/// interrupt; minus selections past the main field (L4/WB INMESEL, F3x4's
/// bit 22) are not reached. Add them as config fields when an app needs one.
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
/// @addtogroup comp_v1
/// @{

/// Comparator N of instance G.
/// @tparam G the instance (`mcu::comp`, `mcu::comp1` on H7,
/// `mcu::syscfg_comp_opamp` on F3, `mcu::syscfg_comp` on F0/L0).
/// @tparam N the comparator, from 1.
/// @tparam C its settings.
template <auto G, unsigned N, comparator_config C = {}>
struct comp_v1 {
  static constexpr auto n = detail::num<N>;

  template <stdx::ct_string R>
  static constexpr bool reg_is = detail::has_reg<"comp", R, G>;

  /// The comparator's register.
  static constexpr auto reg = [] {
    constexpr auto csr  = stdx::ct_string{"comp"} + n + stdx::ct_string{"_csr"};
    constexpr auto c4   = stdx::ct_string{"c"} + n + stdx::ct_string{"csr"};
    constexpr auto cfgr = stdx::ct_string{"cfgr"} + n;
    if constexpr (reg_is<csr>) {
      return csr;
    } else if constexpr (reg_is<c4>) {
      return c4; // G4: comp_c<n>csr
    } else if constexpr (detail::has_field<"comp", cfgr, "en", G>) {
      return cfgr; // H5, H7
    } else if constexpr (reg_is<"comp_csr">) {
      return stdx::ct_string{"comp_csr"}; // F0
    } else {
      return stdx::ct_string{"csr"}; // L1, WL3x
    }
  }();
  static constexpr bool shared =
    std::string_view{reg} == "csr" or std::string_view{reg} == "comp_csr";

  template <stdx::ct_string F, stdx::ct_string R = reg>
  static constexpr bool has = detail::has_field<"comp", R, F, G>;

  template <stdx::ct_string P>
  static constexpr bool owns =
    has<P + stdx::ct_string{"en"}> or has<P + stdx::ct_string{"value"}> or
    has<P + stdx::ct_string{"out"}>;

  /// The field prefix: the comparator's own, or none where the register is its
  /// own.
  static constexpr auto pre = [] {
    constexpr auto a = stdx::ct_string{"comp"} + n + stdx::ct_string{"_"};
    constexpr auto b = stdx::ct_string{"comp"} + n;
    constexpr auto c =
      stdx::ct_string{"com"} + n + stdx::ct_string{"_"}; // U5 COMP2
    constexpr auto d = stdx::ct_string{"cmp"} + n;       // L1
    if constexpr (owns<a>) {
      return a;
    } else if constexpr (owns<b>) {
      return b;
    } else if constexpr (owns<c>) {
      return c;
    } else if constexpr (owns<d>) {
      return d;
    } else {
      return stdx::ct_string{""};
    }
  }();

  template <stdx::ct_string F>
  static constexpr auto f = pre + F;

  /// The first of the fields that R has, or "" for none.
  template <stdx::ct_string R, stdx::ct_string A, stdx::ct_string... Rest>
  static constexpr auto first() {
    if constexpr (has<A, R>) {
      return A;
    } else if constexpr (sizeof...(Rest) > 0) {
      return first<R, Rest...>();
    } else {
      return stdx::ct_string{""};
    }
  }

  static constexpr auto en    = first<reg, f<"en">>();
  static constexpr auto pol   = first<reg, f<"polarity">, f<"pol">>();
  // F3's COMP2 has INSEL[6:4] and a one-bit INMSEL; L1's COMP2 the shared,
  // unprefixed INSEL.
  static constexpr auto minus = [] {
    if constexpr (std::string_view{pre} == "cmp2") {
      return first<reg, stdx::ct_string{"insel"}>();
    } else {
      return first<reg, f<"insel">, f<"innsel">, f<"inmsel">>();
    }
  }();
  // A field split into inpsel0, inpsel1 (H5) also answers to inpsel: take it
  // bit by bit.
  static constexpr auto plus = [] {
    if constexpr (has<f<"inpsel0">> or has<f<"inpsel1">>) {
      return stdx::ct_string{""};
    } else {
      return first<reg, f<"inpsel">>();
    }
  }();
  static constexpr auto out = first<reg, f<"value">, f<"out">>();
  // H5, H7: the output in SR.
  static constexpr auto val = stdx::ct_string{"c"} + n + stdx::ct_string{"val"};

  template <std::size_t K>
  static constexpr bool none(stdx::ct_string<K> const &s) {
    return std::string_view{s}.empty();
  }

  /// The part has comparator N (a shared CSR's unprefixed fields are comparator
  /// 1's).
  static constexpr bool exists = (not shared or N == 1 or not none(pre)) and
                                 (not none(en) or not none(minus)) and
                                 (not none(out) or has<val, "sr">);

  /// v at the field's place; a value that does not fit fails to compile.
  template <stdx::ct_string F, stdx::ct_string R = reg>
  static constexpr auto place(std::uint32_t v) -> std::uint32_t {
    constexpr auto m = detail::field_mask<"comp", R, F, G>;
    return v << std::countr_zero(m);
  }

  template <stdx::ct_string F, stdx::ct_string R = reg>
  static constexpr bool fits(std::uint32_t v) {
    constexpr auto m = detail::field_mask<"comp", R, F, G>;
    return ((v << std::countr_zero(m)) & ~m) == 0;
  }

  /// The plus selection's bits, from a field split into inpsel0, inpsel1...
  /// (H5).
  template <stdx::ct_string R>
  static constexpr auto split_plus(std::uint32_t &mask) -> std::uint32_t {
    std::uint32_t v = 0;
    [&]<unsigned... K>(std::integer_sequence<unsigned, K...>) {
      (
        [&] {
          if constexpr (has<f<"inpsel"> + detail::num<K>, R>) {
            constexpr auto m =
              detail::field_mask<"comp", R, f<"inpsel"> + detail::num<K>, G>;
            mask |= m;
            v    |= (C.plus >> K & 1U) != 0 ? m : 0U;
          }
        }(),
        ...);
    }(std::make_integer_sequence<unsigned, 3>{});
    return v;
  }

  /// Mask and value of the settings in register R.
  struct bits {
    std::uint32_t mask;
    std::uint32_t value;
  };

  static constexpr auto settings = [] {
    bits b{0, 0};
    auto add = [&]<stdx::ct_string F>(std::uint32_t v) {
      if constexpr (not none(F)) {
        b.mask  |= detail::field_mask<"comp", reg, F, G>;
        b.value |= place<F>(v);
      }
    };
    add.template operator()<en>(1U);
    add.template operator()<minus>(C.minus);
    add.template operator()<pol>(C.inverted ? 1U : 0U);
    if constexpr (not none(plus)) {
      add.template operator()<plus>(C.plus);
    } else {
      b.value |= split_plus<reg>(b.mask);
    }
    return b;
  }();
  // H503: INPSEL0 of its one comparator sits in CFGR2.
  static constexpr bool plus_in_cfgr2 =
    N == 1 and has<f<"inpsel0">, "cfgr2"> and not has<f<"inpsel0">>;
  static constexpr auto settings2 = [] {
    bits b{0, 0};
    if constexpr (plus_in_cfgr2) {
      b.value = split_plus<"cfgr2">(b.mask);
    }
    return b;
  }();
  static constexpr std::uint32_t plus_reach = [] {
    std::uint32_t m = 0;
    if constexpr (not none(plus)) {
      m = detail::field_mask<"comp", reg, plus, G> >>
          std::countr_zero(detail::field_mask<"comp", reg, plus, G>);
    } else {
      std::uint32_t k = 0;
      [&]<unsigned... K>(std::integer_sequence<unsigned, K...>) {
        ((k |= (has<f<"inpsel"> + detail::num<K>> or
                (plus_in_cfgr2 and has<f<"inpsel"> + detail::num<K>, "cfgr2">))
                 ? 1U << K
                 : 0U),
         ...);
      }(std::make_integer_sequence<unsigned, 3>{});
      m = k;
    }
    return m;
  }();
  static constexpr bool minus_fits = [] {
    if constexpr (none(minus)) {
      return C.minus == 0;
    } else {
      return fits<minus>(C.minus);
    }
  }();

  /// Clock, then the comparator on with its inputs and polarity.
  static void init() {
    static_assert(exists, "hal: the part has no comparator N");
    static_assert(minus_fits,
                  "hal: minus selection out of this comparator's range");
    static_assert((C.plus & ~plus_reach) == 0,
                  "hal: plus selection out of this comparator's range");
    static_assert(
      not none(en) or C.minus != 0,
      "hal: this comparator is on while its minus selection is not 0");
    static_assert(not C.inverted or not none(pol),
                  "hal: this comparator has no polarity bit");
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } // WB, WL: always clocked
    if constexpr (settings2.mask != 0) {
      rmw<"cfgr2">(settings2);
    }
    rmw<reg>(settings);
  }

  /// The output: plus above minus, inverted when C.inverted.
  static auto output() -> bool {
    if constexpr (not none(out)) {
      return detail::get<"comp", reg, out>(G) != 0;
    } else {
      return detail::get<"comp", "sr", val>(G) != 0;
    }
  }

private:
  template <stdx::ct_string R>
  static void rmw(bits b) {
    detail::set_reg<"comp", R>(G, (detail::get_reg<"comp", R>(G) & ~b.mask) |
                                    b.value);
  }
};

/// @}
} // namespace erworks::hal::ip
