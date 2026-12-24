#pragma once

/// @defgroup mdios_v1 mdios_v1
/// @ingroup ip
/// MDIOS (F7, H7, N6) as a polled hal::mdio_target: an external MDIO master
/// reads DOUTRn and writes DINRn (n the register, 0 to 31) at the port
/// address in CR. WRFR and RDFR mark the registers written and read; they
/// clear through CWRFR and CRDFR.
///
/// shortcut: polled, no interrupts (WRIE, RDIE, EIE); frame errors (SR:
/// preamble, start, turnaround) are cleared and dropped by init() only. Add
/// an irq with the first target that must answer within one MDIO frame.
#include <hal/platform/detail/names.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <cstdint>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup mdios_v1
/// @{

/// MDIOS.
/// @tparam G the instance (`mcu::mdios`).
template <auto G>
struct mdios_v1 {
  /// The register name prefix: "mdios_" (F7, H7 mostly, N6) or none.
  static constexpr auto pre = [] {
    if constexpr (detail::has_reg<"mdios", "mdios_cr", G>) {
      return stdx::ct_string{"mdios_"};
    } else {
      return stdx::ct_string{""};
    }
  }();
  static_assert(detail::has_reg<"mdios", pre + stdx::ct_string{"dinr0"}, G>,
                "hal: not an MDIOS instance");

  /// Clock, flags and errors cleared, the port address (0 to 31), on.
  static void init(std::uint8_t port_address) {
    enable_clock<G>();
    set<"cr">(0);
    set<"cwrfr">(~0U);
    set<"crdfr">(~0U);
    set<"clrfr">(7U); // CPERF, CSERF, CTERF
    set<"cr">(std::uint32_t{port_address & 0x1FU} << 8 |
              1U); // PORT_ADDRESS, EN
  }

  /// What the master reads from register reg (0 to 31).
  static void set(std::uint8_t reg, std::uint16_t v) {
    each(
      [&]<unsigned I> {
        set<stdx::ct_string{"doutr"} + detail::num<I>>(v);
      },
      reg);
  }

  /// What the master last wrote to register reg (0 to 31).
  static auto get(std::uint8_t reg) -> std::uint16_t {
    std::uint16_t v = 0;
    each(
      [&]<unsigned I> {
        v = static_cast<std::uint16_t>(
          get<stdx::ct_string{"dinr"} + detail::num<I>>());
      },
      reg);
    return v;
  }

  /// A bit per register the master wrote since the last call.
  static auto written() -> std::uint32_t {
    return take<"wrfr", "cwrfr">();
  }

  /// A bit per register the master read since the last call.
  static auto fetched() -> std::uint32_t {
    return take<"rdfr", "crdfr">();
  }

private:
  /// f.template operator()<n>() for the register n (ignored past 31).
  template <typename F>
  static void each(F &&f, std::uint8_t n) {
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      static_cast<void>(
        ((n == I ? (f.template operator()<I>(), true) : false) or ...));
    }(std::make_integer_sequence<unsigned, 32>{});
  }

  /// The flags in R, cleared through C (only those seen: a new one stays).
  template <stdx::ct_string R, stdx::ct_string C>
  static auto take() -> std::uint32_t {
    auto const f = get<R>();
    if (f != 0) {
      set<C>(f);
    }
    return f;
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"mdios", pre + R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"mdios", pre + R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
