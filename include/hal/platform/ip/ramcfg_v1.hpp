#pragma once

/// @defgroup ramcfg_v1 ramcfg_v1
/// @ingroup ip
/// SRAM error checking as hal::ecc_monitor, and erase:
///
/// - RAMCFG (H5, N6, U3, U5, WBA), SRAM N's registers spelt MNxx, RAMNxx or
///   AXISRAMNxx by part. ECC SRAMs (H5, U5): init() unlocks ECCKEYR (0xAE,
///   0x75) and sets ECCE with ALE (address latching); status() from ISR SEDC
///   and DED with SEAR and DEAR; clear() through ICR. Parity SRAMs (U3, WBA)
///   the same through PARKEYR, PCE, PED and PEAR. erase() unlocks ERKEYR
///   (0xCA, 0x53), sets SRAMER and waits SRAMBUSY (every SRAM, N6's too).
/// - RAMECC (H7): monitor N of a domain's block; ECC is always on, init()
///   sets ECCELEN to latch the failing address; status() from SR SEDCF,
///   DEDF and DEBWDF (a double error on a byte write) with FAR; clear()
///   writes SR 0.
///
/// Turning ECC on over RAM that holds data written without it makes reads
/// of that data fail: init() before the RAM is used, or erase() after.
///
/// shortcut: no interrupts or NMI, write protection (WPRx) or wait states
/// (WSC). Add them with the first app.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/system.hpp>
#include <hal/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup ramcfg_v1
/// @{

/// RAMCFG, one SRAM.
/// @tparam G the instance (`mcu::ramcfg`).
/// @tparam N the SRAM, 1 up.
template <auto G, unsigned N>
struct ramcfg_v1 {
  /// SRAM N's register R: MNR, RAMNR or AXISRAMNR, whichever the part has.
  template <stdx::ct_string R>
  static constexpr auto reg = [] {
    constexpr auto m   = stdx::ct_string{"m"} + detail::num<N> + R;
    constexpr auto ram = stdx::ct_string{"ram"} + detail::num<N> + R;
    if constexpr (detail::has_reg<"ramcfg", m, G>) {
      return m;
    } else if constexpr (detail::has_reg<"ramcfg", ram, G>) {
      return ram;
    } else {
      return stdx::ct_string{"axisram"} + detail::num<N> + R;
    }
  }();
  static_assert(detail::has_reg<"ramcfg", reg<"cr">, G>,
                "hal: no such SRAM in RAMCFG");

  /// ECC switched by software, with its key and latched addresses (H5's and
  /// U5's SRAM1 have neither).
  static constexpr bool ecc = detail::has_reg<"ramcfg", reg<"ecckeyr">, G> and
                              detail::has_reg<"ramcfg", reg<"dear">, G>;
  static constexpr bool parity = detail::has_reg<"ramcfg", reg<"pear">, G>;
  /// Parity switched by software (PCE, U3); WBA's is an option byte.
  static constexpr bool pce =
    parity and detail::has_reg<"ramcfg", reg<"parkeyr">, G>;
  static constexpr bool ale = detail::has_field<"ramcfg", reg<"cr">, "ale", G>;
  /// The erase key register: SRAM 1's is RAM1ERKEYR on U5's M-named layout.
  static constexpr auto erkey = [] {
    if constexpr (detail::has_reg<"ramcfg", reg<"erkeyr">, G>) {
      return reg<"erkeyr">;
    } else {
      return stdx::ct_string{"ram"} + detail::num<N> +
             stdx::ct_string{"erkeyr"};
    }
  }();

  static constexpr std::uint32_t sramer = 1U << 8, busy = 1U << 8, single = 1U,
                                 dbl = 1U << 1;

  /// Clock, ECC or parity checking on (nothing more for SRAMs without).
  static void init() {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    if constexpr (ecc or pce) {
      constexpr auto key = [] {
        if constexpr (ecc) {
          return reg<"ecckeyr">;
        } else {
          return reg<"parkeyr">;
        }
      }();
      set<key>(0xAE);
      set<key>(0x75);
      set<reg<"cr">>(get<reg<"cr">>() | 1U |
                     (ale ? 1U << 4 : 0U)); // ECCE or PCE, ALE
    } else if constexpr (parity and ale) {
      set<reg<"cr">>(get<reg<"cr">>() |
                     1U << 4); // ALE: parity itself by option byte
    }
  }

  /// Errors seen since clear().
  static auto status() -> ecc_status {
    if constexpr (ecc) {
      auto const isr = get<reg<"isr">>();
      return {(isr & single) != 0, (isr & dbl) != 0,
              (isr & dbl) != 0      ? get<reg<"dear">>()
              : (isr & single) != 0 ? get<reg<"sear">>()
                                    : 0U};
    } else if constexpr (parity) {
      auto const isr = get<reg<"isr">>();
      return {false, (isr & dbl) != 0,
              (isr & dbl) != 0 ? get<reg<"pear">>() : 0U};
    } else {
      return {};
    }
  }

  static void clear() {
    if constexpr (ecc) {
      set<reg<"icr">>(single | dbl);
    } else if constexpr (parity) {
      set<reg<"icr">>(dbl);
    }
  }

  /// SRAM N zeroed (with fresh ECC).
  /// @return Error::timeout when SRAMBUSY stays.
  static auto erase(milliseconds) -> result<> {
    set<erkey>(0xCA);
    set<erkey>(0x53);
    set<reg<"cr">>(get<reg<"cr">>() | sramer);
    return detail::poll([] -> result<bool> {
      return (get<reg<"isr">>() & busy) == 0;
    });
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"ramcfg", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"ramcfg", R>(G);
  }
};

/// RAMECC (H7), one monitor.
/// @tparam G the domain's block (`mcu::ramecc1`, `ramecc2`, `ramecc3`, or
/// `ramecc`).
/// @tparam N the monitor, 1 up.
template <auto G, unsigned N>
struct ramecc_v1 {
  template <stdx::ct_string R>
  static constexpr auto reg = [] {
    constexpr auto m = stdx::ct_string{"m"} + detail::num<N> + R;
    if constexpr (detail::has_reg<"ramecc", m, G>) {
      return m;
    } else {
      return stdx::ct_string{"ramecc_"} + m; // H7R/S
    }
  }();
  static_assert(detail::has_field<"ramecc", reg<"cr">, "eccelen", G>,
                "hal: no such RAMECC monitor");

  static constexpr std::uint32_t eccelen = 1U << 5, sedcf = 1U, dedf = 1U << 1,
                                 debwdf = 1U << 2;

  /// Failure latching on (ECC itself is always on).
  static void init() {
    set<reg<"cr">>(get<reg<"cr">>() | eccelen);
  }

  static auto status() -> ecc_status {
    auto const sr = get<reg<"sr">>();
    return {(sr & sedcf) != 0, (sr & (dedf | debwdf)) != 0,
            sr != 0 ? get<reg<"far">>() : 0U};
  }

  static void clear() {
    set<reg<"sr">>(0);
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"ramecc", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"ramecc", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
