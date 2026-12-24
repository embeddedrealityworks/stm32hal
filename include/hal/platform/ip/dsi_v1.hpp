#pragma once

/// @defgroup dsi_v1 dsi_v1
/// @ingroup ip
/// DSI host in video burst mode behind the LTDC, polled, after ST's HAL
/// (HAL_DSI_Init, _ConfigVideoMode, _ConfigCommand, _ConfigPhyTimer, _Start,
/// _ShortWrite, _LongWrite):
///
/// - init(c): the regulator on (U5: BCFGR.PWRUP), the PLL from c's NDIV,
///   IDF, ODF (U5: and its VCO band, loop filter, charge pump) until locked,
///   escape clock at 20 MHz at most, the PHY's lanes up (U5: band control),
///   UIX4 from the lane bit rate (not U5), clock lane run by the host; video
///   burst mode from the panel timing T, its horizontal parts turned into
///   lane byte clocks, polarities as ST's HAL_LTDCEx_StructInitFromVideoConfig
///   maps them (DE inverted); commands in low power in the blanking; the PHY
///   timers (ST's 35/35/35, stop wait 10); then the host and wrapper on.
/// - write(cmd, params): a DCS write, short (0x05, 0x15) or long (0x39),
///   once the command FIFO is empty.
///
/// shortcut: video burst mode, 1 or 2 lanes, RGB565 or RGB888, virtual
/// channel 0, all commands in low power; no adapted command mode, reads,
/// ULPM, interrupts or error monitoring. The LTDC is set up separately with
/// the same T; the panel's own init sequence is the application's.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/ltdc_v1.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <algorithm>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup dsi_v1
/// @{

/// DSI link settings.
struct dsi_config {
  std::uint16_t ndiv = 0, idf = 0,
                odf = 0; ///< WRPCR PLL fields, as ST's DSI_PLLInitTypeDef.
  std::uint32_t lane_bit_hz = 0;    ///< What the PLL makes of them, per lane.
  std::uint32_t pixel_hz    = 0;    ///< The LTDC pixel clock.
  std::uint8_t  lanes       = 2;    ///< Data lanes: 1 or 2.
  bool          rgb888      = true; ///< Else RGB565.
  /// U5 D-PHY only, ST's codes: DSI_DPHY_FRANGE_*, DSI_DPHY_VCO_FRANGE_*,
  /// DSI_PLL_LOOP_FILTER_*, DSI_PLL_CHARGE_PUMP_*.
  std::uint8_t  band = 0, vco = 0, loop_filter = 0, charge_pump = 0;
};

/// DSI host and wrapper.
/// @tparam G the instance (`mcu::dsi`, F4's `mcu::dsihost`).
/// @tparam T the panel timing (the LTDC's).
/// @tparam Mem raw access for U5's registers missing from the part data.
template <auto G, ltdc_timing T, typename Mem = mapped_words>
struct dsi_v1 {
  /// U5's D-PHY: power-up in BCFGR, band control, no UIX4.
  static constexpr bool u5 = detail::has_reg<"dsi", "bcfgr", G>;

  /// The link up and streaming video from the LTDC.
  /// @return Error::denied: lanes not 1 or 2, a zero rate; Error::timeout:
  ///   no regulator, PLL lock or PHY stop state.
  static auto init(dsi_config const &c) -> result<> {
    if ((c.lanes != 1 and c.lanes != 2) or c.lane_bit_hz == 0 or
        c.pixel_hz == 0) {
      return std::unexpected(Error::denied);
    }
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    auto const ms = [](unsigned n) {
      clock{}.delay(n * mp_units::si::milli<mp_units::si::second>);
    };
    if constexpr (u5) {
      set<"bcfgr">(get<"bcfgr">() | 1U << 6); // PWRUP
      ms(2);
    } else {
      set<"wrpcr">(get<"wrpcr">() | 1U << 24);      // REGEN
      if (auto r = wait<"wisr">(1U << 12); not r) { // RRS
        return r;
      }
    }
    // NDIV at 2, IDF at 11, ODF at 16 (U5: 9 bits each, ODF at 20, and BC at
    // 29, as ST's HAL shifts it).
    std::uint32_t const odf_at = u5 ? 20U : 16U, wide = u5 ? 0x1FFU : 0U;
    auto pll = (get<"wrpcr">() & ~((wide | 0x7FU) << 2 | (wide | 0xFU) << 11 |
                                   (wide | 3U) << odf_at)) |
               std::uint32_t{c.ndiv} << 2 | std::uint32_t{c.idf} << 11 |
               std::uint32_t{c.odf} << odf_at;
    if constexpr (u5) {
      pll = (pll & ~(1U << 29)) | std::uint32_t{c.vco & 1U} << 29; // BC
      raw(0x434, std::uint32_t{c.loop_filter} << 12 |
                   std::uint32_t{c.charge_pump} << 8); // WPTR LPF, CP
    }
    set<"wrpcr">(pll);
    set<"wrpcr">(pll | 1U); // PLLEN
    ms(1);
    if (auto r = wait<"wisr">(1U << 8); not r) { // PLLLS
      return r;
    }
    auto const lbc = c.lane_bit_hz / 8U;
    set<"cr">(1U);
    set<"ccr">((lbc + 19'999'999U) /
               20'000'000U); // TXECKDIV: escape clock 20 MHz at most
    set<"pctlr">(get<"pctlr">() | 1U << 1); // DEN
    if constexpr (u5) {
      band(c.band);
    }
    set<"pctlr">(get<"pctlr">() | 1U << 2);                  // CKE
    set<"pconfr">((get<"pconfr">() & ~3U) | (c.lanes - 1U)); // NL
    std::uint32_t const stop = c.lanes == 2
                                 ? (1U << 4 | 1U << 7 | 1U << 2)
                                 : (1U << 4 | 1U << 2); // PSS0, PSS1, PSSC
    if (auto r = wait<"psr">(stop); not r) {
      return r;
    }
    if constexpr (not u5) {
      wpcr0((get_wpcr0() & ~0x3FU) |
            static_cast<std::uint32_t>(4'000'000'000ULL /
                                       c.lane_bit_hz)); // UIX4, ns
    }
    set<"ier0">(0);
    set<"ier1">(0);
    set<"cr">(0);
    set<"clcr">(1U); // DPCC: the host runs the clock lane
    video(c, lbc);
    set<"cmcr">(0x010F'7F00U); // every command type in low power, MRDPS
    set<"cltcr">(35U | 35U << 16);
    dltcr(35U << 16 | 35U << 24);
    set<"pconfr">((get<"pconfr">() & ~(0xFFU << 8)) | 10U << 8); // SW_TIME
    set<"cr">(1U);
    set<"wcr">(get<"wcr">() | 1U << 3); // DSIEN
    return {};
  }

  /// DCS write of cmd with params.
  /// @return Error::timeout: the command FIFO never emptied.
  static auto write(std::uint8_t cmd, std::span<std::uint8_t const> params)
    -> result<> {
    if (auto r = wait<"gpsr">(1U); not r) { // CMDFE
      return r;
    }
    if (params.empty()) {
      set<"ghcr">(0x05U | std::uint32_t{cmd} << 8);
    } else if (params.size() == 1) {
      set<"ghcr">(0x15U | std::uint32_t{cmd} << 8 |
                  std::uint32_t{params[0]} << 16);
    } else {
      std::uint32_t w = cmd, k = 1;
      for (auto const p : params) {
        w |= std::uint32_t{p} << (8 * k);
        if (++k == 4) {
          set<"gpdr">(w);
          w = k = 0;
        }
      }
      if (k != 0) {
        set<"gpdr">(w);
      }
      auto const n = static_cast<std::uint32_t>(params.size() + 1);
      set<"ghcr">(0x39U | (n & 0xFFU) << 8 | (n >> 8 & 0xFFU) << 16);
    }
    return {};
  }

private:
  static void video(dsi_config const &c, std::uint32_t lbc) {
    std::uint32_t const coding    = c.rgb888 ? 5U : 0U;
    auto const          lanebytes = [&](std::uint32_t px) {
      return static_cast<std::uint32_t>(std::uint64_t{px} * lbc / c.pixel_hz);
    };
    set<"mcr">(0);             // video mode
    set<"wcfgr">(coding << 1); // DSIM video, COLMUX
    set<"vmcr">(2U | 0x3FU << 8 |
                1U << 15); // burst, LP in every blanking, LPCE
    set<"vpcr">(T.width);
    set<"vccr">(0);
    set<"vnpcr">(0xFFFU);
    set<"lvcidr">(0);
    set<"lpcr">((T.de_high ? 1U : 0U) | (T.vs_high ? 0U : 1U << 1) |
                (T.hs_high ? 0U : 1U << 2)); // DEP, VSP, HSP
    set<"lcolcr">(coding);
    set<"vhsacr">(lanebytes(T.hsync));
    set<"vhbpcr">(lanebytes(T.hbp));
    set<"vlcr">(lanebytes(std::uint32_t{T.hsync} + T.hbp + T.width + T.hfp));
    set<"vvsacr">(T.vsync);
    set<"vvbpcr">(T.vbp);
    set<"vvfpcr">(T.vfp);
    set<"vvacr">(T.height);
    set<"lpmcr">(16U << 16); // LPSIZE 16, VLPSIZE 0
  }

  // U5 D-PHY band control, ST's DSI_ConfigBandControl (HS prepare offset by
  // band).
  static void band(std::uint32_t b) {
    set<"dpcbcr">(b << 3);
    set<"dpcsrcr">(0x0EU); // DSI_DPHY_SLEW_HS_TX_SPEED
    set<"dpdl0bcr">(b);
    set<"dpdl0srcr">(0x0EU);
    set<"dpdl1bcr">(b);
    set<"dpdl1srcr">(0x0EU);
    std::uint32_t const off = (b == 1 or b == 2 or b == 5) ? 0U
                              : (b == 7 or b == 8)         ? 2U
                                                           : 1U;
    raw(0xC5C, off << 4); // DPDL0HSOCR
    raw(0xCF4, off << 4); // DPDL1HSOCR
    raw(0xC60, 0);        // DPDL0LPXOCR (ST's PHYLowPowerOffset 0)
    raw(0xCF8, 0);        // DPDL1LPXOCR
  }

  static void wpcr0(std::uint32_t v) {
    if constexpr (detail::has_reg<"dsi", "wpcr0", G>) {
      set<"wpcr0">(v);
    } else {
      set<"wpcr1">(v); // F7's part data names the register at 0x418 WPCR1
    }
  }

  static auto get_wpcr0() -> std::uint32_t {
    if constexpr (detail::has_reg<"dsi", "wpcr0", G>) {
      return get<"wpcr0">();
    } else {
      return get<"wpcr1">();
    }
  }

  static void dltcr(std::uint32_t v) {
    if constexpr (detail::has_reg<"dsi", "dltcr", G>) {
      set<"dltcr">(v);
    } else {
      set<"dltrc">(v); // L4+'s part data spells it DLTRC
    }
  }

  template <stdx::ct_string R>
  static auto wait(std::uint32_t bits) -> result<> {
    return detail::poll([bits] -> result<bool> {
      return (get<R>() & bits) == bits;
    });
  }

  static void raw(std::uintptr_t off, std::uint32_t v) {
    Mem::store(detail::reg_address<"dsi", "vr">(G) + off, v);
  }

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"dsi", R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"dsi", R>(G);
  }
};

/// @}
} // namespace erworks::hal::ip
