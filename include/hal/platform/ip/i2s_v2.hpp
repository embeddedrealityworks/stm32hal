#pragma once

/// @defgroup i2s_v2 i2s_v2
/// @ingroup ip
/// The registers of SPI v2 in I2S mode (H5, H7: the dividers in I2SCFGR, TXDR
/// and RXDR) for ip::i2s_port, see i2s_v1. The kernel clock is the SPI's:
/// `stm32_kernel_clocks = ['spi1=pll2_p']` with a PLL that makes the rate.
///
/// Out goes on SDO, in comes on SDI. The DMA reads and writes memory, not the
/// data cache: with the cache on (H7), put the buffer where it isn't cached.
/// H7's DMA1 and DMA2 do not reach the DTCM RAM.
/// shortcut: one direction for each SPI, two of them for both at once; use
/// I2SCFG 4 and 5 (full duplex) when a board has only one to spare.
#include <hal/audio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/i2s_v1.hpp>
#include <hal/platform/rcc.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup i2s_v2
/// @{

/// The registers of SPI v2 in I2S mode, for i2s_port.
/// @tparam G the SPI.
/// @tparam C the port settings.
/// @tparam In receive.
template <auto G, audio_config C, bool In>
struct i2s_regs_v2 {
  static constexpr bool controller = C.role == audio_role::controller;
  static_assert(C.format != audio_format::pcm_short and
                  C.format != audio_format::pcm_long,
                "hal: PCM frames on H5 and H7 have one channel; use SAI");

  /// The FIFO takes and gives whole samples.
  static constexpr bool halfwords = false;

  /// The clock settings for C.rate.
  static constexpr detail::i2s_clock clock =
    controller ? detail::i2s_prescaler(
                   kernel_hz<G>, hz<C.rate>, detail::i2s_per_frame(C))
               : detail::i2s_clock{};

  /// I2SCFGR: MCKOE, ODD, I2SDIV, DATFMT (left aligned), CHLEN, DATLEN, I2SSTD,
  /// I2SCFG, I2SMOD.
  static constexpr std::uint32_t cfg =
    (controller and C.mclk ? 1U << 25 : 0U) | (clock.odd ? 1U << 24 : 0U) |
    clock.div << 16 | 1U << 14 | (C.bits > 16 ? 1U << 10 : 0U) |
    (C.bits == 16   ? 0U
     : C.bits == 24 ? 1U
                    : 2U)
      << 8 |
    (C.format == audio_format::i2s              ? 0U
     : C.format == audio_format::left_justified ? 1U
                                                : 2U)
      << 4 |
    (controller ? 2U : 0U) << 1 | (In ? 1U : 0U) << 1 | 1U;
  static constexpr std::uint32_t spe = 1U << 0, cstart = 1U << 9;  ///< CR1
  static constexpr std::uint32_t dmaen = In ? 1U << 14 : 1U << 15; ///< CFG1

  /// The data register's bus address.
  static auto data() -> std::uint32_t {
    if constexpr (In) {
      return detail::reg_address<"spi", "rxdr">(G);
    } else {
      return detail::reg_address<"spi", "txdr">(G);
    }
  }

  /// Clock and the port, off; SPE off also empties the FIFOs.
  static void configure() {
    enable_clock<G>();
    detail::set_reg<"spi", "cr1">(G, 0);
    detail::set_reg<"spi", "cr2">(G, 0);  // TSIZE 0: no end
    detail::set_reg<"spi", "cfg1">(G, 0); // FTHLV 0: a request each sample
    // AFCNTR: the clock pins stay driven while off.
    detail::set_reg<"spi", "cfg2">(G, controller ? 1U << 31 : 0U);
    detail::set_reg<"spi", detail::i2scfgr<G>>(G, cfg);
    detail::set_reg<"spi", "ifcr">(G, 0x0FF8U);
  }

  /// DMA requests and the port on.
  static void on() {
    detail::set_reg<"spi", "cfg1">(G, dmaen);
    detail::set_reg<"spi", "cr1">(G, spe);
    detail::set_reg<"spi", "cr1">(G, spe | cstart);
  }

  /// The port and its DMA requests off.
  static void off() {
    detail::set_reg<"spi", "cr1">(G, 0);
    detail::set_reg<"spi", "cfg1">(G, 0);
  }
};

/// @}
} // namespace erworks::hal::ip
