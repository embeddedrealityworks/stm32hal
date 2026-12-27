#pragma once

/// @defgroup mdf_v1 mdf_v1
/// @ingroup ip
/// MDF and ADF (H5, H7R/S, N6, U3, U5; ADF is MDF with one filter) as a PDM
/// microphone input (hal::audio_port): CCK0 out from the clock generator,
/// serial interface 0 in normal SPI mode on it, bitstream 0 (rising edge)
/// into digital filter 0, sinc4 with MCICD from the plan, the reshape
/// filter bypassed, the high-pass filter on, asynchronous continuous
/// acquisition moved by DMA from DFLT0DR.
///
/// CCK0 is the kernel clock (AHB at reset) divided by (PROCDIV + 1) x
/// (CCKDIV + 1); the plan picks the dividers and the decimation for C.rate
/// within 0.5%. SCALE takes the sinc4 output into 24 bits: -6 dB per bit,
/// two codes each (as remembered from the reference manual's gain table).
///
/// shortcut: one microphone (CCK0, SITF0, filter 0); no second microphone
/// on the falling edge, reshape filter, sound activity detection, out-of-
/// limit or short-circuit detectors. Register names: gcr or mdf_gcr, adf_gcr.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/pdm_in.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup mdf_v1
/// @{

namespace detail {
  template <auto G>
  constexpr bool has_mdf =
    has_reg<"mdf", "ckgcr", G> and has_reg<"mdf", "dflt0cicr", G>;
} // namespace detail

namespace ip {
  /// @addtogroup mdf_v1
  /// @{

  /// MDF or ADF as a PDM microphone input.
  /// @tparam G the instance (`mcu::mdf1`, `mcu::adf1`, `mcu::adf`...).
  /// @tparam C the port settings: 1 channel, 24 or 32 bits, the rate.
  /// @tparam Handler a stream_sink of audio_frame<C>.
  /// @tparam Dma filter 0's DMA channel, from the request table.
  template <auto G, audio_config C, typename Handler, typename Dma>
  struct mdf_in_v1 : pdm_stream<G, C, Handler, Dma> {
    static_assert(detail::has_mdf<G>, "hal: not an MDF or ADF instance");

    /// CCKDIV + 1 for a total divider d (PROCDIV + 1 the rest), or 0.
    static constexpr auto cck_of(std::uint32_t d) -> std::uint32_t {
      for (std::uint32_t c = 16; c >= 1; --c) {
        if (d % c == 0 and d / c <= 128) {
          return c;
        }
      }
      return 0;
    }

    /// The total divider and MCICD + 1 for C.rate.
    static constexpr pdm_plan plan =
      pdm_search(kernel_hz<G>, hz<C.rate>, 2048, 128, [](std::uint32_t d) {
        return d >= 2 and cck_of(d) != 0;
      });
    static_assert(plan.rate_hz != 0,
                  "hal: no microphone clock of 1 to 3.25 MHz from the MDF/ADF "
                  "kernel clock");
    static_assert(
      (plan.rate_hz > hz<C.rate> ? plan.rate_hz - hz<C.rate>
                                 : hz<C.rate> - plan.rate_hz) *
          200 <=
        hz<C.rate>,
      "hal: MDF/ADF can't make the rate within 0.5% from its kernel clock");

    static constexpr std::uint32_t cck   = cck_of(plan.div);
    static constexpr std::uint32_t proc  = plan.div / cck;
    static constexpr std::uint32_t shift = sinc4_shift(plan.osr);
    static_assert(shift <= 8, "hal: decimation too high for SCALE (-48 dB)");

    /// CKGCR: PROCDIV, CCKDIV, CCK0DIR (out), CCK0EN, CKGDEN.
    static constexpr std::uint32_t ckgcr =
      (proc - 1) << 24 | (cck - 1) << 16 | 1U << 5 | 1U << 1 | 1U;
    /// SITF0CR: STH 31, SITFMOD 01 (normal SPI), SCKSRC 00 (CCK0), SITFEN.
    static constexpr std::uint32_t sitfcr = 31U << 8 | 1U << 4 | 1U;
    /// DFLT0CICR: SCALE, MCICD, CICMOD 100 (sinc4), DATSRC 00 (bitstream).
    static constexpr std::uint32_t cicr =
      ((64U - 2U * shift) & 0x3FU) << 20 | (plan.osr - 1) << 8 | 4U << 4;
    /// DFLT0RSFR: RSFLTBYP (reshape filter off), high-pass on.
    static constexpr std::uint32_t rsfr   = 1U;
    /// DFLT0CR: DMAEN, DFLTEN; ACQMOD 000 (asynchronous continuous).
    static constexpr std::uint32_t dfltcr = 1U << 1 | 1U;
    static constexpr std::uint32_t dovrf  = 1U << 1;

    /// Clock, the clock generator, interface 0 and filter 0, the DMA, then
    /// conversions.
    static void start() {
      enable_clock<G>();
      set<"dflt0cr">(0);
      set<"ckgcr">(ckgcr);
      set<"sitf0cr">(sitfcr);
      set<"bsmx0cr">(0); // BSSEL 0: SITF0, rising edge
      set<"dflt0cicr">(cicr);
      set<"dflt0rsfr">(rsfr);
      set<"dflt0isr">(dovrf); // clears it
      mdf_in_v1::start_dma(detail::reg_address<"mdf", "dflt0dr">(G));
      set<"dflt0cr">(dfltcr);
    }

    /// Filter, interface, clock generator and DMA off.
    static void stop() {
      set<"dflt0cr">(0);
      set<"sitf0cr">(0);
      set<"ckgcr">(0);
      Dma::stop();
    }

    /// Whether samples are coming: the DMA moving and no overrun.
    static auto running() -> bool {
      return Dma::running() and
             (detail::get_reg<"mdf", "dflt0isr">(G) & dovrf) == 0;
    }

  private:
    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"mdf", R>(G, v);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
