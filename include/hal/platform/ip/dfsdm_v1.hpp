#pragma once

/// @defgroup dfsdm_v1 dfsdm_v1
/// @ingroup ip
/// DFSDM (F4, F7, H7, L4, L5) as a PDM microphone input (hal::audio_port):
/// channel 0 in SPI mode on DATIN0, clocked by CKOUT (SPICKSEL 01, rising
/// edge), filter 0 converting it continuously (sinc4, FOSR from the plan,
/// IOSR 1, FAST) with its regular data moved by DMA.
///
/// CKOUT is the DFSDM kernel clock (APB2 at reset, CKOUTSRC 0) divided by
/// CKOUTDIV + 1 (2 to 256); the plan picks it and FOSR for C.rate within
/// 0.5%. DTRBS shifts the sinc4 output into the 24 bits of RDATAR.
///
/// shortcut: one microphone (channel 0, filter 0); no stereo pair on one
/// data line (the second channel taking DATIN0 on the falling edge), no
/// integrator, offset or watchdogs. Register names: ch0cfgr1 or chcfg0r1,
/// flt0cr1 or dfsdm0_cr1, each maybe after "dfsdm_".
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/pdm_in.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup dfsdm_v1
/// @{

namespace detail {
  /// Channel 0's and filter 0's register names.
  template <auto G>
  struct dfsdm_names {
    static constexpr bool ch_first = has_reg<"dfsdm", "ch0cfgr1", G>;
    static constexpr bool flt      = has_reg<"dfsdm", "flt0cr1", G>;
    /// CFGR<R>: ch<"r1"> is ch0cfgr1 or chcfg0r1.
    template <stdx::ct_string R>
    static constexpr auto ch = [] {
      if constexpr (ch_first) {
        return stdx::ct_string{"ch0cfg"} + R;
      } else {
        return stdx::ct_string{"chcfg0"} + R;
      }
    }();
    template <stdx::ct_string R>
    static constexpr auto filter = [] {
      if constexpr (flt) {
        return stdx::ct_string{"flt0"} + R; // flt0cr1
      } else {
        return stdx::ct_string{"dfsdm0_"} + R; // dfsdm0_cr1
      }
    }();
  };

  template <auto G>
  constexpr bool has_dfsdm =
    has_reg<"dfsdm", "ch0cfgr1", G> or has_reg<"dfsdm", "chcfg0r1", G>;
} // namespace detail

namespace ip {
  /// @addtogroup dfsdm_v1
  /// @{

  /// DFSDM as a PDM microphone input.
  /// @tparam G the instance (`mcu::dfsdm1`, `mcu::dfsdm`).
  /// @tparam C the port settings: 1 channel, 24 or 32 bits, the rate.
  /// @tparam Handler a stream_sink of audio_frame<C>.
  /// @tparam Dma filter 0's DMA channel, from the request table.
  template <auto G, audio_config C, typename Handler, typename Dma>
  struct dfsdm_in_v1 : pdm_stream<G, C, Handler, Dma> {
    static_assert(detail::has_dfsdm<G>, "hal: not a DFSDM instance");
    using names = detail::dfsdm_names<G>;

    /// CKOUTDIV + 1 and FOSR for C.rate.
    static constexpr pdm_plan plan =
      pdm_search(bus_hz<G>, hz<C.rate>, 256, 215, [](std::uint32_t d) {
        return d >= 2;
      });
    static_assert(
      plan.rate_hz != 0,
      "hal: no microphone clock of 1 to 3.25 MHz from the DFSDM kernel clock");
    static_assert(
      (plan.rate_hz > hz<C.rate> ? plan.rate_hz - hz<C.rate>
                                 : hz<C.rate> - plan.rate_hz) *
          200 <=
        hz<C.rate>,
      "hal: DFSDM can't make the rate within 0.5% from its kernel clock");

    /// CH0CFGR1: CKOUTDIV, CHEN, SPICKSEL 01 (CKOUT), SITP 00 (SPI rising).
    static constexpr std::uint32_t chcfgr1 =
      (plan.div - 1) << 16 | 1U << 7 | 1U << 2;
    static constexpr std::uint32_t dfsdmen = 1U << 31;
    /// FLT0FCR: FORD 4 (sinc4), FOSR - 1, IOSR 0 (integrator bypassed).
    static constexpr std::uint32_t fcr     = 4U << 29 | (plan.osr - 1) << 16;
    /// FLT0CR1: FAST, RCH 0, RDMAEN, RCONT, DFEN; RSWSTART starts.
    static constexpr std::uint32_t cr1 = 1U << 29 | 1U << 21 | 1U << 18 | 1U;
    static constexpr std::uint32_t rswstart = 1U << 17;
    static constexpr std::uint32_t rovrf    = 1U << 3;

    /// Clock, channel 0 and filter 0, the DMA, then conversions.
    static void start() {
      enable_clock<G>();
      set<names::template filter<"cr1">>(0);
      set<names::template ch<"r1">>(chcfgr1);
      set<names::template ch<"r2">>(sinc4_shift(plan.osr) << 3); // DTRBS
      set<names::template filter<"fcr">>(fcr);
      set<names::template filter<"icr">>(rovrf);
      dfsdm_in_v1::start_dma(
        detail::reg_address<"dfsdm", names::template filter<"rdatar">>(G));
      set<names::template ch<"r1">>(chcfgr1 | dfsdmen);
      set<names::template filter<"cr1">>(cr1);
      set<names::template filter<"cr1">>(cr1 | rswstart);
    }

    /// Filter, channel and DMA off.
    static void stop() {
      set<names::template filter<"cr1">>(0);
      set<names::template ch<"r1">>(0);
      Dma::stop();
    }

    /// Whether samples are coming: the DMA moving and no overrun.
    static auto running() -> bool {
      return Dma::running() and
             (detail::get_reg<"dfsdm", names::template filter<"isr">>(G) &
              rovrf) == 0;
    }

  private:
    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"dfsdm", R>(G, v);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
