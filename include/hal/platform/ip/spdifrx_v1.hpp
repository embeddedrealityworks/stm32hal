#pragma once

/// @defgroup spdifrx_v1 spdifrx_v1
/// @ingroup ip
/// S/PDIF receiver (SPDIFRX: F446, F7, H7, H7R/S, N6) as an audio input
/// stream: stereo, samples left aligned in 32 bits (DRFMT 01, the parity,
/// validity, user, channel status and preamble bits masked to 0), a circular
/// DMA from DR into two halves; the DMA interrupt hands the half it has just
/// filled to Handler::consume.
///
/// start() enables the receiver straight into receive (SPDIFEN 11): it syncs
/// on the first activity on its input (WFA) and then decodes; running() turns
/// false when sync fails or is lost (SERR, TERR, FERR) and start() must run
/// again. The rate follows the source; settings.rate is the application's
/// expectation. The kernel clock (the application's) must be fast enough for
/// the rate: at least 11 x the symbol rate (128 x Fs).
///
/// shortcut: input 0 (INSEL), 24-bit stereo only, channel status and user
/// data dropped; take INSEL in the config and read CSR with the first
/// application that needs them. Going from idle straight to receive is as
/// remembered from the reference manuals.
#include <hal/audio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup spdifrx_v1
/// @{

namespace detail {
  /// The register name prefix: "spdifrx_" (H7R/S, N6) or none.
  template <auto G>
  constexpr auto spdifrx_prefix() {
    if constexpr (has_reg<"spdifrx", "spdifrx_cr", G>) {
      return stdx::ct_string{"spdifrx_"};
    } else {
      return stdx::ct_string{""};
    }
  }

  /// The data register's name: "dr", "fmt0_dr", "dr_00" (H74x), with the
  /// prefix.
  template <auto G>
  constexpr auto spdifrx_dr() {
    constexpr auto pre = spdifrx_prefix<G>();
    if constexpr (has_reg<"spdifrx", pre + stdx::ct_string{"dr"}, G>) {
      return pre + stdx::ct_string{"dr"};
    } else if constexpr (has_reg<"spdifrx", pre + stdx::ct_string{"dr_00"},
                                 G>) {
      return pre + stdx::ct_string{"dr_00"};
    } else {
      return pre + stdx::ct_string{"fmt0_dr"};
    }
  }

  template <auto G>
  constexpr bool has_spdifrx =
    has_reg<"spdifrx", spdifrx_prefix<G>() + stdx::ct_string{"cr"}, G>;
} // namespace detail

namespace ip {
  /// @addtogroup spdifrx_v1
  /// @{

  /// SPDIFRX as an audio input.
  /// @tparam G the instance (`mcu::spdifrx`, F446/F74x `mcu::spdif_rx`).
  /// @tparam C the port settings: 24 or 32 bits (24 decoded), 2 channels.
  /// @tparam Handler a stream_sink of audio_frame<C>.
  /// @tparam Dma the instance's RX DMA stream, from the request table.
  template <auto G, audio_config C, typename Handler, typename Dma>
  struct spdifrx_in_v1 {
    static constexpr audio_config settings =
      C;                               ///< The port settings (hal::audio_port).
    using frame_type = audio_frame<C>; ///< What Handler::consume takes.

    static_assert(detail::has_spdifrx<G>, "hal: not an SPDIFRX instance");
    static_assert(
      stream_sink<Handler, frame_type>,
      "hal: Handler needs static void consume(std::span<frame_type const>)");
    static_assert(
      requires { Dma::irq_name; },
      "hal: SPDIFRX needs a DMA channel (hal::dma)");
    static_assert(C.channels == 2 and (C.bits == 24 or C.bits == 32),
                  "hal: SPDIFRX gives 24-bit stereo");

    static constexpr auto pre = detail::spdifrx_prefix<G>();
    static constexpr auto dr  = detail::spdifrx_dr<G>();

    /// The two halves the DMA fills round, frame by frame.
    alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
    static constexpr auto items =
      2 * C.frames * C.channels; ///< Samples in buffer.
    static_assert(items <= 0xFFFF,
                  "hal: SPDIFRX buffer over 65535 samples (frames too large)");

    /// CR: SPDIFEN 11 (receive), RXDMAEN, RXSTEO, DRFMT 01 (left aligned),
    /// PMSK, VMSK, CUMSK, PTMSK, NBTR 15 retries, WFA.
    static constexpr std::uint32_t cr =
      3U | 1U << 2 | 1U << 3 | 1U << 4 | 0xFU << 6 | 2U << 12 | 1U << 14;
    /// SR: FERR, SERR, TERR (the receiver went back to idle).
    static constexpr std::uint32_t lost = 1U << 6 | 1U << 7 | 1U << 8;

    /// Clock, the circular DMA from DR, then the receiver.
    static void start() {
      enable_clock<G>();
      set<"cr">(0);
      Dma::init();
      Dma::template start_circular<4>(
        DmaDir::to_memory, detail::reg_address<"spdifrx", dr>(G), buffer.data(),
        static_cast<std::uint16_t>(items));
      set<"ifcr">(0x3CU); // PERR, OVR, SBD, SYNCD
      set<"cr">(cr);
    }

    /// The receiver and the DMA off.
    static void stop() {
      set<"cr">(0);
      Dma::stop();
    }

    /// Whether frames are coming: the DMA moving and sync not lost.
    static auto running() -> bool {
      return Dma::running() and
             (detail::get_reg<"spdifrx", pre + stdx::ct_string{"sr"}>(G) &
              lost) == 0;
    }

    static constexpr auto name =
      decltype(G)::name; ///< The instance name, e.g. "spdifrx".

    /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_in"},
                    flow::log_policies::none> {};

    static constexpr std::size_t irq_priority =
      4; ///< Above the mid-range: a late half is overwritten.

    /// The DMA channel's interrupt, for hal::interrupts.
    using irq = interrupt::irq<Dma::irq_name,
                               device_irq<Dma::irq_name>,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;

    /// What the interrupt does: hand over the half the DMA has just filled.
    static void on_half() {
      if (auto const h = Dma::take_half(); h >= 0) {
        Handler::consume(
          std::span<frame_type const>{buffer.data() + h * C.frames, C.frames});
      }
    }

    /// irq_flow's step: on_half().
    static constexpr auto on_irq =
      flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_half"}>(
        [] {
          on_half();
        });

    /// Its cib configuration: the flow and its step.
    constexpr static auto config =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

  private:
    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"spdifrx", pre + R>(G, v);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
