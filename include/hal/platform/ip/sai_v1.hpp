#pragma once

/// @defgroup sai_v1 sai_v1
/// @ingroup ip
/// SAI as a hal::audio_port each way (F4, F7, G4, H5, H7, L4, L5, N6, U3, U5,
/// WB): block A transmits, block B receives, each with a circular DMA buffer
/// whose halves the Handler renders or consumes from the channel's interrupt.
///
/// @code
/// // F7 SAI1_A
/// using out = hal::audio_out<mcu::sai1, {.rate = 48000 * Hz, .bits = 16},
///                            sine, hal::dma<mcu::dma2, 1, 0>, 49'152'000>;
/// // SAI1_B, on SAI1_A's clocks: only its SD pin
/// using in = hal::audio_in<mcu::sai1,
///                          {.rate = 48000 * Hz, .bits = 16,
///                           .role = hal::audio_role::linked},
///                          meter, hal::dma<mcu::dma2, 5, 0>>;
/// in::start(); // first: it waits for the clocks
/// out::start();
/// @endcode
///
/// A block is a controller (SCK, FS and MCLK out on its own pins), a target
/// (SCK and FS in on them), or linked: on the other block's clocks, inside the
/// chip. Give a linked block the other's rate, bits, channels, format and
/// frames; nothing checks that. Only one of the two can be linked.
///
/// A controller's MCLK is 256 x the rate (NODIV 0), MCKDIV picked at compile
/// time from the kernel clock; one it can't make within 0.1% is an error. I2S,
/// left and right justified are stereo; PCM and TDM take 1 to 16 slots.
///
/// The kernel clock is the board file's, `stm32_kernel_clocks = ['sai1=...']`
/// (PLL2, PLL3), or KernelHz where the application sets it up.
///
/// shortcut: no links between two SAIs, and a target that loses the frame sync
/// (LFSDET, AFSDET) isn't restarted; add these with a board that needs them.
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
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup sai_v1
/// @{

namespace detail {
  /// MCKDIV and the frame rate it makes.
  struct sai_clock {
    unsigned      mckdiv = 0; ///< MCKDIV.
    std::uint32_t hz     = 0; ///< The frame rate made; 0 when nothing fits.
  };

  /// The MCKDIV (0 to max) whose frame rate is closest to rate, MCLK at 256 x
  /// Fs.
  /// @param kernel the SAI kernel clock.
  /// @param plain MCLK = kernel / MCKDIV (SAIs with OSR); else kernel / (2 x
  /// MCKDIV). Either way MCKDIV 0 divides by 1.
  constexpr auto sai_divider(std::uint32_t kernel,
                             std::uint32_t rate,
                             bool          plain,
                             unsigned      max) -> sai_clock {
    sai_clock best{};
    auto      err = [&](std::uint32_t hz) {
      return hz > rate ? hz - rate : rate - hz;
    };
    for (unsigned m = 0; m <= max; ++m) {
      auto const div = m == 0 ? 1U : plain ? m : 2 * m;
      auto const hz  = kernel / (256U * div);
      if (best.hz == 0 or err(hz) < err(best.hz)) {
        best = {m, hz};
      }
    }
    return best;
  }

  /// The register name prefix of the instance ("acr1", H5 "sai_acr1",
  /// "sai1_acr1"); has_sai false without one.
  template <auto G>
  constexpr auto sai_prefix() {
    if constexpr (has_reg<"sai", "sai_acr1", G>) {
      return stdx::ct_string{"sai_"};
    } else if constexpr (has_reg<"sai", "sai1_acr1", G>) {
      return stdx::ct_string{"sai1_"};
    } else {
      return stdx::ct_string{""};
    }
  }

  template <auto G>
  constexpr bool has_sai =
    has_reg<"sai", sai_prefix<G>() + stdx::ct_string{"acr1"}, G>;
  template <stdx::ct_string F, auto G>
  constexpr bool sai_cr1_has =
    has_field<"sai", sai_prefix<G>() + stdx::ct_string{"acr1"}, F, G>;
} // namespace detail

namespace ip {
  /// @addtogroup sai_v1
  /// @{

  /// One SAI block, one direction: a hal::audio_port.
  /// @tparam G the SAI instance (`mcu::sai1`, G4/U3 `mcu::sai`).
  /// @tparam C the port settings.
  /// @tparam Handler a stream_source (out) or stream_sink (in) of
  /// audio_frame<C>.
  /// @tparam Dma the block's DMA channel (hal::dma), from the request table.
  /// @tparam KernelHz the SAI kernel clock; only a controller needs it.
  /// @tparam In block B receives; else block A transmits.
  template <auto         G,
            audio_config C,
            typename Handler,
            typename Dma,
            std::uint32_t KernelHz,
            bool          In>
  struct sai_port {
    static constexpr audio_config settings =
      C;                               ///< The port settings (hal::audio_port).
    using frame_type = audio_frame<C>; ///< What the Handler gets.

    static_assert(
      In or stream_source<Handler, frame_type>,
      "hal: Handler needs static void render(std::span<frame_type>)");
    static_assert(
      not In or stream_sink<Handler, frame_type>,
      "hal: Handler needs static void consume(std::span<frame_type const>)");
    static_assert(
      requires { Dma::irq_name; }, "hal: SAI needs a DMA channel (hal::dma)");
    /// It makes the clocks.
    static constexpr bool controller = C.role == audio_role::controller;
    static_assert(not controller or KernelHz != 0,
                  "hal: SAI needs a kernel clock: stm32_kernel_clocks in the "
                  "board file, or the port's KernelHz");
    static_assert(
      not controller or not kernel_clock<G>.given or
        kernel_clock<G>.hz == KernelHz,
      "hal: KernelHz is not the clock stm32_kernel_clocks gives this SAI");
    static_assert(C.bits == 16 or C.bits == 24 or C.bits == 32,
                  "hal: SAI bits are 16, 24 or 32");
    static_assert(C.channels >= 1 and C.channels <= 16,
                  "hal: SAI takes 1 to 16 slots");
    static_assert(C.channels == 2 or C.format == audio_format::pcm_short or
                    C.format == audio_format::pcm_long or
                    C.format == audio_format::tdm,
                  "hal: I2S and justified formats are stereo");

    static constexpr std::uint32_t slot =
      C.bits == 16 ? 16 : 32; ///< Bits per slot.
    static constexpr std::uint32_t frame =
      slot * C.channels; ///< Bits per frame.
    static_assert(frame <= 256, "hal: SAI frame over 256 bits");
    static_assert(not controller or std::has_single_bit(frame),
                  "hal: SAI frame (slots x slot bits) must be a power of two "
                  "up to 256 (MCLK 256 x Fs)");

    /// SAIs with OSR divide MCLK by MCKDIV; the older ones by 2 x MCKDIV. MCKEN
    /// marks a 6-bit MCKDIV.
    static constexpr bool              plain = detail::sai_cr1_has<"osr", G>;
    static constexpr bool              mcken = detail::sai_cr1_has<"mcken", G>;
    /// The clock settings for C.rate; none but a controller's.
    static constexpr detail::sai_clock clock =
      controller
        ? detail::sai_divider(KernelHz, hz<C.rate>, plain, mcken ? 63 : 15)
        : detail::sai_clock{.hz = hz<C.rate>};
    static_assert(
      (clock.hz > hz<C.rate> ? clock.hz - hz<C.rate> : hz<C.rate> - clock.hz) *
          1000 <=
        hz<C.rate>,
      "hal: no MCKDIV makes this rate within 0.1% of the kernel clock / 256");

    /// The two halves the DMA moves round, frame by frame.
    alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
    using sample =
      typename decltype(frame_type::ch)::value_type; ///< One slot's sample.
    static constexpr auto items =
      2 * C.frames * C.channels; ///< Samples in buffer.
    static_assert(items <= 0xFFFF,
                  "hal: SAI buffer over 65535 samples (frames too large)");

    static constexpr auto pre = detail::sai_prefix<G>();
    static_assert(detail::has_sai<G>, "hal: not an SAI instance");
    /// The block's registers: "acr1", "bcr1"...
    template <stdx::ct_string R>
    static constexpr auto reg =
      pre + (In ? stdx::ct_string{"b"} : stdx::ct_string{"a"}) + R;

    /// The CR1, FRCR and SLOTR values start() writes (SAIEN apart).
    static constexpr std::uint32_t ds = C.bits == 16 ? 4 : C.bits == 24 ? 6 : 7;
    /// CKSTR: data changes on SCK's falling edge and is read on the rising one;
    /// in PCM the other way round (as ST's HAL).
    static constexpr bool falling     = C.format != audio_format::pcm_short and
                                        C.format != audio_format::pcm_long;
    /// MODE: target (1), receive (0); a linked block is a target with SYNCEN 1.
    static constexpr std::uint32_t cr1 =
      (controller and mcken and C.mclk ? 1U << 27 : 0U) | clock.mckdiv << 20 |
      1U << 17 | // DMAEN
      (C.role == audio_role::linked ? 1U << 10 : 0U) |
      (falling ? 1U << 9 : 0U) | ds << 5 | (controller ? 0U : 2U) |
      (In ? 1U : 0U);
    static constexpr std::uint32_t frcr = [] {
      // FSDEF (channel identification), FSPOL (active high), FSOFF (one bit
      // early), FSALL.
      constexpr auto          f      = C.format;
      constexpr bool          fsdef  = f == audio_format::i2s or
                                       f == audio_format::left_justified or
                                       f == audio_format::right_justified;
      constexpr bool          fspol  = f != audio_format::i2s;
      constexpr bool          fsoff  = f == audio_format::i2s or
                                       f == audio_format::pcm_short or
                                       f == audio_format::tdm;
      constexpr std::uint32_t active = fsdef                         ? frame / 2
                                       : f == audio_format::pcm_long ? slot
                                                                     : 1;
      return (fsoff ? 1U << 18 : 0U) | (fspol ? 1U << 17 : 0U) |
             (fsdef ? 1U << 16 : 0U) | (active - 1) << 8 | (frame - 1);
    }();
    static constexpr std::uint32_t slotr =
      ((1U << C.channels) - 1) << 16 | (C.channels - 1) << 8 |
      (slot == 16 ? 1U : 2U) << 6 |
      (C.format == audio_format::right_justified ? slot - C.bits : 0U);

    /// Clock, the block, out: both halves rendered; then the DMA and SAIEN.
    static void start() {
      enable_clock<G>();
      Dma::init();
      set<"cr1">(0);
      // A block still running finishes its frame first, and takes no settings
      // until then.
      static_cast<void>(detail::poll([] {
        return (detail::get_reg<"sai", reg<"cr1">>(G) & 1U << 16) == 0;
      }));
      set<"cr2">(1U << 3 | 1U); // FFLUSH, FTH a quarter
      set<"frcr">(frcr);
      set<"slotr">(slotr);
      if constexpr (not In) {
        fill(0);
        fill(1);
      }
      Dma::template start_circular<sizeof(sample)>(
        In ? DmaDir::to_memory : DmaDir::to_peripheral,
        detail::reg_address<"sai", reg<"dr">>(G), buffer.data(),
        static_cast<std::uint16_t>(items));
      set<"cr1">(cr1);
      set<"cr1">(cr1 | 1U << 16); // SAIEN
    }

    /// SAIEN and the DMA off; the frame on the wire is cut short.
    static void stop() {
      set<"cr1">(cr1 & ~(1U << 17));
      Dma::stop();
    }

    /// Whether the DMA is moving frames.
    static auto running() -> bool {
      return Dma::running();
    }

    /// Out: renders half h (0 or 1) and puts it in the FIFO's order.
    /// @param h the half.
    static void fill(int h)
    requires(not In)
    {
      Handler::render(half(h));
      align(half(h));
    }

    /// In: puts half h (0 or 1) in the frame's order and hands it over.
    /// @param h the half.
    static void take(int h)
    requires In
    {
      align(half(h));
      Handler::consume(std::span<frame_type const>{half(h)});
    }

    static constexpr auto name =
      decltype(G)::name; ///< The instance name, e.g. "sai1".

    /// Tells the two ports of one SAI apart.
    static constexpr auto side =
      In ? stdx::ct_string{"_rx"} : stdx::ct_string{"_tx"};

    /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name + side,
                    flow::log_policies::none> {};

    static constexpr std::size_t irq_priority =
      4; ///< Above the mid-range: a late half is a click.

    /// The DMA channel's interrupt, for hal::interrupts.
    using irq = interrupt::irq<Dma::irq_name,
                               device_irq<Dma::irq_name>,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;

    /// What the interrupt does: the half the DMA has just left.
    static void on_half() {
      if (auto const h = Dma::take_half(); h >= 0) {
        if constexpr (In) {
          take(h);
        } else {
          fill(h);
        }
      }
    }

    /// irq_flow's step: on_half().
    static constexpr auto on_irq =
      flow::action<stdx::ct_string{"hal_"} + name + side +
                   stdx::ct_string{"_half"}>([] {
        on_half();
      });

    /// Its cib configuration: the flow and its step.
    constexpr static auto config =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

  private:
    static auto half(int h) -> std::span<frame_type> {
      return {buffer.data() + h * C.frames, C.frames};
    }

    /// The FIFO holds a 24-bit sample right aligned, the frame left aligned.
    static void align(std::span<frame_type> frames) {
      if constexpr (C.bits == 24) {
        for (auto &f : frames) {
          for (auto &s : f.ch) {
            s =
              In ? static_cast<std::int32_t>(static_cast<std::uint32_t>(s) << 8)
                 : s >> 8;
          }
        }
      }
    }

    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      detail::set_reg<"sai", reg<R>>(G, v);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
