#pragma once

/// @defgroup i2s_v1 i2s_v1
/// @ingroup ip
/// SPI in I2S mode (I2SCFGR, F2/F4/F7) as a hal::audio_port: transmit, the
/// MCU driving the clocks from PLLI2S, a circular DMA buffer whose halves
/// the Handler renders from the stream's interrupt.
///
/// @code
/// struct sine {
///   static void render(std::span<hal::frame<std::int32_t, 2>>);
/// };
///
/// using out =
///   hal::audio_out<mcu::spi2, {.rate = 48000 * Hz, .bits = 24, .mclk = false},
///                  sine, hal::dma<mcu::dma1, 4, 0>>; // F4 SPI2 TX
/// out::start();
/// @endcode
///
/// PLLI2S N and R and the prescaler (I2SDIV, ODD) are picked at compile time
/// for the rate; one it can't make within 0.1% is an error. When the board file
/// sets PLLI2S (stm32_pll2_*), only the prescaler is. List the port as
/// a cib component and its irq in hal::interrupts.
///
/// shortcut: controller role and transmit only (no I2Sext full duplex, no
/// audio_in); PLLI2S fed by the main PLL's input (SYSCLK from the PLL). Add
/// receive with the first microphone or codec input.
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
/// @addtogroup i2s_v1
/// @{

namespace detail {
  /// PLLI2S and I2S prescaler settings, and the rate they give.
  struct i2s_clock {
    unsigned      n   = 0;     ///< PLLI2SN.
    unsigned      r   = 0;     ///< PLLI2SR.
    unsigned      div = 0;     ///< I2SDIV.
    bool          odd = false; ///< ODD.
    std::uint32_t hz  = 0;     ///< The frame rate made.
  };

  /// The prescaler nearest to a rate from an I2SCLK.
  /// @param i2sclk PLLI2S R's frequency.
  /// @param rate, per_frame as for i2s_divider.
  /// @return the settings, n and r 0; hz 0 when nothing fits.
  constexpr auto i2s_prescaler(std::uint64_t i2sclk,
                               std::uint32_t rate,
                               std::uint32_t per_frame) -> i2s_clock {
    if (i2sclk == 0 or i2sclk > 192'000'000) {
      return {};
    }
    auto const step = std::uint64_t{per_frame} * rate;
    auto const x    = (i2sclk + step / 2) / step; // 2 x I2SDIV + ODD, rounded
    if (x < 4 or x > 511) {
      return {};
    }
    return {0, 0, static_cast<unsigned>(x / 2), (x & 1U) != 0,
            static_cast<std::uint32_t>(i2sclk / (per_frame * x))};
  }

  /// The PLLI2S N (50-432, VCO 100-432 MHz), R (2-7, I2SCLK up to 192 MHz)
  /// and prescaler (2 x I2SDIV + ODD, 4-511) closest to rate.
  /// @param vco_in the PLLI2S input (the PLL source over PLLM).
  /// @param rate frames per second.
  /// @param per_frame I2SCLK cycles per frame over the prescaler: 256 with
  /// MCLK, else 32 (16-bit channels) or 64 (32-bit).
  /// @return the settings; hz 0 when nothing fits.
  constexpr auto i2s_divider(std::uint32_t vco_in,
                             std::uint32_t rate,
                             std::uint32_t per_frame) -> i2s_clock {
    i2s_clock best{};
    auto      err = [&](std::uint32_t hz) {
      return hz > rate ? hz - rate : rate - hz;
    };
    for (unsigned n = 50; n <= 432; ++n) {
      auto const vco = std::uint64_t{vco_in} * n;
      if (vco < 100'000'000 or vco > 432'000'000) {
        continue;
      }
      for (unsigned r = 2; r <= 7; ++r) {
        auto const c = i2s_prescaler(vco / r, rate, per_frame);
        if (c.hz != 0 and (best.hz == 0 or err(c.hz) < err(best.hz))) {
          best = {n, r, c.div, c.odd, c.hz};
        }
      }
    }
    return best;
  }

  /// The PLLI2S input: the main PLL's source over PLLM.
  /// @tparam G the instance, so the check waits for a port to be used.
  template <typename Clocks, auto G>
  consteval auto plli2s_input() -> std::uint32_t {
    using S = typename Clocks::sysclk;
    static_assert(
      clk::is_pll<S>,
      "hal: I2S needs SYSCLK from the PLL (PLLI2S shares its input)");
    return Clocks::family::template hz<typename S::source>() /
           clk::pll_traits<S>::template get<clk::m, 16>;
  }

  /// PLLI2S as the board file sets it (stm32_pll2_*), else free to choose.
  template <typename Clocks, auto G>
  consteval auto i2s_clock_of(std::uint32_t rate, std::uint32_t per_frame)
    -> i2s_clock {
    if constexpr (not std::is_void_v<typename Clocks::pll2>) {
      return i2s_prescaler(clk::source_hz<Clocks, rcc_t>(clk::source::pll2_r),
                           rate, per_frame);
    } else {
      return i2s_divider(plli2s_input<Clocks, G>(), rate, per_frame);
    }
  }

  /// PLLM, for the parts with their own PLLI2SM in PLLI2SCFGR[5:0].
  template <typename Clocks, auto G>
  consteval auto pll_m() -> std::uint32_t {
    return clk::pll_traits<typename Clocks::sysclk>::template get<clk::m, 16>;
  }
} // namespace detail

namespace ip {
  /// @addtogroup i2s_v1
  /// @{

  /// SPI-I2S transmit (F2, F4, F7): a hal::audio_port fed by Handler::render.
  /// @tparam G the SPI instance (`mcu::spi2`...).
  /// @tparam C the port settings.
  /// @tparam Handler a stream_source of audio_frame<C>.
  /// @tparam Dma the SPI's TX DMA stream (hal::dma), from the request table.
  template <auto G, audio_config C, typename Handler, typename Dma>
  struct i2s_out_v1 {
    static constexpr audio_config settings =
      C;                               ///< The port settings (hal::audio_port).
    using frame_type = audio_frame<C>; ///< What Handler::render fills.

    static_assert(
      stream_source<Handler, frame_type>,
      "hal: Handler needs static void render(std::span<frame_type>)");
    static_assert(
      requires { Dma::irq_name; },
      "hal: I2S needs a DMA stream (F2/F4/F7 hal::dma<G, stream, channel>)");
    static_assert(detail::has_reg<"rcc", "plli2scfgr", mcu::rcc>,
                  "hal: I2S clock from PLLI2S only so far (F2, F4, F7)");
    static_assert(C.role == audio_role::controller,
                  "hal: I2S target role not implemented yet");
    static_assert(C.channels == 2, "hal: I2S is stereo; TDM needs SAI");
    static_assert(C.bits == 16 or C.bits == 24 or C.bits == 32,
                  "hal: I2S bits are 16, 24 or 32");
    static_assert(C.format != audio_format::tdm, "hal: TDM needs SAI");

    static constexpr bool wide =
      C.bits > 16; ///< 32-bit channels, samples as two halfwords.
    /// The clock settings for C.rate.
    static constexpr detail::i2s_clock clock =
      detail::i2s_clock_of<mcu::config::clocks, G>(hz<C.rate>,
                                                   C.mclk ? 256
                                                   : wide ? 64
                                                          : 32);
    static_assert(
      clock.hz != 0 and (clock.hz > hz<C.rate> ? clock.hz - hz<C.rate>
                                               : hz<C.rate> - clock.hz) *
                            1000 <=
                          hz<C.rate>,
      "hal: PLLI2S (stm32_pll2_r where the board file sets it) does "
      "not make this rate within 0.1%");

    /// The two halves the DMA moves round, frame by frame.
    alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
    static constexpr auto items = sizeof(buffer) / 2; ///< Halfwords in buffer.
    static_assert(items <= 0xFFFF,
                  "hal: I2S buffer over 65535 halfwords (frames too large)");

    /// Clocks, PLLI2S, the port; both halves rendered, then the DMA and I2SE.
    static void start() {
      enable_clock<G>();
      Dma::init();
      if constexpr (clock.n != 0) { // else clockconfig() started it
        detail::set<"rcc", "cr">(mcu::rcc, detail::value<"plli2son">{0});
        // Written whole: bits 5:0 are PLLI2SM on the parts that have it (F411,
        // F446; the SVD calls them reserved), reserved on the others.
        detail::set_reg<"rcc", "plli2scfgr">(
          mcu::rcc, clock.r << 28U | clock.n << 6U |
                      detail::pll_m<mcu::config::clocks, G>());
        detail::set<"rcc", "cr">(mcu::rcc, detail::value<"plli2son">{1});
        static_cast<void>(detail::poll([] -> result<bool> {
          return detail::get<"rcc", "cr", "plli2srdy">(mcu::rcc) != 0;
        }));
      }

      constexpr unsigned std_bits =
        C.format == audio_format::i2s               ? 0U
        : C.format == audio_format::left_justified  ? 1U
        : C.format == audio_format::right_justified ? 2U
                                                    : 3U;
      detail::set_reg<"spi", "i2scfgr">(G, 0);
      detail::set<"spi", "i2scfgr">(
        G, detail::value<"i2smod">{1},
        detail::value<"i2scfg">{2}, // controller transmit
        detail::value<"i2sstd">{std_bits},
        detail::value<"pcmsync">{C.format == audio_format::pcm_long ? 1U : 0U},
        detail::value<"datlen">{C.bits == 16   ? 0U
                                : C.bits == 24 ? 1U
                                               : 2U},
        detail::value<"chlen">{wide ? 1U : 0U});
      detail::set<"spi", "i2spr">(G, detail::value<"i2sdiv">{clock.div},
                                  detail::value<"odd">{clock.odd ? 1U : 0U},
                                  detail::value<"mckoe">{C.mclk ? 1U : 0U});
      fill(0);
      fill(1);
      detail::set<"spi", "cr2">(G, detail::value<"txdmaen">{1});
      Dma::template start_circular<2>(
        DmaDir::to_peripheral, detail::reg_address<"spi", "dr">(G),
        buffer.data(), static_cast<std::uint16_t>(items));
      detail::set<"spi", "i2scfgr">(G, detail::value<"i2se">{1});
    }

    /// I2SE and the DMA off; the frame going out is cut short.
    /// shortcut: no wait for TXE and not BSY first (RM0383 20.4.9), so the
    /// last frame may click; fine for a stop that's followed by silence.
    static void stop() {
      detail::set<"spi", "i2scfgr">(G, detail::value<"i2se">{0});
      Dma::stop();
      detail::set<"spi", "cr2">(G, detail::value<"txdmaen">{0});
    }

    /// Whether the DMA is moving frames.
    static auto running() -> bool {
      return Dma::running();
    }

    /// Renders half h (0 or 1) and puts it in wire order.
    /// @param h the half.
    static void fill(int h) {
      std::span<frame_type> const half{buffer.data() + h * C.frames, C.frames};
      Handler::render(half);
      if constexpr (wide) {
        // The DR takes a 32-bit sample MSB halfword first; memory holds it LSB
        // first.
        for (auto &f : half) {
          for (auto &s : f.ch) {
            auto const u = static_cast<std::uint32_t>(s);
            s            = static_cast<std::int32_t>(u << 16U | u >> 16U);
          }
        }
      }
    }

    static constexpr auto name =
      decltype(G)::name; ///< The instance name, e.g. "spi2".

    /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_i2s"},
                    flow::log_policies::none> {};

    static constexpr std::size_t irq_priority =
      4; ///< Above the mid-range: a late half is a click.

    /// The TX DMA stream's interrupt, for hal::interrupts.
    using irq = interrupt::irq<Dma::irq_name,
                               device_irq<Dma::irq_name>,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;

    /// What the interrupt does: render the half the DMA has just left.
    static void on_half() {
      if (auto const h = Dma::take_half(); h >= 0) {
        fill(h);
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
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
