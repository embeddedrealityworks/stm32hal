#pragma once

/// @defgroup i2s_v1 i2s_v1
/// @ingroup ip
/// SPI in I2S mode as a hal::audio_port, one direction: a circular DMA buffer
/// whose halves the Handler renders (out) or consumes (in) from the channel's
/// interrupt. Here with I2SCFGR and I2SPR (F0 to F4, F7, G0, G4, L0, L1);
/// i2s_v2 has H5 and H7.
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
/// The clock of a controller: F2, F4 and F7 pick PLLI2S N and R and the
/// prescaler (I2SDIV, ODD) at compile time, or only the prescaler when the
/// board file sets PLLI2S (stm32_pll2_*). Ports that run together share
/// PLLI2S: give them one rate, or set it in the board file. The others divide
/// SYSCLK (F37x: the APB clock; F410: the PLL's R, stm32_pll_r; G0, G4: what
/// stm32_kernel_clocks gives i2s1, i2s2 or i2s3). A rate not made within 0.1%
/// is an error that says the nearest one; ask for that: 72 MHz makes 47872 Hz,
/// not 48000.
///
/// Both directions at once take two ports on one set of clock wires: a
/// controller, and a target (audio_role::target), either a second SPI or, on F3
/// and F4, the port's other half (`mcu::i2s2ext`, `mcu::i2s3ext`). Start the
/// target first: it finds the frame's start only when it is on before the
/// clocks run.
#include <hal/audio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp> // DmaDir
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/static_assert.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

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

  /// The number of the SPI G is or belongs to: 2 for spi2 and i2s2ext.
  template <auto G>
  constexpr char i2s_digit = [] {
    constexpr std::string_view n{decltype(G)::name};
    return n[n.find_first_of("123456789", n.starts_with("i2s") ? 3 : 0)];
  }();

  /// Pre and that number: "spi2", "i2s2".
  template <auto G, stdx::ct_string Pre>
  constexpr auto i2s_name = [] {
    char const c[] = {i2s_digit<G>, 0};
    return Pre + stdx::ct_string<2>{c, 1};
  }();

  /// I2SCFGR's name: H74x's SVD spells it CGFR.
  template <auto G>
  constexpr auto i2scfgr = [] {
    if constexpr (has_reg<"spi", "cgfr", G>) {
      return stdx::ct_string{"cgfr"};
    } else {
      return stdx::ct_string{"i2scfgr"};
    }
  }();

  /// G has I2S: ST's headers say which (IS_I2S_ALL_INSTANCE), as the SVDs give
  /// every SPI the registers. F0: not SPI2 of F04x; F1: not F100 and F102, nor
  /// F101 and F103 below 256 KB (F103RB).
  template <auto G>
  constexpr bool has_i2s = [] {
    constexpr std::string_view f = mcu::config::mcu_family;
    constexpr std::string_view l = mcu::config::mcu_line;
    // "STM32F103RBTx": the letter at 10 is the flash size.
    constexpr std::string_view n = mcu::config::mcu_name;
    constexpr bool             f1 =
      n[8] == '5' or n[8] == '7' or
      ((n[8] == '1' or n[8] == '3') and n[10] >= 'C' and n[10] <= 'G');
    constexpr std::string_view have =
      f == "f0"   ? (l == "f0x0"   ? ""
                     : n[7] == '4' ? "1"
                                   : "12")
      : f == "f1" ? (f1 ? "23" : "")
      : f == "f3" ? (l.starts_with("f37") ? "123" : "23")
      : f == "f2" or f == "g4" or f == "l1"                  ? "23"
      : l == "f410"                                          ? "125"
      : l.starts_with("f41") and l[3] <= '3' and l[3] >= '1' ? "12345"
      : l == "f423"                                          ? "12345"
      : f == "f7" or l == "f446"                             ? "123"
      : f == "f4"                                            ? "23"
      : f == "g0" ? (l.starts_with("g0b") or l.starts_with("g0c") ? "12" : "1")
      : f == "l0" ? "2"
      : l.starts_with("h7a") or l.starts_with("h7b") or l.starts_with("h7r") or
          l.starts_with("h7s")
        ? "1236"
        : "123"; // H5, H7
    return have.contains(i2s_digit<G>);
  }();

  /// I2SCLK where it isn't PLLI2S.
  template <auto G>
  constexpr std::uint32_t i2s_source_hz = [] {
    using clocks     = mcu::config::clocks;
    constexpr auto k = clk::kernel_of<clocks, rcc_t, i2s_name<G, "i2s">>;
    if constexpr (k.has_mux) { // F410, G0, G4
      return k.hz;
    } else if constexpr (std::string_view{mcu::config::mcu_line}.starts_with(
                           "f37")) {
      return bus_hz<G>;
    } else {
      return std::uint32_t{clocks::sysclk_hz};
    }
  }();

  /// I2SCLK cycles per frame over the prescaler.
  constexpr auto i2s_per_frame(audio_config const &c) -> std::uint32_t {
    return c.mclk ? 256 : c.bits > 16 ? 64 : 32;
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

  /// The registers of SPI v1 in I2S mode, for i2s_port.
  /// @tparam G the SPI, or its other half (`mcu::i2s2ext`).
  /// @tparam C the port settings.
  /// @tparam In receive.
  template <auto G, audio_config C, bool In>
  struct i2s_regs_v1 {
    static constexpr bool controller = C.role == audio_role::controller;
    /// The other half of a port, which has only a target's part to play.
    static constexpr bool extension =
      std::string_view{decltype(G)::name}.starts_with("i2s");
    static_assert(not(extension and controller),
                  "hal: I2SxEXT is a target: .role = audio_role::target");
    static constexpr bool plli2s =
      detail::has_reg<"rcc", "plli2scfgr", mcu::rcc>;
    static_assert(not controller or plli2s or detail::i2s_source_hz<G> != 0,
                  "hal: F410's I2S runs on the PLL's R: set stm32_pll_r");

    /// The DR takes and gives a 32-bit sample MSB halfword first.
    static constexpr bool halfwords = true;

    /// The clock settings for C.rate.
    static constexpr detail::i2s_clock clock = [] {
      using clocks = mcu::config::clocks;
      if constexpr (not controller) {
        return detail::i2s_clock{};
      } else if constexpr (plli2s) {
        return detail::i2s_clock_of<clocks, G>(hz<C.rate>,
                                               detail::i2s_per_frame(C));
      } else {
        return detail::i2s_prescaler(detail::i2s_source_hz<G>, hz<C.rate>,
                                     detail::i2s_per_frame(C));
      }
    }();

    /// I2SCFGR but I2SE (bit 10): I2SMOD, I2SCFG, PCMSYNC, I2SSTD, DATLEN,
    /// CHLEN. By bits: G0's SVD calls I2SE SE2.
    static constexpr std::uint32_t i2se = 1U << 10;
    static constexpr std::uint32_t cfg =
      1U << 11 | (controller ? 2U : 0U) << 8 | (In ? 1U : 0U) << 8 |
      (C.format == audio_format::pcm_long ? 1U << 7 : 0U) |
      (C.format == audio_format::i2s               ? 0U
       : C.format == audio_format::left_justified  ? 1U
       : C.format == audio_format::right_justified ? 2U
                                                   : 3U)
        << 4 |
      (C.bits == 16   ? 0U
       : C.bits == 24 ? 1U
                      : 2U)
        << 1 |
      (C.bits > 16 ? 1U : 0U);
    static constexpr std::uint32_t dmaen = In ? 1U : 2U; ///< CR2.

    /// DR's bus address.
    static auto data() -> std::uint32_t {
      return detail::reg_address<"spi", "dr">(G);
    }

    /// Clocks and the port, off.
    static void configure() {
      if constexpr (extension) {
        detail::enable_by_name<detail::i2s_name<G, "spi">>();
      } else {
        enable_clock<G>();
      }
      if constexpr (clock.n != 0) { // else clockconfig() started it
        start_pll();
      } else if constexpr (controller and not plli2s) {
        detail::clk::enable_kernel<mcu::config::clocks,
                                   detail::i2s_name<G, "i2s">>(mcu::rcc);
      }
      detail::set_reg<"spi", "i2scfgr">(G, 0);
      detail::set_reg<"spi", "i2scfgr">(G, cfg);
      if constexpr (controller) {
        detail::set_reg<"spi", "i2spr">(
          G, clock.div | (clock.odd ? 1U << 8 : 0U) | (C.mclk ? 1U << 9 : 0U));
      }
      if constexpr (In) {
        // What an earlier run left would shift the channels: up to 4 halfwords
        // where there is a FIFO. DR, then SR, clears OVR too.
        for (int i = 0; i < 4; ++i) {
          static_cast<void>(detail::get_reg<"spi", "dr">(G));
          static_cast<void>(detail::get_reg<"spi", "sr">(G));
        }
      }
    }

    /// DMA requests and the port on.
    static void on() {
      detail::set_reg<"spi", "cr2">(G,
                                    detail::get_reg<"spi", "cr2">(G) | dmaen);
      detail::set_reg<"spi", "i2scfgr">(G, cfg | i2se);
    }

    /// The port and its DMA requests off.
    static void off() {
      detail::set_reg<"spi", "i2scfgr">(G, cfg);
      detail::set_reg<"spi", "cr2">(G,
                                    detail::get_reg<"spi", "cr2">(G) & ~dmaen);
    }

  private:
    /// PLLI2S at clock; left alone when it is, as another port may run on it.
    static void start_pll() {
      // Written whole: bits 5:0 are PLLI2SM on the parts that have it (F411,
      // F446; the SVD calls them reserved), reserved on the others.
      std::uint32_t const v     = clock.r << 28U | clock.n << 6U |
                                  detail::pll_m<mcu::config::clocks, G>();
      auto const          ready = [] -> result<bool> {
        return detail::get<"rcc", "cr", "plli2srdy">(mcu::rcc) != 0;
      };
      if (*ready() and detail::get_reg<"rcc", "plli2scfgr">(mcu::rcc) == v) {
        return;
      }
      detail::set<"rcc", "cr">(mcu::rcc, detail::value<"plli2son">{0});
      detail::set_reg<"rcc", "plli2scfgr">(mcu::rcc, v);
      detail::set<"rcc", "cr">(mcu::rcc, detail::value<"plli2son">{1});
      static_cast<void>(detail::poll(ready));
    }
  };

  /// An SPI in I2S mode, one direction: a hal::audio_port.
  /// @tparam G the SPI instance (`mcu::spi2`...), or `mcu::i2s2ext`.
  /// @tparam C the port settings; mclk and rate mean nothing to a target.
  /// @tparam Handler a stream_source of audio_frame<C>, or a stream_sink (In).
  /// @tparam Dma the SPI's TX or RX DMA channel (hal::dma), from the request
  /// table.
  /// @tparam In receive.
  /// @tparam Regs the registers: i2s_regs_v1 or i2s_regs_v2.
  template <auto         G,
            audio_config C,
            typename Handler,
            typename Dma,
            bool In,
            typename Regs>
  struct i2s_port {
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
      requires { Dma::irq_name; }, "hal: I2S needs a DMA channel (hal::dma)");
    static_assert(detail::has_i2s<G>, "hal: this SPI has no I2S");
    static_assert(C.channels == 2, "hal: I2S is stereo; TDM needs SAI");
    static_assert(C.bits == 16 or C.bits == 24 or C.bits == 32,
                  "hal: I2S bits are 16, 24 or 32");
    static_assert(C.format != audio_format::tdm, "hal: TDM needs SAI");
    static_assert(C.role != audio_role::linked,
                  "hal: linked ports need SAI; here one is a target");

    /// The clock settings for C.rate; a target has none.
    static constexpr detail::i2s_clock clock = Regs::clock;

    using sample =
      typename decltype(frame_type::ch)::value_type; ///< One channel's sample.
    /// What the DMA moves at a time.
    static constexpr std::size_t unit = Regs::halfwords ? 2 : sizeof(sample);

    /// The two halves the DMA moves round, frame by frame.
    alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
    static constexpr auto items = sizeof(buffer) / unit; ///< Units in buffer.
    static_assert(items <= 0xFFFF,
                  "hal: I2S buffer over 65535 items (frames too large)");

    /// Clocks and the port; out: both halves rendered; then the DMA and I2S on.
    static void start() {
      if constexpr (C.role == audio_role::controller) {
        constexpr auto off =
          clock.hz > hz<C.rate> ? clock.hz - hz<C.rate> : hz<C.rate> - clock.hz;
        STATIC_ASSERT(clock.hz != 0 and std::uint64_t{off} * 1000 <= hz<C.rate>,
                      "hal: the I2S clock does not make this rate within 0.1%; "
                      "the nearest it makes is {} Hz (0: none)",
                      stdx::ct<clock.hz>());
      }
      Regs::configure();
      Dma::init();
      if constexpr (not In) {
        fill(0);
        fill(1);
      }
      Dma::template start_circular<unit>(
        In ? DmaDir::to_memory : DmaDir::to_peripheral, Regs::data(),
        buffer.data(), static_cast<std::uint16_t>(items));
      Regs::on();
    }

    /// I2S and the DMA off; the frame on the wire is cut short.
    /// shortcut: no wait for the last frame (RM0383 20.4.9), so it may click;
    /// fine for a stop that's followed by silence.
    static void stop() {
      Regs::off();
      Dma::stop();
    }

    /// Whether the DMA is moving frames.
    static auto running() -> bool {
      return Dma::running();
    }

    /// Out: renders half h (0 or 1) and puts it in wire order.
    /// @param h the half.
    static void fill(int h)
    requires(not In)
    {
      Handler::render(half(h));
      reorder(half(h));
    }

    /// In: puts half h (0 or 1) in memory order and hands it over.
    /// @param h the half.
    static void take(int h)
    requires In
    {
      reorder(half(h));
      Handler::consume(std::span<frame_type const>{half(h)});
    }

    static constexpr auto name =
      decltype(G)::name; ///< The instance name, e.g. "spi2".

    /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_i2s"},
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
      flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_half"}>(
        [] {
          on_half();
        });

    /// Its cib configuration: the flow and its step.
    constexpr static auto config =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

  private:
    static auto half(int h) -> std::span<frame_type> {
      return {buffer.data() + h * C.frames, C.frames};
    }

    /// Memory holds a sample LSB halfword first.
    static void reorder(std::span<frame_type> frames) {
      if constexpr (Regs::halfwords and sizeof(sample) == 4) {
        for (auto &f : frames) {
          for (auto &s : f.ch) {
            auto const u = static_cast<std::uint32_t>(s);
            s            = static_cast<std::int32_t>(u << 16U | u >> 16U);
          }
        }
      }
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
