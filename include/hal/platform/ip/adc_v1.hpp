#pragma once

/// @defgroup adc_v1 adc_v1
/// @ingroup ip
/// ADC with SR/CR1/CR2/SQR (F1, F2, F4, L1), 12 bits, one software-started
/// conversion at a time, timeouts on hal::clock. F1 calibrates at init and
/// has its prescaler in RCC CFGR; F2/F4 have it in the ADC common block; L1
/// (HSI16-clocked) in the ADC's own CCR.
/// With a DMA channel, scan() converts up to 16 channels in one sequence;
/// adc_scan_v1 scans continuously on a timer into a circular buffer.
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/ip/tim_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal {
/// @addtogroup adc_v1
/// @{

/// ADC settings.
struct adc_config {
  millivolts vref =
    3300 *
    mp_units::si::milli<mp_units::si::volt>; ///< VREF+, the full-scale voltage.
  /// Sample every channel at least this long; 0: as long as it can, for any
  /// source. The datasheet's RAIN table says what a source needs; the
  /// temperature sensor and VREFINT need 3 to 17 us.
  std::uint32_t sample_ns = 0;
};

namespace detail {
  /// SMPx codes 0 to 7, in half ADC clocks.
  using adc_sample_times = std::array<std::uint16_t, 8>;

  /// The shortest setting of at least ns.
  /// @param times what the ADC has.
  /// @param clk the ADC clock.
  /// @param ns the time; 0 gives the longest.
  /// @return the code; 8 when ns is out of reach.
  constexpr auto adc_sample_code(adc_sample_times const &times,
                                 std::uint32_t           clk,
                                 std::uint32_t           ns) -> std::uint32_t {
    if (ns == 0) {
      return 7;
    }
    std::uint32_t code = 0;
    while (code < 8 and std::uint64_t{times[code]} * 1'000'000'000 <
                          std::uint64_t{ns} * clk * 2) {
      ++code;
    }
    return code;
  }

  /// The code in every channel's three bits.
  constexpr auto adc_sample_fields(std::uint32_t code) -> std::uint32_t {
    return code * 0111'1111'111U;
  }
} // namespace detail

namespace ip {
  /// @addtogroup adc_v1
  /// @{

  /// ADC v1 (F1, F2, F4): hal::adc_device with an optional DMA scan.
  /// @tparam G the instance.
  /// @tparam C its configuration.
  /// @tparam Dma a DMA channel for scan(), or no_dma.
  template <auto G, adc_config C, typename Dma = no_dma>
  struct adc_v1 : adc_base {
    static constexpr unsigned   bits = 12; ///< Resolution.
    static constexpr millivolts full_scale =
      C.vref; ///< The voltage of code 2^bits: VREF+.

    /// The F1 variant: calibration bits, prescaler in RCC.
    static constexpr bool f1 = detail::has_field<"adc", "cr2", "cal", G>;
    /// The L1 variant: clocked from HSI16, CCR in the ADC itself, SQ1 in
    /// SQR5, channels 0 to 9 sampled per SMPR3.
    static constexpr bool l1 = detail::has_reg<"adc", "sqr5", G>;

    /// ADCCLK limit: 14 MHz on F1, 36 MHz on F2/F4 (VDDA 2.4 V and up).
    /// The APB2 clock feeding the prescaler.
    static constexpr std::uint32_t pclk = bus_hz<G>;
    static constexpr std::uint32_t limit =
      f1 ? 14'000'000 : 36'000'000; ///< ADCCLK maximum.
    /// Prescaler code 0 to 3: PCLK2 / 2, 4, 6, 8; on L1 0, HSI16 / 1.
    static constexpr std::uint32_t adcpre = [] {
      if (l1) {
        return 0U;
      }
      std::uint32_t code = 0;
      while (code < 3 and pclk / (2 * (code + 1)) > limit) {
        ++code;
      }
      return code;
    }();
    static_assert(pclk / (2 * (adcpre + 1)) <= limit,
                  "hal: APB2 too fast for the ADC prescaler");
    /// The ADC clock.
    static constexpr std::uint32_t adcclk =
      l1 ? 16'000'000 : pclk / (2 * (adcpre + 1));

    /// F1: 1.5 to 239.5 ADC clocks; L1: 4 to 384; F2, F4, F7: 3 to 480.
    static constexpr detail::adc_sample_times sample_times =
      f1   ? detail::adc_sample_times{3, 15, 27, 57, 83, 111, 143, 479}
      : l1 ? detail::adc_sample_times{8, 18, 32, 48, 96, 192, 384, 768}
           : detail::adc_sample_times{6, 30, 56, 112, 168, 224, 288, 960};
    static constexpr std::uint32_t sample =
      detail::adc_sample_code(sample_times, adcclk, C.sample_ns); ///< SMPx.
    static_assert(sample < 8,
                  "hal: the ADC can't sample that long: lower sample_ns");
    /// ADC clocks a conversion takes: the sample time and 12 (F1 12.5).
    static constexpr std::uint32_t cycles =
      (sample_times[sample] + (f1 ? 25U : 24U) + 1U) / 2U;
    static constexpr std::uint32_t smpr2 =
      detail::adc_sample_fields(sample); ///< Channels 0 to 9.
    static constexpr std::uint32_t smpr1 =
      smpr2 & (f1 ? 0x00FF'FFFFU : 0x07FF'FFFFU); ///< Channels 10 and up.

    /// SR reads that outlast tSTAB (3 us at most).
    static constexpr std::uint32_t stab_polls =
      3 * (mcu::config::clocks::hclk_hz / 1'000'000);

    /// Clock, prescaler, sample times, power on, internal channels on; F1 also
    /// calibrates and selects SWSTART.
    /// @return nothing, or Error::timeout when the calibration never ends (F1).
    static auto init() -> result<> {
      enable_clock<G>();
      if constexpr (f1) {
        detail::set<"rcc", "cfgr">(mcu::rcc, detail::value<"adcpre">{adcpre});
      } else if constexpr (l1) {
        detail::set<"rcc", "cr">(mcu::rcc, detail::value<"hsion">{1});
        if (auto r = detail::poll([] {
              return detail::get<"rcc", "cr", "hsirdy">(mcu::rcc) != 0;
            });
            !r) {
          return r; // HSI never came up
        }
        detail::set<"adc", "ccr">(G, detail::value<"adcpre">{adcpre});
      } else {
        static_assert(detail::group<mcu::adc_common>,
                      "hal: no ADC common block (prescaler) on this part");
        detail::set<"adc", "ccr">(mcu::adc_common,
                                  detail::value<"adcpre">{adcpre});
      }
      if constexpr (not std::is_same_v<Dma, no_dma>) {
        Dma::init();
      }
      detail::set_reg<"adc", "smpr2">(G, smpr2);
      detail::set_reg<"adc", "smpr1">(G, smpr1);
      if constexpr (l1) {
        detail::set_reg<"adc", "smpr3">(G, smpr2); // channels 0 to 9
      }
      detail::set<"adc", "cr2">(G, detail::value<"adon">{1});
      // shortcut: the temperature sensor and VREFINT (channels 16, 17) always
      // on, a few uA; enable them on demand if that matters.
      if constexpr (f1) {
        detail::set<"adc", "cr2">(G, detail::value<"tsvrefe">{1});
      } else if constexpr (l1) {
        detail::set<"adc", "ccr">(G, detail::value<"tsvrefe">{1});
      } else {
        detail::set<"adc", "ccr">(mcu::adc_common, detail::value<"tsvrefe">{1});
      }
      // tSTAB (1 us F1, 3 us F4): an SR read takes a cycle or more.
      for (std::uint32_t i = 0; i < stab_polls; ++i) {
        static_cast<void>(detail::get_reg<"adc", "sr">(G));
      }
      if constexpr (f1) {
        // Writing CR2 with ADON set starts a conversion only when no other bit
        // changes, so these writes do not.
        auto const expired =
          clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>);
        detail::set<"adc", "cr2">(G, detail::value<"rstcal">{1});
        while (detail::get<"adc", "cr2", "rstcal">(G) != 0) {
          if (expired()) {
            return std::unexpected(Error::timeout);
          }
        }
        detail::set<"adc", "cr2">(G, detail::value<"cal">{1});
        while (detail::get<"adc", "cr2", "cal">(G) != 0) {
          if (expired()) {
            return std::unexpected(Error::timeout);
          }
        }
        // Regular group started by SWSTART (EXTSEL 7).
        detail::set<"adc", "cr2">(G, detail::value<"extsel">{7},
                                  detail::value<"exttrig">{1});
      }
      return {};
    }

    /// One software-started conversion.
    /// @param channel 0 to 17 (F1) or 18 (F4); 16 and up are internal
    /// (temperature, VREFINT, VBAT).
    /// @param timeout for the conversion.
    /// @return the 12-bit code, or Error::timeout.
    static auto convert(unsigned channel, milliseconds timeout)
      -> result<std::uint16_t> {
      auto const expired = clock{}.deadline(timeout);
      detail::set_reg<"adc",
                      l1 ? stdx::ct_string{"sqr5"} : stdx::ct_string{"sqr3"}>(
        G, channel & 0x1FU); // one conversion: SQ1
      detail::set<"adc", "cr2">(G, detail::value<"swstart">{1});
      while (detail::get<"adc", "sr", "eoc">(G) == 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      // Reading DR clears EOC.
      return static_cast<std::uint16_t>(detail::get_reg<"adc", "dr">(G) &
                                        0xFFFFU);
    }

    /// One conversion that goes before the regular ones, so also while a
    /// stream scans (an injected conversion).
    /// @param channel as convert().
    /// @param timeout for the conversion.
    /// @return the 12-bit code, or Error::timeout.
    static auto inject(unsigned channel, milliseconds timeout)
      -> result<std::uint16_t> {
      constexpr std::uint32_t jeoc    = 1U << 2; // rc_w0: 1s leave the others
      auto const              expired = clock{}.deadline(timeout);
      detail::set_reg<"adc", "sr">(G, ~jeoc);
      // JL = 0: the one conversion is JSQ4.
      detail::set_reg<"adc", "jsqr">(G, (channel & 0x1FU) << 15U);
      auto const cr2 = detail::get_reg<"adc", "cr2">(G);
      if constexpr (f1) { // JEXTTRIG, JEXTSEL 7 (JSWSTART), JSWSTART
        detail::set_reg<"adc", "cr2">(G, cr2 | 1U << 15 | 7U << 12);
        detail::set_reg<"adc", "cr2">(G, cr2 | 1U << 15 | 7U << 12 | 1U << 21);
      } else {
        detail::set_reg<"adc", "cr2">(G, cr2 | 1U << 22);
      }
      while ((detail::get_reg<"adc", "sr">(G) & jeoc) == 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return static_cast<std::uint16_t>(detail::get_reg<"adc", "jdr1">(G) &
                                        0xFFFFU);
    }

    /// One conversion of each channel in order, moved by the DMA channel.
    /// F1: ADC1 only (ADC2 has no DMA request).
    /// @param channels 1 to 16 channel numbers.
    /// @param out the codes, the same size as channels.
    /// @param timeout for the whole sequence.
    /// @return nothing, Error::bus for bad sizes or a DMA transfer error,
    /// Error::timeout.
    static auto scan(std::span<std::uint8_t const> channels,
                     std::span<std::uint16_t>      out,
                     milliseconds                  timeout) -> result<>
    requires(not std::is_same_v<Dma, no_dma>)
    {
      // shortcut: F1-F4 sequence layout; L1's (SQ1 in SQR5, length in SQR1
      // 24:20) when a scan on L1 is needed.
      static_assert(not l1, "hal: ADC scan on L1 not implemented yet");
      auto const n = static_cast<std::uint32_t>(channels.size());
      if (n == 0 or n > 16 or out.size() != channels.size()) {
        return std::unexpected(Error::bus);
      }
      // SQ1-6 in SQR3, SQ7-12 in SQR2, SQ13-16 and the length L in SQR1.
      std::uint32_t sqr[3] = {(n - 1U) << 20U, 0, 0};
      for (std::uint32_t i = 0; i < n; ++i) {
        sqr[2 - i / 6] |= (channels[i] & 0x1FU) << (5U * (i % 6));
      }
      detail::set_reg<"adc", "sqr1">(G, sqr[0]);
      detail::set_reg<"adc", "sqr2">(G, sqr[1]);
      detail::set_reg<"adc", "sqr3">(G, sqr[2]);
      Dma::template start<2>(DmaDir::to_memory,
                             detail::reg_address<"adc", "dr">(G), out.data(),
                             static_cast<std::uint16_t>(n));
      detail::set<"adc", "cr1">(G, detail::value<"scan">{1});
      detail::set<"adc", "cr2">(G, detail::value<"dma">{1});
      detail::set<"adc", "cr2">(G, detail::value<"swstart">{1});
      auto const r = Dma::wait(timeout);
      // Back to single conversions (convert() sets SQ1 only); F4 needs DMA
      // cleared before the next scan anyway.
      detail::set<"adc", "cr2">(G, detail::value<"dma">{0});
      detail::set<"adc", "cr1">(G, detail::value<"scan">{0});
      detail::set_reg<"adc", "sqr1">(G, 0);
      return r;
    }
  };

  /// What the continuous scans of every ADC share: the circular buffer and the
  /// DMA interrupt that hands each finished half to Handler::consume.
  ///
  /// The DMA writes memory, not the Cortex-M7's data cache: with the cache on
  /// (F7, H7), invalidate the half at the start of consume(). On H7 keep .bss
  /// out of the DTCM RAM, which the DMA doesn't reach.
  /// @tparam G the instance.
  /// @tparam C channels, order, rate, scans per half.
  /// @tparam Handler a stream_sink of frame_type.
  /// @tparam Dma the ADC's DMA channel or stream.
  /// @tparam Timer paces the scans.
  template <auto            G,
            adc_scan_config C,
            typename Handler,
            typename Dma,
            auto Timer = mcu::tim3>
  struct adc_scan_base {
    static constexpr adc_scan_config settings =
      C; ///< The scan settings (hal::adc_stream).
    using frame_type =
      frame<std::uint16_t, C.channels>; ///< One scan's codes, in order.
    /// Paces the scans: its TRGO is EXTSEL's trigger.
    /// shortcut: one timer a part; pick the trigger when two scans need
    /// different ones.
    using trigger = periodic_v1<Timer, C.rate>;

    static_assert(
      requires { Dma::irq_name; },
      "hal: ADC stream needs a DMA channel or stream (hal::dma<...>)");
    static_assert(C.channels >= 1 and C.channels <= 16,
                  "hal: ADC scan of 1 to 16 channels");
    static_assert(
      stream_sink<Handler, frame_type>,
      "hal: Handler needs static void consume(std::span<frame_type const>)");

    /// The two halves the DMA fills round, scan by scan.
    alignas(4) static inline std::array<frame_type, 2 * C.frames> buffer{};
    static constexpr auto items = sizeof(buffer) / 2; ///< Halfwords in buffer.
    static_assert(items <= 0xFFFF, "hal: ADC scan buffer over 65535 codes");

    /// Whether the DMA is moving codes.
    static auto running() -> bool {
      return Dma::running();
    }

    /// What the interrupt does: hand the half just filled to the handler.
    static void on_half() {
      if (auto const h = Dma::take_half(); h >= 0) {
        Handler::consume(
          std::span<frame_type const>{buffer.data() + h * C.frames, C.frames});
      }
    }

    static constexpr auto name =
      decltype(G)::name; ///< The instance name, e.g. "adc1".

    /// The DMA interrupt's flow. Unlogged: it runs every half buffer.
    struct irq_flow :
      flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_scan"},
                    flow::log_policies::none> {};

    static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

    /// The DMA's interrupt, for hal::interrupts.
    using irq = interrupt::irq<Dma::irq_name,
                               device_irq<Dma::irq_name>,
                               irq_priority,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               irq_flow>;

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

  /// Continuous scans (hal::adc_stream, F1/F2/F4/F7/L1): TIM3's update event
  /// (TRGO) starts each scan of C.order and the DMA moves the codes round a
  /// circular buffer.
  /// @tparam G the instance (F1: ADC1, the only one with both).
  /// @tparam C channels, order, rate, scans per half.
  /// @tparam Handler a stream_sink of frame_type.
  /// @tparam Dma the ADC's DMA (F1, L1: DMA1 channel 1; F4 ADC1: DMA2 stream 0
  /// or 4, channel 0).
  template <auto G, adc_scan_config C, typename Handler, typename Dma>
  struct adc_scan_v1 : adc_scan_base<G, C, Handler, Dma> {
    using base = adc_scan_base<G, C, Handler, Dma>; ///< The shared part.
    using adc =
      adc_v1<G, adc_config{.sample_ns = C.sample_ns}, Dma>; ///< Sets
                                                            ///< the ADC up.

    static_assert(not adc::f1 or (base::name != stdx::ct_string{"adc2"} and
                                  base::name != stdx::ct_string{"adc3"}),
                  "hal: ADC stream on F1 is ADC1 only: ADC2 has no DMA, ADC3 "
                  "no TIM3 trigger");
    static_assert(std::uint64_t{adc::cycles} * C.channels * hz<C.rate> <
                    adc::adcclk,
                  "hal: ADC scan takes longer than its period: lower the rate, "
                  "the channels or sample_ns");

    /// The ADC (init as adc_v1), the sequence, DMA circular, then the timer.
    /// When the ADC's calibration fails (F1) it stays off: see running().
    static void start() {
      enable_clock<G>();
      stop(); // whatever it was doing: a sequence starts at its first channel
      if (not adc::init()) {
        return;
      }
      detail::set_reg<"adc", "sr">(G, 0); // an old OVR would hold it up
      // Six positions a register, the length in SQR1.
      constexpr std::uint32_t length = (C.channels - 1U) << 20U;
      std::uint32_t           sq[3]{};
      for (std::uint32_t i = 0; i < C.channels; ++i) {
        sq[i / 6] |= (C.order[i] & 0x1FU) << (5U * (i % 6));
      }
      if constexpr (adc::l1) {
        detail::set_reg<"adc", "sqr1">(G, length);
        detail::set_reg<"adc", "sqr3">(G, sq[2]);
        detail::set_reg<"adc", "sqr4">(G, sq[1]);
        detail::set_reg<"adc", "sqr5">(G, sq[0]);
      } else {
        detail::set_reg<"adc", "sqr1">(G, length | sq[2]);
        detail::set_reg<"adc", "sqr2">(G, sq[1]);
        detail::set_reg<"adc", "sqr3">(G, sq[0]);
      }
      detail::set<"adc", "cr1">(G, detail::value<"scan">{1});
      Dma::template start_circular<2>(
        DmaDir::to_memory, detail::reg_address<"adc", "dr">(G),
        base::buffer.data(), static_cast<std::uint16_t>(base::items));
      if constexpr (adc::f1) { // EXTSEL 4: TIM3 TRGO; init() set EXTTRIG
        detail::set<"adc", "cr2">(G, detail::value<"dma">{1},
                                  detail::value<"extsel">{4});
      } else {
        // DDS: requests go on after the last one (circular); EXTSEL 8 (L1: 4)
        // TIM3 TRGO, EXTEN rising.
        detail::set<"adc", "cr2">(
          G, detail::value<"dma">{1}, detail::value<"dds">{1},
          detail::value<"extsel">{adc::l1 ? 4 : 8}, detail::value<"exten">{1});
      }
      base::trigger::start();
    }

    /// The timer, the ADC and the DMA off; adc_v1's init() turns the ADC on
    /// again for single conversions.
    static void stop() {
      base::trigger::stop();
      detail::set_reg<"adc", "cr2">(G, 0); // ADON off ends a running sequence
      detail::set<"adc", "cr1">(G, detail::value<"scan">{0});
      detail::set_reg<"adc", "sqr1">(G, 0); // convert() sets SQ1 only
      Dma::stop();
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
