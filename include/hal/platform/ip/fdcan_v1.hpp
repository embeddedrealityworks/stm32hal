#pragma once

/// @defgroup fdcan_v1 fdcan_v1
/// @ingroup ip
/// FDCAN (C0, G0, G4, H5, L5, U3, U5 with the fixed message RAM layout; H7
/// with the configurable one), polled. Each instance has 212 words of message
/// RAM at fixed offsets (RM0440 44.3.3): 28 11-bit and 8 29-bit filters, two
/// receive FIFOs of 3, a TX event FIFO and 3 TX buffers, 72 bytes an element.
/// No filters: every frame goes to RX FIFO 0 (RXGFC at reset). TX buffers as
/// a FIFO (TXBC.TFQM at reset). Whole-register access only, like bxCAN.
#include <hal/can.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>

#include <stm32/clock.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_stopped.hpp>
#include <async/let_value.hpp>
#include <async/sequence.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup fdcan_v1
/// @{

/// @cond INTERNAL
namespace fdcan_detail {
  struct timing {
    std::uint32_t brp, ts1, ts2; ///< counts; the registers take them minus one
  };

  /// The most time quanta per bit (Max down to Min) the kernel clock divides
  /// into exactly with the prescaler at most MaxBrp and the segments in range,
  /// the sample point at Sp/8 of the bit.
  constexpr auto find_timing(std::uint32_t clk,
                             std::uint32_t bitrate,
                             std::uint32_t max_n,
                             std::uint32_t min_n,
                             std::uint32_t max_brp,
                             std::uint32_t max_ts1,
                             std::uint32_t max_ts2,
                             std::uint32_t sp) -> timing {
    for (std::uint32_t n = max_n; n >= min_n; --n) {
      if (bitrate * n == 0 or clk % (bitrate * n) != 0 or
          clk / (bitrate * n) > max_brp) {
        continue;
      }
      std::uint32_t const ts1 =
        (n * sp + 4) / 8 - 1; // the sync segment is 1 tq
      std::uint32_t const ts2 = n - 1 - ts1;
      if (ts1 <= max_ts1 and ts2 >= 1 and ts2 <= max_ts2) {
        return {clk / (bitrate * n), ts1, ts2};
      }
    }
    return {0, 0, 0};
  }

  /// Nominal phase: NBRP to 512, NTSEG1 to 256, NTSEG2 to 128; 87.5%.
  constexpr auto nominal(std::uint32_t clk, std::uint32_t bitrate) -> timing {
    return find_timing(clk, bitrate, 80, 8, 512, 256, 128, 7);
  }

  /// Data phase: DBRP to 32, DTSEG1 to 32, DTSEG2 to 16; 75%.
  constexpr auto data(std::uint32_t clk, std::uint32_t bitrate) -> timing {
    return find_timing(clk, bitrate, 25, 4, 32, 32, 16, 6);
  }

  /// The HSE's frequency when it is the oscillator behind SYSCLK, else 0.
  template <typename Osc>
  constexpr std::uint32_t hse_hz = 0;
  template <std::uint32_t Hz, bool B>
  constexpr std::uint32_t hse_hz<stm32::clock::hse<Hz, B>> = Hz;

  /// Bytes for each DLC code: 0-8, then 12, 16, 20, 24, 32, 48, 64.
  inline constexpr std::array<std::uint8_t, 16> dlc_bytes{
    0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

  /// The smallest DLC carrying len bytes (an FD length not in the table rounds
  /// up).
  constexpr auto dlc_of(std::uint8_t len) -> std::uint32_t {
    std::uint32_t d = 0;
    while (d < 15 and dlc_bytes[d] < len) {
      ++d;
    }
    return d;
  }

  /// SRAMCAN, the message RAM, by family and FDCAN1's address (secure
  /// aliases 0x5... as 0x4...); 0 where not known.
  /// shortcut: from the reference manuals (G0/C0 0x4000B400, G4 0x4000A400,
  /// H5/L5/U3/U5 0x4000AC00, H7 0x4000AC00); N6 and H7R/S not known. Read it
  /// from the part data when svd2groov carries it.
  constexpr auto sramcan(std::string_view family, std::uintptr_t fdcan1)
    -> std::uintptr_t {
    std::uintptr_t const alias = fdcan1 & 0xF000'0000U;
    switch (fdcan1 & 0x0FFF'FFFFU) {
    case 0x0000'6400U:
      return family == "g0" or family == "c0"   ? alias | 0xB400U
             : family == "g4" or family == "gb" ? alias | 0xA400U
                                                : 0;
    case 0x0000'A400U:
      return family == "h5" or family == "l5" or family == "u3" or
                 family == "u5"
               ? alias | 0xAC00U
               : 0;
    case 0x0000'A000U:
      return family == "h7" ? alias | 0xAC00U : 0; // FDCAN1/2 share it
    default:
      return 0;
    }
  }
} // namespace fdcan_detail

/// @endcond

/// FDCAN: send and receive of canfd_frame (FD on) or can_frame (classic),
/// polled, every frame accepted into RX FIFO 0. The fixed message RAM
/// layout, or on H7 the configurable one laid out the same way per
/// instance: RX FIFO 0 and the TX FIFO, 8 elements each, 64 data bytes.
/// @tparam G the instance (`mcu::fdcan1`).
/// @tparam C bit rates and mode.
/// @tparam Fd FD frames on (FDOE, BRSE); false: classic frames only.
/// @tparam Mem message RAM access (mapped_words on the chip).
template <auto G, canfd_config C, bool Fd, typename Mem = mapped_words>
struct fdcan_v1 {
  /// The kernel clock: PCLK where the reset selection is PCLK (C0, G0) or
  /// G4's FDCANSEL can pick it; HSE elsewhere, its reset selection.
  static constexpr bool pclk_reset =
    detail::has_reg<"rcc", "apbenr1", mcu::rcc>;
  static constexpr bool pclk_sel =
    detail::has_field<"rcc", "ccipr", "fdcansel", mcu::rcc>;
  /// The kernel clock's frequency, 0 without a known one.
  static constexpr std::uint32_t kernel_hz =
    pclk_reset or pclk_sel
      ? bus_hz<G>
      : fdcan_detail::hse_hz<
          stm32::clock::root_t<typename mcu::config::clocks::sysclk>>;
  static_assert(
    kernel_hz != 0,
    "hal: FDCAN runs from HSE on this part: clock the system from an HSE");

  /// The message RAM layout is set in SIDFC, RXF0C, TXBC... (H7), not fixed.
  static constexpr bool configurable = detail::has_reg<"fdcan", "sidfc", G>;
  static constexpr std::uintptr_t elements =
    configurable ? 8 : 3;                       ///< RX FIFO 0, TX FIFO.
  static constexpr std::uintptr_t element = 72; ///< Bytes an RX or TX element.
  static constexpr std::uintptr_t rx0_off =
    configurable ? 0 : 0x0B0; ///< RX FIFO 0.
  static constexpr std::uintptr_t tx_off =
    configurable ? elements * element : 0x278; ///< TX buffers.
  static constexpr std::uintptr_t ram_bytes =
    configurable ? 2 * elements * element : 0x350; ///< One instance's.
  /// The instance's registers, FDCAN1's, and the message RAM they share.
  static constexpr std::uintptr_t base =
    detail::reg_address<"fdcan", "crel">(G);
  static constexpr std::uintptr_t index = [] {
    constexpr std::string_view n{decltype(G)::name};
    return n.back() >= '1' and n.back() <= '9'
             ? static_cast<std::uintptr_t>(n.back() - '1')
             : 0U;
  }();
  static constexpr std::uintptr_t sramcan =
    fdcan_detail::sramcan(mcu::config::mcu_family, base - 0x400U * index);
  static_assert(
    sramcan != 0,
    "hal: FDCAN message RAM address not known for this part (N6, H7R/S)");

  static constexpr auto nt =
    fdcan_detail::nominal(kernel_hz, hz<C.bitrate>); ///< Nominal timing.
  static constexpr auto dt =
    fdcan_detail::data(kernel_hz, hz<C.data_bitrate>); ///< Data phase timing.
  static_assert(nt.brp != 0,
                "hal: no exact FDCAN nominal bit timing at this kernel clock");
  static_assert(not Fd or dt.brp != 0,
                "hal: no exact FDCAN data bit timing at this kernel clock");

  /// Clock on, message RAM cleared, bit timing and mode, then running. Leaving
  /// init waits for 11 recessive bits: a bus held dominant ends in
  /// Error::timeout.
  /// @return a sender; fails with Error::timeout.
  static auto init() -> async::sender auto {
    return result_of([]() -> result<> {
      if constexpr (pclk_sel) {
        detail::set<"rcc", "ccipr">(mcu::rcc,
                                    detail::value<"fdcansel">{2}); // PCLK1
      }
      enable_clock<G>();
      detail::set_reg<"fdcan", "cccr">(G, init_bit);
      if (auto r = detail::poll([] -> result<bool> {
            return (cccr() & init_bit) != 0;
          });
          !r) {
        return r;
      }
      detail::set_reg<"fdcan", "cccr">(G, init_bit | cce);
      if constexpr (configurable) {
        // No filters (SIDFC, XIDFC 0); RX FIFO 0 and the TX FIFO, 8 elements of
        // 64 data bytes, start addresses relative to the RAM (bits 15:2).
        constexpr std::uint32_t at = ram_at - sramcan;
        detail::set_reg<"fdcan", "sidfc">(G, 0);
        detail::set_reg<"fdcan", "xidfc">(G, 0);
        detail::set_reg<"fdcan", "rxf0c">(G, elements << 16U |
                                               ((at + rx0_off) & 0xFFFCU));
        detail::set_reg<"fdcan", "txbc">(
          G, elements << 24U | ((at + tx_off) & 0xFFFCU)); // TFQS; FIFO mode
        detail::set_reg<"fdcan", "rxesc">(G, 7U);          // F0DS: 64 bytes
        detail::set_reg<"fdcan", "txesc">(G, 7U);          // TBDS: 64 bytes
      }
      for (std::uintptr_t a  = 0; a < ram_bytes;
           a                += 4) { // undefined after reset
        Mem::store(ram() + a, 0);
      }
      // NSJW 31:25, NBRP 24:16, NTSEG1 15:8, NTSEG2 6:0; SJW = TSEG2.
      detail::set_reg<"fdcan", "nbtp">(G, (nt.ts2 - 1) << 25U |
                                            (nt.brp - 1) << 16U |
                                            (nt.ts1 - 1) << 8U | (nt.ts2 - 1));
      if constexpr (Fd) {
        // TDC 23, DBRP 20:16, DTSEG1 12:8, DTSEG2 7:4, DSJW 3:0; transmitter
        // delay compensation (TDCO at the sample point) above 1 Mbit/s.
        constexpr bool tdc = hz<C.data_bitrate> > 1'000'000;
        detail::set_reg<"fdcan", "dbtp">(
          G, (tdc ? 1U << 23U : 0U) | (dt.brp - 1) << 16U | (dt.ts1 - 1) << 8U |
               (dt.ts2 - 1) << 4U | (dt.ts2 - 1));
        if constexpr (tdc) {
          detail::set_reg<"fdcan", "tdcr">(
            G, std::min<std::uint32_t>(dt.brp * (dt.ts1 + 1), 127) << 8U);
        }
      }
      auto const m =
        static_cast<std::uint32_t>(C.mode); // bit 0 loopback, bit 1 silent
      detail::set_reg<"fdcan", "cccr">(
        G, init_bit | cce | ((m & 1U) != 0 ? test : 0U) |
             ((m & 2U) != 0 ? mon : 0U) | (Fd ? fdoe | brse : 0U));
      if ((m & 1U) != 0) {
        detail::set_reg<"fdcan", "test">(
          G, 1U << 4U); // LBCK; locked until CCCR.TEST is set
      }
      detail::set_reg<"fdcan", "cccr">(G, cccr() & ~(init_bit | cce));
      return detail::poll([] -> result<bool> {
        return (cccr() & init_bit) == 0;
      });
    });
  }

  /// Sends f (FD with Fd). The controller retries lost arbitration, errors and
  /// a frame that nobody acknowledges; if the sender is stopped, the request is
  /// cancelled.
  /// @param f the frame.
  /// @return a sender that completes when f has gone out.
  static auto send(canfd_frame const &f) -> async::sender auto
  requires Fd
  {
    std::uint32_t const dlc =
      fdcan_detail::dlc_of(f.fd ? f.len : std::min<std::uint8_t>(f.len, 8));
    return transmit(t0(f.id, f.extended, false),
                    dlc << 16U | (f.fd ? 1U << 21U : 0U) |
                      (f.fd and f.brs ? 1U << 20U : 0U),
                    std::span{f.data}.first(fdcan_detail::dlc_bytes[dlc]));
  }

  /// Sends a classic frame (RTR for f.remote); as send(canfd_frame).
  /// @param f the frame.
  /// @return a sender that completes when f has gone out.
  static auto send(can_frame const &f) -> async::sender auto {
    std::uint8_t const n = f.remote ? 0 : std::min<std::uint8_t>(f.dlc, 8);
    return transmit(t0(f.id, f.extended, f.remote),
                    std::uint32_t{std::min<std::uint8_t>(f.dlc, 8)} << 16U,
                    std::span{f.data}.first(n));
  }

  /// The next frame from RX FIFO 0 (classic frames with fd false).
  /// @return a sender that completes with the frame.
  static auto receive() -> async::sender auto
  requires Fd
  {
    return take([](std::uint32_t r0, std::uint32_t r1, std::uintptr_t data) {
      canfd_frame f{};
      f.extended = (r0 & xtd) != 0;
      f.id       = f.extended ? r0 & 0x1FFF'FFFFU : (r0 >> 18U) & 0x7FFU;
      f.fd       = (r1 & 1U << 21U) != 0;
      f.brs      = (r1 & 1U << 20U) != 0;
      f.len      = std::min(fdcan_detail::dlc_bytes[(r1 >> 16U) & 0xFU],
                            static_cast<std::uint8_t>(f.fd ? 64 : 8));
      copy_in(data, std::span{f.data}.first(f.len));
      return f;
    });
  }

  /// The next classic frame from RX FIFO 0 (an FD frame keeps its first 8
  /// bytes).
  /// @return a sender that completes with the frame.
  static auto receive() -> async::sender auto
  requires(not Fd)
  {
    return take([](std::uint32_t r0, std::uint32_t r1, std::uintptr_t data) {
      can_frame f{};
      f.extended = (r0 & xtd) != 0;
      f.remote   = (r0 & rtr) != 0;
      f.id       = f.extended ? r0 & 0x1FFF'FFFFU : (r0 >> 18U) & 0x7FFU;
      f.dlc      = static_cast<std::uint8_t>(std::min((r1 >> 16U) & 0xFU, 8U));
      if (not f.remote) {
        copy_in(data, std::span{f.data}.first(f.dlc));
      }
      return f;
    });
  }

  /// The instance's part of the message RAM.
  static constexpr std::uintptr_t ram_at = sramcan + index * ram_bytes;

  static auto ram() -> std::uintptr_t {
    return ram_at;
  }

private:
  static constexpr std::uint32_t init_bit = 1U << 0U, cce = 1U << 1U,
                                 mon = 1U << 5U, test = 1U << 7U,
                                 fdoe = 1U << 8U, brse = 1U << 9U; // CCCR
  static constexpr std::uint32_t xtd  = 1U << 30U,
                                 rtr  = 1U << 29U; // element word 0
  static constexpr std::uint32_t tfqf = 1U << 21U; // TXFQS

  static auto cccr() -> std::uint32_t {
    return detail::get_reg<"fdcan", "cccr">(G);
  }

  static constexpr auto t0(std::uint32_t id, bool extended, bool remote)
    -> std::uint32_t {
    return (extended ? (id & 0x1FFF'FFFFU) | xtd : (id & 0x7FFU) << 18U) |
           (remote ? rtr : 0U);
  }

  static void copy_in(std::uintptr_t a, std::span<std::uint8_t> out) {
    for (std::size_t i = 0; i < out.size(); i += 4) {
      auto const w = Mem::load(a + i);
      for (std::size_t k = 0; k < 4 and i + k < out.size(); ++k) {
        out[i + k] = static_cast<std::uint8_t>(w >> (8U * k));
      }
    }
  }

  /// Completes once ready() is true.
  /// shortcut: looks every millisecond or two, so RX FIFO 0 (3 frames, 8 on H7)
  /// overflows on a busy bus; use the FDCAN interrupts then.
  static auto when(auto ready) -> async::sender auto {
    return poll_until(async::just_result_of(ready), std::identity{});
  }

  struct tx_frame {
    std::uint32_t                w0, w1;
    std::uint8_t                 size;
    std::array<std::uint8_t, 64> data;
  };

  static auto transmit(std::uint32_t                 w0,
                       std::uint32_t                 w1,
                       std::span<std::uint8_t const> data) -> async::sender
    auto {
    tx_frame f{w0, w1, static_cast<std::uint8_t>(data.size()), {}};
    std::ranges::copy(data, f.data.begin());
    return async::just(std::uint32_t{0}) |
           async::let_value([f](std::uint32_t &buffer) { // its bit; 0: none yet
             return when([] {
                      return (detail::get_reg<"fdcan", "txfqs">(G) & tfqf) == 0;
                    }) |
                    async::seq(async::just_result_of([f, &buffer] {
                      buffer = request(f);
                    })) |
                    async::seq(when([&buffer] {
                      return (detail::get_reg<"fdcan", "txbto">(G) & buffer) !=
                             0;
                    })) |
                    async::let_stopped([&buffer] {
                      detail::set_reg<"fdcan", "txbcr">(G, buffer);
                      return async::just_stopped();
                    });
           });
  }

  /// Puts f in a free TX buffer and requests its transmission.
  /// @return the buffer's bit.
  static auto request(tx_frame const &f) -> std::uint32_t {
    std::uint32_t const  put = (detail::get_reg<"fdcan", "txfqs">(G) >> 16U) &
                               (configurable ? 0x1FU : 0x3U); // TFQPI
    std::uintptr_t const a   = ram() + tx_off + put * element;
    Mem::store(a, f.w0);
    Mem::store(a + 4, f.w1);
    for (std::size_t i = 0; i < f.size; i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 and i + k < f.size; ++k) {
        w |= std::uint32_t{f.data[i + k]} << (8U * k);
      }
      Mem::store(a + 8 + i, w);
    }
    detail::set_reg<"fdcan", "txbar">(G, 1U << put);
    return 1U << put;
  }

  /// Waits for RX FIFO 0, hands its oldest element to read, then acknowledges
  /// it.
  template <typename Read>
  static auto take(Read read) -> async::sender auto {
    return when([] {
             return (detail::get_reg<"fdcan", "rxf0s">(G) &
                     (configurable ? 0x7FU : 0xFU)) != 0;
           }) | // F0FL
           async::seq(async::just_result_of([read] {
             std::uint32_t const get =
               (detail::get_reg<"fdcan", "rxf0s">(G) >> 8U) &
               (configurable ? 0x3FU : 0x3U); // F0GI
             std::uintptr_t const a = ram() + rx0_off + get * element;
             auto const f = read(Mem::load(a), Mem::load(a + 4), a + 8);
             detail::set_reg<"fdcan", "rxf0a">(G, get);
             return f;
           }));
  }
};

/// @}
} // namespace erworks::hal::ip
