#pragma once

/// @file
/// FDCAN with the fixed message RAM layout (C0, G0, G4, H5, L5, U3, U5),
/// polled, timeouts on hal::clock. Each instance has 212 words of message RAM
/// at fixed offsets (RM0440 44.3.3): 28 11-bit and 8 29-bit filters, two
/// receive FIFOs of 3, a TX event FIFO and 3 TX buffers, 72 bytes an element.
/// No filters: every frame goes to RX FIFO 0 (RXGFC at reset). TX buffers as
/// a FIFO (TXBC.TFQM at reset). Whole-register access only, like bxCAN.
#include <hal/can.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/clock.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace erworks::hal::ip {

/// @cond INTERNAL
namespace fdcan_detail {
  struct timing {
    std::uint32_t brp, ts1, ts2; ///< counts; the registers take them minus one
  };

  /// The most time quanta per bit (Max down to Min) the kernel clock divides
  /// into exactly with the prescaler at most MaxBrp and the segments in range,
  /// the sample point at Sp/8 of the bit.
  constexpr auto find_timing(std::uint32_t clk, std::uint32_t bitrate, std::uint32_t max_n,
                             std::uint32_t min_n, std::uint32_t max_brp, std::uint32_t max_ts1,
                             std::uint32_t max_ts2, std::uint32_t sp) -> timing {
    for (std::uint32_t n = max_n; n >= min_n; --n) {
      if (bitrate * n == 0 or clk % (bitrate * n) != 0 or clk / (bitrate * n) > max_brp) {
        continue;
      }
      std::uint32_t const ts1 = (n * sp + 4) / 8 - 1; // the sync segment is 1 tq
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
  inline constexpr std::array<std::uint8_t, 16> dlc_bytes{0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

  /// The smallest DLC carrying len bytes (an FD length not in the table rounds up).
  constexpr auto dlc_of(std::uint8_t len) -> std::uint32_t {
    std::uint32_t d = 0;
    while (d < 15 and dlc_bytes[d] < len) {
      ++d;
    }
    return d;
  }

  /// The message RAM of the controller whose registers start at base: SRAMCAN
  /// plus 0x350 bytes per instance before it (registers 0x400 apart).
  /// shortcut: SRAMCAN by FDCAN1's address and the part's RCC, from the
  /// reference manuals (G0/C0 0x4000B400, G4 0x4000A400, H5/L5/U3/U5 FDCAN1
  /// + 0x800); read it from the part data when svd2groov carries it.
  constexpr auto ram_of(std::uintptr_t base, std::uintptr_t fdcan1, bool apbenr) -> std::uintptr_t {
    std::uintptr_t const sramcan = (fdcan1 & 0xFFFFU) == 0x6400U ? (apbenr ? fdcan1 + 0x5000U : fdcan1 + 0x4000U)
                                                                 : fdcan1 + 0x800U;
    return sramcan + (base - fdcan1) / 0x400U * 0x350U;
  }
} // namespace fdcan_detail
/// @endcond

/// FDCAN, fixed message RAM: send and receive of canfd_frame (FD on) or
/// can_frame (classic), polled, every frame accepted into RX FIFO 0.
/// @tparam G the instance (`mcu::fdcan1`).
/// @tparam C bit rates and mode.
/// @tparam Fd FD frames on (FDOE, BRSE); false: classic frames only.
/// @tparam Mem message RAM access (mapped_words on the chip).
template <auto G, canfd_config C, bool Fd, typename Mem = mapped_words>
struct fdcan_v1 {
  /// The kernel clock: PCLK where the reset selection is PCLK (C0, G0) or
  /// G4's FDCANSEL can pick it; HSE elsewhere, its reset selection.
  static constexpr bool pclk_reset = detail::has_reg<"rcc", "apbenr1", mcu::rcc>;
  static constexpr bool pclk_sel   = detail::has_field<"rcc", "ccipr", "fdcansel", mcu::rcc>;
  /// The kernel clock's frequency, 0 without a known one.
  static constexpr std::uint32_t kernel_hz =
    pclk_reset or pclk_sel ? bus_hz<G> : fdcan_detail::hse_hz<stm32::clock::root_t<typename mcu::config::clocks::sysclk>>;
  static_assert(kernel_hz != 0, "hal: FDCAN runs from HSE on this part: clock the system from an HSE");

  static constexpr auto nt = fdcan_detail::nominal(kernel_hz, hz<C.bitrate>); ///< Nominal timing.
  static constexpr auto dt = fdcan_detail::data(kernel_hz, hz<C.data_bitrate>); ///< Data phase timing.
  static_assert(nt.brp != 0, "hal: no exact FDCAN nominal bit timing at this kernel clock");
  static_assert(not Fd or dt.brp != 0, "hal: no exact FDCAN data bit timing at this kernel clock");

  /// Clock on, message RAM cleared, bit timing and mode, then running. Leaving
  /// init waits for 11 recessive bits: a bus held dominant ends in
  /// Error::timeout.
  /// @return nothing, or Error::timeout.
  static auto init() -> result<> {
    if constexpr (pclk_sel) {
      detail::set<"rcc", "ccipr">(mcu::rcc, detail::value<"fdcansel">{2}); // PCLK1
    }
    enable_clock<G>();
    detail::set_reg<"fdcan", "cccr">(G, init_bit);
    if (auto r = detail::poll([] -> result<bool> { return (cccr() & init_bit) != 0; }); !r) {
      return r;
    }
    detail::set_reg<"fdcan", "cccr">(G, init_bit | cce);
    for (std::uintptr_t a = 0; a < ram_bytes; a += 4) { // undefined after reset
      Mem::store(ram() + a, 0);
    }
    // NSJW 31:25, NBRP 24:16, NTSEG1 15:8, NTSEG2 6:0; SJW = TSEG2.
    detail::set_reg<"fdcan", "nbtp">(G, (nt.ts2 - 1) << 25U | (nt.brp - 1) << 16U | (nt.ts1 - 1) << 8U |
                                          (nt.ts2 - 1));
    if constexpr (Fd) {
      // TDC 23, DBRP 20:16, DTSEG1 12:8, DTSEG2 7:4, DSJW 3:0; transmitter
      // delay compensation (TDCO at the sample point) above 1 Mbit/s.
      constexpr bool tdc = hz<C.data_bitrate> > 1'000'000;
      detail::set_reg<"fdcan", "dbtp">(G, (tdc ? 1U << 23U : 0U) | (dt.brp - 1) << 16U | (dt.ts1 - 1) << 8U |
                                            (dt.ts2 - 1) << 4U | (dt.ts2 - 1));
      if constexpr (tdc) {
        detail::set_reg<"fdcan", "tdcr">(G, std::min<std::uint32_t>(dt.brp * (dt.ts1 + 1), 127) << 8U);
      }
    }
    auto const m = static_cast<std::uint32_t>(C.mode); // bit 0 loopback, bit 1 silent
    if ((m & 1U) != 0) {
      detail::set_reg<"fdcan", "test">(G, 1U << 4U); // LBCK; needs CCCR.TEST
    }
    detail::set_reg<"fdcan", "cccr">(G, init_bit | cce | ((m & 1U) != 0 ? test : 0U) |
                                          ((m & 2U) != 0 ? mon : 0U) | (Fd ? fdoe | brse : 0U));
    detail::set_reg<"fdcan", "cccr">(G, cccr() & ~(init_bit | cce));
    return detail::poll([] -> result<bool> { return (cccr() & init_bit) == 0; });
  }

  /// Sends f (FD with Fd) and waits for it to go out; not in time: the
  /// request is cancelled. The controller retries lost arbitration and errors
  /// by itself, so a frame nobody acknowledges ends in Error::timeout.
  /// @param f the frame.
  /// @param timeout for a free buffer and the frame to finish.
  /// @return nothing, or Error::timeout.
  static auto send(canfd_frame const &f, milliseconds timeout) -> result<>
    requires Fd
  {
    std::uint32_t const dlc = fdcan_detail::dlc_of(f.fd ? f.len : std::min<std::uint8_t>(f.len, 8));
    return transmit(t0(f.id, f.extended, false),
                    dlc << 16U | (f.fd ? 1U << 21U : 0U) | (f.fd and f.brs ? 1U << 20U : 0U),
                    std::span{f.data}.first(fdcan_detail::dlc_bytes[dlc]), timeout);
  }

  /// Sends a classic frame (RTR for f.remote); as send(canfd_frame).
  /// @param f the frame.
  /// @param timeout for a free buffer and the frame to finish.
  /// @return nothing, or Error::timeout.
  static auto send(can_frame const &f, milliseconds timeout) -> result<> {
    std::uint8_t const n = f.remote ? 0 : std::min<std::uint8_t>(f.dlc, 8);
    return transmit(t0(f.id, f.extended, f.remote), std::uint32_t{std::min<std::uint8_t>(f.dlc, 8)} << 16U,
                    std::span{f.data}.first(n), timeout);
  }

  /// The next frame from RX FIFO 0 (classic frames with fd false).
  /// @param timeout how long to wait; 0 ms polls once.
  /// @return the frame, or Error::timeout.
  static auto receive(milliseconds timeout) -> result<canfd_frame>
    requires Fd
  {
    canfd_frame f{};
    return take(timeout, [&](std::uint32_t r0, std::uint32_t r1, std::uintptr_t data) {
      f.extended = (r0 & xtd) != 0;
      f.id       = f.extended ? r0 & 0x1FFF'FFFFU : (r0 >> 18U) & 0x7FFU;
      f.fd       = (r1 & 1U << 21U) != 0;
      f.brs      = (r1 & 1U << 20U) != 0;
      f.len      = std::min(fdcan_detail::dlc_bytes[(r1 >> 16U) & 0xFU], static_cast<std::uint8_t>(f.fd ? 64 : 8));
      copy_in(data, std::span{f.data}.first(f.len));
      return f;
    });
  }

  /// The next classic frame from RX FIFO 0 (an FD frame keeps its first 8 bytes).
  /// @param timeout how long to wait; 0 ms polls once.
  /// @return the frame, or Error::timeout.
  static auto receive(milliseconds timeout) -> result<can_frame>
    requires(not Fd)
  {
    can_frame f{};
    return take(timeout, [&](std::uint32_t r0, std::uint32_t r1, std::uintptr_t data) {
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

  /// The instance's message RAM.
  static auto ram() -> std::uintptr_t {
    constexpr std::uintptr_t base = detail::reg_address<"fdcan", "crel">(G);
    constexpr std::string_view name{decltype(G)::name};
    constexpr std::uintptr_t index = name.back() >= '1' and name.back() <= '9'
                                       ? static_cast<std::uintptr_t>(name.back() - '1') : 0;
    return fdcan_detail::ram_of(base, base - 0x400U * index, pclk_reset);
  }

  static constexpr std::uintptr_t ram_bytes = 0x350; ///< One instance's message RAM.
  static constexpr std::uintptr_t rx0_off   = 0x0B0; ///< RX FIFO 0.
  static constexpr std::uintptr_t tx_off    = 0x278; ///< TX buffers.
  static constexpr std::uintptr_t element   = 72;    ///< Bytes an RX or TX element.

private:
  static constexpr std::uint32_t init_bit = 1U << 0U, cce = 1U << 1U, mon = 1U << 5U, test = 1U << 7U,
                                 fdoe = 1U << 8U, brse = 1U << 9U;         // CCCR
  static constexpr std::uint32_t xtd = 1U << 30U, rtr = 1U << 29U;        // element word 0
  static constexpr std::uint32_t tffl = 0x7U, tfqf = 1U << 21U;           // TXFQS

  static auto cccr() -> std::uint32_t { return detail::get_reg<"fdcan", "cccr">(G); }

  static constexpr auto t0(std::uint32_t id, bool extended, bool remote) -> std::uint32_t {
    return (extended ? (id & 0x1FFF'FFFFU) | xtd : (id & 0x7FFU) << 18U) | (remote ? rtr : 0U);
  }

  static void copy_in(std::uintptr_t a, std::span<std::uint8_t> out) {
    for (std::size_t i = 0; i < out.size(); i += 4) {
      auto const w = Mem::load(a + i);
      for (std::size_t k = 0; k < 4 and i + k < out.size(); ++k) {
        out[i + k] = static_cast<std::uint8_t>(w >> (8U * k));
      }
    }
  }

  static auto transmit(std::uint32_t w0, std::uint32_t w1, std::span<std::uint8_t const> data,
                       milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    auto       txfqs   = detail::get_reg<"fdcan", "txfqs">(G);
    while ((txfqs & tfqf) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
      txfqs = detail::get_reg<"fdcan", "txfqs">(G);
    }
    std::uint32_t const  put = (txfqs >> 16U) & 0x3U; // TFQPI
    std::uintptr_t const a   = ram() + tx_off + put * element;
    Mem::store(a, w0);
    Mem::store(a + 4, w1);
    for (std::size_t i = 0; i < data.size(); i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 and i + k < data.size(); ++k) {
        w |= std::uint32_t{data[i + k]} << (8U * k);
      }
      Mem::store(a + 8 + i, w);
    }
    std::uint32_t const bit = 1U << put;
    detail::set_reg<"fdcan", "txbar">(G, bit);
    while ((detail::get_reg<"fdcan", "txbto">(G) & bit) == 0) {
      if (expired()) {
        detail::set_reg<"fdcan", "txbcr">(G, bit); // nobody acknowledged: stop retrying
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

  /// Waits for RX FIFO 0, hands its oldest element to read, then acknowledges it.
  template <typename Read>
  static auto take(milliseconds timeout, Read read) {
    using frame = decltype(read(0U, 0U, std::uintptr_t{}));
    auto const expired = clock{}.deadline(timeout);
    auto       rxf0s   = detail::get_reg<"fdcan", "rxf0s">(G);
    while ((rxf0s & 0xFU) == 0) { // F0FL
      if (expired()) {
        return result<frame>{std::unexpected(Error::timeout)};
      }
      rxf0s = detail::get_reg<"fdcan", "rxf0s">(G);
    }
    std::uint32_t const  get = (rxf0s >> 8U) & 0x3U; // F0GI
    std::uintptr_t const a   = ram() + rx0_off + get * element;
    frame const          f   = read(Mem::load(a), Mem::load(a + 4), a + 8);
    detail::set_reg<"fdcan", "rxf0a">(G, get);
    return result<frame>{f};
  }
};

} // namespace erworks::hal::ip
