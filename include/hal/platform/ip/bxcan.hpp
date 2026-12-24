#pragma once

/// @defgroup bxcan bxcan
/// @ingroup ip
/// bxCAN (F0, F1, F2, F3, F4, F7, L4), polled, timeouts on hal::clock.
/// Register names resolve with or without the "can_" prefix some SVDs (F1)
/// use. One filter bank takes every frame into FIFO 0. Whole-register access
/// only (bits named below): groov's field writes on this large group take
/// GCC gigabytes.
#include <hal/can.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>

#include <async/concepts.hpp>
#include <async/just.hpp>
#include <async/just_result_of.hpp>
#include <async/let_stopped.hpp>
#include <async/sequence.hpp>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup bxcan
/// @{

/// @cond INTERNAL
namespace bxcan_detail {
  struct timing {
    std::uint32_t brp, ts1, ts2; ///< as counts, registers take them minus one
  };

  /// The most time quanta per bit (16 down to 8) the APB clock divides into
  /// exactly, with the sample point near 87.5%.
  constexpr auto find_timing(std::uint32_t clk, std::uint32_t bitrate)
    -> timing {
    for (std::uint32_t n = 16; n >= 8; --n) {
      if (clk % (bitrate * n) == 0 and clk / (bitrate * n) <= 1024) {
        std::uint32_t const ts1 = (n * 7 + 4) / 8 - 1; // sync segment is 1 tq
        return {clk / (bitrate * n), ts1, n - 1 - ts1};
      }
    }
    return {0, 0, 0};
  }
} // namespace bxcan_detail

/// @endcond

/// bxCAN: a hal::can_bus, polled, mailbox 0 and FIFO 0, every frame accepted.
/// @tparam G the instance (`mcu::can1`, F3 `mcu::can`).
/// @tparam C bit rate and mode.
template <auto G, can_config C>
struct bxcan {
  /// The bit timing: prescaler and segments, exact for the APB1 clock.
  static constexpr auto t = bxcan_detail::find_timing(bus_hz<G>, hz<C.bitrate>);
  static_assert(t.brp != 0,
                "hal: no exact CAN bit timing for this bitrate at "
                "this APB1 clock");

  /// Clock on, bit timing and mode, the accept-all filter, then normal mode.
  /// Also switches mode: a second init with another config re-enters init
  /// mode. Leaving init mode waits for 11 recessive bits: a bus held
  /// dominant (or a floating RX pin) ends in Error::timeout.
  /// @return a sender; fails with Error::timeout.
  static auto init() -> async::sender auto {
    return result_of([]() -> result<> {
      enable_clock<G>();
      modify<"mcr">(sleep, inrq);
      if (auto r = detail::poll([] -> result<bool> {
            return detail::get<"can", "msr", "inak">(G) != 0;
          });
          !r) {
        return r;
      }
      // SILM 31, LBKM 30, SJW 25:24 (1 tq), TS2 22:20, TS1 19:16, BRP 9:0.
      auto const m = static_cast<std::uint32_t>(C.mode);
      detail::set_reg<"can", "btr">(G, (m >> 1U) << 31U | (m & 1U) << 30U |
                                         (t.ts2 - 1) << 20U |
                                         (t.ts1 - 1) << 16U | (t.brp - 1));
      // Recover from bus-off by itself; send in request order.
      modify<"mcr">(0, abom | txfp);
      accept_all();
      modify<"mcr">(inrq, 0);
      return detail::poll([] -> result<bool> {
        return detail::get<"can", "msr", "inak">(G) == 0;
      });
    });
  }

  /// Sends f. The controller retries a frame that nobody acknowledges; if the
  /// sender is stopped, the frame is aborted. One send at a time: mailbox 0 is
  /// the only one used.
  /// @param f the frame.
  /// @return a sender that completes when f is acknowledged, or fails with
  /// Error::arbitration or Error::bus for a lost or failed transmission.
  static auto send(can_frame const &f) -> async::sender auto {
    return when([] {
             return detail::get<"can", "tsr", "tme0">(G) != 0;
           }) |
           async::seq(async::just_result_of([f] {
             request(f);
           })) |
           async::seq(when([] {
             return (detail::get_reg<"can", "tsr">(G) & rqcp0) != 0;
           })) |
           async::seq(result_of([] {
             return finished();
           })) |
           async::let_stopped([] {
             detail::set_reg<"can", "tsr">(G, abrq0);
             return async::just_stopped();
           });
  }

  /// @return a sender that completes with the next frame from FIFO 0.
  static auto receive() -> async::sender auto {
    return when([] {
             return detail::get<"can", "rf0r", "fmp0">(G) != 0;
           }) |
           async::seq(async::just_result_of([] {
             return take();
           }));
  }

private:
  /// Completes once ready() is true.
  /// shortcut: looks every millisecond or two, so FIFO 0 (3 frames) overflows
  /// on a bus with more than about 1500 frames a second; use the TX and RX0
  /// interrupts then.
  static auto when(auto ready) -> async::sender auto {
    return poll_until(async::just_result_of(ready), std::identity{});
  }

  /// FIFO 0's oldest frame, released after reading.
  static auto take() -> can_frame {
    auto const ri = detail::get_reg<"can", "ri0r">(G);
    auto const lo = detail::get_reg<"can", "rdl0r">(G);
    auto const hi = detail::get_reg<"can", "rdh0r">(G);
    can_frame  f{};
    f.extended = (ri & 4U) != 0;
    f.remote   = (ri & 2U) != 0;
    f.id       = f.extended ? ri >> 3U : ri >> 21U;
    f.dlc      = static_cast<std::uint8_t>(
      std::min(detail::get_reg<"can", "rdt0r">(G) & 0xFU, 8U));
    for (unsigned i = 0; i < 4; ++i) {
      f.data[i]     = static_cast<std::uint8_t>(lo >> (8 * i));
      f.data[i + 4] = static_cast<std::uint8_t>(hi >> (8 * i));
    }
    detail::set_reg<"can", "rf0r">(G, 1U << 5U); // RFOM0: release
    return f;
  }

  static constexpr std::uint32_t inrq = 1U << 0U, sleep = 1U << 1U,
                                 txfp = 1U << 2U, abom = 1U << 6U; // MCR

  template <stdx::ct_string R>
  static void modify(std::uint32_t clear, std::uint32_t set) {
    detail::set_reg<"can", R>(G, (detail::get_reg<"can", R>(G) & ~clear) | set);
  }

  /// Filter bank 0: one 32-bit mask of zeros, every frame to FIFO 0.
  /// shortcut: banks belong to CAN1; CAN2 (F105/F107, F4) needs CAN2SB and
  /// the CAN1 registers, add when a board uses it.
  static void accept_all() {
    static_assert(std::string_view{decltype(G)::name} != "can2",
                  "hal: CAN2 filters are not set up yet");
    // Bit 0 of each is bank 0: FINIT, FACT0, FSC0 (32-bit), FBM0 (mask
    // mode), FFA0 (FIFO 0).
    modify<"fmr">(0, 1);
    modify<"fa1r">(1, 0);
    modify<"fs1r">(0, 1);
    modify<"fm1r">(1, 0);
    detail::set_reg<"can", "f0r1">(G, 0);
    detail::set_reg<"can", "f0r2">(G, 0);
    modify<"ffa1r">(1, 0);
    modify<"fa1r">(0, 1);
    modify<"fmr">(1, 0);
  }

  /// TSR bits are write-1-to-clear: whole-register writes, no read first.
  static constexpr std::uint32_t rqcp0 = 1U << 0U, txok0 = 1U << 1U,
                                 alst0 = 1U << 2U, abrq0 = 1U << 7U;

  /// Puts f in mailbox 0 and requests its transmission.
  static void request(can_frame const &f) {
    std::uint32_t const id =
      (f.extended ? (f.id & 0x1FFF'FFFFU) << 3U | 4U : (f.id & 0x7FFU) << 21U) |
      (f.remote ? 2U : 0U);
    std::uint32_t lo = 0, hi = 0;
    for (unsigned i = 0; i < 4; ++i) {
      lo |= std::uint32_t{f.data[i]} << (8 * i);
      hi |= std::uint32_t{f.data[i + 4]} << (8 * i);
    }
    detail::set_reg<"can", "ti0r">(G, id);
    detail::set_reg<"can", "tdt0r">(G, std::min<unsigned>(f.dlc, 8));
    detail::set_reg<"can", "tdl0r">(G, lo);
    detail::set_reg<"can", "tdh0r">(G, hi);
    detail::set_reg<"can", "ti0r">(G, id | 1U); // TXRQ
  }

  /// RQCP: sent, or given up (error, or lost arbitration with NART).
  static auto finished() -> result<> {
    auto const tsr = detail::get_reg<"can", "tsr">(G);
    detail::set_reg<"can", "tsr">(G, rqcp0); // clears TXOK, ALST, TERR too
    if ((tsr & txok0) != 0) {
      return {};
    }
    return std::unexpected((tsr & alst0) != 0 ? Error::arbitration
                                              : Error::bus); // TERR
  }
};

/// @}
} // namespace erworks::hal::ip
