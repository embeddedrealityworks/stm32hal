#pragma once

// bxCAN (F1, F2, F4, F7, L4), polled. Register names resolve with or without
// the "can_" prefix some SVDs (F1) use.
#include <hal/can.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/sender.hpp>

#include <algorithm>
#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {

namespace bxcan_detail {
  struct timing {
    std::uint32_t brp, ts1, ts2; // as counts, registers take them minus one
  };

  // The most time quanta per bit (16 down to 8) the APB clock divides into
  // exactly, with the sample point near 87.5%.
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

  template <stdx::ct_string Pre, unsigned I>
  constexpr auto mailbox = detail::indexed<Pre, I> + stdx::ct_string{"r"};
} // namespace bxcan_detail

template <auto G, can_config C>
struct bxcan : blocking {
  static constexpr auto t = bxcan_detail::find_timing(bus_hz<G>, hz<C.bitrate>);
  static_assert(t.brp != 0,
                "hal: no exact CAN bit timing for this bitrate at "
                "this APB1 clock");

  // Leaving init mode waits for 11 recessive bits: with no transceiver or a
  // dead bus this ends in Error::timeout.
  [[nodiscard]] auto init() const -> result<> {
    enable_clock<G>();
    detail::set<"can", "mcr">(G, detail::value<"sleep">{0},
                              detail::value<"inrq">{1});
    if (auto r = detail::poll([] -> result<bool> {
          return detail::get<"can", "msr", "inak">(G) != 0;
        });
        !r) {
      return r;
    }
    auto const m = static_cast<std::uint32_t>(C.mode);
    detail::set<"can", "btr">(
      G, detail::value<"silm">{m >> 1U}, detail::value<"lbkm">{m & 1U},
      detail::value<"sjw">{0}, detail::value<"ts1">{t.ts1 - 1},
      detail::value<"ts2">{t.ts2 - 1}, detail::value<"brp">{t.brp - 1});
    // Recover from bus-off by itself; send in request order.
    detail::set<"can", "mcr">(G, detail::value<"abom">{1},
                              detail::value<"txfp">{1});
    accept_all();
    detail::set<"can", "mcr">(G, detail::value<"inrq">{0});
    return detail::poll([] -> result<bool> {
      return detail::get<"can", "msr", "inak">(G) == 0;
    });
  }

  // Completes when the frame is acknowledged; a frame nobody acknowledges is
  // aborted with Error::timeout.
  [[nodiscard]] auto send(can_frame const &f) const {
    return lift([f] -> result<> {
      if (auto r = detail::poll([] -> result<bool> {
            return (detail::get_reg<"can", "tsr">(G) >> 26U) != 0; // TME0..2
          });
          !r) {
        return r;
      }
      switch (detail::get<"can", "tsr", "code">(G)) {
      case 0:
        return transmit<0>(f);
      case 1:
        return transmit<1>(f);
      default:
        return transmit<2>(f);
      }
    });
  }

  // Next frame from FIFO 0; waits as long as it takes.
  [[nodiscard]] auto receive() const {
    return lift([] -> result<can_frame> {
      while (detail::get<"can", "rf0r", "fmp0">(G) == 0) {}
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
      detail::set<"can", "rf0r">(G, detail::value<"rfom0">{1}); // release
      return f;
    });
  }

private:
  // Filter bank 0: one 32-bit mask of zeros, every frame to FIFO 0.
  // shortcut: banks belong to CAN1; CAN2 (F105/F107, F4) needs CAN2SB and
  // the CAN1 registers, add when a board uses it.
  static void accept_all() {
    static_assert(std::string_view{decltype(G)::name} == "can1",
                  "hal: CAN2 filters are not set up yet");
    detail::set<"can", "fmr">(G, detail::value<"finit">{1});
    detail::set<"can", "fa1r">(G, detail::value<"fact0">{0});
    detail::set<"can", "fs1r">(G, detail::value<"fsc0">{1});
    detail::set<"can", "fm1r">(G, detail::value<"fbm0">{0});
    detail::set_reg<"can", "f0r1">(G, 0);
    detail::set_reg<"can", "f0r2">(G, 0);
    detail::set<"can", "ffa1r">(G, detail::value<"ffa0">{0});
    detail::set<"can", "fa1r">(G, detail::value<"fact0">{1});
    detail::set<"can", "fmr">(G, detail::value<"finit">{0});
  }

  template <unsigned I>
  static auto transmit(can_frame const &f) -> result<> {
    using bxcan_detail::mailbox;
    std::uint32_t const id =
      (f.extended ? (f.id & 0x1FFF'FFFFU) << 3U | 4U : (f.id & 0x7FFU) << 21U) |
      (f.remote ? 2U : 0U);
    std::uint32_t lo = 0, hi = 0;
    for (unsigned i = 0; i < 4; ++i) {
      lo |= std::uint32_t{f.data[i]} << (8 * i);
      hi |= std::uint32_t{f.data[i + 4]} << (8 * i);
    }
    detail::set_reg<"can", mailbox<"ti", I>>(G, id);
    detail::set_reg<"can", mailbox<"tdt", I>>(G, std::min<unsigned>(f.dlc, 8));
    detail::set_reg<"can", mailbox<"tdl", I>>(G, lo);
    detail::set_reg<"can", mailbox<"tdh", I>>(G, hi);
    detail::set_reg<"can", mailbox<"ti", I>>(G, id | 1U); // TXRQ

    auto r = detail::poll([] -> result<bool> {
      return detail::get<"can", "tsr", detail::indexed<"rqcp", I>>(G) != 0;
    });
    if (!r) {
      detail::set<"can", "tsr">(G,
                                detail::value<detail::indexed<"abrq", I>>{1});
      return r;
    }
    auto const tsr = detail::get_reg<"can", "tsr">(G) >> (8 * I);
    detail::set<"can", "tsr">(G, detail::value<detail::indexed<"rqcp", I>>{1});
    if ((tsr & 2U) != 0) { // TXOK
      return {};
    }
    return std::unexpected((tsr & 4U) != 0 ? Error::arbitration // ALST
                                           : Error::bus);       // TERR
  }
};

} // namespace erworks::hal::ip
