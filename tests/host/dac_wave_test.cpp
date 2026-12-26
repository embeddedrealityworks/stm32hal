// The DAC's waveform stream on mock registers: set-up, the halves rendered,
// and what stop() and an underrun leave.
#include <hal/platform/dac.hpp>
#include <hal/platform/dac_wave.hpp>
#include <hal/platform/dma.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto             G       = mcu::HOST_INSTANCE;
constexpr std::string_view family  = mcu::config::mcu_family;
constexpr bool             streams = family == "f2" or family == "f4";
constexpr std::string_view line    = mcu::config::mcu_line;
// From ST's headers: TEN, TSEL's place, and its code for TIM6.
constexpr bool             g4      = family == "g4";
constexpr bool             l4plus  = line == "l4r5";
constexpr std::uint32_t    ten     = g4 or l4plus ? 1U << 1U : 1U << 2U;
constexpr std::uint32_t    tsel    = g4 or l4plus ? 0xFU << 2U : 7U << 3U;
constexpr std::uint32_t    tim6    = g4 ? 7U << 2U : l4plus ? 5U << 2U : 0U;

// DAC channel 1's DMA.
template <bool Streams>
auto pick_dma() {
  if constexpr (Streams) {
    return hal::dma<mcu::dma1, 5, 7>{};
  } else {
    return hal::dma<mcu::dma2, 3, g4 or l4plus ? 6 : 0>{};
  }
}

using dma = decltype(pick_dma<streams>());

// Numbers the samples: 0, 1, 2...; channel 2 counts from 1000.
template <std::size_t N>
struct counter {
  static inline std::uint16_t next = 0;

  static void render(std::span<hal::frame<std::uint16_t, N>> half) {
    for (auto &f : half) {
      for (std::size_t c = 0; c < N; ++c) {
        f.ch[c] = static_cast<std::uint16_t>(next + 1000 * c);
      }
      ++next;
    }
  }
};

using mono =
  hal::dac_wave<G, {.rate = 8000 * Hz, .frames = 4}, counter<1>, dma>;
using stereo = hal::
  dac_wave<G, {.channels = 2, .rate = 8000 * Hz, .frames = 4}, counter<2>, dma>;
static_assert(hal::dac_stream<mono> and hal::dac_stream<stereo>);

template <stdx::ct_string R, typename GT = decltype(G)>
constexpr auto addr = hal::detail::clk::reg_address<GT, "dac", R>;
constexpr auto tim_cr1 =
  hal::detail::clk::reg_address<decltype(mcu::tim6), "tim", "cr1">;

// The DMA's registers and flags: a channel (F1, F3) or a stream (F2, F4).
template <stdx::ct_string R, auto D = dma::instance>
auto dma_reg() -> std::uint32_t & {
  return mock::regs[hal::detail::clk::reg_address<decltype(D), "dma", R>];
}

struct channel {
  std::uint32_t &to, &count, &control, &flags;
  std::uint32_t  half, full;       // HTIF, TCIF
  std::uint32_t  halfwords, words; // the control register for each size
};

template <bool Streams>
auto channel_of() -> channel {
  if constexpr (Streams) { // stream 5, flags in HISR from bit 6
    return {dma_reg<"s5par">(),
            dma_reg<"s5ndtr">(),
            dma_reg<"s5cr">(),
            dma_reg<"hisr">(),
            1U << 10U,
            1U << 11U,
            1U << 11U | 1U << 13U,
            2U << 11U | 2U << 13U};
  } else { // channel 3, flags from bit 8
    return {dma_reg<"cpar3">(),   dma_reg<"cndtr3">(), dma_reg<"ccr3">(),
            dma_reg<"isr">(),     1U << 10U,           1U << 9U,
            1U << 8U | 1U << 10U, 2U << 8U | 2U << 10U};
  }
}

constexpr std::uint32_t sizes = streams ? 0xFU << 11U : 0xFU << 8U;
constexpr std::uint32_t mode =
  streams ? 7U << 25U | 1U << 8U | 1U << 6U | 1U : 1U << 5U | 1U << 4U | 1U;
constexpr std::uint32_t mode_mask =
  streams ? 7U << 25U | 1U << 8U | 3U << 6U | 1U : 1U << 5U | 1U << 4U | 1U;

template <typename W>
auto codes() -> std::vector<unsigned> {
  std::vector<unsigned> v;
  for (auto const &f : W::buffer) {
    v.push_back(f.ch[0]);
  }
  return v;
}

// SR's flags clear by writing 1. In templates, so that a part without SR (F1)
// never names it.
template <typename W = mono, typename GT = decltype(G)>
void hardware() {
  mock::reset();
  if constexpr (W::has_sr) {
    mock::on_store[addr<"sr", GT>] = [](std::uint32_t &v) {
      v = mock::regs[addr<"sr", GT>] & ~v;
    };
  }
  if constexpr (W::dac::ready_flags) { // DACxRDY follow EN
    mock::on_store[addr<"cr", GT>] = [](std::uint32_t &v) {
      mock::regs[addr<"sr", GT>] = (v & 0x10001U) << 11U;
    };
  }
}

// G4: MCR only while both channels are off, and the timer waits for DACxRDY.
template <typename W, typename GT = decltype(G)>
void ready_test() {
  if constexpr (W::dac::ready_flags) {
    "the mode before the enable, ready before the timer"_test = [] {
      hardware();
      W::start();
      bool moded = false, enabled = false, waited = false;
      for (auto const &a : mock::log) {
        if (a.address == addr<"mcr", GT> and a.store) {
          moded = not enabled;
        } else if (a.address == addr<"cr", GT> and a.store) {
          enabled = (a.value & 1U) != 0;
        } else if (a.address == addr<"sr", GT> and not a.store) {
          waited = enabled;
        }
      }
      expect(moded and enabled and waited);
      W::start(); // on already: MCR is left alone
      auto const last_mode =
        std::ranges::count_if(mock::log, [](auto const &a) {
          return a.address == addr<"mcr", GT> and a.store;
        });
      expect(last_mode == 1);
    };
  }
}

template <typename W, typename GT = decltype(G)>
void underrun_test() {
  if constexpr (W::has_sr) {
    "an underrun: not running, until started again"_test = [] {
      hardware();
      W::start();
      mock::regs[addr<"sr", GT>] = 1U << 13U;
      expect(not W::running());
      W::start();
      expect(W::running());
    };
  }
}
} // namespace

auto main() -> int {
  "one channel: rendered, DMA to DHR12R1, on TIM6"_test = [] {
    hardware();
    counter<1>::next       = 0;
    // Channel 2 in use by hal::dac, channel 1 with another trigger.
    mock::regs[addr<"cr">] = 1U << 16U | (tsel & ~tim6);
    mono::start();
    auto const c = channel_of<streams>();
    expect(codes<mono>() == std::vector<unsigned>{0, 1, 2, 3, 4, 5, 6, 7});
    expect(c.to == addr<"dhr12r1"> and c.count == 8U);
    expect((c.control & sizes) == c.halfwords);
    expect((c.control & mode_mask) == mode);
    expect(mock::regs[addr<"cr">] == (1U << 16U | 1U << 12U | tim6 | ten | 1U));
    // The timer goes last, at 8 kHz, its update on TRGO.
    expect(mock::log.back().store and mock::log.back().address == tim_cr1);
    expect(mock::log.back().value == 1U);
    expect(mock::regs[hal::detail::clk::reg_address<decltype(mcu::tim6), "tim",
                                                    "cr2">] == 0x20U);
    expect(mono::running());
  };

  "each half is rendered when the DMA has left it"_test = [] {
    hardware();
    counter<1>::next = 0;
    mono::start();
    auto const c = channel_of<streams>();
    c.flags      = c.half;
    mono::on_half();
    expect(codes<mono>() == std::vector<unsigned>{8, 9, 10, 11, 4, 5, 6, 7});
    c.flags = c.full;
    mono::on_half();
    expect(codes<mono>() ==
           std::vector<unsigned>{8, 9, 10, 11, 12, 13, 14, 15});
    c.flags = 0;
    mono::on_half(); // a shared interrupt: nothing
    expect(counter<1>::next == 16U);
  };

  "two channels: one word for both"_test = [] {
    hardware();
    counter<2>::next = 0;
    stereo::start();
    auto const c = channel_of<streams>();
    expect(c.to == addr<"dhr12rd"> and c.count == 8U);
    expect((c.control & sizes) == c.words);
    expect(stereo::buffer[1].ch[0] == 1U and stereo::buffer[1].ch[1] == 1001U);
    static_assert(sizeof(stereo::frame_type) == 4);
    // EN, TEN of both; channel 1's DMA only.
    expect(mock::regs[addr<"cr">] ==
           ((tim6 | ten | 1U) * 0x10001U | 1U << 12U));
  };

  "stop: the output holds, and write() works again"_test = [] {
    hardware();
    stereo::start();
    stereo::stop();
    expect(not stereo::running());
    expect(mock::regs[tim_cr1] == 0U);
    expect(mock::regs[addr<"cr">] == (tim6 * 0x10001U | 1U << 16U | 1U));
    constexpr hal::dac<G> dac{};
    expect(wait_for(dac.write(0, 0x123), 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 0x123U);
  };

  underrun_test<mono>();
  ready_test<stereo>();
}
