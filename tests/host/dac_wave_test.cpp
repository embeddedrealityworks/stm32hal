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
constexpr auto             G      = mcu::HOST_INSTANCE;
constexpr std::string_view family = mcu::config::mcu_family;
constexpr std::string_view line   = mcu::config::mcu_line;
constexpr bool             h7     = family == "h7";
constexpr bool             gp     = family == "h5"; // GPDMA
constexpr bool             streams =
  family == "f2" or family == "f4" or family == "f7" or h7;
constexpr bool l4plus = line == "l4r5";
// From ST's headers: TEN, TSEL's place, and its code for TIM6.
constexpr bool wide =
  family == "g0" or family == "g4" or gp or h7 or family == "l5" or l4plus;
constexpr std::uint32_t ten  = wide ? 1U << 1U : 1U << 2U;
constexpr std::uint32_t tsel = wide ? 0xFU << 2U : 7U << 3U;
constexpr std::uint32_t tim6 = family == "g4" ? 7U << 2U : wide ? 5U << 2U : 0U;
// DAC channel 1's DMA request, and its interrupt's number.
constexpr unsigned      request = h7                         ? 67
                                  : gp                       ? 2
                                  : family == "g0"           ? 8
                                  : family == "l5"           ? 7
                                  : family == "g4" or l4plus ? 6
                                  : family == "l0"           ? 9
                                  : streams                  ? 7
                                                             : 0;

// Where it is fixed: F0 DMA1 channel 3, L0 and L1 channel 2, F1 and F3 DMA2
// channel 3, F2 to F7 DMA1 stream 5.
#if defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                      \
  defined(HOST_FAMILY_F7) || defined(HOST_FAMILY_H7)
using dma = hal::dma<mcu::dma1, 5, request>;
#elif defined(HOST_FAMILY_H5)
using dma = hal::dma<mcu::gpdma1, 0, request>;
#elif defined(HOST_FAMILY_L0) || defined(HOST_FAMILY_L1)
using dma = hal::dma<mcu::dma1, 2, request>;
#elif defined(HOST_FAMILY_F0) || defined(HOST_FAMILY_G0) ||                    \
  defined(HOST_FAMILY_L5)
using dma = hal::dma<mcu::dma1, 3, request>;
#else
using dma = hal::dma<mcu::dma2, 3, request>;
#endif

// Its interrupt, shared by channels 2 and 3 on F0, G0 and L0.
static_assert(hal::device_irq<dma::irq_name> ==
              hal::irq_num_t{
                16U + (streams          ? 16U
                       : gp             ? 27U
                       : family == "l1" ? 12U
                       : family == "l5" ? 31U
                       : family == "f0" or family == "g0" or family == "l0"
                         ? 10U
                         : 58U)});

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
constexpr unsigned channels = hal::dac<G>::channels;
// Both channels; on a one-channel part the same as mono.
using stereo =
  hal::dac_wave<G,
                {.channels = channels, .rate = 8000 * Hz, .frames = 4},
                counter<channels>,
                dma>;
static_assert(hal::dac_stream<mono> and hal::dac_stream<stereo>);

template <stdx::ct_string R, typename GT = decltype(G)>
constexpr auto addr = hal::detail::clk::reg_address<GT, "dac", R>;
constexpr auto tim_cr1 =
  hal::detail::clk::reg_address<decltype(mcu::tim6), "tim", "cr1">;

// The DMA's registers and flags: a stream (F2, F4, F7, H7), a GPDMA channel
// (H5) or a channel.
template <stdx::ct_string R, stdx::ct_string P = "dma", auto D = dma::instance>
auto dma_reg() -> std::uint32_t & {
  return mock::regs[hal::detail::clk::reg_address<decltype(D), P, R>];
}

struct channel {
  std::uint32_t &to, &count, &control, &flags;
  std::uint32_t  half, full;       // HTIF, TCIF
  std::uint32_t &width;            // the register with the sizes
  std::uint32_t  sizes;            // their bits,
  std::uint32_t  halfwords, words; // and values
  std::uint32_t  mode_mask, mode;  // control: circular, to peripheral, on
  std::uint32_t  items;            // count, in 4-frame halves of mono
};

template <typename M = void>
auto channel_of() -> channel {
  if constexpr (streams) { // stream 5, flags in HISR from bit 6
    auto &cr = dma_reg<"s5cr">();
    return {dma_reg<"s5par">(),
            dma_reg<"s5ndtr">(),
            cr,
            dma_reg<"hisr">(),
            1U << 10U,
            1U << 11U,
            cr,
            0xFU << 11U,
            1U << 11U | 1U << 13U,
            2U << 11U | 2U << 13U,
            7U << 25U | 1U << 8U | 3U << 6U | 1U,
            (h7 ? 0U : 7U << 25U) | 1U << 8U | 1U << 6U | 1U,
            8};
  } else if constexpr (gp) { // bytes; round and round by its linked list
    return {dma_reg<"c0dar", "gpdma">(),
            dma_reg<"c0br1", "gpdma">(),
            dma_reg<"c0cr", "gpdma">(),
            dma_reg<"c0sr", "gpdma">(),
            1U << 9U,
            1U << 8U,
            dma_reg<"c0tr1", "gpdma">(),
            3U << 16U | 3U,
            1U << 16U | 1U,
            2U << 16U | 2U,
            1U,
            1U,
            16};
  } else {
    constexpr auto n     = family == "l0" or family == "l1" ? 2U : 3U;
    constexpr auto shift = 4 * (n - 1);
    auto          &cr    = dma_reg<hal::detail::indexed<"ccr", n>>();
    return {dma_reg<hal::detail::indexed<"cpar", n>>(),
            dma_reg<hal::detail::indexed<"cndtr", n>>(),
            cr,
            dma_reg<"isr">(),
            4U << shift,
            2U << shift,
            cr,
            0xFU << 8U,
            1U << 8U | 1U << 10U,
            2U << 8U | 2U << 10U,
            1U << 5U | 1U << 4U | 1U,
            1U << 5U | 1U << 4U | 1U,
            8};
  }
}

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

template <typename W>
void two_channel_test() {
  if constexpr (sizeof(typename W::frame_type) == 4) {
    "two channels: one word for both"_test = [] {
      hardware();
      counter<channels>::next = 0;
      W::start();
      auto const c = channel_of();
      expect(c.to == addr<"dhr12rd"> and c.count == c.items * (gp ? 2 : 1));
      expect((c.width & c.sizes) == c.words);
      expect(W::buffer[1].ch[0] == 1U and W::buffer[1].ch[1] == 1001U);
      // EN, TEN of both; channel 1's DMA only.
      expect(mock::regs[addr<"cr">] ==
             ((tim6 | ten | 1U) * 0x10001U | 1U << 12U));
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
    auto const c = channel_of();
    expect(codes<mono>() == std::vector<unsigned>{0, 1, 2, 3, 4, 5, 6, 7});
    expect(c.to == addr<"dhr12r1"> and c.count == c.items);
    expect((c.width & c.sizes) == c.halfwords);
    expect((c.control & c.mode_mask) == c.mode);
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
    auto const c = channel_of();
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

  two_channel_test<stereo>();

  "stop: the output holds, and write() works again"_test = [] {
    hardware();
    stereo::start();
    stereo::stop();
    expect(not stereo::running());
    expect(mock::regs[tim_cr1] == 0U);
    expect(mock::regs[addr<"cr">] ==
           ((tim6 | 1U) * (channels == 2 ? 0x10001U : 1U)));
    constexpr hal::dac<G> dac{};
    expect(wait_for(dac.write(0, 0x123), 1 * ms).has_value());
    expect(mock::regs[addr<"dhr12r1">] == 0x123U);
  };

  underrun_test<mono>();
  ready_test<stereo>();
}
