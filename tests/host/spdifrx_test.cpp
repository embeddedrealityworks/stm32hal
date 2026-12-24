// SPDIFRX as an audio input on mock registers: CR (receive, DMA, stereo,
// left aligned, flags masked), circular DMA from DR, the interrupt handing
// over the half just filled, running() false once sync is lost; on each DMA
// IP SPDIFRX parts use.
#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
template <auto G, stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), P, R>;
}

// The DMA SPDIFRX uses here, the half flags it raises, its peripheral address
// register.
#if defined(HOST_FAMILY_F4) || defined(HOST_FAMILY_F7) ||                      \
  defined(HOST_FAMILY_H7) && !defined(HOST_HEADER_STM32H7S)
using dma_t          = hal::dma<mcu::dma1, 1, 0>;
constexpr auto dma_g = mcu::dma1;

void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "lisr">()] = (tc ? 0x20U : 0x10U)
                                             << dma_t::shift;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::par>()];
}
#else // H7R/S, N6
using dma_t          = hal::dma<mcu::gpdma, 0, 0>;
constexpr auto dma_g = mcu::gpdma;

void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::sar>()];
}
#endif

constexpr auto G = mcu::HOST_INSTANCE;

struct taker {
  static inline int                                calls = 0;
  static inline hal::frame<std::int32_t, 2> const *first = nullptr;

  static void consume(std::span<hal::frame<std::int32_t, 2> const> half) {
    ++calls;
    first = half.data();
    expect(half.size() == 4U);
  }
};

using in =
  hal::audio_in<G, {.rate = 48000 * Hz, .bits = 24, .frames = 4}, taker, dma_t>;
static_assert(hal::audio_port<in>);

template <stdx::ct_string R>
auto reg() -> std::uintptr_t {
  return addr<G, "spdifrx", in::pre + R>();
}

void start() {
  mock::reset();
  taker::calls = 0;
  in::start();
}
} // namespace

auto main() -> int {
  "start: receive, DMA, stereo, left aligned, flags masked, retries, wait for activity"_test =
    [] {
      start();
      expect(mock::regs[reg<"cr">()] == (3U | 1U << 2 | 1U << 3 | 1U << 4 |
                                         0xFU << 6 | 2U << 12 | 1U << 14));
      expect(mock::regs[reg<"ifcr">()] == 0x3CU);
    };

  "start: circular DMA from DR"_test = [] {
    start();
    expect(periph() == addr<G, "spdifrx", in::dr>());
    expect(in::running());
  };

  "interrupt: half flag hands over the first half, complete the second"_test =
    [] {
      start();
      raise(false);
      in::on_half();
      expect(taker::calls == 1 and taker::first == in::buffer.data());
      raise(true);
      in::on_half();
      expect(taker::calls == 2 and taker::first == in::buffer.data() + 4);
    };

  "running: false once sync is lost; stop: receiver and DMA off"_test = [] {
    start();
    mock::regs[reg<"sr">()] = 1U << 7; // SERR
    expect(not in::running());
    mock::regs[reg<"sr">()] = 0;
    in::stop();
    expect(mock::regs[reg<"cr">()] == 0U);
    expect(not in::running());
  };
}
