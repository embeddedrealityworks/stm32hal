// A PDM microphone input on mock registers, DFSDM or MDF/ADF: the clock
// plan, the channel/interface and filter setup for 16 kHz from the reset
// kernel clock, circular DMA from the filter's data register, and the
// interrupt handing over the half just filled; on each DMA IP the parts use.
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

// The plan: 49.152 MHz to 48 kHz is 3.072 MHz and 64; sinc4 at 64 needs 2 bits
// off.
static_assert(
  hal::ip::pdm_search(49'152'000, 48000, 256, 215, [](std::uint32_t d) {
    return d >= 2;
  }).div == 16);
static_assert(
  hal::ip::pdm_search(49'152'000, 48000, 256, 215, [](std::uint32_t d) {
    return d >= 2;
  }).osr == 64);
static_assert(hal::ip::sinc4_shift(64) == 2);
static_assert(hal::ip::sinc4_shift(16) == 0);

// The DMA the filter uses here, the half flags it raises, its peripheral
// address register.
#if defined(HOST_FAMILY_F4) || defined(HOST_FAMILY_F7) ||                      \
  defined(HOST_FAMILY_H7) && !defined(HOST_HEADER_STM32H7S)
using dma_t          = hal::dma<mcu::dma2, 0, 0>;
constexpr auto dma_g = mcu::dma2;

void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "lisr">()] = (tc ? 0x20U : 0x10U)
                                             << dma_t::shift;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::par>()];
}
#elif (defined(HOST_FAMILY_H5) && !defined(HOST_HEADER_STM32H5E4) &&           \
       !defined(HOST_HEADER_STM32H5E5) && !defined(HOST_HEADER_STM32H5F4) &&   \
       !defined(HOST_HEADER_STM32H5F5)) ||                                     \
  defined(HOST_FAMILY_U5) || defined(HOST_FAMILY_U3)
using dma_t          = hal::dma<mcu::gpdma1, 0, 0>;
constexpr auto dma_g = mcu::gpdma1;

void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::sar>()];
}
#elif defined(HOST_FAMILY_N6) || defined(HOST_FAMILY_H7) ||                    \
  defined(HOST_FAMILY_H5) // H7R/S, N6, H5Ex/H5Fx: gpdma
using dma_t          = hal::dma<mcu::gpdma, 0, 0>;
constexpr auto dma_g = mcu::gpdma;

void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::sar>()];
}
#else                     // L4, L5
using dma_t          = hal::dma<mcu::dma1, 1, 0>;
constexpr auto dma_g = mcu::dma1;

void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "isr">()] = tc ? 2U : 4U;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::cpar>()];
}
#endif

constexpr auto G = mcu::HOST_INSTANCE;

struct taker {
  static inline int                                calls = 0;
  static inline hal::frame<std::int32_t, 1> const *first = nullptr;

  static void consume(std::span<hal::frame<std::int32_t, 1> const> half) {
    ++calls;
    first = half.data();
    expect(half.size() == 4U);
  }
};

using in =
  hal::audio_in<G,
                {.rate = 16000 * Hz, .bits = 24, .channels = 1, .frames = 4},
                taker,
                dma_t>;
static_assert(hal::audio_port<in>);

// The registers start() leaves, per IP (templates: only the one the part has is
// named).
template <typename I = in, auto GG = G>
void check_setup() {
  constexpr auto rate = I::plan.clock_hz / I::plan.osr;
  expect(rate == 16000U) << "16 kHz exactly from the reset clock";
  if constexpr (requires { typename I::names; }) {
    using n = typename I::names;
    expect(mock::regs[addr<GG, "dfsdm", n::template ch<"r1">>()] ==
           (I::chcfgr1 | 1U << 31));
    expect(mock::regs[addr<GG, "dfsdm", n::template ch<"r2">>()] ==
           hal::ip::sinc4_shift(I::plan.osr) << 3);
    expect(mock::regs[addr<GG, "dfsdm", n::template filter<"fcr">>()] ==
           (4U << 29 | (I::plan.osr - 1) << 16));
    expect(mock::regs[addr<GG, "dfsdm", n::template filter<"cr1">>()] ==
           (I::cr1 | 1U << 17))
      << "started";
    expect(periph() == addr<GG, "dfsdm", n::template filter<"rdatar">>());
  } else {
    expect(mock::regs[addr<GG, "mdf", "ckgcr">()] == I::ckgcr);
    expect(I::proc * I::cck == I::plan.div);
    expect(mock::regs[addr<GG, "mdf", "sitf0cr">()] ==
           (31U << 8 | 1U << 4 | 1U));
    expect(mock::regs[addr<GG, "mdf", "dflt0cicr">()] == I::cicr);
    expect(mock::regs[addr<GG, "mdf", "dflt0cr">()] == 3U) << "DMAEN, DFLTEN";
    expect(periph() == addr<GG, "mdf", "dflt0dr">());
  }
}
} // namespace

auto main() -> int {
  "start: microphone clock, filter, DMA"_test = [] {
    mock::reset();
    in::start();
    check_setup();
  };

  "interrupt: each half handed over"_test = [] {
    mock::reset();
    in::start();
    taker::calls = 0;
    raise(false);
    in::on_half();
    expect(taker::calls == 1 and taker::first == in::buffer.data());
    raise(true);
    in::on_half();
    expect(taker::calls == 2 and taker::first == in::buffer.data() + 4);
  };
}
