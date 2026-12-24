// SAI block A transmit on mock registers: MCKDIV per divider style, the
// block's frame and slot setup per format, both halves rendered (24-bit
// right aligned), circular DMA to ADR, and the interrupt rendering the
// finished half, on each DMA IP SAI parts use.
#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>
#include <string_view>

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

// The SAIs that divide MCLK by MCKDIV (with OSR) and those by 2 x MCKDIV.
static_assert(d::sai_divider(49'152'000, 48000, false, 15).mckdiv == 2);
static_assert(d::sai_divider(49'152'000, 48000, true, 15).mckdiv == 4);
static_assert(d::sai_divider(12'288'000, 48000, false, 15).mckdiv ==
              0); // divide by 1
static_assert(d::sai_divider(45'158'400, 44100, true, 63).hz == 44100);

// The DMA a SAI's block A uses here, the half flags it raises, its peripheral
// address register.
#if defined(HOST_FAMILY_F7) || defined(HOST_FAMILY_H7)
using dma_t          = hal::dma<mcu::dma2, 1, 0>;
constexpr auto dma_g = mcu::dma2;
#if defined(HOST_FAMILY_H7)
constexpr std::string_view irq = "dma2_str1";
#else
constexpr std::string_view irq = "dma2_stream1";
#endif
void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "lisr">()] = (tc ? 0x20U : 0x10U)
                                             << dma_t::shift;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::par>()];
}
#elif defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_U5) ||                    \
  defined(HOST_FAMILY_U3)
using dma_t          = hal::dma<mcu::gpdma1, 0, 0>;
constexpr auto dma_g = mcu::gpdma1;
#if defined(HOST_FAMILY_U3)
constexpr std::string_view irq = "gpdma1_channel0";
#else
constexpr std::string_view irq = "gpdma1_ch0";
#endif
void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::dar>()];
}
#else // L4, L5, G4, WB
using dma_t          = hal::dma<mcu::dma1, 1, 0>;
constexpr auto dma_g = mcu::dma1;
#if defined(HOST_FAMILY_L5) || defined(HOST_FAMILY_WB)
constexpr std::string_view irq = "dma1_channel1";
#else
constexpr std::string_view irq = "dma1_ch1";
#endif
void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "isr">()] = tc ? 2U : 4U;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::cpar>()];
}
#endif
static_assert(std::string_view{dma_t::irq_name} == irq);

constexpr auto G = mcu::HOST_INSTANCE;

// Each render writes calls * 0x100 + i (slot 0) and its negative (slot 1).
struct counter {
  static inline int calls = 0;

  static void render(std::span<hal::frame<std::int16_t, 2>> half) {
    ++calls;
    for (std::size_t i = 0; i < half.size(); ++i) {
      half[i].ch[0] =
        static_cast<std::int16_t>(calls << 8 | static_cast<int>(i));
      half[i].ch[1] = static_cast<std::int16_t>(-half[i].ch[0]);
    }
  }
};

// Left-aligned 24-bit samples in four TDM slots.
struct wide {
  static void render(std::span<hal::frame<std::int32_t, 4>> half) {
    for (auto &f : half) {
      f.ch = {0x1234'5600, -256, 0x7FFF'FF00, 0};
    }
  }
};

using out = hal::audio_out<G,
                           {.rate = 48000 * Hz, .bits = 16, .frames = 4},
                           counter,
                           dma_t,
                           49'152'000>;
using tdm = hal::audio_out<G,
                           {.rate     = 48000 * Hz,
                            .bits     = 24,
                            .channels = 4,
                            .format   = hal::audio_format::tdm,
                            .mclk     = false,
                            .frames   = 2},
                           wide,
                           dma_t,
                           49'152'000>;
static_assert(hal::audio_port<out> and hal::audio_port<tdm>);

#if defined(HOST_FAMILY_F7) || defined(HOST_FAMILY_L4)
static_assert(not out::plain and out::clock.mckdiv == 2 and not out::mcken);
#else
static_assert(out::plain and out::clock.mckdiv == 4);
#endif
#if defined(HOST_FAMILY_G4) || defined(HOST_FAMILY_U5) ||                      \
  defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_WB)
static_assert(out::mcken);
#endif

template <stdx::ct_string R>
auto sai() -> std::uintptr_t {
  return addr<G, "sai", out::pre + R>();
}

void start() {
  mock::reset();
  counter::calls = 0;
  out::start();
}
} // namespace

auto main() -> int {
  "start: controller transmit, MCLK 256 x Fs, 16 bits, DMA, SAIEN"_test = [] {
    start();
    auto const m = out::mcken ? 1U << 27 : 0U;
    expect(mock::regs[sai<"acr1">()] ==
           (m | out::clock.mckdiv << 20 | 1U << 17 | 1U << 16 | 4U << 5));
    // I2S: FS one bit early, active low, channel identification, half the
    // 32-bit frame.
    expect(mock::regs[sai<"afrcr">()] ==
           (1U << 18 | 1U << 16 | 15U << 8 | 31U));
    // Slots 0 and 1, two of them, 16 bits.
    expect(mock::regs[sai<"aslotr">()] == (3U << 16 | 1U << 8 | 1U << 6));
    expect(mock::regs[sai<"acr2">()] == (1U << 3 | 1U));
  };

  "start: both halves rendered, circular DMA to ADR"_test = [] {
    start();
    expect(counter::calls == 2);
    expect(out::buffer[1].ch[0] == (1 << 8 | 1));
    expect(out::buffer[4].ch[1] == -(2 << 8));
    expect(periph() == sai<"adr">());
    expect(out::running());
  };

  "interrupt: the half flag renders the first half, complete the second"_test =
    [] {
      start();
      raise(false);
      out::on_half();
      expect(counter::calls == 3);
      expect(out::buffer[0].ch[0] == 3 << 8);
      expect(out::buffer[4].ch[0] == 2 << 8);
      raise(true);
      out::on_half();
      expect(counter::calls == 4);
      expect(out::buffer[4].ch[0] == 4 << 8);
    };

  "stop: SAIEN and the DMA off"_test = [] {
    start();
    out::stop();
    expect((mock::regs[sai<"acr1">()] & (1U << 16 | 1U << 17)) == 0U);
    expect(not out::running());
  };

  "TDM: four 32-bit slots, one-bit FS, 24-bit samples right aligned"_test = [] {
    mock::reset();
    tdm::start();
    expect(mock::regs[sai<"afrcr">()] == (1U << 18 | 1U << 17 | 127U));
    expect(mock::regs[sai<"aslotr">()] == (0xFU << 16 | 3U << 8 | 2U << 6));
    expect((mock::regs[sai<"acr1">()] & (0x3FU << 20 | 1U << 27 | 7U << 5)) ==
           (tdm::clock.mckdiv << 20 | 6U << 5));
    expect(tdm::buffer[0].ch[0] == 0x12'3456);
    expect(tdm::buffer[3].ch[1] == -1);
    expect(tdm::buffer[2].ch[2] == 0x7F'FFFF);
  };
}
