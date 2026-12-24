// Camera ports on mock registers. DCMI/PSSI: CR (polarities, enable,
// capture or DMA enable), the circular DMA from DR, each DMA half handing
// over its rows, running() false on an overrun. DCMIPP: PRCR, pipe 0 into
// two buffers in turn (DBM), each frame-end interrupt handing over the frame
// just written, running() false on an overrun.
#include <hal/platform/camera.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
template <auto G, stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), P, R>;
}

constexpr auto G      = mcu::HOST_INSTANCE;
constexpr bool dcmipp = d::has_reg<"dcmipp", "prcr", G>;

// The DMA DCMI/PSSI use here, the half flags it raises, its peripheral address
// register.
#if defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                      \
  defined(HOST_FAMILY_F7) ||                                                   \
  defined(HOST_FAMILY_H7) && !defined(HOST_HEADER_STM32H7S)
using dma_t          = hal::dma<mcu::dma2, 1, 1>;
constexpr auto dma_g = mcu::dma2;

void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "lisr">()] = (tc ? 0x20U : 0x10U)
                                             << dma_t::shift;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::par>()];
}
#elif defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_U5)
using dma_t          = hal::dma<mcu::gpdma1, 0, 0>;
constexpr auto dma_g = mcu::gpdma1;

void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::sar>()];
}
#elif defined(HOST_FAMILY_N6) || defined(HOST_FAMILY_H7) // H7R/S, N6
using dma_t          = hal::dma<mcu::gpdma, 0, 0>;
constexpr auto dma_g = mcu::gpdma;

void raise(bool tc) {
  mock::regs[addr<dma_g, "gpdma", dma_t::sr>()] = tc ? dma_t::tcf : dma_t::htf;
}

auto periph() {
  return mock::regs[addr<dma_g, "gpdma", dma_t::sar>()];
}
#else                                                    // L4
using dma_t          = hal::dma<mcu::dma2, 6, 4>;
constexpr auto dma_g = mcu::dma2;

void raise(bool tc) {
  mock::regs[addr<dma_g, "dma", "isr">()] = (tc ? 2U : 4U) << 20;
}

auto periph() {
  return mock::regs[addr<dma_g, "dma", dma_t::cpar>()];
}
#endif

constexpr hal::camera_config cfg{.width       = 4,
                                 .height      = 4,
                                 .pclk_rising = true,
                                 .hsync_high  = false,
                                 .vsync_high  = true};
using row = hal::frame<std::uint16_t, 4>;

struct viewer {
  static inline int         calls = 0;
  static inline row const  *first = nullptr;
  static inline std::size_t rows  = 0;

  static void consume(std::span<row const> r) {
    ++calls;
    first = r.data();
    rows  = r.size();
  }
};

// The port under test: DMA for DCMI/PSSI, none for DCMIPP (only the one picked
// is instantiated).
template <bool PP>
struct pick {
  using type = hal::camera<G, cfg, viewer, dma_t>;
};

template <>
struct pick<true> {
  using type = hal::camera<G, cfg, viewer>;
};

using cam = pick<dcmipp>::type;
static_assert(hal::camera_port<cam>);

template <stdx::ct_string R, typename Cam = cam>
auto reg() -> std::uint32_t & {
  if constexpr (dcmipp) {
    return mock::regs[addr<G, "dcmipp", R>()];
  } else {
    return mock::regs[addr<G, Cam::P, R>()];
  }
}
} // namespace

int main() {
  // Cam dependent, so the other port's branch is not compiled.
  []<typename Cam> {
    if constexpr (dcmipp) {
      "DCMIPP: parallel input, pipe 0 into two buffers in turn"_test = [] {
        mock::reset();
        viewer::calls = 0;
        Cam::start();
        expect(reg<"prcr">() == (0x22U << 16 | 1U << 14 | 1U << 5 |
                                 1U << 7)); // RGB565, ENABLE, PCKPOL, VSPOL
        expect((reg<"cmcr">() & 1U) == 0U);
        auto const b0 = static_cast<std::uint32_t>(
          reinterpret_cast<std::uintptr_t>(Cam::buffer.data()));
        expect(reg<"p0ppm0ar1">() == b0 and
               reg<"p0ppm0ar2">() == b0 + 4 * sizeof(row));
        expect((reg<"p0ppcr">() & 1U << 16) != 0U); // DBM
        expect((reg<"p0fscr">() & 1U << 31) != 0U and
               (reg<"p0fctcr">() & 0xCU) == 8U); // PIPEN, CPTREQ, continuous
        expect(Cam::running());
        reg<"cmsr2">() = Cam::frame;
        Cam::on_frame();
        expect(viewer::calls == 1 and viewer::first == Cam::buffer.data() and
               viewer::rows == 4U);
        Cam::on_frame();
        expect(viewer::calls == 2 and viewer::first == Cam::buffer.data() + 4);
        reg<"cmsr2">() = Cam::ovr;
        expect(not Cam::running());
        Cam::stop();
        expect((reg<"p0fctcr">() & 8U) == 0U and
               (reg<"p0fscr">() & 1U << 31) == 0U);
      };
    } else {
      "DCMI/PSSI: circular DMA from DR, half a frame at a time"_test = [] {
        mock::reset();
        viewer::calls = 0;
        Cam::start();
        if constexpr (Cam::pssi) {
          // ENABLE, DMAEN, DE only, DE valid high (HSYNC blanks low), CKPOL
          // rising; receive.
          expect(reg<"cr">() ==
                 (1U << 14 | 1U << 30 | 2U << 18 | 1U << 6 | 1U << 5));
        } else {
          expect(reg<"cr">() == (1U << 14 | 1U << 5 | 1U << 7 |
                                 1U)); // ENABLE, PCKPOL, VSPOL, CAPTURE
        }
        expect(periph() == static_cast<std::uint32_t>(addr<G, Cam::P, "dr">()));
        raise(false);
        Cam::on_half();
        expect(viewer::calls == 1 and viewer::first == Cam::buffer.data() and
               viewer::rows == 2U);
        raise(true);
        Cam::on_half();
        expect(viewer::calls == 2 and viewer::first == Cam::buffer.data() + 2);
        reg<"ris">() = 1U << 1; // OVR
        expect(not Cam::running());
        Cam::stop();
        expect(reg<"cr">() == 0U);
      };
    }
  }.template operator()<cam>();
}
