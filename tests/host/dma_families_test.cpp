// DMA request routing and the newer controllers on mock registers: DMAMUX
// (G4, H7 with DMAMUX2 for BDMA), CSELR (L4), GPDMA/LPDMA (H5, U5) and MDMA
// (H7). Hooks play the controller: enabling a channel sets its done flag.
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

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
auto addr() {
  return d::clk::reg_address<decltype(G), P, R>;
}

auto stores(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &x : mock::log) {
    if (x.store and x.address == a) {
      v.push_back(x.value);
    }
  }
  return v;
}
} // namespace

namespace dd = hal::ip::dma_detail;

auto main() -> int {
#if defined(HOST_FAMILY_G4) || defined(HOST_FAMILY_H7)
  "DMAMUX: init routes the request; DMA2 after DMA1's channels (G4) or on 8-15 (H7)"_test =
    [] {
      mock::reset();
      hal::dma<mcu::dma2, 3, 11>::init();
      constexpr unsigned mux_ch =
        dd::streams ? 8U + 3U : dd::dma1_channels<> + 2U;
      static_assert(dd::streams or dd::dma1_channels<> == 8); // G474
      expect(stores(addr<mcu::dma_mux, "dmamux",
                         d::indexed<"c", mux_ch> + stdx::ct_string{"cr"}>()) ==
             std::vector<std::uint32_t>{11});
    };
#endif

#if defined(HOST_FAMILY_L4) && !defined(HOST_HAS_DMAMUX1) // L4+: DMAMUX
  "CSELR: init sets the channel's four bits"_test = [] {
    mock::reset();
    mock::regs[addr<mcu::dma1, "dma", "cselr">()] = 0xFFFF'FFFFU;
    hal::dma<mcu::dma1, 3, 2>::init();
    expect(stores(addr<mcu::dma1, "dma", "cselr">()) ==
           std::vector<std::uint32_t>{0xFFFF'F2FFU});
  };
#endif

#if defined(HOST_FAMILY_H7)
  "H7: BDMA channel 0 on DMAMUX2, CM0AR as its memory register"_test = [] {
    using ch = hal::dma<mcu::bdma, 0, 5>;
    static_assert(std::string_view{ch::cmar} == "cm0ar0" and ch::shift == 0);
    mock::reset();
    ch::init();
    expect(stores(addr<mcu::dma_mux2, "dmamux", "c0cr">()) ==
           std::vector<std::uint32_t>{5});
  };

  "H7: MDMA block, one item per trigger, TCM memory over AHBS"_test = [] {
    using ch         = hal::dma<mcu::mdma, 2, 9>;
    constexpr auto G = mcu::mdma;
    mock::reset();
    std::array<std::uint16_t, 4> buf{};
    auto const                   m =
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(buf.data()));
    ch::start<2>(hal::DmaDir::to_memory, 0x4000'1000U, buf.data(), 4);
    expect(stores(addr<G, "mdma", ch::bndtr>()) ==
           std::vector<std::uint32_t>{8});
    expect(stores(addr<G, "mdma", ch::dar>()) == std::vector<std::uint32_t>{m});
    expect(stores(addr<G, "mdma", ch::tcr>()) ==
           std::vector<std::uint32_t>{2U << 2 | 1U << 4 | 1U << 6 | 1U << 8 |
                                      1U << 10 | 1U << 18});
    auto const tbr = stores(addr<G, "mdma", ch::tbr>());
    expect(tbr.size() == 1 and (tbr[0] & 0x3FU) == 9);
    mock::regs[addr<G, "mdma", ch::isr>()] = ch::ctcif;
    expect(ch::wait(10 * ms).has_value());
    mock::regs[addr<G, "mdma", ch::isr>()] = ch::teif;
    expect(ch::wait(10 * ms).error() == hal::Error::bus);
  };
#endif

#if defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_U5)
  "GPDMA: one block, REQSEL, DREQ toward the peripheral, length in bytes"_test =
    [] {
      using ch         = hal::dma<mcu::gpdma1, 2, 7>;
      constexpr auto G = mcu::gpdma1;
      mock::reset();
      std::array<std::uint16_t, 10> buf{};
      auto const                    m = static_cast<std::uint32_t>(
        reinterpret_cast<std::uintptr_t>(buf.data()));
      ch::start<2>(hal::DmaDir::to_peripheral, 0x4001'300CU, buf.data(), 10);
      expect(stores(addr<G, "gpdma", ch::tr1>()) ==
             std::vector<std::uint32_t>{1U | 1U << 16 | 1U << 3});
      expect(stores(addr<G, "gpdma", ch::tr2>()) ==
             std::vector<std::uint32_t>{7U | 1U << 10});
      expect(stores(addr<G, "gpdma", ch::br1>()) ==
             std::vector<std::uint32_t>{20});
      expect(stores(addr<G, "gpdma", ch::sar>()) ==
             std::vector<std::uint32_t>{m});
      expect(stores(addr<G, "gpdma", ch::dar>()) ==
             std::vector<std::uint32_t>{0x4001'300CU});
      expect(stores(addr<G, "gpdma", ch::cr>()).back() == 1U);
      mock::regs[addr<G, "gpdma", ch::sr>()] = ch::tcf;
      expect(ch::wait(10 * ms).has_value());
      mock::regs[addr<G, "gpdma", ch::sr>()] = 1U << 10; // DTEF
      expect(ch::wait(10 * ms).error() == hal::Error::bus);
      mock::regs[addr<G, "gpdma", ch::sr>()] = 0;
      expect(ch::wait(0 * ms).error() == hal::Error::timeout);
    };
#endif

#if defined(HOST_FAMILY_U5)
  "LPDMA: the same channel registers, no DREQ"_test = [] {
    using ch         = hal::dma<mcu::lpdma1, 0, 3>;
    constexpr auto G = mcu::lpdma1;
    static_assert(ch::dreq == 0);
    mock::reset();
    std::array<std::uint8_t, 4> buf{};
    ch::start<1>(hal::DmaDir::to_memory, 0x4600'2424U, buf.data(), 4);
    expect(stores(addr<G, "gpdma", ch::tr1>()) ==
           std::vector<std::uint32_t>{1U << 19});
    expect(stores(addr<G, "gpdma", ch::tr2>()) ==
           std::vector<std::uint32_t>{3});
  };
#endif
}
