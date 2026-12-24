// DSI against a model of the wrapper: the regulator ready and the PLL
// locked once enabled, the PHY in stop state once its clock runs, the
// command FIFO empty. Checks the PLL fields per layout, escape clock, lanes,
// UIX4, the video registers in lane byte clocks for ST's OTM8009A example
// (62.5 MHz lane bytes, 27.429 MHz pixels), polarities, the PHY timers, the
// start, DCS short and long packets, U5's D-PHY band registers, and the
// refusals and timeouts. A thread ticks the milliseconds the waits count.
#include <hal/platform/dsi.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <thread>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

std::map<std::uintptr_t, std::uint32_t> raw;

struct words {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return raw[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    raw[a] = v;
  }
};

constexpr hal::ip::ltdc_timing panel{.width  = 800,
                                     .height = 480,
                                     .hsync  = 2,
                                     .hbp    = 34,
                                     .hfp    = 34,
                                     .vsync  = 1,
                                     .vbp    = 15,
                                     .vfp    = 16};
using dsi = hal::ip::dsi_v1<G, panel, words>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "dsi", R>;
}

template <stdx::ct_string R>
auto reg() -> std::uint32_t {
  return mock::regs[addr<R>()];
}

auto base() -> std::uintptr_t {
  return addr<"vr">();
}

bool regulator = true;

void model() {
  mock::reset();
  raw.clear();
  regulator                       = true;
  mock::on_store[addr<"wrpcr">()] = [](std::uint32_t &v) {
    mock::regs[addr<"wisr">()] =
      ((v & 1U << 24) != 0 and regulator ? 1U << 12 : 0U) |
      ((v & 1U) != 0 ? 1U << 8 : 0U);
  };
  mock::on_store[addr<"pctlr">()] = [](std::uint32_t &v) {
    mock::regs[addr<"psr">()] =
      (v & 1U << 2) != 0 ? (1U << 2 | 1U << 4 | 1U << 7) : 0U;
  };
  mock::regs[addr<"gpsr">()] = 1U; // CMDFE
}

// ST's F769 example: 500 Mbit/s per lane (HSE 25 MHz, NDIV 100, IDF 5, ODF 0).
constexpr hal::ip::dsi_config st_link{.ndiv        = 100,
                                      .idf         = 5,
                                      .odf         = 0,
                                      .lane_bit_hz = 500'000'000,
                                      .pixel_hz    = 27'429'000,
                                      .band        = 7,
                                      .vco         = 1,
                                      .loop_filter = 1,
                                      .charge_pump = 3};
} // namespace

int main() {
  std::jthread ticker(
    [](std::stop_token st) { // the PLL and PWRUP waits count real milliseconds
      while (not st.stop_requested()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
        hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
      }
    });
  "init brings the st_link up in video burst mode"_test = [] {
    model();
    expect(dsi::init(st_link).has_value());
    auto const pll = reg<"wrpcr">();
    expect((pll & 1U) == 1U and (pll >> 2 & 0x7FU) == 100U and
           (pll >> 11 & 0xFU) == 5U); // PLLEN, NDIV, IDF
    if constexpr (dsi::u5) {
      expect((reg<"bcfgr">() & 1U << 6) != 0U);                      // PWRUP
      expect((pll >> 20 & 0x1FFU) == 0U and (pll >> 29 & 1U) == 1U); // ODF, BC
      expect(raw[base() + 0x434] == (1U << 12 | 3U << 8));           // WPTR
      expect(reg<"dpcbcr">() == 7U << 3 and reg<"dpdl0bcr">() == 7U and
             reg<"dpdl1bcr">() == 7U);
      expect(raw[base() + 0xC5C] == 2U << 4 and
             raw[base() + 0xCF4] == 2U << 4); // HS prepare offset 2
    } else {
      expect((pll & 1U << 24) != 0U and (pll >> 16 & 3U) == 0U); // REGEN, ODF
      expect((mock::regs[base() + 0x418] & 0x3FU) ==
             8U); // WPCR0 UIX4: 4 x 2 ns
    }
    expect(reg<"ccr">() == 4U);                 // 62.5 MHz / 4 <= 20 MHz
    expect(reg<"pconfr">() == (1U | 10U << 8)); // 2 lanes, stop wait 10
    expect(reg<"clcr">() == 1U and reg<"cmcr">() == 0x010F'7F00U);
    expect(reg<"mcr">() == 0U and reg<"wcfgr">() == 5U << 1 and
           reg<"lcolcr">() == 5U); // video, RGB888
    expect(reg<"vmcr">() == (2U | 0x3FU << 8 | 1U << 15));
    expect(reg<"vpcr">() == 800U and reg<"vnpcr">() == 0xFFFU);
    expect(reg<"vhsacr">() == 4U and reg<"vhbpcr">() == 77U and
           reg<"vlcr">() == 1982U)
      << reg<"vlcr">();
    expect(reg<"vvsacr">() == 1U and reg<"vvbpcr">() == 15U and
           reg<"vvfpcr">() == 16U and reg<"vvacr">() == 480U);
    expect(reg<"lpcr">() ==
           (1U << 1 | 1U << 2)); // HS, VS active low as the LTDC's; DE inverted
    expect(reg<"cltcr">() == (35U | 35U << 16));
    expect(mock::regs[base() + 0x9C] == (35U << 16 | 35U << 24)); // DLTCR
    expect(reg<"cr">() == 1U and (reg<"wcr">() & 1U << 3) != 0U); // on, DSIEN
  };

  "DCS writes: short with 0 or 1 parameter, long beyond"_test = [] {
    model();
    std::array<std::uint32_t, 4> gpdr{};
    std::size_t                  n = 0;
    mock::on_store[addr<"gpdr">()] = [&](std::uint32_t &v) {
      gpdr[n++] = v;
    };
    expect(dsi::write(0x29, {}).has_value());
    expect(reg<"ghcr">() == (0x05U | 0x29U << 8));
    std::array<std::uint8_t, 1> const one{0x77};
    expect(dsi::write(0x36, one).has_value());
    expect(reg<"ghcr">() == (0x15U | 0x36U << 8 | 0x77U << 16));
    std::array<std::uint8_t, 5> const five{1, 2, 3, 4, 5};
    expect(dsi::write(0x2A, five).has_value());
    expect(n == 2U and gpdr[0] == 0x0302'012AU and gpdr[1] == 0x0504U);
    expect(reg<"ghcr">() == (0x39U | 6U << 8));
  };

  "refusals and timeouts"_test = [] {
    model();
    auto bad  = st_link;
    bad.lanes = 3;
    expect(dsi::init(bad).error() == hal::Error::denied);
    mock::regs[addr<"gpsr">()] = 0;
    expect(dsi::write(0x29, {}).error() == hal::Error::timeout);
    if constexpr (not dsi::u5) {
      model();
      regulator = false;
      expect(dsi::init(st_link).error() == hal::Error::timeout);
    }
  };
}
