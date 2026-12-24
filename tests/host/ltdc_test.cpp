// LTDC against plain registers, with ST's F746G-DISCO panel (RK043FN48H,
// 480x272: HSYNC 41, HBP 13, HFP 32, VSYNC 10, VBP 2, VFP 2): the timing
// registers must hold the BSP's numbers (HorizontalSync 40, AccumulatedHBP
// 53, AccumulatedActiveW 533, TotalWidth 565; 9, 11, 283, 285), the layer
// window, format and line length ST's LTDC_SetConfig computes, and show/
// vsync the reload at vertical blank.
#include <hal/platform/ltdc.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto             G = mcu::HOST_INSTANCE;
constexpr hal::ltdc_timing rk043{.width         = 480,
                                 .height        = 272,
                                 .hsync         = 41,
                                 .hbp           = 13,
                                 .hfp           = 32,
                                 .vsync         = 10,
                                 .vbp           = 2,
                                 .vfp           = 2,
                                 .pclk_inverted = false};
using lcd = hal::ltdc<G, rk043>;
static_assert(hal::framebuffer_display<lcd>);

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(G), "ltdc", R>];
}

std::array<hal::rgb565, 480 * 272> fb{};
} // namespace

int main() {
  "init writes ST's numbers"_test = [] {
    mock::reset();
    lcd::init();
    expect(reg<"sscr">() == (40U << 16 | 9U));
    expect(reg<"bpcr">() == (53U << 16 | 11U));
    expect(reg<"awcr">() == (533U << 16 | 283U));
    expect(reg<"twcr">() == (565U << 16 | 285U));
    expect(reg<"gcr">() == 1U); // polarities low, LTDCEN
    expect(reg<"l1whpcr">() == (533U << 16 | 54U));
    expect(reg<"l1wvpcr">() == (283U << 16 | 12U));
    expect(reg<"l1pfcr">() == (lcd::n6 ? 4U : 2U));
    expect(reg<"l1bfcr">() == 0x405U and reg<"l1cacr">() == 255U);
    auto const pad =
      std::string_view{mcu::config::mcu_family}.starts_with("h7") or lcd::n6
        ? 7U
        : 3U;
    expect(reg<"l1cfblr">() == (960U << 16 | (960U + pad)));
    expect(reg<"l1cfblnr">() == 272U);
    expect(reg<"l1cr">() == 0U); // off until shown
    expect(reg<"srcr">() == 1U); // IMR
  };

  "show points the layer at fb from the next blank"_test = [] {
    mock::reset();
    lcd::init();
    lcd::show(fb);
    expect(reg<"l1cfbar">() == static_cast<std::uint32_t>(
                                 reinterpret_cast<std::uintptr_t>(fb.data())));
    expect(reg<"l1cr">() == 1U and reg<"srcr">() == 2U);
  };

  "a frame buffer too small is not shown"_test = [] {
    mock::reset();
    lcd::init();
    lcd::show(std::span{fb}.first(100));
    expect(reg<"l1cfbar">() == 0U and reg<"l1cr">() == 0U);
  };

  "vsync waits for the hardware to clear VBR, or times out"_test = [] {
    mock::reset();
    reg<"srcr">()    = 2U;
    auto const a     = d::clk::reg_address<decltype(G), "ltdc", "srcr">;
    mock::on_load[a] = [](std::uint32_t &v) {
      v = 0;
    }; // the blank comes after the first read
    expect(lcd::vsync(20 * ms).has_value());
    mock::on_load.erase(a);
    reg<"srcr">() = 2U;
    auto const r  = lcd::vsync(20 * ms);
    expect(not r.has_value() and r.error() == hal::Error::timeout);
  };
}
