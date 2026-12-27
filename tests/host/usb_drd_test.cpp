// USB DRD device on mock registers, with CHEPnR and the packet memory
// modelled word by word (written values kept; no toggle semantics).
#include <hal/platform/usb.hpp>

#include "kernel_clock.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto inst = mcu::HOST_INSTANCE;
using G             = decltype(inst);

struct model {
  static inline std::map<std::uintptr_t, std::uint32_t> words;

  static auto load(std::uintptr_t a) -> std::uint32_t {
    return words[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    words[a] = v;
  }
};

using usb = hal::ip::usb_drd_v1<inst, model>;

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<G, "usb", R>];
}

auto chep(unsigned n) -> std::uint32_t & {
  return model::words[usb::base + 4 * n];
}

auto pma(unsigned off) -> std::uint32_t & {
  return model::words[usb::pma + off];
}

void reset() {
  mock::reset();
  hsi48_runs();
  model::words.clear();
  usb::init();
}
} // namespace

static_assert(hal::usb_controller<hal::usb<inst>>);
// The packet memory: after the registers on H5/U3, 0x40009800 on C0/G0/U0.
static_assert(hal::ip::usb_drd_detail::pma_of(0x4001'6000) == 0x4001'6400);
static_assert(hal::ip::usb_drd_detail::pma_of(0x5001'6000) == 0x5001'6400);
static_assert(hal::ip::usb_drd_detail::pma_of(0x4000'5C00) == 0x4000'9800);
static_assert(hal::ip::usb_drd_detail::pma_of(0x4000'6000) == 0);

auto main() -> int {
  "init leaves reset and power down; connect sets DPPU"_test = [] {
    reset();
    expect(reg<"cntr">() == 0U);
    usb::connect(true);
    expect(reg<"bcdr">() == 1U << 15U);
    usb::connect(false);
    expect(reg<"bcdr">() == 0U);
    usb::set_address(5);
    expect(reg<"daddr">() == (0x80U | 5U));
  };

  "EP0 opens both ways: buffer table and CHEP0R"_test = [] {
    reset();
    usb::open(0, hal::usb_ep_type::control, 64);
    expect(pma(0) == usb::table_end); // TXBD: after the table
    expect(pma(4) ==
           ((usb::table_end + 64U) | (0x8000U | 1U << 10U)
                                       << 16U)); // RXBD: 2 x 32-byte blocks
    // Control type, VTRX/VTTX written 1, STAT_TX NAK, STAT_RX VALID from 0.
    expect(chep(0) == (1U << 9U | 0x8080U | 2U << 4U | 3U << 12U));
  };

  "write packs bytes into words and arms IN"_test = [] {
    reset();
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    std::array<std::uint8_t, 5> const tx{1, 2, 3, 4, 5};
    expect(usb::write(0x81, tx));
    auto const a = pma(8) & 0xFFFFU;
    expect(pma(a) == 0x0403'0201U and pma(a + 4) == 5U);
    expect((pma(8) >> 16U) == 5U); // COUNT_TX
    chep(1) |= 3U << 4U;           // still VALID: the host hasn't taken it
    expect(not usb::write(0x81, tx));
  };

  "read copies the count received"_test = [] {
    reset();
    usb::open(0x02, hal::usb_ep_type::bulk, 64);
    auto const a  = pma(16 + 4) & 0xFFFFU;
    pma(16 + 4)  |= 3U << 16U; // COUNT_RX 3
    pma(a)        = 0x00CC'BBAAU;
    std::array<std::uint8_t, 8> rx{};
    expect(usb::read(0x02, rx) == 3U);
    expect(rx[0] == 0xAAU and rx[2] == 0xCCU and rx[3] == 0U);
  };

  "poll: reset, then a SETUP on EP0"_test = [] {
    reset();
    reg<"istr">() = 1U << 10U;
    expect(usb::poll().kind == hal::usb_event::reset);
    reg<"istr">() = 1U << 15U;             // CTR, EP0
    chep(0)       = 1U << 15U | 1U << 11U; // VTRX, SETUP
    auto const e  = usb::poll();
    expect(e.kind == hal::usb_event::setup and e.ep == 0U);
    expect((chep(0) & (1U << 15U)) == 0U and
           (chep(0) & (1U << 7U)) != 0U); // VTRX cleared
  };
}
