// OTG HS through USBPHYC as a high-speed device: the PHY's start, the FIFOs,
// the speed the host settled on, 512-byte packets. The core is in a map; bits
// and addresses are ST's headers'.
#include <hal/platform/usb.hpp>

#include <boost/ut.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <thread>
#include <utility>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr std::uintptr_t core = 0x4004'0000, phy = 0x4001'7C00;

std::map<std::uintptr_t, std::uint32_t>               mem;
std::vector<std::pair<std::uintptr_t, std::uint32_t>> stores;
std::deque<std::uint32_t>                             rx_words, rx_status;
std::vector<std::uint32_t>                            tx_words;

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    auto pop = [](auto &q) {
      auto const v = q.front();
      q.pop_front();
      return v;
    };
    return a == core + 0x020    ? pop(rx_status)
           : a == core + 0x1000 ? pop(rx_words)
                                : mem[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    stores.emplace_back(a, v);
    if (a == core + 0x2000) {
      tx_words.push_back(v);
    } else if (a == core + 0x010) { // GRSTCTL: done at once, AHBIDL
      mem[a] = 1U << 31;
    } else if (a == core + 0x014) { // GINTSTS: write 1 to clear
      mem[a] &= ~v;
    } else if (a == phy + 0x18) { // the regulator gets ready
      mem[a] = v | (v >> 1 & 2U);
    } else {
      mem[a] = v;
    }
  }
};

using usb = hal::ip::otg_fs_v1<mcu::HOST_INSTANCE, model>;
static_assert(hal::usb_high_speed<usb>);
static_assert(hal::usb_high_speed<hal::usb<mcu::HOST_INSTANCE>>);
static_assert(usb::core == core);
using usb_phy = hal::ip::usbphyc_v1<model>;
static_assert(usb_phy::pll_select(12'000'000) == 0 and
              usb_phy::pll_select(12'500'000) == 2 and
              usb_phy::pll_select(16'000'000) == 3 and
              usb_phy::pll_select(24'000'000) == 4 and
              usb_phy::pll_select(25'000'000) == 5 and
              usb_phy::pll_select(32'000'000) == 7 and
              usb_phy::pll_select(8'000'000) == -1);

auto r(std::uintptr_t off) -> std::uint32_t & {
  return mem[core + off];
}

void fresh() {
  mock::reset();
  mem.clear();
  stores.clear();
  rx_words.clear();
  rx_status.clear();
  tx_words.clear();
  r(0x010) = 1U << 31; // AHBIDL
}

// Where a store was, in order; stores.size() for never.
auto when(std::uintptr_t a, std::uint32_t v) -> std::size_t {
  std::size_t i = 0;
  while (i < stores.size() and stores[i] != std::pair{a, v}) {
    ++i;
  }
  return i;
}
} // namespace

auto main() -> int {
  "init: the PHY from 25 MHz, UTMI before the reset, the FIFOs"_test = [] {
    fresh();
    std::atomic<bool> done{false};
    std::thread       ticker([&] { // init() waits on the tick
      while (not done) {
        hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
        std::this_thread::yield();
      }
    });
    usb::init();
    done = true;
    ticker.join();

    auto rcc = [](std::uintptr_t off) {
      return mock::regs[0x4002'3800 + off];
    };
    expect((rcc(0x30) >> 29) == 3U);           // OTGHSEN, OTGHSULPIEN
    expect((rcc(0x44) & 1U << 31) != 0U);      // OTGPHYCEN
    expect((mem[phy + 0x18] & 1U << 2) != 0U); // the regulator
    expect(mem[phy] == (5U << 1 | 1U));        // 25 MHz, on
    expect(mem[phy + 0x0C] == 0xF13U);
    expect(r(0x038) == 1U << 23); // PHYHSEN, no transceiver, no VBUS sensing

    // Device, TRDT 9, no PHYSEL: before the core's reset, and after it.
    auto const usbcfg = when(core + 0x00C, 1U << 30 | 9U << 10);
    auto const reset  = when(core + 0x010, 1U);
    expect(when(phy + 0x18, 1U << 2) < when(phy, 5U << 1));
    expect(when(phy + 0x0C, 0xF13U) < when(phy, 5U << 1 | 1U));
    expect(when(phy, 5U << 1 | 1U) < reset and usbcfg < reset and
           reset < stores.size());
    expect(r(0x00C) == (1U << 30 | 9U << 10));

    expect(r(0x000) == 3U << 6); // B-valid overridden
    expect(r(0x800) == 0U);      // DSPD: high speed
    expect(r(0x024) == 512U and r(0x028) == (16U << 16 | 512U));
    expect(r(0x104) == (128U << 16 | 528U) and
           r(0x108) == (128U << 16 | 656U) and
           r(0x10C) == (128U << 16 | 784U)); // ends at 912 of 1024 words
  };

  "the speed: high, or full on a full-speed port"_test = [] {
    fresh();
    r(0x00C) = 1U << 30 | 9U << 10;
    r(0x808) = 1U << 1; // DSTS.ENUMSPD: full speed
    r(0x014) = 1U << 13;
    expect(usb::poll().kind == hal::usb_event::none);
    expect(r(0x014) == 0U);
    expect(usb::speed() == hal::usb_speed::full);
    expect(r(0x00C) == (1U << 30 | 6U << 10));
    r(0x808) = 1U; // high speed, and suspended (bit 0)
    r(0x014) = 1U << 13;
    static_cast<void>(usb::poll());
    expect(usb::speed() == hal::usb_speed::high);
    expect(r(0x00C) == (1U << 30 | 9U << 10));
  };

  "512 bytes each way; EP0 stays at 64"_test = [] {
    fresh();
    usb::open(0, hal::usb_ep_type::control, 512);
    expect((r(0xB10) & 0x7FFU) == 64U);
    usb::open(0x81, hal::usb_ep_type::bulk, 512);
    expect((r(0x920) & 0x7FFU) == 512U);
    r(0x938) = 128; // room
    std::array<std::uint8_t, 512> b{};
    b.back() = 0xEE;
    expect(usb::write(0x81, b));
    expect(tx_words.size() == 128U and tx_words.back() == 0xEE00'0000U);
    expect(r(0x930) == (1U << 19 | 512U));

    usb::open(0x02, hal::usb_ep_type::bulk, 512);
    expect(r(0xB50) == (1U << 19 | 512U));
    r(0x014)  = 1U << 4;
    rx_status = {2U | 512U << 4 | 2U << 17};
    rx_words.assign(128, 0x0403'0201U);
    auto const e = usb::poll();
    expect(e.kind == hal::usb_event::out and e.ep == 2);
    expect(usb::read(0x02, b) == 512U and b[511] == 4 and b[508] == 1);
  };
}
