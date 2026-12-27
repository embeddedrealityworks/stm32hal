// OTG FS as a device against a model of its memory: registers in a map,
// FIFO 0 popping scripted RX words on loads and keeping EP0's TX words on
// stores, the other FIFOs keeping their TX words.
#include <hal/platform/usb.hpp>

#include "kernel_clock.hpp"

#include <boost/ut.hpp>

#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <thread>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
std::map<std::uintptr_t, std::uint32_t>               mem;
std::deque<std::uint32_t>                             rx_words, rx_status;
std::map<unsigned, std::vector<std::uint32_t>>        tx_words;
std::vector<std::pair<std::uintptr_t, std::uint32_t>> stores;
std::uintptr_t                                        base = 0;

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    auto const off = a - base;
    if (off == 0x020) { // GRXSTSP
      auto const v = rx_status.front();
      rx_status.pop_front();
      return v;
    }
    if (off == 0x1000) {
      auto const v = rx_words.front();
      rx_words.pop_front();
      return v;
    }
    return mem[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    auto const off = a - base;
    stores.emplace_back(off, v);
    if (off >= 0x1000 and off < 0x5000) {
      tx_words[static_cast<unsigned>(off / 0x1000 - 1)].push_back(v);
      return;
    }
    if (off == 0x010) { // GRSTCTL: resets and flushes finish at once
      mem[a] = 1U << 31;
      return;
    }
    if (off == 0x014) { // GINTSTS: write 1 to clear
      mem[a] &= ~v;
      return;
    }
    mem[a] = v;
  }
};

using usb = hal::ip::otg_fs_v1<mcu::HOST_INSTANCE, model>;
static_assert(hal::usb_controller<usb>);
static_assert(std::is_base_of_v<hal::ip::otg_fs_v1<mcu::HOST_INSTANCE>,
                                hal::usb<mcu::HOST_INSTANCE>>);
static_assert(hal::ip::otg_detail::hs_phy_only("f7", "f723", "otg_hs_global"));
static_assert(not hal::ip::otg_detail::hs_phy_only("f7",
                                                   "f746",
                                                   "otg_hs_global"));
static_assert(not hal::ip::otg_detail::hs_phy_only("u5", "u5a5", "otg_fs"));

auto r(std::uintptr_t off) -> std::uint32_t & {
  return mem[base + off];
}

void fresh() {
  mock::reset();
  hsi48_runs();
  mem.clear();
  rx_words.clear();
  rx_status.clear();
  tx_words.clear();
  stores.clear();
  base     = usb::core;
  r(0x010) = 1U << 31; // AHBIDL
}

// One RX FIFO entry: endpoint, bytes, packet status.
auto entry(unsigned ep, unsigned bytes, unsigned status) -> std::uint32_t {
  return ep | bytes << 4 | status << 17;
}
} // namespace

auto main() -> int {
  "init: device mode, no VBUS sensing, FIFOs, disconnected"_test = [] {
    fresh();
    // init() waits 25 ms on the tick: a thread lets time pass meanwhile.
    std::atomic<bool> done{false};
    std::thread       ticker([&] {
      while (not done) {
        erworks::hal::detail::ms_ticks = erworks::hal::detail::ms_ticks + 1;
        std::this_thread::yield();
      }
    });
    usb::init();
    done = true;
    ticker.join();
    expect(r(0x00C) == (1U << 30 | 6U << 10 | 1U << 6));
    if constexpr (usb::vbden) { // no VBUS sensing: B-valid overridden
      expect(r(0x038) == 1U << 16 and r(0x000) == (1U << 6 | 1U << 7));
    } else {
      expect(r(0x038) == (1U << 16 | 1U << 21));
    }
    expect(r(0x024) == 128U and r(0x028) == (16U << 16 | 128U));
    expect(r(0x104) == (48U << 16 | 144U) and
           r(0x10C) == (48U << 16 | 240U)); // ends at 288 of 320 words
    expect(r(0x804) == 2U and r(0x800) == 3U);
    usb::connect(true);
    expect(r(0x804) == 0U);
  };

  "reset, then EP0 armed for SETUPs"_test = [] {
    fresh();
    r(0x014) = 1U << 12;
    expect(usb::poll().kind == hal::usb_event::reset);
    expect((r(0x014) & 1U << 12) == 0U);
    usb::open(0, hal::usb_ep_type::control, 64);
    expect(r(0xB10) == (3U << 29 | 1U << 19 | 64U));
    expect((r(0xB00) & (usb::epena | usb::cnak)) == (usb::epena | usb::cnak));
  };

  "a SETUP: popped from the shared FIFO at once, read() later"_test = [] {
    fresh();
    r(0x014)     = usb::rxflvl;
    rx_status    = {entry(0, 8, 6), entry(0, 0, 4)};
    rx_words     = {0x0500'0000U | 0x0080U << 0,
                    0x0000'0000U}; // 80 00 00 05 ...: a GET_STATUS-like packet
    rx_words     = {0x0005'0080U, 0x0000'0000U};
    auto const e = usb::poll();
    expect(e.kind == hal::usb_event::setup and e.ep == 0);
    expect(rx_words.empty());
    expect(usb::poll().kind == hal::usb_event::none); // the "setup done" entry
    std::array<std::uint8_t, 8> b{};
    expect(usb::read(0, b) == 8U);
    expect(b[0] == 0x80 and b[1] == 0x00 and b[2] == 0x05);
  };

  "write: one packet into the endpoint's FIFO; busy until sent; IN event"_test =
    [] {
      fresh();
      usb::open(0x81, hal::usb_ep_type::bulk, 64);
      expect(r(0x920) ==
             (usb::usbaep | usb::sd0pid | 2U << 18 | 1U << 22 | 64U));
      r(0x938) = 16; // DTXFSTS1: room
      std::array<std::uint8_t, 5> const p{1, 2, 3, 4, 5};
      expect(usb::write(0x81, p));
      expect(r(0x930) == (1U << 19 | 5U));
      expect(tx_words[1] == std::vector<std::uint32_t>{0x0403'0201U, 0x05U});
      expect(not usb::write(0x81, p)); // EPENA still set
      r(0x920)     &= ~usb::epena;
      r(0x014)      = usb::iepint;
      r(0x818)      = 1U << 1;
      r(0x928)      = 1U; // XFRC
      auto const e  = usb::poll();
      expect(e.kind == hal::usb_event::in and e.ep == 0x81);
      expect(stores.back() ==
             std::pair<std::uintptr_t, std::uint32_t>{0x928, 1U});
    };

  "an OUT packet: kept until read(), then the endpoint re-armed"_test = [] {
    fresh();
    usb::open(0x02, hal::usb_ep_type::bulk, 64);
    r(0x014)  = usb::rxflvl;
    rx_status = {entry(2, 3, 2)};
    rx_words  = {0x00CC'BBAAU};
    expect(usb::poll().kind == hal::usb_event::out);
    r(0xB40) &= ~usb::epena; // the core disables it after the transfer
    std::array<std::uint8_t, 64> b{};
    expect(usb::read(0x02, b) == 3U and b[0] == 0xAA and b[2] == 0xCC);
    expect((r(0xB40) & usb::epena) != 0U and r(0xB50) == (1U << 19 | 64U));
  };

  "stall and unstall: SD0PID back on a non-control endpoint"_test = [] {
    fresh();
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    usb::stall(0x81, true);
    expect((r(0x920) & usb::stall_bit) != 0U);
    r(0x920) &= ~usb::sd0pid;
    usb::stall(0x81, false);
    expect((r(0x920) & (usb::stall_bit | usb::sd0pid)) == usb::sd0pid);
    usb::stall(0, true);
    expect((r(0x900) & usb::stall_bit) != 0U and
           (r(0xB00) & usb::stall_bit) != 0U);
  };
}
