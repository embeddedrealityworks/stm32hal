// SWPMI on mock registers: a small model plays the SWP slave (words taken
// from TDR, the first one's low byte the count, TCF once the frame is out;
// frames fed in through RDR, RXBFF and RFL at their end, CRC errors on demand).
#include <hal/platform/swp.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using swp = hal::swp<G, 250'000>; // the host setups' PCLK1 (4 MHz L4, 64 MHz
                                  // H7) divide it exactly
static_assert(hal::swp_link<swp>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "swpmi", R>;
}

struct model {
  std::vector<std::uint8_t> sent, rx;
  std::size_t want = 0, at = 0; // bytes of the frame going out; rx words read
  bool        tcf = false, ready = false, crc = false, deaf = false;

  auto isr() const -> std::uint32_t {
    bool const words = at * 4 < rx.size();
    bool const end   = not rx.empty() and not words;
    return (words ? 1U << 5 : 0U) | (end ? 1U : 0U) | (crc ? 1U << 2 : 0U) |
           1U << 6 | (tcf ? 1U << 7 : 0U) | (ready ? 1U << 11 : 0U);
  }
};

model sim;

void sync_regs() {
  mock::regs[addr<"isr">()] = sim.isr();
  mock::regs[addr<"rfl">()] = static_cast<std::uint32_t>(sim.rx.size());
  std::uint32_t w           = 0;
  for (std::size_t k = 0; k < 4 and sim.at * 4 + k < sim.rx.size(); ++k) {
    w |= std::uint32_t{sim.rx[sim.at * 4 + k]} << (8 * k);
  }
  mock::regs[addr<"rdr">()] = w;
}

void attach() {
  mock::reset();
  sim                          = model{};
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    sim.ready = (v & 1U << 11) != 0;
    sync_regs();
  };
  mock::on_store[addr<"tdr">()] = [](std::uint32_t &v) {
    for (int k = 0; k < 4; ++k) {
      auto const b = static_cast<std::uint8_t>(v >> (8 * k));
      if (sim.want == 0) {
        sim.want = b + 1U; // the count, then the frame
      }
      if (sim.sent.size() < sim.want) {
        sim.sent.push_back(b);
      }
    }
    sim.tcf = sim.sent.size() == sim.want and not sim.deaf;
    sync_regs();
  };
  mock::on_load[addr<"rdr">()] = [](std::uint32_t &) {
    ++sim.at;
    sync_regs();
  };
  mock::on_store[addr<"icr">()] = [](std::uint32_t &v) {
    sim.tcf = sim.tcf and (v & 1U << 7) == 0;
    sim.crc = sim.crc and (v & 1U << 2) == 0;
    if ((v & 1U) != 0 and sim.at * 4 >= sim.rx.size()) {
      sim.rx.clear();
      sim.at = 0;
    }
    sync_regs();
  };
  sync_regs();
}

auto bytes(std::initializer_list<int> v) {
  std::vector<std::byte> b;
  for (auto x : v) {
    b.push_back(static_cast<std::byte>(x));
  }
  return b;
}
} // namespace

auto main() -> int {
  std::jthread ticker([](std::stop_token s) {
    while (not s.stop_requested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
      hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    }
  });

  "activate: 250 kbit/s, class B, transceiver ready, SWPACT"_test = [] {
    attach();
    expect(swp::activate(10 * ms).has_value());
    expect(mock::regs[addr<"brr">()] == static_cast<std::uint32_t>(swp::br));
    expect(swp::rate == 250'000U);
    if constexpr (d::has_reg<"swpmi", "or", G>) {
      expect(mock::regs[addr<"or">()] == 2U);
    }
    expect(mock::regs[addr<"cr">()] ==
           (swp::ten ? 1U << 11 | 1U << 5 : 1U << 5));
  };

  "send: the count and five bytes in two words, TCF"_test = [] {
    attach();
    expect(swp::send(bytes({1, 2, 3, 4, 5}), 10 * ms).has_value());
    expect(sim.sent == std::vector<std::uint8_t>{5, 1, 2, 3, 4, 5});
  };

  "send: empty or over 30 bytes refused; no TCF, Error::timeout"_test = [] {
    attach();
    auto r = swp::send({}, 10 * ms);
    expect(not r and r.error() == hal::Error::denied);
    std::vector<std::byte> big(31);
    r = swp::send(big, 10 * ms);
    expect(not r and r.error() == hal::Error::denied);
    sim.deaf = true;
    r        = swp::send(bytes({1}), 5 * ms);
    expect(not r and r.error() == hal::Error::timeout);
  };

  "receive: a six-byte frame, then one into a small buffer"_test = [] {
    attach();
    sim.rx = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15};
    sync_regs();
    std::array<std::byte, 30> b{};
    auto const                n = swp::receive(b, 10 * ms);
    expect(n.has_value() and *n == 6U);
    expect(b[0] == std::byte{0x10} and b[5] == std::byte{0x15});
    expect(sim.rx.empty()); // RXBFF cleared

    sim.rx = {0x20, 0x21, 0x22};
    sync_regs();
    std::array<std::byte, 2> two{};
    auto const               m = swp::receive(two, 10 * ms);
    expect(m.has_value() and *m == 3U and two[1] == std::byte{0x21});
  };

  "receive: a bad CRC, Error::crc; nothing, Error::timeout"_test = [] {
    attach();
    sim.rx  = {1, 2};
    sim.crc = true;
    sync_regs();
    std::array<std::byte, 4> b{};
    auto                     r = swp::receive(b, 10 * ms);
    expect(not r and r.error() == hal::Error::crc);
    attach();
    r = swp::receive(b, 5 * ms);
    expect(not r and r.error() == hal::Error::timeout);
  };
}
