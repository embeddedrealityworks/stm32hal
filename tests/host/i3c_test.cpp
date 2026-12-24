// I3C controller on mock registers: a small model plays the bus (control
// words taken from CR, data counted through TDR/RDR, FCF at the end of a
// MEND message, an address NACK for 0x55, ENTDAA with some targets).
#include <hal/platform/i3c.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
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
using bus        = hal::i3c<G>;
static_assert(hal::i3c_bus<bus>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "i3c", bus::pre + R>;
}

struct model {
  std::deque<std::uint32_t>  queued;
  std::vector<std::uint32_t> crs, written;
  int                        tx_left = 0, rx_left = 0, targets = 0, id = 0;
  bool active = false, end = false, fcf = false, err = false, daa = false,
       want_da = false, ibi = false;
  std::uint32_t ser = 0, next_byte = 0xA0;

  void finish() {
    active = false;
    if (end) {
      fcf = true;
    } else if (not queued.empty()) {
      start();
    }
  }

  void start() {
    auto const w = queued.front();
    queued.pop_front();
    active            = true;
    end               = (w >> 31) != 0;
    auto const type   = w >> 27 & 0xFU;
    auto const n      = static_cast<int>(w & 0xFFFFU);
    auto const target = w >> 17 & 0x7FU;
    bool const read   = (w >> 16 & 1U) != 0;
    if (type == 6 and (w >> 16 & 0xFFU) == 0x07) { // ENTDAA
      daa = true;
      if (targets == 0) {
        err = true;
        ser = 1U << 8; // ANACK
      }
      return;
    }
    if (type != 6 and target == 0x55) {
      err = true;
      ser = 1U << 8;
      return;
    }
    (type != 6 and read ? rx_left : tx_left) = n;
    if (n == 0) {
      finish();
    }
  }

  auto evr() const -> std::uint32_t {
    bool const tx = tx_left > 0 or want_da;
    bool const rx = rx_left > 0 or (daa and targets > 0 and id < 8);
    return 1U << 2 | (tx ? 1U << 4 : 0U) | (rx ? 1U << 5 : 0U) |
           (fcf ? 1U << 9 : 0U) | (err ? 1U << 11 : 0U) | (ibi ? 1U << 15 : 0U);
  }
};

model sim;

// The mock reads a register before its load hook runs: keep these current.
void sync_regs() {
  mock::regs[addr<"evr">()] = sim.evr();
  mock::regs[addr<"ser">()] = sim.ser;
  mock::regs[addr<"rdr">()] = sim.next_byte;
}

void attach() {
  mock::reset();
  sim                          = model{};
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    sim.crs.push_back(v);
    sim.queued.push_back(v);
    if (not sim.active) {
      sim.start();
    }
    sync_regs();
  };
  mock::on_store[addr<"tdr">()] = [](std::uint32_t &v) {
    sim.written.push_back(v);
    if (sim.daa) {
      sim.want_da = false;
      sim.id      = 0;
      if (--sim.targets == 0) {
        sim.daa = false;
        sim.fcf = true;
      }
    } else if (--sim.tx_left == 0) {
      sim.finish();
    }
    sync_regs();
  };
  mock::on_load[addr<"rdr">()] = [](std::uint32_t &) {
    ++sim.next_byte;
    if (sim.daa) {
      sim.want_da = ++sim.id == 8;
    } else if (--sim.rx_left == 0) {
      sim.finish();
    }
    sync_regs();
  };
  mock::on_store[addr<"cevr">()] = [](std::uint32_t &v) {
    sim.fcf = sim.fcf and (v & 1U << 9) == 0;
    sim.err = sim.err and (v & 1U << 11) == 0;
    sim.ibi = sim.ibi and (v & 1U << 15) == 0;
    sync_regs();
  };
  static_cast<void>(bus::init());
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

  "init: timings from the kernel clock, own address, controller on"_test = [] {
    attach();
    expect(mock::regs[addr<"timingr0">()] == bus::timingr0);
    expect((bus::timingr0 & 0xFFU) == bus::pp and
           (bus::pp + 1) * 1e9 / bus::kernel >=
             40.0); // SCL push-pull high and low
    expect(mock::regs[addr<"timingr1">()] == bus::timingr1);
    expect(mock::regs[addr<"devr0">()] == (0x08U << 1 | 1U));
    expect(mock::regs[addr<"cfgr">()] == 3U); // CRINIT, EN
  };

  "transfer: a private write, one word ending in STOP"_test = [] {
    attach();
    auto const tx = bytes({1, 2, 3});
    expect(bus::transfer(0x09, tx, {}, 10 * ms).has_value());
    expect(sim.crs == std::vector<std::uint32_t>{
                        0x9012'0003U}); // MEND, private, 0x09 write, 3
    expect(sim.written == std::vector<std::uint32_t>{1, 2, 3});
  };

  "transfer: write then read, a repeated start between"_test = [] {
    attach();
    auto const               tx = bytes({0x10});
    std::array<std::byte, 2> rx{};
    expect(bus::transfer(0x09, tx, rx, 10 * ms).has_value());
    expect(sim.crs == std::vector<std::uint32_t>{0x1012'0001U, 0x9013'0002U});
    expect(rx[0] == std::byte{0xA0} and rx[1] == std::byte{0xA1});
  };

  "transfer: an address NACK, FIFOs flushed"_test = [] {
    attach();
    auto const r = bus::transfer(0x55, bytes({1}), {}, 10 * ms);
    expect(not r and r.error() == hal::Error::nack);
    expect((mock::regs[addr<"cfgr">()] & (1U << 21 | 1U << 13 | 1U << 9)) ==
           (1U << 21 | 1U << 13 | 1U << 9));
  };

  "ccc: broadcast writes its data, direct GET reads"_test = [] {
    attach();
    auto b = bytes({0x0B});
    expect(bus::ccc(0x00, 0x7E, b, 10 * ms).has_value()); // ENEC
    expect(sim.crs == std::vector<std::uint32_t>{0xB000'0001U} and
           sim.written == std::vector<std::uint32_t>{0x0B});

    attach();
    std::array<std::byte, 6> pid{};
    expect(bus::ccc(0x8D, 0x09, pid, 10 * ms).has_value()); // GETPID
    expect(sim.crs == std::vector<std::uint32_t>{0x308D'0000U, 0x9813'0006U});
    expect(pid[5] == std::byte{0xA5});
  };

  "assign: ENTDAA hands out 0x09, 0x0A; IBIs acknowledged from both"_test = [] {
    attach();
    sim.targets = 2;
    sync_regs();
    auto const n = bus::assign(10 * ms);
    expect(n.has_value() and *n == 2);
    expect(sim.crs == std::vector<std::uint32_t>{0xB007'0000U});
    expect(sim.written == std::vector<std::uint32_t>{0x09U << 1, 0x0AU << 1});
    expect(mock::regs[addr<"devr1">()] == (1U << 16 | 0x09U << 1));
    expect(mock::regs[addr<"devr2">()] == (1U << 16 | 0x0AU << 1));

    attach();
    auto const none = bus::assign(10 * ms);
    expect(none.has_value() and *none == 0);
  };

  "ibi: the raising target's address; timeout without one"_test = [] {
    attach();
    sim.ibi = true;
    sync_regs();
    mock::regs[addr<"rmr">()] = 0x0AU << 17;
    auto const who            = bus::ibi(10 * ms);
    expect(who.has_value() and *who == 0x0A);
    expect(not sim.ibi);
    auto const late = bus::ibi(5 * ms);
    expect(not late and late.error() == hal::Error::timeout);
  };
}
