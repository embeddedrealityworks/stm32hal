// HDMI-CEC on mock registers, either IP: a small model plays the bus (bytes
// taken as TXBR or TBTRF asks, the message ended after TXEOM or TEOM, no
// acknowledge from address 5, nothing at all from 6; frames fed in through
// RXDR or RXD).
#include <hal/platform/cec.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <type_traits>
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
constexpr auto G  = mcu::HOST_INSTANCE;
using cec         = hal::cec<G>;
constexpr bool f1 = d::has_reg<"cec", "csr", G>;
static_assert(hal::cec_bus<cec>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  if constexpr (f1) {
    return d::clk::reg_address<decltype(G), "cec", R>;
  } else {
    return d::clk::reg_address<decltype(G), "cec",
                               hal::ip::cec_detail::prefix<G>() + R>;
  }
}

struct model {
  std::vector<std::uint8_t> sent, rx;
  std::size_t               at      = 0;
  std::uint32_t             pending = 0, flags = 0, esr = 0;
  bool active = false, eom = false, done = false, rx_error = false;

  auto dest() const {
    return sent.empty() ? 0U : sent.front() & 0xFU;
  }

  // The byte now on the bus: true if the message ends here.
  auto put(std::uint8_t b, bool last) -> bool {
    sent.push_back(b);
    if (dest() == 6) { // nobody there: nothing ever happens
      return false;
    }
    if (dest() == 5) {
      flags  = f1 ? 1U << 2 : 1U << 12; // TERR (ESR.ACKE) or TXACKE
      esr    = 1U << 4;
      active = false;
      return false;
    }
    return last;
  }
};

model sim;

template <bool F1 = f1>
void sync_regs() {
  if constexpr (F1) {
    bool const    more = sim.at < sim.rx.size();
    std::uint32_t csr  = sim.flags;
    if (sim.rx_error) {
      csr |= 1U << 6;
    } else if (more) {
      csr |= 1U << 7 | (sim.at == 0 ? 1U << 4 : 0U) |
             (sim.at + 1 == sim.rx.size() ? 1U << 5 : 0U);
    }
    mock::regs[addr<"csr">()] = csr;
    mock::regs[addr<"esr">()] = sim.esr;
    mock::regs[addr<"rxd">()] = more ? sim.rx[sim.at] : 0U;
  } else {
    bool const    more = sim.at < sim.rx.size();
    std::uint32_t isr  = sim.flags | (sim.rx_error ? 1U << 3 : 0U);
    if (more) {
      isr |= 1U | (sim.at + 1 == sim.rx.size() ? 1U << 1 : 0U);
    }
    mock::regs[addr<"isr">()]  = isr;
    mock::regs[addr<"rxdr">()] = more ? sim.rx[sim.at] : 0U;
  }
}

template <bool = f1>
void hooks_v1() {
  mock::on_store[addr<"txdr">()] = [](std::uint32_t &v) {
    if (not sim.active) {
      sim.pending = v;
    } else if (sim.put(static_cast<std::uint8_t>(v), sim.eom)) {
      sim.flags = 1U << 9; // TXEND
    } else if (sim.active and sim.dest() != 6) {
      sim.flags |= 1U << 8;
    }
    sync_regs();
  };
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    sim.eom = (v & 1U << 2) != 0;
    if ((v & 1U << 1) != 0 and not sim.active) {
      sim.active = true;
      if (sim.put(static_cast<std::uint8_t>(sim.pending), sim.eom)) {
        sim.flags = 1U << 9;
      } else if (sim.active and sim.dest() != 6) {
        sim.flags |= 1U << 8; // TXBR
      }
    }
    sync_regs();
  };
  mock::on_store[addr<"isr">()] = [](std::uint32_t &v) {
    sim.flags &= ~v;
    if ((v & 1U) != 0 and sim.at < sim.rx.size()) {
      ++sim.at;
    }
    if ((v & 1U << 3) != 0) {
      sim.rx_error = false;
    }
    sync_regs();
  };
}

template <bool = f1>
void hooks_f1() {
  mock::on_store[addr<"txd">()] = [](std::uint32_t &v) {
    sim.pending = v;
    sync_regs();
  };
  mock::on_store[addr<"csr">()] = [](std::uint32_t &v) {
    bool const tbtrf = (sim.flags & 1U << 3) != 0;
    bool const rbtf  = sim.at < sim.rx.size() and not sim.rx_error;
    sim.flags        = 0;
    if ((v & 1U) != 0) { // TSOM: the header
      sim.active = true;
      sim.done = sim.put(static_cast<std::uint8_t>(sim.pending), (v & 2U) != 0);
      if (sim.active and sim.dest() != 6) {
        sim.flags = 1U << 3;
      }
    } else if (sim.active and tbtrf and
               not sim.done) { // TBTRF written 0: the next byte
      sim.done = sim.put(static_cast<std::uint8_t>(sim.pending), (v & 2U) != 0);
      sim.flags = 1U << 3;
    } else if (sim.done) {
      sim.active = sim.done = false;
    } else if (rbtf) {
      ++sim.at;
    }
    sim.rx_error = false;
    sync_regs();
  };
}

template <bool F1 = f1>
void attach() {
  mock::reset();
  sim = model{};
  if constexpr (F1) {
    hooks_f1();
  } else {
    hooks_v1();
  }
  sync_regs();
  cec::init(4);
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

  "init: own address 4, on"_test = []<bool F1 = f1> {
    attach();
    if constexpr (F1) {
      expect(mock::regs[addr<"oar">()] == 4U);
      expect(
        mock::regs[addr<"pres">()] == std::conditional_t<F1, cec, cec>::pres and
        (std::conditional_t<F1, cec, cec>::pres + 1) * 1e6 / hal::bus_hz<G> >
          49.0);
      expect(mock::regs[addr<"cfgr">()] == 1U);
    } else {
      expect(mock::regs[addr<"cfgr">()] == 1U << 20);
      expect(mock::regs[addr<"cr">()] == 1U);
    }
  };

  "send: header then data, the last byte marked"_test = [] {
    attach();
    expect(cec::send(0, bytes({0x04, 0x01}), 10 * ms).has_value());
    expect(sim.sent == std::vector<std::uint8_t>{0x40, 0x04, 0x01});
  };

  "send: a poll, the header alone"_test = [] {
    attach();
    expect(cec::send(0xF, {}, 10 * ms).has_value());
    expect(sim.sent == std::vector<std::uint8_t>{0x4F});
  };

  "send: not acknowledged, Error::nack; nobody, Error::timeout"_test = [] {
    attach();
    auto r = cec::send(5, bytes({0x8F}), 10 * ms);
    expect(not r and r.error() == hal::Error::nack);
    attach();
    r = cec::send(6, bytes({0x8F}), 5 * ms);
    expect(not r and r.error() == hal::Error::timeout);
  };

  "receive: header, opcode and operands; bytes past the buffer dropped"_test =
    [] {
      attach();
      sim.rx = {0x04, 0x82, 0x10, 0x00};
      sync_regs();
      std::array<std::byte, 8> b{};
      auto const               f = cec::receive(b, 10 * ms);
      expect(f.has_value() and f->from == 0 and f->to == 4 and f->length == 3);
      expect(b[0] == std::byte{0x82} and b[1] == std::byte{0x10} and
             b[2] == std::byte{0x00});

      attach();
      sim.rx = {0x0F, 0x36, 0x01};
      sync_regs();
      std::array<std::byte, 1> one{};
      auto const               g = cec::receive(one, 10 * ms);
      expect(g.has_value() and g->to == 0xF and g->length == 1 and
             one[0] == std::byte{0x36});
    };

  "receive: a bit error, Error::bus; nothing, Error::timeout"_test = [] {
    attach();
    sim.rx_error = true;
    sync_regs();
    std::array<std::byte, 2> b{};
    auto                     r = cec::receive(b, 10 * ms);
    expect(not r and r.error() == hal::Error::bus);
    attach();
    r = cec::receive(b, 5 * ms);
    expect(not r and r.error() == hal::Error::timeout);
  };
}
