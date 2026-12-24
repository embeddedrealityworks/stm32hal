// UCPD sink on mock registers: a small model plays the PD source (messages
// fed through RXDR with RXMSGEND at the end, ours taken from TXDR as TXIS
// asks; it answers with GoodCRC, then Accept and PS_RDY or Reject).
#include <hal/platform/usb_pd.hpp>

#include <boost/ut.hpp>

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
using pd         = hal::usb_pd<G>;
static_assert(hal::pd_sink<pd>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "ucpd", R>;
}

using bytes = std::vector<std::uint8_t>;

// A source message: header (source, DFP, PD 3.0), data objects, a CRC.
auto msg(std::uint8_t               type,
         std::uint8_t               id,
         std::vector<std::uint32_t> obj = {}) -> bytes {
  auto const h = static_cast<std::uint16_t>(type | 1U << 5 | 2U << 6 | 1U << 8 |
                                            id << 9 | obj.size() << 12);
  bytes      b{static_cast<std::uint8_t>(h), static_cast<std::uint8_t>(h >> 8)};
  for (auto o : obj) {
    for (int k = 0; k < 4; ++k) {
      b.push_back(static_cast<std::uint8_t>(o >> (8 * k)));
    }
  }
  b.insert(b.end(), {0xC0, 0xC1, 0xC2, 0xC3});
  return b;
}

constexpr auto fixed(std::uint32_t mv, std::uint32_t ma) -> std::uint32_t {
  return mv / 50 << 10 | ma / 10;
}

struct model {
  std::uint32_t     vstate = 1U << 16 | 0U << 18; // CC1 at default USB
  std::deque<bytes> rx;                           // to the sink
  std::size_t       at   = 0;
  bool              rxon = false, rxend = false, hard_reset = false, ack = true,
                    reject = false;
  std::uint32_t     txsz = 0, txflags = 0;
  bytes             tx;
  std::vector<bytes>         sent; // from the sink
  std::uint8_t               id = 0;
  std::vector<std::uint32_t> caps{fixed(5000, 3000), fixed(9000, 3000),
                                  fixed(15000, 2000)};

  void queue(bytes b) {
    rx.push_back(std::move(b));
  }

  void sent_one() {
    sent.push_back(tx);
    auto const h    = static_cast<std::uint16_t>(tx[0] | tx[1] << 8);
    auto const type = h & 0x1FU, n = h >> 12 & 7U;
    tx.clear();
    if (n == 0 and type == 1) { // GoodCRC
      return;
    }
    if (not ack) { // a source that hears nothing
      return;
    }
    queue(msg(1, h >> 9 & 7U));
    if (n == 1 and type == 2) { // Request
      if (reject) {
        queue(msg(4, ++id));
      } else {
        queue(msg(3, ++id));
        queue(msg(6, ++id));
      }
    } else if (n == 0 and type == 7) { // Get_Source_Cap
      queue(msg(1, ++id, caps));
    }
  }

  auto sr() const -> std::uint32_t {
    bool const ne = rxon and not rx.empty() and at < rx.front().size();
    return vstate | (ne ? 1U << 8 : 0U) | (rxend ? 1U << 12 : 0U) |
           (hard_reset ? 1U << 10 : 0U) | (tx.size() < txsz ? 1U : 0U) |
           txflags;
  }
};

model sim;

// The mock reads a register before its load hook runs: keep these current.
void sync_regs() {
  mock::regs[addr<pd::sr_r>()] = sim.sr();
  mock::regs[addr<pd::rxdr_r>()] =
    sim.rx.empty() or sim.at >= sim.rx.front().size() ? 0U
                                                      : sim.rx.front()[sim.at];
}

void attach() {
  mock::reset();
  sim                              = model{};
  mock::on_store[addr<pd::cr_r>()] = [](std::uint32_t &v) {
    sim.rxon = (v & 1U << 5) != 0;
    if ((v & 1U << 2) != 0) { // TXSEND, cleared by the hardware
      v        &= ~(1U << 2);
      sim.txsz  = mock::regs[addr<pd::sz_r>()];
      expect(mock::regs[addr<pd::ord_r>()] == 0x8E318U);
    }
    sync_regs();
  };
  mock::on_store[addr<pd::txdr_r>()] = [](std::uint32_t &v) {
    sim.tx.push_back(static_cast<std::uint8_t>(v));
    if (sim.tx.size() == sim.txsz) {
      sim.txsz    = 0;
      sim.txflags = 1U << 2; // TXMSGSENT
      sim.sent_one();
    }
    sync_regs();
  };
  mock::on_load[addr<pd::rxdr_r>()] = [](std::uint32_t &) {
    if (++sim.at == sim.rx.front().size()) {
      sim.rxend = true;
    }
    sync_regs();
  };
  mock::on_store[addr<pd::icr_r>()] = [](std::uint32_t &v) {
    if ((v & 1U << 12) != 0 and sim.rxend) {
      sim.rxend = false;
      sim.at    = 0;
      sim.rx.pop_front();
    }
    sim.hard_reset  = sim.hard_reset and (v & 1U << 10) == 0;
    sim.txflags    &= ~v;
    sync_regs();
  };
  sync_regs();
  pd::init();
}

auto header(bytes const &b) -> std::uint16_t {
  return static_cast<std::uint16_t>(b[0] | b[1] << 8);
}

auto word(bytes const &b, std::size_t i) -> std::uint32_t {
  return b[2 + 4 * i] | b[3 + 4 * i] << 8 | b[4 + 4 * i] << 16 |
         static_cast<std::uint32_t>(b[5 + 4 * i]) << 24;
}
} // namespace

auto main() -> int {
  std::jthread ticker([](std::stop_token s) {
    while (not s.stop_requested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
      hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    }
  });

  "init: 16 MHz kernel: /2, half-bit /14, windows; sink on both CC; dead battery off"_test =
    [] {
      attach();
      expect(pd::cfg1 == (0x9U << 20 | 1U << 17 | 7U << 11 | 16U << 6 | 13U));
      expect(mock::regs[addr<pd::cfg1_r>()] == (pd::cfg1 | 1U << 31));
      expect(mock::regs[addr<pd::cr_r>()] == (1U << 9 | 3U << 10));
#if defined(HOST_FAMILY_G4) or defined(HOST_FAMILY_L5)
      expect(
        (mock::regs[d::clk::reg_address<decltype(mcu::pwr), "pwr", "cr3">] &
         1U << 14) != 0);
#elif defined(HOST_FAMILY_U5) or defined(HOST_FAMILY_H5) or                    \
  defined(HOST_FAMILY_H7)
      expect(
        (mock::regs[d::clk::reg_address<decltype(mcu::pwr), "pwr", "ucpdr">] &
         1U) != 0);
#elif defined(HOST_FAMILY_G0)
      expect((mock::regs[d::clk::reg_address<decltype(mcu::exticr), "syscfg",
                                             "cfgr1">] &
              1U << 9) != 0);
#endif
    };

  "offer: the stronger CC line"_test = [] {
    attach();
    expect(pd::offer() == hal::type_c_current::usb);
    sim.vstate = 2U << 18;
    sync_regs();
    expect(pd::offer() == hal::type_c_current::amps_1_5);
    sim.vstate = 3U << 16 | 1U << 18;
    sync_regs();
    expect(pd::offer() == hal::type_c_current::amps_3_0);
    sim.vstate = 0;
    sync_regs();
    expect(pd::offer() == hal::type_c_current::none);
  };

  "request: 9 V 2 A from the second PDO, each source message acknowledged"_test =
    [] {
      attach();
      sim.vstate = 3U << 18; // attached on CC2
      sync_regs();
      sim.queue(msg(1, 0, sim.caps));
      auto const r = pd::request(9000 * mV, 2000, 100 * ms);
      expect(r.has_value());
      expect((mock::regs[addr<pd::cr_r>()] & (1U << 5 | 1U << 6)) ==
             (1U << 5 | 1U << 6)); // PHYRXEN, CC2
      expect(sim.sent.size() == 4U);
      // GoodCRC for the capabilities (id 0, PD 2.0 until then), the Request,
      // GoodCRC for Accept and PS_RDY.
      expect(header(sim.sent[0]) == (1U | 1U << 6) and
             sim.sent[0].size() == 2U);
      expect(header(sim.sent[1]) == (2U | 2U << 6 | 1U << 12));
      expect(word(sim.sent[1], 0) == (2U << 28 | 1U << 24 | 200U << 10 | 200U));
      expect(header(sim.sent[2]) == (1U | 2U << 6 | 1U << 9));
      expect(header(sim.sent[3]) == (1U | 2U << 6 | 2U << 9));
    };

  "request: again, Get_Source_Cap first with the next id"_test = [] {
    attach();
    sim.queue(msg(1, 0, sim.caps));
    expect(pd::request(5000 * mV, 500, 100 * ms).has_value());
    sim.sent.clear();
    expect(pd::request(15000 * mV, 2000, 100 * ms).has_value());
    expect(header(sim.sent[0]) == (7U | 2U << 6 | 1U << 9));
    expect(header(sim.sent[2]) == (2U | 2U << 6 | 2U << 9 | 1U << 12));
    expect(word(sim.sent[2], 0) >> 28 == 3U);
  };

  "request: not offered or rejected, Error::denied"_test = [] {
    attach();
    sim.queue(msg(1, 0, sim.caps));
    auto r = pd::request(20000 * mV, 1000, 100 * ms);
    expect(not r and r.error() == hal::Error::denied);
    expect(sim.sent.size() == 1U); // only the GoodCRC
    sim.queue(msg(1, 1, sim.caps));
    r = pd::request(9000 * mV, 3100, 100 * ms);
    expect(not r and r.error() == hal::Error::denied);

    attach();
    sim.reject = true;
    sim.queue(msg(1, 0, sim.caps));
    r = pd::request(9000 * mV, 1000, 100 * ms);
    expect(not r and r.error() == hal::Error::denied);
  };

  "request: no GoodCRC for the Request, three tries then Error::bus"_test = [] {
    attach();
    sim.ack = false;
    sim.queue(msg(1, 0, sim.caps));
    auto const r = pd::request(9000 * mV, 1000, 100 * ms);
    expect(not r and r.error() == hal::Error::bus);
    expect(sim.sent.size() == 4U); // GoodCRC, then the Request three times
  };

  "request: a hard reset, Error::bus; nothing at all, Error::timeout"_test =
    [] {
      attach();
      sim.hard_reset = true;
      sync_regs();
      auto r = pd::request(9000 * mV, 1000, 100 * ms);
      expect(not r and r.error() == hal::Error::bus);

      attach();
      r = pd::request(9000 * mV, 1000, 5 * ms);
      expect(not r and r.error() == hal::Error::timeout);
    };
}
