// LIN on mock registers: a bus that gives the USART its own bytes back, with a
// responder or a commander on the other end. Bits are ST's headers'.
#include <hal/platform/lin.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

template <stdx::ct_string R, auto I = G>
auto reg() -> std::uint32_t & {
  return mock::regs[d::reg_address<"usart", R>(I)];
}

constexpr std::uint32_t fe = 1U << 1U, rxne = 1U << 5U, tc_txe = 3U << 6U,
                        lbd = 1U << 8U;

template <auto I>
struct wire_of {
  static constexpr bool isr = d::has_reg<"usart", "isr", I>;

  static auto status() -> std::uint32_t & {
    if constexpr (isr) {
      return reg<"isr", I>();
    } else {
      return reg<"sr", I>();
    }
  }

  static auto data() -> std::uint32_t & {
    if constexpr (isr) {
      return reg<"rdr", I>();
    } else {
      return reg<"dr", I>();
    }
  }
};

using wire = wire_of<G>;

std::vector<std::uint8_t> sent;       ///< What the USART put on the bus.
unsigned                  breaks = 0; ///< Breaks it sent.

template <auto I = G>
void hardware() {
  mock::reset();
  sent.clear();
  breaks             = 0;
  wire::status()     = tc_txe;
  auto const on_send = [](std::uint32_t &v) {
    sent.push_back(static_cast<std::uint8_t>(v));
  };
  if constexpr (wire_of<I>::isr) {
    mock::on_store[d::reg_address<"usart", "tdr">(I)] = on_send;
    mock::on_store[d::reg_address<"usart", "rqr">(I)] = [](std::uint32_t &v) {
      expect(v == 2U); // SBKRQ
      ++breaks;
    };
    mock::on_store[d::reg_address<"usart", "icr">(I)] = [](std::uint32_t &v) {
      reg<"isr", I>() &= ~v;
    };
  } else {
    mock::on_store[d::reg_address<"usart", "dr">(I)] = on_send;
    mock::on_store[d::reg_address<"usart", "sr">(I)] = [](std::uint32_t &v) {
      v &= reg<"sr", I>(); // rc_w0
    };
    mock::on_store[d::reg_address<"usart", "cr1">(I)] = [](std::uint32_t &v) {
      breaks += v & 1U; // SBK, which the USART clears
      v      &= ~1U;
    };
  }
}

// The line gives the USART a byte, or a break: a 0 with a framing error, then
// LBD.
template <typename Bus>
void hear(std::uint8_t b) {
  wire::status() = tc_txe | rxne;
  wire::data()   = b;
  Bus::on_irq();
  wire::status() = tc_txe;
}

template <typename Bus>
void hear_break() {
  wire::data()   = 0;
  wire::status() = tc_txe | rxne | fe;
  Bus::on_irq();
  wire::status() = tc_txe | lbd;
  Bus::on_irq();
  expect((wire::status() & lbd) == 0U);
  wire::status() = tc_txe;
}

// Gives back what the USART sent since the last call.
template <typename Bus>
auto echo() -> std::vector<std::uint8_t> {
  std::vector<std::uint8_t> all;
  while (not sent.empty()) {
    auto const now = std::exchange(sent, {});
    expect(now.size() == 1U); // one at a time
    all.push_back(now[0]);
    hear<Bus>(now[0]);
  }
  return all;
}

using bus = hal::lin<G>;
static_assert(hal::lin_commander<bus>);
using bytes = std::vector<std::uint8_t>;

struct lamp {
  static inline std::array<std::uint8_t, 2>   state{0x4A, 0x55};
  static inline std::optional<hal::lin_frame> got;

  static auto requested(std::uint8_t id) -> std::span<std::uint8_t const> {
    return id == 0x11 ? std::span<std::uint8_t const>{state}
                      : std::span<std::uint8_t const>{};
  }

  static auto expected(std::uint8_t id) -> std::size_t {
    return id == 0x10 ? 2 : 0;
  }

  static void received(hal::lin_frame const &f) {
    got = f;
  }
};

using node = hal::lin<G, {}, lamp>;
static_assert(not hal::lin_commander<node>);
} // namespace

auto main() -> int {
  "init: LINEN, the break interrupt, 11 bits, set while off"_test = [] {
    hardware();
    bus::init();
    expect(reg<"cr2">() == (1U << 14U | 1U << 6U | 1U << 5U));
    expect((reg<"cr1">() & bus::port::ue) != 0U);
    std::uint32_t cr1 = 0;
    for (auto const &a : mock::log) {
      if (a.store and a.address == d::reg_address<"usart", "cr1">(G)) {
        cr1 = a.value;
      } else if (a.store and a.address == d::reg_address<"usart", "cr2">(G)) {
        expect((cr1 & bus::port::ue) == 0U);
      }
    }
  };

  "send: break, sync, identifier, data, checksum"_test = [] {
    hardware();
    bus::init();
    outcome out;
    start(bus::send({
            .id = 0x01, .size = 4, .data = {0x4A, 0x55, 0x93, 0xE5}
    }),
          out);
    expect(breaks == 1U and sent.empty());
    hear_break<bus>();
    expect(echo<bus>() == bytes{0x55, 0xC1, 0x4A, 0x55, 0x93, 0xE5, 0x25});
    expect(out.ok());
    expect(breaks == 1U);
  };

  "request: the header, then the responder's frame"_test = [] {
    hardware();
    bus::init();
    std::optional<hal::lin_frame> got;
    outcome                       out;
    start(bus::request(0x3D, 4) | async::then([&](hal::lin_frame f) {
            got = f;
          }),
          out);
    hear_break<bus>();
    expect(echo<bus>() == bytes{0x55, 0x7D});
    for (std::uint8_t const b : {0x4A, 0x55, 0x93, 0xE5}) {
      hear<bus>(b);
    }
    expect(out.pending());
    hear<bus>(0xE6); // diagnostic: the classic checksum
    expect(out.ok() and
           got == hal::lin_frame{
                    .id = 0x3D, .size = 4, .data = {0x4A, 0x55, 0x93, 0xE5}
    });
  };

  "request: a wrong checksum; a framing error"_test = [] {
    for (bool const framing : {false, true}) {
      hardware();
      bus::init();
      outcome out;
      start(bus::request(0x3D, 1), out);
      hear_break<bus>();
      echo<bus>();
      hear<bus>(0x4A);
      if (framing) {
        wire::status() = tc_txe | rxne | fe;
        bus::on_irq();
      } else {
        hear<bus>(0x4A);
      }
      expect(out.error == (framing ? hal::Error::bus : hal::Error::crc));
    }
  };

  "send: a byte that comes back different"_test = [] {
    for (unsigned wrong = 0; wrong < 4; ++wrong) {
      hardware();
      bus::init();
      outcome out;
      start(bus::send({.id = 0x10, .size = 1, .data = {7}}), out);
      hear_break<bus>();
      for (unsigned i = 0; i < wrong; ++i) {
        hear<bus>(std::exchange(sent, {}).at(0));
      }
      hear<bus>(static_cast<std::uint8_t>(std::exchange(sent, {}).at(0) ^ 1U));
      expect(out.error == hal::Error::bus and sent.empty()) << wrong;
    }
  };

  "an identifier or size that isn't one"_test = [] {
    for (hal::lin_frame const f : {
           hal::lin_frame{.id = 64, .size = 1},
           { .id = 1, .size = 0},
           { .id = 1, .size = 9}
    }) {
      hardware();
      bus::init();
      outcome out;
      start(bus::send(f), out);
      expect(out.error == hal::Error::bus and breaks == 0U);
    }
  };

  "stopped: the rest is ignored, the next frame works"_test = [] {
    hardware();
    bus::init();
    outcome   out;
    stoppable op{bus::request(0x10, 1), out};
    hear_break<bus>();
    op.stop();
    expect(out.stopped);
    echo<bus>();
    outcome next;
    start(bus::send({.id = 0x10, .size = 1, .data = {7}}), next);
    hear_break<bus>();
    echo<bus>();
    expect(next.ok());
  };

  "responder: answers its identifier"_test = [] {
    hardware();
    node::init();
    hear_break<node>();
    hear<node>(0x55);
    hear<node>(0x11); // parity bits 0
    // 0x11 + 0x4A + 0x55 = 0xB0.
    expect(echo<node>() == bytes{0x4A, 0x55, 0x4F});
  };

  "responder: takes a frame for it, checked"_test = [] {
    // 0x50 + 0x12 + 0x34 = 0x96; its complement is 0x69.
    for (std::uint8_t const sum : {0x69, 0x68}) {
      hardware();
      node::init();
      lamp::got.reset();
      hear_break<node>();
      for (auto const b : bytes{0x55, 0x50, 0x12, 0x34, sum}) {
        hear<node>(b);
      }
      expect(lamp::got.has_value() == (sum == 0x69));
      if (lamp::got) {
        expect(*lamp::got == hal::lin_frame{
                               .id = 0x10, .size = 2, .data = {0x12, 0x34}
        });
      }
      expect(sent.empty());
    }
  };

  "responder: others' frames, bad parity, a break in the middle"_test = [] {
    hardware();
    node::init();
    lamp::got.reset();
    for (std::uint8_t const id : {0x92, 0x91}) { // 0x12; 0x11 with P1 wrong
      hear_break<node>();
      hear<node>(0x55);
      hear<node>(id);
      hear<node>(0x55);
      hear<node>(0x11);
      expect(sent.empty());
    }
    hear_break<node>();
    hear<node>(0x55);
    hear<node>(0x50);
    hear<node>(0x12);
    hear_break<node>(); // the commander starts over
    hear<node>(0x55);
    hear<node>(0x11);
    expect(echo<node>() == bytes{0x4A, 0x55, 0x4F});
    expect(not lamp::got);
  };
}
