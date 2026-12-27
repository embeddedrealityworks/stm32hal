// bxCAN on mock registers (CAN1 on F1/F4, CAN on F3). Hooks play the
// hardware: INAK follows INRQ, a requested mailbox completes with TXOK.
#include <hal/platform/can.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto g = mcu::HOST_INSTANCE;
using G          = decltype(g);
constexpr hal::can<g, {.bitrate = 500 * kHz, .mode = hal::CanMode::loopback}>
  can{};

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<G, "can", R>];
}

template <stdx::ct_string R>
auto hook(auto f) {
  mock::on_store[d::clk::reg_address<G, "can", R>] = f;
}

void hardware(bool acked = true) {
  mock::reset();
  reg<"tsr">() = 7U << 26U; // all mailboxes empty, CODE 0
  hook<"mcr">([](std::uint32_t &mcr) {
    reg<"msr">() = mcr & 1U;
  });
  hook<"ti0r">([acked](std::uint32_t &ti) {
    if ((ti & 1U) != 0 and acked) {
      reg<"tsr">() |= 3U; // RQCP0 TXOK0
      ti           &= ~1U;
    }
  });
}
} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::can_bus<decltype(can)>);

auto main() -> int {
  "init: 500 kbit/s, exact divider, sample point near 87.5%"_test = [] {
    hardware();
    expect(wait_for(can.init()).has_value());
    auto const btr = reg<"btr">();
    expect((btr >> 30U) == 1U); // LBKM, not SILM
    // Fields hold n - 1: 1 + TS1 + TS2 quanta of (BRP) APB1 clocks a bit.
    auto const brp = (btr & 0x3FFU) + 1, ts1 = ((btr >> 16U) & 0xFU) + 1,
               ts2 = ((btr >> 20U) & 7U) + 1, n = 1 + ts1 + ts2;
    expect(brp * n * 500'000U == hal::bus_hz<mcu::HOST_INSTANCE>);
    expect((1 + ts1) * 100 / n >= 80U and (1 + ts1) * 100 / n <= 92U);
    expect((reg<"mcr">() & 1U) == 0U); // left init mode
    // By offset: L433's SVD leaves the filters out.
    auto const base = d::reg_address<"can", "mcr">(mcu::HOST_INSTANCE);
    expect(mock::regs[base + 0x21CU] == 1U); // FA1R
    expect(mock::regs[base + 0x20CU] == 1U); // FS1R
  };

  "init times out when the bus never goes idle"_test = [] {
    hardware();
    hook<"mcr">([](std::uint32_t &) {
      reg<"msr">() = 1U;
    }); // stuck in init
    expect(wait_for(can.init()).error() == hal::Error::timeout);
  };

  "send fills mailbox 0 and completes on TXOK"_test = [] {
    hardware();
    hal::can_frame const f{
      .id = 0x123, .dlc = 2, .data = {0xAA, 0xBB}
    };
    expect(wait_for(can.send(f), 0 * ms).has_value());
    expect(reg<"ti0r">() == 0x123U << 21U);
    expect(reg<"tdt0r">() == 2U and reg<"tdl0r">() == 0xBBAAU);
  };

  "an unacknowledged frame is aborted"_test = [] {
    hardware(false);
    hal::can_frame const f{.id = 0x1AB'CDEF, .extended = true};
    expect(wait_for(can.send(f), 0 * ms).error() == hal::Error::timeout);
    expect((reg<"tsr">() & (1U << 7U)) != 0U); // ABRQ0
  };

  "receive reads FIFO 0 and releases it"_test = [] {
    hardware();
    reg<"rf0r">()  = 1U; // one pending
    reg<"ri0r">()  = 0x7FFU << 21U;
    reg<"rdt0r">() = 3U;
    reg<"rdl0r">() = 0x0003'0201U;
    auto const f   = wait_for(can.receive(), 0 * ms);
    expect(f.has_value());
    expect(*f == hal::can_frame{
                   .id = 0x7FF, .dlc = 3, .data = {1, 2, 3}
    });
    expect((reg<"rf0r">() & (1U << 5U)) != 0U); // RFOM0
  };
}
