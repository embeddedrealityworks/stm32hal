// CAN1 on mock registers (APB1 32 MHz on the F103 board, 42 MHz on the F407
// board). Hooks play the
// hardware: INAK follows INRQ, a requested mailbox completes with TXOK.
#include <hal/platform/can.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr hal::can<mcu::can1,
                   {.bitrate = 500 * kHz, .mode = hal::can_mode::loopback}>
  can{};

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  using G = decltype(mcu::can1);
  return mock::regs[d::clk::reg_address<G, "can", R>];
}

template <stdx::ct_string R>
auto hook(auto f) {
  using G                                          = decltype(mcu::can1);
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
    expect(can.init().has_value());
    // LBKM; F1 32 MHz: 4 x 16 tq, TS1 13, TS2 2 (87.5%)
    //       F4 42 MHz: 6 x 14 tq, TS1 11, TS2 2 (85.7%); fields hold n - 1
    auto const timing = mcu::config::mcu_family == "f4"
                          ? (1U << 20U | 10U << 16U | 5U)
                          : (1U << 20U | 12U << 16U | 3U);
    expect(reg<"btr">() == (1U << 30U | timing));
    expect((reg<"mcr">() & 1U) == 0U); // left init mode
    expect(reg<"fa1r">() == 1U and reg<"fs1r">() == 1U);
  };

  "init times out when the bus never goes idle"_test = [] {
    hardware();
    hook<"mcr">([](std::uint32_t &) {
      reg<"msr">() = 1U;
    }); // stuck in init
    expect(can.init().error() == hal::Error::timeout);
  };

  "send fills mailbox 0 and completes on TXOK"_test = [] {
    hardware();
    hal::can_frame const f{
      .id = 0x123, .dlc = 2, .data = {0xAA, 0xBB}
    };
    expect(can.send_now(f).has_value());
    expect(reg<"ti0r">() == 0x123U << 21U);
    expect(reg<"tdt0r">() == 2U and reg<"tdl0r">() == 0xBBAAU);
  };

  "an unacknowledged frame is aborted"_test = [] {
    hardware(false);
    hal::can_frame const f{.id = 0x1AB'CDEF, .extended = true};
    expect(can.send_now(f).error() == hal::Error::timeout);
    expect((reg<"tsr">() & (1U << 7U)) != 0U); // ABRQ0
  };

  "receive reads FIFO 0 and releases it"_test = [] {
    hardware();
    reg<"rf0r">()  = 1U; // one pending
    reg<"ri0r">()  = 0x7FFU << 21U;
    reg<"rdt0r">() = 3U;
    reg<"rdl0r">() = 0x0003'0201U;
    auto const f   = can.receive_now();
    expect(f.has_value());
    expect(*f == hal::can_frame{
                   .id = 0x7FF, .dlc = 3, .data = {1, 2, 3}
    });
    expect((reg<"rf0r">() & (1U << 5U)) != 0U); // RFOM0
  };
}
