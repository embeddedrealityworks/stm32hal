// USART line settings on mock registers, any family: CR1/CR2/CR3 for parity,
// word length, stop bits, half-duplex and RS-485, the data mask, parity
// errors and the run-time BRR; then a write and received bytes through the ISR.
#include <hal/platform/usart.hpp>

#include "run.hpp"

#include <cib/cib.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart",
                                        R>];
}

// Where the part's own register description has it: F1, F4... at bit 13.
constexpr std::uint32_t ue =
  d::field_mask<"usart", "cr1", "ue", mcu::HOST_INSTANCE>;
constexpr std::uint32_t re = 1U << 2, te = 1U << 3, pce = 1U << 10,
                        ps = 1U << 9, m = 1U << 12, rxneie = 1U << 5;

template <hal::serial_config C, hal::serial_mode Mode = hal::serial_mode::uart>
void line(std::uint32_t cr1, std::uint32_t cr2, std::uint32_t cr3) {
  mock::reset();
  hal::usart<mcu::HOST_INSTANCE, C, Mode>::init();
  expect(reg<"cr1">() == (cr1 | rxneie | te | re | ue)) << reg<"cr1">();
  expect(reg<"cr2">() == cr2);
  expect(reg<"cr3">() == cr3);
}

// The status register by layout, dependent so the other name is never looked
// up.
template <typename U>
auto status() -> std::uint32_t & {
  if constexpr (U::isr) {
    return reg<"isr">();
  } else {
    return reg<"sr">();
  }
}

template <typename U>
auto data() -> std::uint32_t & {
  if constexpr (U::isr) {
    return reg<"rdr">();
  } else {
    return reg<"dr">();
  }
}

// Only where the USART has DEM: elsewhere RS-485 is a compile error.
template <auto G>
void rs485() {
  if constexpr (d::has_field<"usart", "cr3", "dem", G>) {
    line<{}, hal::serial_mode::rs485>(16U << 21U | 16U << 16U, 0, 1U << 14U);
  }
}

using port_t = hal::usart<mcu::HOST_INSTANCE>;
constexpr port_t port{};
static_assert(hal::serial_driver<port_t>);

std::vector<std::byte>  heard;
std::vector<hal::Error> errors;

struct app {
  constexpr static auto config =
    cib::config(cib::extend<hal::serial_received<port_t>>(
      [](hal::result<std::span<std::byte const>> r) {
        if (r) {
          heard.insert(heard.end(), r->begin(), r->end());
        } else {
          errors.push_back(r.error());
        }
      }));
};

struct project {
  constexpr static auto config = cib::components<port_t, app>;
};

constexpr std::uint32_t rxne = 1U << 5, tc = 1U << 6, txe = 1U << 7;

// The data register writes go to sent, which sets TXE; TC follows once nothing
// more comes.
std::vector<std::uint8_t> sent;

template <typename U, auto G = mcu::HOST_INSTANCE>
void transmitter() {
  auto on_send = [](std::uint32_t &v) {
    sent.push_back(static_cast<std::uint8_t>(v));
    status<U>() = txe;
  };
  if constexpr (U::isr) {
    mock::on_store[d::reg_address<"usart", "tdr">(G)] = on_send;
  } else {
    mock::on_store[d::reg_address<"usart", "dr">(G)] = on_send;
  }
}
} // namespace

auto main() -> int {
  "8N1"_test = [] {
    line<{}>(0, 0, 0);
  };
  "8E1: a 9-bit frame with even parity"_test = [] {
    line<{.parity = hal::Parity::even}>(m | pce, 0, 0);
  };
  "7O2: an 8-bit frame, odd parity, two stop bits"_test = [] {
    line<{.data_bits = 7,
          .parity    = hal::Parity::odd,
          .stop_bits = hal::StopBits::two}>(pce | ps, 2U << 12U, 0);
  };
  "half-duplex: HDSEL"_test = [] {
    line<{}, hal::serial_mode::half_duplex>(0, 0, 1U << 3U);
  };

  "7 data bits: the parity bit masked off; a parity error"_test = [] {
    using u = hal::usart<mcu::HOST_INSTANCE,
                         {.data_bits = 7, .parity = hal::Parity::even}>;
    mock::reset();
    status<u>() = 1U << 5U; // RXNE
    data<u>()   = 0xC1;     // parity bit 7 set
    expect(*u::try_get() == std::optional<std::uint8_t>{0x41});
    status<u>() = 1U << 5U | 1U; // RXNE, PE
    expect(u::try_get().error() == hal::Error::bus);
  };

  "set_brr: USART off around the new rate, back as it was"_test = [] {
    using u = hal::usart<mcu::HOST_INSTANCE, {}, hal::serial_mode::half_duplex>;
    mock::reset();
    u::init();
    mock::log.clear();
    u::set_brr(0x1234);
    expect(reg<"brr">() == 0x1234U);
    expect(reg<"cr1">() == (rxneie | te | re | ue));
    auto const cr1_at =
      d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart", "cr1">;
    std::vector<std::uint32_t> cr1;
    for (auto const &a : mock::log) {
      if (a.store and a.address == cr1_at) {
        cr1.push_back(a.value);
      }
    }
    expect(cr1 == std::vector<std::uint32_t>{
                    rxneie | te | re,
                    rxneie | te | re | ue}); // off around BRR, then back
  };

  "RS-485: DEM, DE times one bit (parts with DEM)"_test = [] {
    rs485<mcu::HOST_INSTANCE>();
  };

  "write: a byte per TXE, done at TC, not before"_test = [] {
    mock::reset();
    sent.clear();
    port_t::init();
    transmitter<port_t>();
    status<port_t>() = txe | tc; // idle line
    outcome out;
    start(port.write("hey"), out);
    for (int i = 0; i < 3; ++i) {
      port_t::on_irq();
    }
    expect(sent == std::vector<std::uint8_t>{'h', 'e', 'y'});
    port_t::on_irq(); // TXE, but the last byte is still going out
    expect(out.pending());
    status<port_t>() |= tc;
    port_t::on_irq();
    expect(out.ok() and reg<"cr1">() == (rxneie | te | re | ue));
  };

  "write: stopped, the transmit interrupts are off"_test = [] {
    mock::reset();
    port_t::init();
    outcome   out;
    stoppable op{port.write("hey"), out};
    op.stop();
    expect(out.stopped and reg<"cr1">() == (rxneie | te | re | ue));
  };

  "received bytes and line errors reach serial_received"_test = [] {
    cib::nexus<project>{}.init();
    mock::reset();
    port_t::init();
    status<port_t>() = rxne;
    data<port_t>()   = 0x41;
    port_t::on_irq();
    status<port_t>() = rxne | 1U << 3U; // ORE
    port_t::on_irq();
    expect(heard == std::vector{std::byte{0x41}});
    expect(errors == std::vector{hal::Error::overrun});
  };
}
