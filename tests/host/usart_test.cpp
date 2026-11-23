// USART2 on mock registers. Clocks from tests/data/nucleo-*.ini: APB1 is
// 42 MHz on the F411 board and 32 MHz on the F103 board.
#include <hal/platform/usart.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace {
constexpr hal::usart<mcu::usart2, {.baud = 11'5200 * Hz}> uart{};

auto addr(auto reg) {
  return mock::address(mcu::usart2, reg);
}

auto stores_to(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &e : mock::log) {
    if (e.store and e.address == a) {
      v.push_back(e.value);
    }
  }
  return v;
}
} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::serial<decltype(uart)>);

auto main() -> int {
  "init sets BRR from the bus clock and enables TX and RX"_test = [] {
    mock::reset();
    uart.init();
    auto const brr = mcu::config::mcu_family == "f4" ? 365U  // 42 MHz / 115200
                                                     : 278U; // 32 MHz / 115200
    expect(mock::regs[addr("brr"_r)] == brr);
    expect((mock::regs[addr("cr1"_r)] & 0x200CU) == 0x200CU); // UE TE RE
  };

  "write sends each byte, then waits for TC"_test = [] {
    mock::reset();
    mock::regs[addr("sr"_r)] = 0xC0; // TXE, TC
    std::array<std::uint8_t, 2> const tx{'h', 'i'};
    expect(uart.write_now(tx).has_value());
    expect(stores_to(addr("dr"_r)) == std::vector<std::uint32_t>{'h', 'i'});
  };

  "write times out when TXE never comes"_test = [] {
    mock::reset();
    std::array<std::uint8_t, 1> const tx{'x'};
    expect(uart.write_now(tx).error() == hal::Error::timeout);
  };

  "read takes DR when RXNE is set"_test = [] {
    mock::reset();
    mock::regs[addr("sr"_r)] = 1U << 5U;
    mock::regs[addr("dr"_r)] = 'x';
    std::array<std::uint8_t, 2> rx{};
    expect(uart.read_now(rx).has_value());
    expect(rx[0] == 'x' and rx[1] == 'x');
  };

  "overrun reaches the error channel"_test = [] {
    mock::reset();
    mock::regs[addr("sr"_r)] = 1U << 3U;
    std::array<std::uint8_t, 1> rx{};
    expect(uart.read_now(rx).error() == hal::Error::overrun);
  };
}
