// GPIO on mock registers, for the configured part (F1 CRL/CRH or F4 MODER).
#include <hal/platform/gpio.hpp>

#include <boost/ut.hpp>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {

template <auto Port>
auto raw(auto reg) -> std::uint32_t {
  return mock::regs[mock::address(Port, reg)];
}

template <auto Port>
void check_output() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(d::get<"gpio", "moder", "moder5">(Port) == 1U); // output
    expect(d::get<"gpio", "otyper", "ot5">(Port) == 0U);
  } else {
    expect(d::get<"gpio", "crl", "mode5">(Port) == 2U); // 2 MHz
    expect(d::get<"gpio", "crl", "cnf5">(Port) == 0U);  // push-pull
  }
}

template <auto Port>
void check_alternate() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(d::get<"gpio", "afrh", "afrh10">(Port) == 7U);
    expect(d::get<"gpio", "moder", "moder10">(Port) == 2U);
    expect(d::get<"gpio", "otyper", "ot10">(Port) == 1U);
  } else {
    expect(d::get<"gpio", "crh", "mode10">(Port) == 3U); // 50 MHz
    expect(d::get<"gpio", "crh", "cnf10">(Port) == 3U);  // AF open drain
  }
}

template <auto Port>
void check_pull_up() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(d::get<"gpio", "pupdr", "pupdr3">(Port) == 1U);
    expect(d::get<"gpio", "moder", "moder3">(Port) == 0U);
  } else {
    expect(d::get<"gpio", "odr", "odr3">(Port) == 1U);
    expect(d::get<"gpio", "crl", "cnf3">(Port) == 2U); // pulled input
    expect(d::get<"gpio", "crl", "mode3">(Port) == 0U);
  }
}

} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::output_pin<hal::pin<mcu::gpioa, 5>>);

auto main() -> int {
  "output enables the port clock and sets the mode"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5>{}.output();
    check_output<mcu::gpioa>();
    constexpr auto reg = d::enable_reg<d::enable_of<mcu::gpioa>.reg>;
    expect(mock::regs[d::clk::reg_address<d::rcc_t, "rcc", reg>] != 0U);
  };

  "write goes through BSRR"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5> const led{};
    led.write(true);
    expect(raw<mcu::gpioa>("bsrr"_r) == (1U << 5));
    led.write(false);
    expect(raw<mcu::gpioa>("bsrr"_r) == (1U << 21));
  };

  "read takes IDR"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 9> const p{};
    expect(not p.read());
    mock::regs[mock::address(mcu::gpioa, "idr"_r)] = 1U << 9;
    expect(p.read());
  };

  "alternate open drain"_test = [] {
    mock::reset();
    hal::pin<mcu::gpiob, 10>{}.alternate(7, hal::Drive::open_drain);
    check_alternate<mcu::gpiob>();
  };

  "input with pull-up"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 3>{}.input(hal::Pull::up);
    check_pull_up<mcu::gpioa>();
  };
}
