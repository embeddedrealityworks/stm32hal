// GPIO on mock registers, for the configured part (F1 CRL/CRH or MODER).
#include <hal/platform/gpio.hpp>

#include <boost/ut.hpp>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {

template <auto Port, stdx::ct_string R>
auto raw() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(Port), "gpio", R>];
}

// Pin n's w-bit field of a v2 register (field names vary by family).
template <auto Port, stdx::ct_string R>
auto bits(unsigned n, unsigned w) -> std::uint32_t {
  return (raw<Port, R>() >> (n * w)) & ((1U << w) - 1U);
}

template <auto Port>
void check_output() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(bits<Port, "moder">(5, 2) == 1U); // output
    expect(bits<Port, "otyper">(5, 1) == 0U);
  } else {
    expect(d::get<"gpio", "crl", "mode5">(Port) == 2U); // 2 MHz
    expect(d::get<"gpio", "crl", "cnf5">(Port) == 0U);  // push-pull
  }
}

template <auto Port>
void check_alternate() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(bits<Port, "afrh">(2, 4) == 7U);
    expect(bits<Port, "moder">(10, 2) == 2U);
    expect(bits<Port, "otyper">(10, 1) == 1U);
  } else {
    expect(d::get<"gpio", "crh", "mode10">(Port) == 3U); // 50 MHz
    expect(d::get<"gpio", "crh", "cnf10">(Port) == 3U);  // AF open drain
  }
}

template <auto Port>
void check_pull_up() {
  if constexpr (d::has_reg<"gpio", "moder", Port>) {
    expect(bits<Port, "pupdr">(3, 2) == 1U);
    expect(bits<Port, "moder">(3, 2) == 0U);
  } else {
    expect(d::get<"gpio", "odr", "odr3">(Port) == 1U);
    expect(d::get<"gpio", "crl", "cnf3">(Port) == 2U); // pulled input
    expect(d::get<"gpio", "crl", "mode3">(Port) == 0U);
  }
}

} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::gpio_output_driver<hal::pin<mcu::gpioa, 5>> and
              hal::gpio_input_driver<hal::pin<mcu::gpioa, 5>>);

auto main() -> int {
  "output enables the port clock and sets the mode"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5>{}.output();
    check_output<mcu::gpioa>();
    constexpr auto reg = d::enable_reg<d::enable_of<mcu::gpioa>.reg>;
    expect(mock::regs[d::clk::reg_address<d::rcc_t, "rcc", reg>] != 0U);
  };

  "output starts at its initial level"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5>{}.output({.initial = hal::Level::high});
    expect(raw<mcu::gpioa, "bsrr">() == (1U << 5));
  };

  "toggle drives the opposite of ODR"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5> const led{};
    raw<mcu::gpioa, "odr">() = 1U << 5;
    led.toggle();
    expect(raw<mcu::gpioa, "bsrr">() == (1U << 21));
  };

  "write goes through BSRR"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 5> const led{};
    led.write(hal::Level::high);
    expect(raw<mcu::gpioa, "bsrr">() == (1U << 5));
    led.write(hal::Level::low);
    expect(raw<mcu::gpioa, "bsrr">() == (1U << 21));
  };

  "read takes IDR"_test = [] {
    mock::reset();
    hal::pin<mcu::gpioa, 9> const p{};
    expect(p.read() == hal::Level::low);
    raw<mcu::gpioa, "idr">() = 1U << 9;
    expect(p.read() == hal::Level::high);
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
