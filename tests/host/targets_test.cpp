// The MCU as I2C and SPI target on mock registers, either I2C IP: the own
// address and interrupts at init, then the ISRs fed flag by flag.
#include <hal/platform/i2c.hpp>
#include <hal/platform/spi.hpp>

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
std::vector<std::vector<std::uint8_t>> writes;
std::uint8_t                           next_out = 0x50;

struct regs {
  static void received(std::span<std::uint8_t const> b) {
    writes.emplace_back(b.begin(), b.end());
  }

  static auto requested() -> std::uint8_t {
    return next_out++;
  }
};

std::vector<std::uint8_t> spi_in;

struct echo {
  static auto exchange(std::uint8_t in) -> std::uint8_t {
    spi_in.push_back(in);
    return static_cast<std::uint8_t>(in + 1);
  }
};

using target = hal::i2c_target<mcu::HOST_I2C, 0x42, regs, 4>;

template <stdx::ct_string P, stdx::ct_string R, auto G = mcu::HOST_I2C>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(G), P, R>];
}

template <stdx::ct_string P, stdx::ct_string R, auto G = mcu::HOST_I2C>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == d::clk::reg_address<decltype(G), P, R>) {
      v.push_back(a.value);
    }
  }
  return v;
}

// The instance, dependent on T: the other IP's register names are never looked
// up.
template <typename T>
constexpr auto i2c_of = mcu::HOST_I2C;

// A write of 3 bytes, a repeated START into a read of 2, a STOP; and a
// write longer than the buffer.
template <typename T>
void i2c_session() {
  mock::reset();
  writes.clear();
  next_out = 0x50;
  T::init();
  if constexpr (requires { T::timingr; }) { // v2
    expect(reg<"i2c", "oar1", i2c_of<T>>() == (1U << 15 | 0x42U << 1));
    expect(reg<"i2c", "cr1", i2c_of<T>>() == T::cr1);
    auto ev = [](std::uint32_t isr, std::uint8_t rx = 0) {
      reg<"i2c", "isr", i2c_of<T>>()  = isr;
      reg<"i2c", "rxdr", i2c_of<T>>() = rx;
      T::on_ev_irq();
    };
    ev(T::addr_f);
    for (std::uint8_t b : {1, 2, 3}) {
      ev(T::rxne, b);
    }
    ev(T::addr_f | 1U << 16); // repeated START, controller reads
    expect(writes == std::vector<std::vector<std::uint8_t>>{
                       {1, 2, 3}
    });
    expect(stores<"i2c", "isr", i2c_of<T>>() ==
           std::vector<std::uint32_t>{T::txe}); // TXDR flushed
    ev(T::txis);
    ev(T::txis);
    ev(T::nackf | T::stopf);
    expect(stores<"i2c", "txdr", i2c_of<T>>() ==
           std::vector<std::uint32_t>{0x50, 0x51});
    expect(writes.size() == 1U); // a read delivers nothing
    ev(T::addr_f);
    for (std::uint8_t b : {1, 2, 3, 4, 5, 6}) {
      ev(T::rxne, b);
    }
    ev(T::stopf);
  } else { // v1
    expect(reg<"i2c", "oar1", i2c_of<T>>() == (1U << 14 | 0x42U << 1));
    expect((reg<"i2c", "cr1", i2c_of<T>>() & (T::pe | T::ack)) ==
           (T::pe | T::ack));
    expect((reg<"i2c", "cr2", i2c_of<T>>() & 0x700U) == 0x700U);
    auto ev = [](std::uint32_t sr1, std::uint32_t sr2 = 0,
                 std::uint8_t rx = 0) {
      reg<"i2c", "sr1", i2c_of<T>>() = sr1;
      reg<"i2c", "sr2", i2c_of<T>>() = sr2;
      reg<"i2c", "dr", i2c_of<T>>()  = rx;
      T::on_ev_irq();
    };
    ev(T::addr_f |
       T::txe); // TXE left from an earlier read: a write, nothing goes out
    for (std::uint8_t b : {1, 2, 3}) {
      ev(T::rxne, 0, b);
    }
    expect(stores<"i2c", "dr", i2c_of<T>>().empty());
    ev(T::addr_f | T::txe,
       T::tra); // repeated START, controller reads: first byte at once
    expect(writes == std::vector<std::vector<std::uint8_t>>{
                       {1, 2, 3}
    });
    ev(T::txe, T::tra);
    reg<"i2c", "sr1", i2c_of<T>>() = T::af;
    T::on_er_irq(); // the controller's NACK ends the read
    expect((reg<"i2c", "sr1", i2c_of<T>>() & T::af) == 0U);
    auto const out = stores<"i2c", "dr", i2c_of<T>>();
    expect(out == std::vector<std::uint32_t>{0x50, 0x51});
    ev(T::addr_f);
    for (std::uint8_t b : {1, 2, 3, 4, 5, 6}) {
      ev(T::rxne, 0, b);
    }
    mock::log.clear();
    ev(T::stopf);
    expect(stores<"i2c", "cr1", i2c_of<T>>().size() ==
           1U); // the write that clears STOPF
  }
  expect(writes.size() == 2U and
         writes[1] == std::vector<std::uint8_t>{1, 2, 3, 4}); // kept 4
}

template <auto G>
void spi_session() {
  using t = hal::spi_target<G, echo, hal::SpiMode::mode3>;
  mock::reset();
  spi_in.clear();
  t::init();
  auto &dr = reg<"spi", "dr", G>();
  expect(dr == 0xFFU); // the first byte out
  expect(reg<"spi", "cr1", G>() ==
         (3U | 1U << 6)); // mode 3, SPE, not MSTR, no SSM
  expect((reg<"spi", "cr2", G>() & 1U << 6) != 0U); // RXNEIE
  dr = 0x10;
  t::on_rxne_irq(); // another SPI's, on a shared vector
  expect(spi_in.empty());
  reg<"spi", "sr", G>() = 1; // RXNE
  t::on_rxne_irq();
  expect(spi_in == std::vector<std::uint8_t>{0x10} and dr == 0x11U);
}
} // namespace

auto main() -> int {
  "I2C target: writes delivered at a repeated START or STOP, reads from the handler"_test =
    [] {
      i2c_session<target>();
    };
  "SPI target: hardware NSS, the handler's answer goes out next"_test = [] {
    spi_session<mcu::HOST_INSTANCE>();
  };
}
