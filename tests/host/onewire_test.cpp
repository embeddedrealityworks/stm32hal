// 1-Wire over a half-duplex USART on mock registers: a hook on the data
// register plays the line (the echo, or a device pulling it low).
#include <hal/platform/onewire.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <deque>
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
using ow = hal::onewire<mcu::HOST_INSTANCE>;
static_assert(hal::onewire_bus<ow>);

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart",
                                        R>];
}

template <stdx::ct_string R>
void hook(auto f) {
  mock::on_store[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart",
                                     R>] = f;
}

constexpr std::uint32_t rxne = 1U << 5, tc = 1U << 6, txe = 1U << 7;
std::deque<std::uint8_t>
  line; // what the line carries for the next sends; else the echo
std::vector<std::uint8_t>  sent;
std::vector<std::uint32_t> brr_at_send;
std::uint32_t              extra = 0; // status bits besides RXNE, as received

// The status and data registers by layout, dependent so the other names are
// never looked up.
template <typename P>
void play() {
  mock::reset();
  sent.clear();
  brr_at_send.clear();
  auto on_send = [](std::uint32_t &v) {
    auto const b = static_cast<std::uint8_t>(v);
    sent.push_back(b);
    brr_at_send.push_back(reg<"brr">());
    std::uint8_t heard = b;
    if (not line.empty()) {
      heard = line.front();
      line.pop_front();
    }
    if constexpr (P::isr) {
      reg<"rdr">() = heard;
      reg<"isr">() = txe | tc | rxne | extra;
    } else {
      reg<"dr">() = heard; // the mock keeps the stored value: replace it with
                           // what was heard
      reg<"sr">() = txe | tc | rxne | extra;
    }
  };
  if constexpr (P::isr) {
    reg<"isr">() = txe | tc;
    hook<"tdr">(on_send);
    hook<"rdr">([](std::uint32_t &) {});
  } else {
    reg<"sr">() = txe | tc;
    hook<"dr">(on_send);
  }
}

// Reading the data register clears RXNE (and the errors) as on the chip.
template <typename P, auto G = mcu::HOST_INSTANCE>
void reads_clear() {
  if constexpr (P::isr) {
    mock::on_load[d::clk::reg_address<decltype(G), "usart", "rdr">] =
      [](std::uint32_t &) {
        reg<"isr">() &= ~(rxne | 0xFU);
      };
  } else {
    mock::on_load[d::clk::reg_address<decltype(G), "usart", "dr">] =
      [](std::uint32_t &) {
        reg<"sr">() &= ~(rxne | 0xFU);
      };
  }
}

// Each status read takes a millisecond, so deadlines pass.
template <typename P, auto G = mcu::HOST_INSTANCE>
void time_passes() {
  auto tick = [](std::uint32_t &) {
    d::ms_ticks = d::ms_ticks + 1;
  };
  if constexpr (P::isr) {
    mock::on_load[d::clk::reg_address<decltype(G), "usart", "isr">] = tick;
  } else {
    mock::on_load[d::clk::reg_address<decltype(G), "usart", "sr">] = tick;
  }
}
} // namespace

auto main() -> int {
  using P = ow::port;

  "reset: 0xF0 at 9600 baud, then back to 115200; a presence pulse"_test = [] {
    play<P>();
    reads_clear<P>();
    line = {0xE0};
    expect(ow::reset(5 * ms).has_value());
    expect(sent == std::vector<std::uint8_t>{0xF0});
    expect(brr_at_send == std::vector<std::uint32_t>{ow::slow});
    expect(reg<"brr">() == ow::fast);
  };

  "reset: the echo unchanged is nobody there"_test = [] {
    play<P>();
    reads_clear<P>();
    line.clear();
    expect(ow::reset(5 * ms).error() == hal::Error::absent);
  };

  "bits: a byte per slot, LSB first; a device pulling low reads 0"_test = [] {
    play<P>();
    reads_clear<P>();
    line.clear();
    ow{}.write_byte(0xCC);
    expect(sent ==
           std::vector<std::uint8_t>{0, 0, 0xFF, 0xFF, 0, 0, 0xFF, 0xFF});
    sent.clear();
    line = {0xFF, 0xFE, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0xFF}; // 0b11101101
    expect(ow{}.read_byte() == 0xED);
    expect(sent == std::vector<std::uint8_t>(8, 0xFF));
  };

  "a stuck USART: timeout on reset, 1s on reads"_test = [] {
    mock::reset();
    time_passes<P>();
    expect(ow::reset(5 * ms).error() == hal::Error::timeout);
    expect(ow::read_bit());
  };
}
