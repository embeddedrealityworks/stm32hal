// USART line settings on mock registers, any family: CR1/CR2/CR3 for parity,
// word length, stop bits, half-duplex and RS-485, the data mask, parity
// errors and the run-time BRR.
#include <hal/platform/usart.hpp>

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
  return mock::regs[d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart", R>];
}
constexpr std::uint32_t ue = 1, re = 1U << 2, te = 1U << 3, pce = 1U << 10, ps = 1U << 9, m = 1U << 12;

template <hal::serial_config C>
void line(std::uint32_t cr1, std::uint32_t cr2, std::uint32_t cr3) {
  mock::reset();
  hal::usart<mcu::HOST_INSTANCE, C>::init();
  expect(reg<"cr1">() == (cr1 | te | re | ue)) << reg<"cr1">();
  expect(reg<"cr2">() == cr2);
  expect(reg<"cr3">() == cr3);
}

// The status register by layout, dependent so the other name is never looked up.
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
    line<{.mode = hal::serial_mode::rs485}>(16U << 21U | 16U << 16U, 0, 1U << 14U);
  }
}
} // namespace

auto main() -> int {
  "8N1"_test = [] { line<{}>(0, 0, 0); };
  "8E1: a 9-bit frame with even parity"_test = [] { line<{.parity = hal::parity::even}>(m | pce, 0, 0); };
  "7O2: an 8-bit frame, odd parity, two stop bits"_test = [] {
    line<{.data_bits = 7, .parity = hal::parity::odd, .stop = hal::stop_bits::two}>(pce | ps, 2U << 12U, 0);
  };
  "half-duplex: HDSEL"_test = [] { line<{.mode = hal::serial_mode::half_duplex}>(0, 0, 1U << 3U); };

  "7 data bits: the parity bit masked off; a parity error"_test = [] {
    using u = hal::usart<mcu::HOST_INSTANCE, {.data_bits = 7, .parity = hal::parity::even}>;
    mock::reset();
    status<u>() = 1U << 5U; // RXNE
    data<u>()   = 0xC1;     // parity bit 7 set
    expect(*u::try_get() == std::optional<std::uint8_t>{0x41});
    status<u>() = 1U << 5U | 1U; // RXNE, PE
    expect(u::try_get().error() == hal::Error::bus);
  };

  "set_brr: USART off around the new rate, back as it was"_test = [] {
    using u = hal::usart<mcu::HOST_INSTANCE, {.mode = hal::serial_mode::half_duplex}>;
    mock::reset();
    u::init();
    mock::log.clear();
    u::set_brr(0x1234);
    expect(reg<"brr">() == 0x1234U);
    expect(reg<"cr1">() == (te | re | ue));
    auto const cr1_at = d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "usart", "cr1">;
    std::vector<std::uint32_t> cr1;
    for (auto const &a : mock::log) {
      if (a.store and a.address == cr1_at) {
        cr1.push_back(a.value);
      }
    }
    expect(cr1 == std::vector<std::uint32_t>{te | re, te | re | ue}); // off around BRR, then back
  };

  "RS-485: DEM, DE times one bit (parts with DEM)"_test = [] { rs485<mcu::HOST_INSTANCE>(); };
}
