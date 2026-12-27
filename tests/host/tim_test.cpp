// Timers on mock registers (TIM3 general purpose, TIM1 advanced, every
// family): the divider and dead-time arithmetic, and what each role writes.
#include <hal/platform/timer.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
using hal::detail::tim_dead_time;
using hal::detail::tim_divider;

// 72 MHz, 1 kHz: 72000 ticks, PSC 1 (2 x 36000).
static_assert(tim_divider(72'000'000, 1000).psc == 1 and
              tim_divider(72'000'000, 1000).arr == 35999);
// 100 Hz at 100 MHz: 1e6 ticks over 16 bits: PSC 15, 62500 counts.
static_assert(tim_divider(100'000'000, 100).psc == 15 and
              tim_divider(100'000'000, 100).arr == 62499);
static_assert(tim_divider(1000, 2000).arr == 0);        // faster than the clock
static_assert(tim_divider(100'000'000, 1).psc == 1525); // 1 Hz still fits

// Dead time at 72 MHz (13.9 ns a tick), each DTG range, rounded up.
static_assert(tim_dead_time(72'000'000, 500) == 36); // 0xx: 36 ticks
static_assert(tim_dead_time(72'000'000, 2000) ==
              (0x80 | (72 - 64))); // 10x: 144 ticks = 2 x 72
static_assert(tim_dead_time(72'000'000, 5000) ==
              (0xC0 | (45 - 32))); // 110: 360 = 8 x 45
static_assert(tim_dead_time(72'000'000, 10000) ==
              (0xE0 | (45 - 32))); // 111: 720 = 16 x 45
static_assert(tim_dead_time(72'000'000, 100'000) == 0xFF);

template <auto G, stdx::ct_string R>
auto addr() {
  return hal::detail::reg_address<"tim", R>(G);
}
} // namespace

auto main() -> int {
  constexpr auto t3 = mcu::tim3;
  constexpr auto t1 = mcu::tim1;

  "pwm: period, mode 1 preloaded on four channels, counting"_test = [&] {
    mock::reset();
    using p = hal::pwm<t3, {.frequency = 1000 * Hz}>;
    static_assert(hal::pwm_output<p>);
    p::init();
    expect(mock::regs[addr<t3, "psc">()] == p::div.psc);
    expect(mock::regs[addr<t3, "arr">()] == p::div.arr);
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '1'>>()] == 0x6868U);
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '2'>>()] == 0x6868U);
    expect(mock::regs[addr<t3, "ccer">()] == 0x1111U);
    expect(mock::regs[addr<t3, "cr1">()] == 0x81U); // ARPE, CEN
    p::duty(2, 250);
    expect(mock::regs[addr<t3, "ccr2">()] == (p::div.arr + 1) / 4);
    p::duty(4, 2000); // clamped
    expect(mock::regs[addr<t3, "ccr4">()] == p::div.arr + 1);
  };

  "pwm: inverted sets CCxP; an advanced timer gets MOE"_test = [&] {
    mock::reset();
    hal::pwm<t3, {.inverted = true}>::init();
    expect(mock::regs[addr<t3, "ccer">()] == 0x3333U);
    hal::pwm<t1>::init();
    expect(mock::regs[addr<t1, "bdtr">()] ==
           0x8000U); // MOE, or the outputs stay off
  };

  "bridge: CHxN on, dead time, outputs off until asked"_test = [&] {
    mock::reset();
    using b = hal::bridge<t1, {.frequency    = 4000 * Hz,
                               .dead_time_ns = 500}>; // 1000 steps even at 4
                                                      // MHz (MSI at reset)
    static_assert(hal::complementary_pwm<b>);
    b::init();
    expect(mock::regs[addr<t1, "ccer">()] == 0x1555U); // CC1E/NE..CC3E/NE, CC4E
    expect(mock::regs[addr<t1, "bdtr">()] == b::dtg);
    b::outputs(true);
    expect(mock::regs[addr<t1, "bdtr">()] == (b::dtg | 0x8000U));
    b::outputs(false);
    expect(mock::regs[addr<t1, "bdtr">()] == b::dtg);
  };

  "encoder: mode 3, both inputs filtered, signed count"_test = [&] {
    mock::reset();
    using e = hal::encoder<t3, {.inverted = true, .filter = 6}>;
    static_assert(hal::quadrature_encoder<e>);
    e::init();
    expect(mock::regs[addr<t3, "smcr">()] == 3U);
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '1'>>()] == 0x6161U);
    expect(mock::regs[addr<t3, "ccer">()] == 2U);
    expect(mock::regs[addr<t3, "arr">()] == hal::detail::tim_max<t3>);
    mock::regs[addr<t3, "cnt">()] = hal::detail::tim_max<t3> - 3; // four back
    expect(e::count() == -4);
    e::reset();
    expect(e::count() == 0);
  };

  "capture: PWM input mode on either channel"_test = [&] {
    mock::reset();
    using c = hal::capture<t3, 1>;
    static_assert(hal::pulse_capture<c>);
    c::init();
    expect(mock::regs[addr<t3, "psc">()] == c::clk / 1'000'000 - 1);
    expect(mock::regs[addr<t3, "arr">()] == hal::detail::tim_max<t3>);
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '1'>>()] == 0x0201U);
    expect(mock::regs[addr<t3, "ccer">()] == 0x31U);
    expect(mock::regs[addr<t3, "smcr">()] == 0x54U);
    expect(mock::regs[addr<t3, "cr1">()] == 0x5U); // URS, CEN
    hal::capture<t3, 2>::init();
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '1'>>()] == 0x0102U);
    expect(mock::regs[addr<t3, "ccer">()] == 0x13U);
    expect(mock::regs[addr<t3, "smcr">()] == 0x64U);
  };

  "capture: a period needs two edges, and none after an overflow"_test = [&] {
    mock::reset();
    using c = hal::capture<t3, 2>;
    c::init();
    // SR is rc_w0: a stored 0 clears, a 1 does nothing.
    static std::uint32_t raised;
    auto const           flags = [&](std::uint32_t v) {
      mock::regs[addr<t3, "sr">()] = raised = v;
    };
    flags(0);
    mock::on_store[addr<t3, "sr">()] = [](std::uint32_t &v) {
      v = raised &= v;
    };
    mock::regs[addr<t3, "ccr2">()] = 19999;
    mock::regs[addr<t3, "ccr1">()] = 1499;
    auto const timeout             = [] {
      auto const r = c::read(0 * ms);
      return not r and r.error() == hal::Error::timeout;
    };
    expect(timeout()); // nothing yet
    flags(1U << 1U);   // the falling edge only
    expect(timeout());
    flags(1U << 2U); // the first rising edge: counted from init()
    expect(timeout());
    flags(0b110U);
    expect(c::read(0 * ms) == hal::pulse{20000, 1500});
    expect(timeout()); // each period once
    flags(0b101U);     // stood still, then an edge
    expect(timeout());
    expect(mock::regs[addr<t3, "sr">()] == 0U);
    flags(0b100U);
    expect(timeout());
    flags(0b100U);
    expect(c::read(0 * ms) == hal::pulse{20000, 1500});
    // Channel 1 takes them the other way round.
    using first = hal::capture<t3, 1>;
    first::init();
    flags(0b10U);
    expect(not first::read(0 * ms).has_value());
    flags(0b10U);
    expect(first::read(0 * ms) == hal::pulse{1500, 20000});
  };

  "one pulse: 1 MHz, PWM mode 2 from 1 to the width, fired by CEN"_test = [&] {
    mock::reset();
    using o = hal::pulse_out<t3>;
    static_assert(hal::one_pulse<o>);
    o::init(150);
    expect(mock::regs[addr<t3, "psc">()] == o::clk / 1'000'000 - 1);
    expect(mock::regs[addr<t3, "arr">()] == 150U);
    expect(mock::regs[addr<t3, "ccr1">()] == 1U);
    expect(mock::regs[addr<t3, hal::ip::ccmr<t3, '1'>>()] == 0x78U);
    expect(mock::regs[addr<t3, "cr1">()] == 0x8U); // OPM, stopped
    o::fire();
    expect(mock::regs[addr<t3, "cr1">()] == 0x9U);
  };

  "periodic: TRGO on update, wait for UIF and clear it"_test = [&] {
    mock::reset();
    using p = hal::periodic<t3, 100 * Hz>;
    static_assert(hal::periodic_timer<p>);
    p::start();
    expect(mock::regs[addr<t3, "cr2">()] == 0x20U);
    expect(mock::regs[addr<t3, "cr1">()] == 1U);
    expect(not p::wait(0 * ms).has_value());
    mock::regs[addr<t3, "sr">()] = 1U;
    expect(p::wait(0 * ms).has_value());
    expect((mock::regs[addr<t3, "sr">()] & 1U) == 0U);
  };
}
