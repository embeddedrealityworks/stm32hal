// Caches on mock registers: ART through FLASH ACR (the enable bits the part
// has, the reset pulse with the caches off); ICACHE invalidation; DCACHE's
// clean-and-invalidate over the whole range, and disable() flushing first.
#include <hal/platform/cache.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
template <auto I, stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(I), P, R>;
}

using art = hal::art<mcu::flash>;
static_assert(hal::cache<art>);
} // namespace

auto main() -> int {
  "art: the part's enable bits; flush pulses the resets with them off"_test =
    [] {
      mock::reset();
      auto const a  = addr<mcu::flash, "flash", "acr">();
      mock::regs[a] = 5U; // a latency
      art::enable();
      expect(mock::regs[a] == (5U | art::on));
      std::vector<std::uint32_t> w;
      mock::on_store[a] = [&](std::uint32_t &v) {
        w.push_back(v);
      };
      art::flush();
      expect(w.front() == 5U) << "off first";
      if constexpr (art::rst != 0) {
        expect(w[1] == (5U | art::rst)) << "reset while off";
      }
      expect(w.back() == (5U | art::on)) << "back on";
      art::disable();
      expect(mock::regs[a] == 5U);
    };

#ifdef HOST_HAS_ICACHE
  "icache: enable, invalidate, disable"_test = [] {
    using ic = hal::icache<mcu::icache>;
    static_assert(hal::cache<ic>);
    mock::reset();
    mock::regs[addr<mcu::icache, "icache", "sr">()] = 1U << 1; // BSYENDF
    ic::enable();
    ic::flush();
    expect(mock::regs[addr<mcu::icache, "icache", "cr">()] == 3U)
      << "EN, CACHEINV";
    expect(mock::regs[addr<mcu::icache, "icache", "fcr">()] == 1U << 1);
    ic::disable();
    expect((mock::regs[addr<mcu::icache, "icache", "cr">()] & 1U) == 0U);
  };
#endif

#ifdef HOST_HAS_DCACHE
  "dcache: clean and invalidate all; disable flushes first"_test = [] {
    constexpr auto G = mcu::HOST_DCACHE;
    using dc         = hal::dcache<G>;
    static_assert(hal::cache<dc>);
    mock::reset();
    mock::regs[addr<G, "dcache", "sr">()] = 1U << 4; // CMDENDF
    dc::flush();
    expect(mock::regs[addr<G, "dcache", "fcr">()] == 0U) << "nothing while off";
    dc::enable();
    dc::flush();
    expect(mock::regs[addr<G, "dcache", "cr">()] == (1U | 3U << 8 | 1U << 11));
    expect(mock::regs[addr<G, "dcache", "cmdreaddrr">()] == 0xFFFF'FFF0U);
    expect(mock::regs[addr<G, "dcache", "fcr">()] == 1U << 4);
    mock::regs[addr<G, "dcache", "fcr">()] = 0;
    dc::disable();
    expect(mock::regs[addr<G, "dcache", "fcr">()] == 1U << 4) << "flushed";
    expect((mock::regs[addr<G, "dcache", "cr">()] & 1U) == 0U);
  };
#endif
}
