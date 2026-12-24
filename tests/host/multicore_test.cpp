// HSEM and IPCC on mock registers. HSEM: a lock read through RLRx is ours
// only with our core ID; unlock writes Rx. IPCC: send() only when the
// channel is free, pending() and done() on CPU2's flags.
#include <hal/platform/multicore.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
using sem = hal::hsem<mcu::hsem>;
static_assert(hal::hardware_semaphore<sem>);
static_assert(sem::count == 16 or sem::count == 32);

template <auto I, stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(I), P, R>;
}
} // namespace

auto main() -> int {
  "hsem: ours, another core's, out of range"_test = [] {
    mock::reset();
    auto const id                                 = hal::ip::hsem_cpu1;
    mock::regs[addr<mcu::hsem, "hsem", "rlr1">()] = 1U << 31 | id << 8;
    expect(sem::try_lock(1));
    mock::regs[addr<mcu::hsem, "hsem", "rlr1">()] = 1U << 31 | 2U << 8;
    expect(not sem::try_lock(1)) << "another core";
    expect(not sem::try_lock(sem::count));
    sem::unlock(1);
    expect(mock::regs[addr<mcu::hsem, "hsem", "r1">()] == id << 8);
  };

#if defined(HOST_FAMILY_WB) || defined(HOST_FAMILY_WL)
  "ipcc: send when free, pending and done"_test = [] {
    using box = hal::ipcc<mcu::ipcc>;
    static_assert(hal::mailbox<box>);
    mock::reset();
    expect(box::send(2));
    expect(mock::regs[addr<mcu::ipcc, "ipcc", "c1scr">()] == 1U << 17);
    mock::regs[addr<mcu::ipcc, "ipcc", box::to_c2>()] = 1U << 1;
    expect(not box::send(2)) << "not taken yet";
    expect(not box::send(7));
    mock::regs[addr<mcu::ipcc, "ipcc", "c2toc1sr">()] = 1U << 5;
    expect(box::pending(6) and not box::pending(1));
    box::done(6);
    expect(mock::regs[addr<mcu::ipcc, "ipcc", "c1scr">()] == 1U << 5);
  };
#endif
}
