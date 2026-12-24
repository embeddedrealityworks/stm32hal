// OPAMP on mock registers, op-amps 1 and 2 where the part has them: follower,
// PGA x8 and external with plus input 1 at the reference manuals' bits for
// the VM_SEL layout (F3, G4, H5, H7) and the OPAMODE one (L4, L5, U0, U3,
// U5); L1's OPAxPD cleared. Other bits are kept.
#include <hal/platform/opamp.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using Mode    = hal::OpampMode;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "opamp", R>;
}

constexpr auto keep = 0x5A5A'5A5AU;

/// init() with C on op-amp N; the register after.
template <unsigned N, hal::opamp_config C>
auto run() -> std::uint32_t {
  using amp = hal::opamp<G, N, C>;
  static_assert(hal::analog_opamp<amp>);
  mock::reset();
  mock::regs[addr<amp::reg>()] = keep;
  amp::init();
  auto const v = mock::regs[addr<amp::reg>()];
  expect((v & ~amp::settings.mask) == (keep & ~amp::settings.mask))
    << "other bits kept, op-amp" << N;
  return v & amp::settings.mask;
}

template <unsigned N>
void check_one() {
  using p = hal::ip::opamp_v1<G, N>;
  if constexpr (p::l1) {
    constexpr auto pd =
      1U << (8 * (N - 1)); // OPA1PD bit 0, OPA2PD 8, OPA3PD 16
    using amp = hal::opamp<G, N, {.mode = Mode::external}>;
    mock::reset();
    mock::regs[addr<amp::reg>()] = ~0U;
    amp::init();
    expect(mock::regs[addr<amp::reg>()] == ~pd)
      << "L1: only OPAxPD cleared, op-amp" << N;
  } else if constexpr (p::opamode) {
    constexpr bool vm2   = p::template width<"vm_sel"> >= 2;
    constexpr auto vm_nc = vm2 ? 2U << 8 : 0U; // VM_SEL[9:8] not connected
    expect(run<N, {.mode = Mode::follower}>() == (1U | 3U << 2 | vm_nc))
      << "follower" << N;
    expect(run<N, {.mode = Mode::pga, .gain = 8}>() ==
           (1U | 2U << 2 | 2U << 4 | vm_nc))
      << "PGA x8" << N;
    if constexpr (p::template has<"vp_sel">) {
      expect(run<N, {.mode = Mode::external, .plus = 1}>() == (1U | 1U << 10))
        << "external, plus 1" << N;
    }
  } else {
    expect(run<N, {.mode = Mode::follower}>() == (1U | 3U << 5))
      << "follower" << N;
    expect(run<N, {.mode = Mode::pga, .gain = 8}>() ==
           (1U | 2U << 5 | 2U << 14))
      << "PGA x8" << N;
    if constexpr (p::template has<"vp_sel">) {
      expect(run<N, {.mode = Mode::external, .plus = 1}>() == (1U | 1U << 2))
        << "external, plus 1" << N;
    }
  }
}

template <unsigned N>
void check() {
  if constexpr (hal::ip::opamp_v1<G, N>::exists) {
    check_one<N>();
  }
}
} // namespace

auto main() -> int {
  "op-amp 1"_test = [] {
    check<1>();
  };
  "op-amp 2"_test = [] {
    check<2>();
  }; // where the part has one
}
