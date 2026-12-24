// COMP on mock registers, comparators 1 and 2 where the part has them:
// init() sets EN, the minus and plus selections and the polarity at the
// bits the reference manuals give and leaves the rest of the register alone
// (the other comparator of F0's and L1's shared CSR); output() reads VALUE,
// OUT or H5/H7's SR.
#include <hal/platform/comp.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "comp", R>;
}

/// What the layout gives comparator N: a plus and a minus selection of 1,
/// inverted, where it has them.
template <unsigned N>
constexpr auto config = [] {
  using p = hal::ip::comp_v1<G, N>;
  return hal::comparator_config{
    .plus     = static_cast<std::uint8_t>(p::plus_reach != 0 ? 1 : 0),
    .minus    = static_cast<std::uint8_t>(p::none(p::minus) ? 0 : 1),
    .inverted = not p::none(p::pol),
  };
}();

/// EN and polarity at the reference manuals' bits.
template <class C>
constexpr auto en_bit() -> std::uint32_t {
  constexpr std::string_view pre{C::pre};
  if constexpr (C::none(C::en)) {
    return 0; // L1 COMP2: on through INSEL
  } else if constexpr (C::shared and pre == "comp2") {
    return 1U << 16; // F0
  } else if constexpr (pre == "cmp1") {
    return 1U << 4; // L1
  } else {
    return 1U;
  }
}

template <class C>
constexpr auto pol_bit() -> std::uint32_t {
  constexpr std::string_view pre{C::pre};
  if constexpr (C::none(C::pol)) {
    return 0;
  } else if constexpr (std::string_view{C::reg}.starts_with("cfgr")) {
    return 1U << 3; // H5, H7
  } else if constexpr (C::shared and pre == "comp1") {
    return 1U << 11; // F0
  } else if constexpr (C::shared and pre == "comp2") {
    return 1U << 27;
  } else {
    return 1U << 15;
  }
}

template <unsigned N>
void check_one() {
  using cmp = hal::comparator<G, N, config<N>>;
  static_assert(hal::analog_comparator<cmp>);
  constexpr auto R    = cmp::reg;
  constexpr auto keep = 0x5A5A'5A5AU;
  mock::reset();
  mock::regs[addr<R>()] = keep;
  cmp::init();
  auto const v = mock::regs[addr<R>()];
  expect((v & ~cmp::settings.mask) == (keep & ~cmp::settings.mask))
    << "other bits kept, comparator" << N;
  expect((v & en_bit<cmp>()) == en_bit<cmp>()) << "EN, comparator" << N;
  expect((v & pol_bit<cmp>()) == pol_bit<cmp>()) << "polarity, comparator" << N;
  if constexpr (not cmp::none(cmp::minus)) {
    expect(d::get<"comp", R, cmp::minus>(G) == 1U) << "minus, comparator" << N;
  }
  if constexpr (not cmp::none(cmp::plus)) {
    expect(d::get<"comp", R, cmp::plus>(G) == 1U) << "plus, comparator" << N;
  }
  if constexpr (cmp::none(cmp::plus) and
                cmp::plus_reach != 0) { // H5: INPSEL split into bits
    constexpr auto bit0 = cmp::template f<"inpsel0">;
    if constexpr (cmp::plus_in_cfgr2) {
      expect(d::get<"comp", "cfgr2", bit0>(G) == 1U) << "plus bit 0 in CFGR2";
    } else {
      expect(d::get<"comp", R, bit0>(G) == 1U) << "plus bit 0, comparator" << N;
    }
  }

  if constexpr (not cmp::none(cmp::out)) {
    constexpr auto m       = d::field_mask<"comp", R, cmp::out, G>;
    mock::regs[addr<R>()] |= m;
    expect(cmp::output());
    mock::regs[addr<R>()] &= ~m;
    expect(not cmp::output());
  } else {
    constexpr auto m         = d::field_mask<"comp", "sr", cmp::val, G>;
    mock::regs[addr<"sr">()] = m;
    expect(cmp::output());
    mock::regs[addr<"sr">()] = ~m;
    expect(not cmp::output());
  }
}

template <unsigned N>
void check() {
  if constexpr (hal::ip::comp_v1<G, N>::exists) {
    check_one<N>();
  }
}
} // namespace

auto main() -> int {
  "comparator 1"_test = [] {
    check<1>();
  };
  "comparator 2"_test = [] {
    check<2>();
  }; // where the part has one
}
