// TZSC attributes, against plain registers (taken) and a model of TrustZone
// off (SECCFGR writes ignored): the field is found by name, in the right
// SECCFGRn/PRIVCFGRn, only its bit moves, and an ignored write is denied.
#include <hal/platform/trustzone.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using tz         = hal::tzsc<G>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "tzsc", R>;
}

// A register's value, 0 where the TZSC has none (L5: no SECCFGR3).
template <stdx::ct_string R>
auto val() -> std::uint32_t {
  if constexpr (d::has_reg<"tzsc", R, G>) {
    return mock::regs[addr<R>()];
  } else {
    return 0U;
  }
}

// TIM2 is in SECCFGR1 / PRIVCFGR1 on every TZSC.
constexpr auto tim2 = d::field_mask<"tzsc", tz::name<"seccfgr1">, "tim2sec", G>;
} // namespace

int main() {
  "secure and privileged set and clear one bit"_test = [] {
    mock::reset();
    mock::regs[addr<tz::name<"seccfgr1">>()] = 0x8000'0000U;
    expect(tz::secure<"tim2">(true).has_value());
    expect(mock::regs[addr<tz::name<"seccfgr1">>()] == (0x8000'0000U | tim2));
    expect(tz::secure<"tim2">(false).has_value());
    expect(mock::regs[addr<tz::name<"seccfgr1">>()] == 0x8000'0000U);
    expect(tz::privileged<"tim2">(true).has_value());
    expect(mock::regs[addr<tz::name<"privcfgr1">>()] ==
           d::field_mask<"tzsc", tz::name<"privcfgr1">, "tim2priv", G>);
  };

  "a write TrustZone ignores is Error::denied"_test = [] {
    mock::reset();
    mock::on_store[addr<tz::name<"seccfgr1">>()] = [](std::uint32_t &v) {
      v = 0;
    };
    auto const r = tz::secure<"tim2">(true);
    expect(not r.has_value() and r.error() == hal::Error::denied);
    expect(
      tz::secure<"tim2">(false).has_value()); // clearing what is clear is fine
  };

  "a peripheral in another register is found there"_test = [] {
    mock::reset();
    expect(tz::secure<"rng">(true).has_value()); // SECCFGR2 or 3, by part
    auto const v = val<tz::name<"seccfgr2">>() | val<tz::name<"seccfgr3">>();
    expect(v != 0U and (v & (v - 1)) == 0U); // one bit
    expect(mock::regs[addr<tz::name<"seccfgr1">>()] == 0U);
  };

  "a register-port name (\"octospi1_regsec\") is found too"_test = [] {
    mock::reset();
    []<int =
         0> { // a template, so the branch for parts without it is not compiled
      if constexpr (d::has_field<"tzsc", tz::name<"seccfgr1">,
                                 "octospi1_regsec", G> or
                    d::has_field<"tzsc", tz::name<"seccfgr2">,
                                 "octospi1_regsec", G> or
                    d::has_field<"tzsc", tz::name<"seccfgr3">,
                                 "octospi1_regsec", G>) {
        expect(tz::secure<"octospi1">(true).has_value());
        auto const v = val<tz::name<"seccfgr1">>() |
                       val<tz::name<"seccfgr2">>() |
                       val<tz::name<"seccfgr3">>();
        expect(v != 0U and (v & (v - 1)) == 0U);
      }
    }();
  };
}
