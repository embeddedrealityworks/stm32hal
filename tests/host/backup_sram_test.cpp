// The backup SRAM on mock registers: write access before the regulator, the
// clock, the ready flag, and where the RAM is.
#include <hal/platform/power.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
using ram = hal::backup_sram<mcu::pwr>;
static_assert(hal::backup_memory<ram>);

template <stdx::ct_string R>
auto pwr() -> std::uint32_t & {
  return mock::regs[d::reg_address<"pwr", R>(mcu::pwr)];
}

template <stdx::ct_string R>
auto rcc() -> std::uint32_t & {
  return mock::regs[d::reg_address<"rcc", R>(mcu::rcc)];
}

// From ST's headers: where each family has it.
#if defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                      \
  defined(HOST_FAMILY_F7)
constexpr std::uint32_t at = 0x4002'4000, size = 4096;
constexpr std::uint32_t clock_on = 1U << 18U, on = 1U << 9U, up = 1U << 3U;
constexpr std::uint32_t dbp = 1U << 8U;

auto enr() -> std::uint32_t & {
  return rcc<"ahb1enr">();
}
#if defined(HOST_FAMILY_F7)
constexpr auto open = stdx::ct_string{"cr1"};
constexpr auto reg  = stdx::ct_string{"csr1"};
#else
constexpr auto open = stdx::ct_string{"cr"};
constexpr auto reg  = stdx::ct_string{"csr"};
#endif
constexpr auto status = reg;
#elif defined(HOST_FAMILY_H7)
constexpr std::uint32_t at = 0x3880'0000, size = 4096;
constexpr std::uint32_t clock_on = 1U << 28U, on = 1U, up = 1U << 16U;
constexpr std::uint32_t dbp = 1U << 8U;

auto enr() -> std::uint32_t & {
  return rcc<"ahb4enr">();
}

constexpr auto open = stdx::ct_string{"cr1"};
#if defined(HOST_HAS_GPDMA) // H7R/S
constexpr auto reg = stdx::ct_string{"csr1"};
#else
constexpr auto reg = stdx::ct_string{"cr2"};
#endif
constexpr auto status = reg;
#else
constexpr std::uint32_t at       = 0x4003'6400;
constexpr std::uint32_t clock_on = 1U << 28U, on = 1U, dbp = 1U;

auto enr() -> std::uint32_t & {
  return rcc<"ahb1enr">();
}
#if defined(HOST_FAMILY_U5)
constexpr std::uint32_t size = 2048;
constexpr auto          open = stdx::ct_string{"dbpr"};
constexpr auto          reg  = stdx::ct_string{"bdcr1"};
#else // H563
constexpr std::uint32_t size = 4096, up = 1U << 16U;
constexpr auto          open   = stdx::ct_string{"dbpcr"};
constexpr auto          reg    = stdx::ct_string{"bdcr"};
constexpr auto          status = stdx::ct_string{"bdsr"};
#endif
#endif
} // namespace

auto main() -> int {
  "enable: write access, then the clock and the regulator"_test = [] {
    mock::reset();
    static int stores                                    = 0;
    mock::on_store[d::reg_address<"pwr", reg>(mcu::pwr)] = [](std::uint32_t &) {
      ++stores;
      expect((pwr<open>() & dbp) != 0U and (enr() & clock_on) != 0U);
    };
    ram::enable();
    expect(stores == 1 and (pwr<reg>() & on) != 0U);
  };

  "ready: the regulator's flag"_test = [] {
#if defined(HOST_FAMILY_U5)
    expect(ram::ready()); // it has none
#else
    mock::reset();
    ram::enable();
    expect(not ram::ready());
    pwr<status>() |= up;
    expect(ram::ready());
#endif
  };

  "data: the address and size in ST's headers"_test = [] {
    expect(reinterpret_cast<std::uintptr_t>(ram::data().data()) == at);
    expect(ram::data().size() == size);
  };
}
