// CAN2 on mock registers: CAN1's slave, with its filters in CAN1's registers
// (F107, F2, F4, F7, L4x6), and CAN3, which stands alone (F413, F76x).
// Addresses by hand, from the reference manuals.
#include <hal/platform/can.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <set>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr std::uint32_t can1 = 0x4000'6400, can2 = 0x4000'6800;
constexpr std::uint32_t mcr = 0x00, msr = 0x04, tsr = 0x08, rf0r = 0x0C,
                        ti0r = 0x180, rdt0r = 0x1B4;
constexpr std::uint32_t fmr = 0x200, fm1r = 0x204, fs1r = 0x20C, ffa1r = 0x214,
                        fa1r = 0x21C, f0r1 = 0x240, f14r1 = 0x2B0;

using first  = hal::can<mcu::can1, {.bitrate = 500 * kHz}>;
using second = hal::can<mcu::can2, {.bitrate = 250 * kHz}>;
static_assert(hal::can_bus<second>);

// Every filter register full of what must go or stay.
void hardware() {
  mock::reset();
  for (auto const base : {can1, can2, 0x4000'3400U, 0x4000'6C00U}) {
    mock::regs[base + tsr]     = 7U << 26U;
    mock::on_store[base + mcr] = [base](std::uint32_t &v) {
      mock::regs[base + msr] = v & 1U; // INAK follows INRQ
    };
    mock::on_store[base + ti0r] = [base](std::uint32_t &v) {
      if ((v & 1U) != 0) {
        mock::regs[base + tsr] |= 3U; // RQCP0 TXOK0
      }
    };
    mock::regs[base + fmr]   = 0x2A1C'0E01U;
    mock::regs[base + fm1r]  = 0x0FFF'FFFFU;
    mock::regs[base + ffa1r] = 0x0FFF'FFFFU;
    for (auto const f : {f0r1, f0r1 + 4, f14r1, f14r1 + 4}) {
      mock::regs[base + f] = 0x1234'5678U;
    }
  }
}

auto stored(std::uint32_t from, std::uint32_t to) {
  std::set<std::uintptr_t> s;
  for (auto const &a : mock::log) {
    if (a.store and a.address >= from and a.address < to) {
      s.insert(a.address);
    }
  }
  return s;
}

template <auto G>
void alone() {
  if constexpr (d::has_reg<"can", "mcr", G>) {
    "CAN3: bank 0 of its own, CAN1 left alone"_test = [] {
      hardware();
      expect(wait_for(hal::can<G>::init()).has_value());
      constexpr auto base = d::reg_address<"can", "mcr">(G);
      expect(mock::regs[base + fa1r] == 1U and mock::regs[base + f0r1] == 0U);
      expect(stored(can1, can2 + 0x400).empty());
    };
  }
}
} // namespace

auto main() -> int {
  "CAN2: both clocks, bank 14 of CAN1, the rest of CAN1 untouched"_test = [] {
    hardware();
    mock::regs[can1 + fmr] = 0x2A1C'1B00U; // a bootloader's split: 27
    expect(wait_for(second::init()).has_value());
    constexpr auto enr = [] {
      if constexpr (d::has_reg<"rcc", "apb1enr1", mcu::rcc>) {
        return stdx::ct_string{"apb1enr1"}; // L4
      } else {
        return stdx::ct_string{"apb1enr"};
      }
    }();
    expect((d::get_reg<"rcc", enr>(mcu::rcc) >> 25U & 3U) == 3U); // CAN1, CAN2
    expect(mock::regs[can1 + fmr] == 0x2A1C'0E00U); // CAN2SB 14, FINIT off
    expect(mock::regs[can1 + fa1r] == 1U << 14U);
    expect(mock::regs[can1 + fs1r] == 1U << 14U);
    expect(mock::regs[can1 + fm1r] == 0x0FFF'BFFFU);
    expect(mock::regs[can1 + ffa1r] == 0x0FFF'BFFFU);
    expect(mock::regs[can1 + f14r1] == 0U and
           mock::regs[can1 + f14r1 + 4] == 0U);
    expect(mock::regs[can1 + f0r1] == 0x1234'5678U);
    expect(stored(can1, can1 + fmr).empty());         // CAN1 itself
    expect(stored(can2 + fmr, can2 + 0x400).empty()); // no filters there
    expect((mock::regs[can2 + mcr] & 1U) == 0U);
  };

  "both, in either order: each its own bank"_test = [] {
    hardware();
    expect(wait_for(first::init()).has_value());
    expect(mock::regs[can1 + fa1r] == 1U);
    expect(wait_for(second::init()).has_value());
    expect(mock::regs[can1 + fa1r] == (1U << 14U | 1U));
    hardware();
    expect(wait_for(second::init()).has_value());
    expect(wait_for(first::init()).has_value());
    expect(mock::regs[can1 + fa1r] == (1U << 14U | 1U));
    expect(mock::regs[can1 + fs1r] == (1U << 14U | 1U));
    expect(mock::regs[can1 + f0r1] == 0U and mock::regs[can1 + f14r1] == 0U);
  };

  "frames go through CAN2's own mailbox and FIFO"_test = [] {
    hardware();
    expect(
      wait_for(second{}.send({.id = 0x123, .dlc = 1}), 0 * ms).has_value());
    expect(mock::regs[can2 + ti0r] >> 21U == 0x123U);
    mock::regs[can2 + rf0r]  = 1U;
    mock::regs[can2 + rdt0r] = 3U;
    auto const f             = wait_for(second{}.receive(), 0 * ms);
    expect(f.has_value() and f->dlc == 3U);
    expect(stored(can1, can2).empty());
  };

#if defined(HOST_FAMILY_F4) or defined(HOST_FAMILY_F7)
  alone<mcu::can3>();
#endif
}
