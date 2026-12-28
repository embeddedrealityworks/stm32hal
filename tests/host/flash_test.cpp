// Internal flash on mock registers: pages (F1/F3) or sectors (F4), whichever
// the part has; the flash itself is a RAM buffer.
#include <hal/platform/flash.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
alignas(4) std::array<std::byte, 64 * 1024> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

constexpr auto fl      = mcu::flash;
using flash            = hal::flash<fl, 64, ram>;
constexpr bool sectors = d::has_reg<"flash", "optcr", fl>;

template <stdx::ct_string R>
auto addr() {
  if constexpr (d::has_reg<"flash", R, fl>) {
    return d::clk::reg_address<decltype(fl), "flash", R>;
  } else {
    return std::uintptr_t{}; // the other kind's
  }
}

template <stdx::ct_string R, typename = void>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == addr<R>()) {
      v.push_back(a.value);
    }
  }
  return v;
}

void unlocked() { // CR reads 0: LOCK clear
  mock::reset();
  mock::regs[addr<"optcr">()] = 3U << 28U; // F7, as shipped: nDBANK, nDBOOT
}

void locked() {
  unlocked();
  mock::regs[addr<"cr">()] = flash::lock;
}

// In sector 1 (page 16).
template <typename F>
constexpr std::uint32_t second_of = [] {
  if constexpr (requires { F::small; }) {
    return F::small + 0x100;
  } else {
    return 0x4100U;
  }
}();
constexpr std::uint32_t second = second_of<flash>;

template <typename F>
void erase_regs() {
  if constexpr (requires { F::sector(0); }) {
    auto const cr = 0x2U | (1U << 3U) | (2U << 8U); // SER, sector 1, x32
    expect(stores<"cr">() ==
           std::vector<std::uint32_t>{cr, cr | (1U << 16U), 1U << 31U});
  } else {
    expect(stores<"cr">() == std::vector<std::uint32_t>{0x2, 0x42, 0x80});
    expect(stores<"ar", F>() == std::vector<std::uint32_t>{0x0800'4100});
  }
}

template <typename F>
void blocks() {
  if constexpr (requires { F::sector(0); }) {
    constexpr std::string_view line = mcu::config::mcu_line;
    static_assert((F::small == 0x8000) ==
                  (line.starts_with("f74") or line.starts_with("f75") or
                   line.starts_with("f76") or line.starts_with("f77")));
    // F74x to F77x: 4 x 32 KB, 128 KB, then 256 KB (RM0385 table 3).
    if constexpr (F::small == 0x8000) {
      static_assert(F::sector(0x7FFF) == 0 and F::sector(0x8000) == 1);
      static_assert(F::sector(0x20000) == 4 and F::sector(0x40000) == 5);
      static_assert(F::sector(0xC0000) == 7);
      expect(F::block_at(0x23456) == hal::flash_block{0x20000, 0x20000});
      expect(F::block_at(0x80001) == hal::flash_block{0x80000, 0x40000});
      return;
    }
    static_assert(F::small == 0x8000 or
                  (F::sector(0x7FFF) == 1 and F::sector(0x10000) == 4 and
                   F::sector(0x20000) == 5 and F::sector(0x60000) == 7));
    expect(F::block_at(0x12345) == hal::flash_block{0x10000, 0x10000});
    expect(F::block_at(0x40001) == hal::flash_block{0x40000, 0x20000});
  } else {
    expect(F::block_at(F::page + 3) == hal::flash_block{F::page, F::page});
  }
}

// The dual-bank parts (RM0090 tables 6 and 7, RM0410 table 4): what OPTCR
// says, an address, its SNB and its sector.
struct place {
  std::uint32_t    optcr, addr, snb;
  hal::flash_block block;
};

template <std::uint32_t Kb>
void banks(std::vector<place> const &places) {
  using chip = hal::flash<fl, Kb, ram>;
  for (auto const &p : places) {
    locked();
    mock::regs[addr<"optcr">()] = p.optcr;
    expect(chip::block_at(p.addr) == p.block) << p.addr;
    expect(wait_for(chip::erase(p.addr), 100 * ms).has_value());
    expect(stores<"cr">().at(1) == (0x10202U | p.snb << 3U)) << p.addr;
  }
}

// SYSCFG MEMRMP bit 8 (FB_MODE, SWP_FB): bank 2 is first, and SNB still
// counts from bank 1 (RM0090 9.3.1, RM0410 7.2.1).
template <std::uint32_t Kb>
void renumbered(std::uint32_t optcr) {
  using chip = hal::flash<fl, Kb, ram>;

  struct at {
    std::uint32_t addr, memrmp, snb;
  };

  for (auto const &p : {
         at{0x00'0000,     0,  0},
         at{0x10'0000,     0, 16},
         at{0x00'0000, 0x100, 16},
         at{0x0F'FFFF, 0x100, 27},
         at{0x10'0000, 0x100,  0},
         at{0x1F'FFFF, 0x100, 11},
  }) {
    locked();
    mock::regs[addr<"optcr">()] = optcr;
    mock::regs[0x4001'3800]     = p.memrmp;
    expect(wait_for(chip::erase(p.addr), 100 * ms).has_value());
    expect(stores<"cr">().at(1) == (0x10202U | p.snb << 3U)) << p.addr;
  }
}

// Booting from bank 2 is on: a 1 MB part erases nothing, as its banks may be
// swapped.
template <std::uint32_t Kb>
void swapped(std::uint32_t optcr, bool refused) {
  locked();
  mock::regs[addr<"optcr">()] = optcr;
  auto const r = wait_for(hal::flash<fl, Kb, ram>::erase(0), 100 * ms);
  expect(r.has_value() != refused);
  expect(stores<"cr">().empty() == refused);
}

template <typename F>
void dual_bank() {
  if constexpr (requires { F::f4_banks; }) {
    constexpr std::string_view line = mcu::config::mcu_line;
    static_assert(F::f4_banks == (line == "f427" or line == "f429" or
                                  line == "f437" or line == "f439" or
                                  line == "f469" or line == "f479"));
    if constexpr (F::f4_banks) {
      constexpr std::uint32_t one = 0x0FFF'AAED, two = 0x4FFF'AAED; // DB1M
      banks<2048>({
        {one, 0x00'0000,  0,  {0x00'0000, 0x4000}},
        {one, 0x0F'FFFF, 11, {0x0E'0000, 0x20000}},
        {one, 0x10'0000, 16,  {0x10'0000, 0x4000}},
        {one, 0x10'C123, 19,  {0x10'C000, 0x4000}},
        {one, 0x11'0000, 20, {0x11'0000, 0x10000}},
        {one, 0x12'0000, 21, {0x12'0000, 0x20000}},
        {one, 0x1F'FFFF, 27, {0x1E'0000, 0x20000}},
      });
      banks<1024>({
        {one, 0x08'0000,  8, {0x08'0000, 0x20000}},
        {one, 0x0F'FFFF, 11, {0x0E'0000, 0x20000}},
        {two, 0x07'FFFF,  7, {0x06'0000, 0x20000}},
        {two, 0x08'0000, 16,  {0x08'0000, 0x4000}},
        {two, 0x09'0000, 20, {0x09'0000, 0x10000}},
        {two, 0x0F'FFFF, 23, {0x0E'0000, 0x20000}},
      });
      renumbered<2048>(one | 0x10U); // BFB2
      swapped<1024>(two | 0x10U, true);
      swapped<1024>(one | 0x10U, false); // one bank: means nothing
    }
    if constexpr (line.starts_with("f76") or line.starts_with("f77")) {
      constexpr std::uint32_t one = 0xFFFF'AAFD, two = 0xDFFF'AAFD; // nDBANK
      banks<2048>({
        {one, 0x10'0000,  8, {0x10'0000, 0x40000}},
        {one, 0x1F'FFFF, 11, {0x1C'0000, 0x40000}},
        {two, 0x00'4000,  1,  {0x00'4000, 0x4000}},
        {two, 0x01'0000,  4, {0x01'0000, 0x10000}},
        {two, 0x0F'FFFF, 11, {0x0E'0000, 0x20000}},
        {two, 0x10'0000, 16,  {0x10'0000, 0x4000}},
        {two, 0x1F'FFFF, 27, {0x1E'0000, 0x20000}},
      });
      banks<1024>({
        {one, 0x08'0000,  6, {0x08'0000, 0x40000}},
        {two, 0x07'FFFF,  7, {0x06'0000, 0x20000}},
        {two, 0x08'0000, 16,  {0x08'0000, 0x4000}},
        {two, 0x0F'FFFF, 23, {0x0E'0000, 0x20000}},
      });
      renumbered<2048>(two & ~(1U << 28U)); // nDBOOT
      swapped<1024>(two & ~(1U << 28U), true);
      swapped<2048>(one & ~(1U << 28U), false);
    }
    if constexpr (line == "f413" or line == "f423") { // RM0430 table 5
      banks<1536>({
        {0x7FFF'AAED, 0x17'FFFF, 15, {0x16'0000, 0x20000}}
      });
    }
  }
}
} // namespace

static_assert(hal::flash_memory<flash>);

auto main() -> int {
  "erase: unlock, start, lock again"_test = [] {
    locked();
    expect(wait_for(flash::erase(second), 100 * ms).has_value());
    expect(stores<"keyr">() ==
           std::vector<std::uint32_t>{0x4567'0123, 0xCDEF'89AB});
    erase_regs<flash>();
  };

  "already unlocked: no second key sequence"_test = [] {
    unlocked();
    expect(wait_for(flash::erase(0), 100 * ms).has_value());
    expect(stores<"keyr">().empty());
  };

  "blocks"_test = [] {
    blocks<flash>();
  };

  "two banks: sector, number and block by the option bytes"_test = [] {
    dual_bank<flash>();
  };

  "program writes the buffer, in program_size units"_test = [] {
    locked();
    buf.fill(std::byte{0xFF});
    std::array const in{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4},
                        std::byte{5}, std::byte{6}, std::byte{7}, std::byte{8}};
    expect(wait_for(flash::program(8, in), 10 * ms).has_value());
    expect(std::equal(in.begin(), in.end(), buf.begin() + 8));
    expect(buf[7] == std::byte{0xFF} and buf[16] == std::byte{0xFF});
    expect(stores<"cr">().back() == flash::lock);
    std::array<std::byte, 8> out{};
    expect(wait_for(flash::read(8, out), 10 * ms).has_value());
    expect(out == in);
    expect(
      wait_for(flash::program(1, std::span{in}.first(4)), 10 * ms).error() ==
      hal::Error::denied);
    expect(
      wait_for(flash::program(flash::size, std::span{in}.first(4)), 10 * ms)
        .error() == hal::Error::denied);
  };

  "write protection: denied, flag cleared"_test = [] {
    locked();
    constexpr std::uint32_t wrp = 1U << 4; // WRPERR (F4), WRPRTERR (F1/F3)
    mock::regs[addr<"sr">()]    = wrp;
    expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::denied);
    expect(not stores<"sr">().empty() and (stores<"sr">().back() & wrp) != 0U);
    expect(stores<"cr">().back() == flash::lock);
  };
}
