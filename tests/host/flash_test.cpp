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
  return d::clk::reg_address<decltype(fl), "flash", R>;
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

void locked() {
  mock::reset();
  mock::regs[addr<"cr">()] = flash::lock;
}

// Templates, so the other IP's branch is never compiled.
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
    static_assert(F::sector(0x0000) == 0 and F::sector(0x7FFF) == 1);
    static_assert(F::sector(0x10000) == 4 and F::sector(0x20000) == 5);
    static_assert(F::sector(0x60000) == 7);
    expect(F::block_at(0x12345) == hal::flash_block{0x10000, 0x10000});
    expect(F::block_at(0x40001) == hal::flash_block{0x40000, 0x20000});
  } else {
    expect(F::block_at(F::page + 3) == hal::flash_block{F::page, F::page});
  }
}
} // namespace

static_assert(hal::flash_memory<flash>);

auto main() -> int {
  "erase: unlock, start, lock again"_test = [] {
    locked();
    expect(wait_for(flash::erase(0x4100), 100 * ms).has_value());
    expect(stores<"keyr">() ==
           std::vector<std::uint32_t>{0x4567'0123, 0xCDEF'89AB});
    erase_regs<flash>();
  };

  "already unlocked: no second key sequence"_test = [] {
    mock::reset(); // CR reads 0: LOCK clear
    expect(wait_for(flash::erase(0), 100 * ms).has_value());
    expect(stores<"keyr">().empty());
  };

  "blocks"_test = [] {
    blocks<flash>();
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
