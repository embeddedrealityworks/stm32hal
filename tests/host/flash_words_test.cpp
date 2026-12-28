// Sector flash with flash words and CCR (H5, H7) on mock registers and a RAM
// buffer: geometry per layout, the erase sequence in the right bank, flash
// words, errors through CCR.
#include <hal/platform/flash.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>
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
alignas(32) std::array<std::byte, 4096> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

constexpr auto          fl = mcu::flash;
constexpr std::uint32_t kb = 2048;
using flash                = hal::flash<fl, kb, ram>;
using fw                   = hal::ip::flash_words<fl, kb, ram>;
static_assert(std::is_base_of_v<fw, flash>);
static_assert(hal::flash_memory<flash>);

constexpr std::string_view line{erworks::stm32::config::mcu_line};
constexpr bool             h5 = line.starts_with("h5");
// H563: 8 KB sectors, 16-byte words, BKSEL; H743: 128 KB, 32-byte, CR1/CR2.
static_assert(fw::sector == (h5 ? 8192U : 128U * 1024U) and
              fw::program_size == (h5 ? 16U : 32U));
static_assert(fw::bksel == h5 and fw::per_bank == not h5 and fw::two_banks);
// Every H5 has two banks (H503: 2 x 64 KB); H750 has bank 1 only.
static_assert(hal::ip::flash_words<fl, 128, ram>::two_banks == h5);

template <stdx::ct_string R, int B = 0>
auto addr() {
  return d::clk::reg_address<decltype(fl), "flash", fw::template name<R, B>>;
}

auto stores(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &x : mock::log) {
    if (x.store and x.address == a) {
      v.push_back(x.value);
    }
  }
  return v;
}

template <int B>
void locked() {
  mock::regs[addr<"cr", B>()]       = fw::lock;
  mock::on_store[addr<"keyr", B>()] = [](std::uint32_t &v) {
    if (v == hal::ip::flash_detail::key2) {
      mock::regs[addr<"cr", B>()] &= ~fw::lock;
    }
  };
}

void fresh() {
  mock::reset();
  buf.fill(std::byte{0xFF});
  locked<0>();
  if constexpr (fw::per_bank) {
    locked<1>();
  }
}
} // namespace

auto main() -> int {
  "erase in bank 1: unlock, SER and the sector, START, locked"_test = [] {
    fresh();
    expect(wait_for(flash::erase(3 * fw::sector + 5), 100 * ms).has_value());
    expect(stores(addr<"keyr">()) ==
           std::vector<std::uint32_t>{hal::ip::flash_detail::key1,
                                      hal::ip::flash_detail::key2});
    auto const cr = fw::ser | fw::psize32 | 3U << fw::snb_shift;
    expect(stores(addr<"cr">()) ==
           std::vector<std::uint32_t>{cr, cr | fw::start, fw::lock});
    expect(stores(addr<"ccr">()) ==
           std::vector<std::uint32_t>{fw::clear}); // old flags first
  };

  "erase in bank 2: sector counted from the bank, BKSEL or the second register set"_test =
    [] {
      fresh();
      expect(wait_for(flash::erase(kb * 1024 / 2 + fw::sector), 100 * ms)
               .has_value());
      auto const cr =
        fw::ser | fw::psize32 | 1U << fw::snb_shift | (h5 ? fw::bank2 : 0U);
      if constexpr (fw::per_bank) {
        expect(stores(addr<"cr", 1>()) ==
               std::vector<std::uint32_t>{cr, cr | fw::start, fw::lock});
        expect(stores(addr<"cr", 0>()).empty());
      } else {
        expect(stores(addr<"cr">()) ==
               std::vector<std::uint32_t>{cr, cr | fw::start, fw::lock});
      }
    };

  "swapped banks: H5 the other BKSEL, H7 the same register set"_test = [] {
    static_assert(fw::swaps == (h5 or line == "h743" or line == "h7a3"));
    auto const sector_1 = fw::ser | fw::psize32 | 1U << fw::snb_shift;
    for (bool const upper : {false, true}) {
      fresh();
      mock::regs[d::clk::reg_address<decltype(fl), "flash", "optcr">] = 1U
                                                                        << 31U;
      expect(
        wait_for(flash::erase((upper ? kb * 512 : 0) + fw::sector), 100 * ms)
          .has_value());
      if constexpr (h5) { // RM0481 7.3.11
        expect(stores(addr<"cr">()).at(0) ==
               (sector_1 | (upper ? 0U : 1U << 31U)));
      } else if constexpr (fw::per_bank) { // RM0433 table 20
        expect(stores(addr<"cr", 0>()).empty() == upper);
        expect(stores(addr<"cr", 1>()).empty() != upper);
      }
    }
  };

  "program: whole flash words, PG, locked"_test = [] {
    fresh();
    std::array<std::byte, 2 * fw::program_size> in{};
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i + 1);
    }
    expect(
      wait_for(flash::program(fw::program_size, in), 100 * ms).has_value());
    expect(std::memcmp(buf.data() + fw::program_size, in.data(), in.size()) ==
           0);
    expect(stores(addr<"cr">()) ==
           std::vector<std::uint32_t>{fw::pg | fw::psize32, fw::lock,
                                      fw::pg | fw::psize32, fw::lock});
    expect(wait_for(flash::program(fw::program_size / 2,
                                   std::span{in}.first(fw::program_size)),
                    100 * ms)
             .error() == hal::Error::denied);
  };

  "H7 with 1 MB: bank 2 at 0x100000, addresses without the gap"_test = [] {
    if constexpr (line == "h743" or line == "h7a3" or line == "h745") {
      constexpr auto n = fw::program_size;
      alignas(32) static std::array<std::byte, 2048 * 1024> chip{};

      struct mem {
        static auto base() -> std::uintptr_t {
          return reinterpret_cast<std::uintptr_t>(chip.data());
        }
      };
      using small = hal::flash<fl, 1024, mem>;
      expect(small::gap == 0x80000U and fw::gap == 0);
      fresh();
      chip.fill(std::byte{0xFF});
      std::array<std::byte, 2 * n> in{}, out{};
      in.fill(std::byte{0x11});
      in[n] = std::byte{0x22};
      expect(wait_for(small::program(0x80000 - n, in), 100 * ms).has_value());
      expect(chip[0x80000 - n] == std::byte{0x11} and
             chip[0x10'0000] == std::byte{0x22} and
             chip[0x80000] == std::byte{0xFF});
      expect(stores(addr<"cr", 1>()).size() == 2U); // bank 2's registers
      expect(wait_for(small::read(0x80000 - n, out), 0 * ms).has_value() and
             out == in);
    }
  };

  "write protection: denied; PGSERR: bus; cleared through CCR"_test = [] {
    fresh();
    mock::regs[addr<"sr">()]      = fw::wrperr;
    mock::on_store[addr<"ccr">()] = [](std::uint32_t &) {
      mock::regs[addr<"sr">()] = 0;
    };
    mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
      if ((v & fw::start) != 0U) {
        mock::regs[addr<"sr">()] = fw::wrperr;
      }
    };
    expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::denied);
    expect(mock::regs[addr<"sr">()] == 0U);
    fresh();
    mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
      if ((v & fw::start) != 0U) {
        mock::regs[addr<"sr">()] = 1U << 18;
      }
    };
    expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::bus);
  };
}
