// PECR flash (L0, L1) on mock registers and a RAM buffer: the two-stage
// unlock, erase by a write to the page with ERASE|PROG, word programming,
// locked after, errors.
#include <hal/platform/flash.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <cstring>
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
alignas(4) std::array<std::byte, 4096> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

constexpr auto fl = mcu::flash;
#if defined(HOST_FAMILY_L1)
constexpr std::uint32_t page = 256;
#else
constexpr std::uint32_t page = 128;
#endif
using flash = hal::flash<fl, 64, ram>;
using pe    = hal::ip::flash_pecr<fl, 64, ram>;
static_assert(std::is_base_of_v<pe, flash>);
static_assert(hal::flash_memory<flash>);

template <stdx::ct_string R>
auto addr() {
  return d::clk::reg_address<decltype(fl), "flash", R>;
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

std::uint32_t sr_now = 0;

void fresh(std::uint32_t fault = 0) {
  mock::reset();
  buf.fill(std::byte{0xA5});
  sr_now                       = fault;
  mock::regs[addr<"pecr">()]   = pe::pelock | pe::prglock;
  mock::regs[addr<"sr">()]     = sr_now;
  mock::on_store[addr<"sr">()] = [](std::uint32_t &v) {
    v = sr_now &= ~v;
  };
  mock::on_store[addr<"pekeyr">()] = [](std::uint32_t &v) {
    if (v == pe::pekey2) {
      mock::regs[addr<"pecr">()] &= ~pe::pelock;
    }
  };
  mock::on_store[addr<"prgkeyr">()] = [](std::uint32_t &v) {
    if (v == pe::prgkey2) {
      mock::regs[addr<"pecr">()] &= ~pe::prglock;
    }
  };
}
} // namespace

auto main() -> int {
  "page: 128 bytes on L0, 256 on L1"_test = [] {
    expect(pe::page == page and
           flash::block_at(2 * page + 44).start == 2 * page);
  };

  "erase: both unlocks in order, ERASE|PROG, a write to the page start, locked"_test =
    [] {
      fresh();
      expect(wait_for(flash::erase(page + 2), 100 * ms).has_value());
      expect(stores(addr<"pekeyr">()) ==
             std::vector<std::uint32_t>{pe::pekey1, pe::pekey2});
      expect(stores(addr<"prgkeyr">()) ==
             std::vector<std::uint32_t>{pe::prgkey1, pe::prgkey2});
      expect(stores(addr<"pecr">()) ==
             std::vector<std::uint32_t>{pe::erase_bit | pe::prog, pe::pelock});
      std::uint32_t w = 1;
      std::memcpy(&w, buf.data() + page, 4);
      expect(w == 0U);                          // the page's first word written
      expect(buf[page + 4] == std::byte{0xA5}); // the rest left to the hardware
    };

  "program: words in order, PECR clear, locked"_test = [] {
    fresh();
    std::array<std::byte, 8> in{};
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i + 1);
    }
    expect(wait_for(flash::program(8, in), 100 * ms).has_value());
    expect(std::memcmp(buf.data() + 8, in.data(), 8) == 0);
    expect(stores(addr<"pecr">()) ==
           std::vector<std::uint32_t>{0U, pe::pelock});
  };

  "misaligned or past the end: denied, nothing written"_test = [] {
    fresh();
    std::array<std::byte, 4> in{};
    expect(wait_for(flash::program(2, in), 100 * ms).error() ==
           hal::Error::denied);
    expect(wait_for(flash::erase(64 * 1024), 100 * ms).error() ==
           hal::Error::denied);
    expect(stores(addr<"pecr">()).empty());
  };

  "write protection: denied; NOTZEROERR: bus"_test = [] {
    fresh();
    mock::on_store[addr<"pecr">()] = [](std::uint32_t &v) {
      if (v != pe::pelock) {
        sr_now                   = pe::wrperr;
        mock::regs[addr<"sr">()] = sr_now;
      }
    };
    expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::denied);
    fresh();
    mock::on_store[addr<"pecr">()] = [](std::uint32_t &v) {
      if (v != pe::pelock) {
        sr_now                   = 1U << 16;
        mock::regs[addr<"sr">()] = sr_now;
      }
    };
    std::array<std::byte, 4> in{};
    expect(wait_for(flash::program(0, in), 100 * ms).error() ==
           hal::Error::bus);
  };
}
