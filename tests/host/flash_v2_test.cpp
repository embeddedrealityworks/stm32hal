// 64-bit page flash (C0, G0, G4, L4, U0, WB, WL) on mock registers; the
// flash itself is a RAM buffer. SR is write-1-to-clear: the test keeps its
// state and injects a fault when an operation starts.
#include <hal/platform/flash.hpp>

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
alignas(8) std::array<std::byte, 64 * 1024> buf{};
struct ram {
  static auto base() -> std::uintptr_t { return reinterpret_cast<std::uintptr_t>(buf.data()); }
};

// Each host-test part: its flash size and what the driver should make of it.
struct geometry {
  std::string_view line;
  std::uint32_t    kb, page;
  bool             dual;
  unsigned         bker_bit;
  bool             continuous; // bank 2's pages numbered on from bank 1 (G0)
};
constexpr std::array parts{
  geometry{"g474", 512, 2048, true, 11, false},  geometry{"l476", 1024, 2048, true, 11, false},
  geometry{"g0b1", 512, 2048, true, 13, true},   geometry{"wb55", 1024, 4096, false, 11, false},
  geometry{"c071", 128, 2048, false, 11, false}, geometry{"u083", 256, 2048, false, 11, false},
};
constexpr auto part = [] {
  for (auto const &p : parts) {
    if (p.line == erworks::stm32::config::mcu_line) {
      return p;
    }
  }
  throw "flash_v2_test: add this part to parts";
}();

constexpr auto fl     = mcu::flash;
constexpr auto kb     = part.kb;
using flash           = hal::flash<fl, kb, ram>;
using dw              = hal::ip::flash_dwords<fl, kb, ram>;
static_assert(std::is_base_of_v<dw, flash>);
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

std::uint32_t sr_now = 0, fault = 0;
void fresh(std::uint32_t initial_sr = 0) {
  mock::reset();
  buf.fill(std::byte{0xFF});
  sr_now                       = initial_sr;
  fault                    = 0;
  mock::regs[addr<"cr">()] = dw::lock;
  mock::regs[addr<"sr">()] = sr_now;
  mock::on_store[addr<"sr">()] = [](std::uint32_t &v) { v = sr_now &= ~v; };
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    if ((v & (dw::strt | dw::pg)) != 0) {
      sr_now |= fault;
      mock::regs[addr<"sr">()] = sr_now;
    }
  };
}
} // namespace

auto main() -> int {
  "page size, banks and bank select as the part has them"_test = [] {
    expect(dw::page == part.page and dw::dual_bank == part.dual);
    expect(dw::erase_cr(0) == dw::per);
    expect(dw::erase_cr(3 * part.page + 5) == (dw::per | 3U << 3));
    if constexpr (part.dual) {
      auto const half = kb * 1024 / 2;
      expect(dw::bker == 1U << part.bker_bit);
      expect(dw::erase_cr(half - 1) == (dw::per | (half / part.page - 1) << 3));
      auto const n = (part.continuous ? half / part.page : 0U) + 1U;
      expect(dw::erase_cr(half + part.page) == (dw::per | n << 3 | dw::bker));
    }
  };

  "erase: unlock, PER and PNB, then STRT, then lock"_test = [] {
    fresh();
    expect(flash::erase(2 * part.page + 4, 100 * ms).has_value());
    expect(stores(addr<"keyr">()) == std::vector<std::uint32_t>{0x4567'0123U, 0xCDEF'89ABU});
    auto const cr = dw::per | 2U << 3;
    expect(stores(addr<"cr">()) == std::vector<std::uint32_t>{cr, cr | dw::strt, dw::lock});
  };

  "a leftover PGSERR is cleared before the operation"_test = [] {
    fresh(1U << 7);
    expect(flash::erase(0, 100 * ms).has_value());
    expect(sr_now == 0U);
  };

  "program: double words, low word first, PG then lock"_test = [] {
    fresh();
    std::array<std::byte, 16> in{};
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i + 1);
    }
    expect(flash::program(8, in, 100 * ms).has_value());
    expect(std::memcmp(buf.data() + 8, in.data(), 16) == 0);
    expect(stores(addr<"cr">()) == std::vector<std::uint32_t>{dw::pg, dw::lock});
    std::array<std::byte, 16> back{};
    expect(flash::read(8, back, 0 * ms).has_value() and back == in);
  };

  "misaligned or past the end: denied, nothing touched"_test = [] {
    fresh();
    std::array<std::byte, 8> in{};
    expect(flash::program(4, in, 100 * ms).error() == hal::Error::denied);
    expect(flash::program(kb * 1024, in, 100 * ms).error() == hal::Error::denied);
    expect(flash::erase(kb * 1024, 100 * ms).error() == hal::Error::denied);
    expect(stores(addr<"cr">()).empty());
  };

  "write protection: denied; not erased (PROGERR): bus; flags cleared, locked"_test = [] {
    fresh();
    fault = dw::wrperr;
    expect(flash::erase(0, 100 * ms).error() == hal::Error::denied);
    expect(sr_now == 0U and stores(addr<"cr">()).back() == dw::lock);
    fresh();
    fault = 1U << 7; // PGSERR
    expect(flash::erase(0, 100 * ms).error() == hal::Error::bus);
    fresh();
    fault = dw::progerr;
    std::array<std::byte, 8> in{};
    expect(flash::program(0, in, 100 * ms).error() == hal::Error::bus);
    expect(sr_now == 0U);
  };

  "busy past the timeout: timeout"_test = [] {
    fresh(dw::bsy);
    mock::on_store.erase(addr<"sr">()); // BSY doesn't clear
    expect(flash::erase(0, 0 * ms).error() == hal::Error::timeout);
  };

  "CFGBSY (C0, G0, U0, WB) holds operations off too"_test = [] {
    if constexpr (d::has_field<"flash", "sr", "cfgbsy", fl>) {
      fresh(dw::cfgbsy);
      mock::on_store.erase(addr<"sr">());
      expect(flash::erase(0, 0 * ms).error() == hal::Error::timeout);
      expect(stores(addr<"cr">()).empty());
    }
  };
}
