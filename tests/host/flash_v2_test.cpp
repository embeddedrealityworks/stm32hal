// 64-bit page flash (C0, G0, G4, L4, U0, WB, WL) on mock registers; the
// flash itself is a RAM buffer. SR is write-1-to-clear: the test keeps its
// state and injects a fault when an operation starts.
#include <hal/platform/flash.hpp>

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
alignas(8) std::array<std::byte, 64 * 1024> buf{};
struct ram {
  static auto base() -> std::uintptr_t { return reinterpret_cast<std::uintptr_t>(buf.data()); }
};

constexpr auto fl     = mcu::flash;
constexpr auto kb     = 512U;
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
  "G474: 2 KB pages, two banks of 256 KB, BKER bit 11"_test = [] {
    expect(dw::page == 2048U and dw::dual_bank and dw::bker == 1U << 11);
    expect(dw::erase_cr(0) == dw::per);
    expect(dw::erase_cr(255 * 1024) == (dw::per | 127U << 3));
    expect(dw::erase_cr(256 * 1024 + 2048) == (dw::per | 1U << 3 | dw::bker));
  };

  "erase: unlock, PER and PNB, then STRT, then lock"_test = [] {
    fresh();
    expect(flash::erase(4100, 100 * ms).has_value());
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
}
