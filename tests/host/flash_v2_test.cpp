// Page flash (C0, G0, G4, L4, L5, U0, U5, WB, WL; 128-bit on U5) on mock
// registers; the flash itself is a RAM buffer. SR is write-1-to-clear: the test
// keeps its state and injects a fault when an operation starts.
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
alignas(8) std::array<std::byte, 64 * 1024> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

// Each host-test part: its flash size and what the driver should make of it.
struct geometry {
  std::string_view line;
  std::uint32_t    kb, page;
  bool             dual;
  unsigned         bker_bit;
  bool             continuous;  // bank 2's pages numbered on from bank 1 (G0)
  std::uint32_t    program = 8; // bytes a programming step writes
};

constexpr std::array parts{
  geometry{"g474", 512, 2048, true, 11, false},
  geometry{"l476", 1024, 2048, true, 11, false},
  geometry{"g0b1", 512, 2048, true, 13, true},
  geometry{"wb55", 1024, 4096, false, 11, false},
  geometry{"c071", 128, 2048, false, 11, false},
  geometry{"u083", 256, 2048, false, 11, false},
  geometry{"l562", 512, 2048, true, 11, false},
  geometry{"u585", 2048, 8192, true, 11, false, 16},
  geometry{"l431", 256, 2048, false, 11, false},
  geometry{"l452", 512, 2048, false, 11, false},
  geometry{"l4r5", 2048, 4096, true, 11, false},
  geometry{"l4r9", 2048, 4096, true, 11, false},
  geometry{"g0c1", 512, 2048, true, 13, true},
  geometry{"wb15", 320, 2048, false, 11, false},
  geometry{"wl55", 256, 2048, false, 11, false},
  geometry{"wle5", 256, 2048, false, 11, false},
  geometry{"c031", 32, 2048, false, 11, false},
  geometry{"l552", 512, 2048, true, 11, false},
  geometry{"u575", 2048, 8192, true, 11, false, 16},
  geometry{"wba55", 1024, 8192, false, 11, false, 16},
};
constexpr auto part = [] {
  for (auto const &p : parts) {
    if (p.line == erworks::stm32::config::mcu_line) {
      return p;
    }
  }
  throw "flash_v2_test: add this part to parts";
}();

constexpr auto fl = mcu::flash;
constexpr auto kb = part.kb;
using flash       = hal::flash<fl, kb, ram>;
using dw          = hal::ip::flash_dwords<fl, kb, ram>;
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

// Which bank is first: SYSCFG MEMRMP (G4, L4), OPTR 20 (L5), or its opposite
// (G0).
void swap(bool on) {
  constexpr std::string_view line = part.line;
  if (line.starts_with("g4") or line.starts_with("l4")) {
    mock::regs[0x4001'0000] = on ? 0x100U : 0U;
  } else if (line.starts_with("l5") or line.starts_with("g0")) {
    mock::regs[addr<"optr">()] = on != line.starts_with("g0") ? 1U << 20U : 0U;
  }
}

void fresh(std::uint32_t initial_sr = 0) {
  mock::reset();
  buf.fill(std::byte{0xFF});
  sr_now                     = initial_sr;
  fault                      = 0;
  mock::regs[addr<dw::cr>()] = dw::lock;
  mock::regs[addr<dw::sr>()] = sr_now;
  swap(false);
  mock::on_store[addr<dw::sr>()] = [](std::uint32_t &v) {
    v = sr_now &= ~v;
  };
  mock::on_store[addr<dw::cr>()] = [](std::uint32_t &v) {
    if ((v & (dw::strt | dw::pg)) != 0) {
      sr_now                     |= fault;
      mock::regs[addr<dw::sr>()]  = sr_now;
    }
  };
}

// Each look at SR takes a second: the driver waits without letting go.
void time_passes() {
  mock::on_load[addr<dw::sr>()] = [](std::uint32_t &) {
    hal::detail::ms_ticks = hal::detail::ms_ticks + 1000;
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
    expect(wait_for(flash::erase(2 * part.page + 4), 100 * ms).has_value());
    expect(stores(addr<hal::ip::flash_detail::reg<fl, "keyr">>()) ==
           std::vector<std::uint32_t>{0x4567'0123U, 0xCDEF'89ABU});
    auto const cr = dw::per | 2U << 3;
    expect(stores(addr<dw::cr>()) ==
           std::vector<std::uint32_t>{cr, cr | dw::strt, dw::lock});
  };

  "swapped banks: the page's own bank, at either address"_test = [] {
    constexpr std::string_view line = part.line;
    static_assert(dw::swaps ==
                  (part.dual and (line[0] == 'g' or line.starts_with("l4") or
                                  line.starts_with("l5"))));
    if constexpr (dw::swaps) {
      auto const half = kb * 1024 / 2;
      auto const n    = part.continuous ? half / part.page : 0U;
      fresh();
      swap(true);
      expect(wait_for(flash::erase(part.page), 100 * ms).has_value());
      expect(stores(addr<dw::cr>()).at(1) ==
             (dw::per | dw::strt | (n + 1U) << 3 | 1U << part.bker_bit));
      fresh();
      swap(true);
      expect(wait_for(flash::erase(half + part.page), 100 * ms).has_value());
      expect(stores(addr<dw::cr>()).at(1) == (dw::per | dw::strt | 1U << 3));
    }
  };

  "the data cache (G4, L4, WB) forgets what was erased"_test = [] {
    constexpr std::string_view line = part.line;
    if (line == "g474" or line == "l476") { // ACR: IC, DC enable 9, 10; reset
      fresh();
      mock::regs[addr<"acr">()] = 0x604U;
      expect(wait_for(flash::erase(0), 100 * ms).has_value());
      expect(stores(addr<"acr">()) ==
             std::vector<std::uint32_t>{0x4U, 0x1804U, 0x604U});
    }
  };

  "G474 with 256 KB: bank 2 at 0x40000, addresses without the gap"_test = [] {
    if constexpr (std::string_view{part.line} == "g474") {
      alignas(8) static std::array<std::byte, 512 * 1024> chip{};

      struct mem {
        static auto base() -> std::uintptr_t {
          return reinterpret_cast<std::uintptr_t>(chip.data());
        }
      };
      using small = hal::flash<fl, 256, mem>;
      expect(small::dual_bank and small::gap == 0x20000U);
      expect(hal::flash<fl, 128, mem>::gap == 0x30000U);
      expect(dw::gap == 0);
      fresh();
      chip.fill(std::byte{0xFF});
      std::array<std::byte, 16> in{}, out{};
      in.fill(std::byte{0x11});
      in[8] = std::byte{0x22};
      expect(wait_for(small::program(0x1FFF8, in), 100 * ms).has_value());
      expect(chip[0x1FFF8] == std::byte{0x11} and
             chip[0x40000] == std::byte{0x22} and
             chip[0x40007] == std::byte{0x11} and
             chip[0x20000] == std::byte{0xFF});
      expect(wait_for(small::read(0x1FFF8, out), 0 * ms).has_value() and
             out == in);
      out = {};
      expect(wait_for(small::read(0x20000, std::span{out}.first(8)), 0 * ms)
               .has_value() and
             out[0] == std::byte{0x22});
      fresh();
      expect(wait_for(small::erase(0x20800), 100 * ms).has_value());
      expect(stores(addr<dw::cr>()).at(0) == (dw::per | 1U << 3 | 1U << 11));
    }
  };

  "a leftover PGSERR is cleared before the operation"_test = [] {
    fresh(1U << 7);
    expect(wait_for(flash::erase(0), 100 * ms).has_value());
    expect(sr_now == 0U);
  };

  "program: double (quad) words, in address order, PG then lock"_test = [] {
    fresh();
    std::array<std::byte, 32> in{};
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i + 1);
    }
    expect(dw::program_size == part.program);
    expect(wait_for(flash::program(16, in), 100 * ms).has_value());
    expect(std::memcmp(buf.data() + 16, in.data(), 32) == 0);
    expect(stores(addr<dw::cr>()) ==
           std::vector<std::uint32_t>{dw::pg, dw::lock});
    expect(not wait_for(flash::program(dw::program_size / 2,
                                       std::span{in}.first(dw::program_size)),
                        100 * ms));
    std::array<std::byte, 32> back{};
    expect(wait_for(flash::read(16, back), 0 * ms).has_value() and back == in);
  };

  "misaligned or past the end: denied, nothing touched"_test = [] {
    fresh();
    std::array<std::byte, 8> in{};
    expect(wait_for(flash::program(4, in), 100 * ms).error() ==
           hal::Error::denied);
    expect(wait_for(flash::program(kb * 1024, in), 100 * ms).error() ==
           hal::Error::denied);
    expect(wait_for(flash::erase(kb * 1024), 100 * ms).error() ==
           hal::Error::denied);
    expect(stores(addr<dw::cr>()).empty());
  };

  "write protection: denied; not erased (PROGERR): bus; flags cleared, locked"_test =
    [] {
      fresh();
      fault = dw::wrperr;
      expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::denied);
      expect(sr_now == 0U and stores(addr<dw::cr>()).back() == dw::lock);
      fresh();
      fault = 1U << 7; // PGSERR
      expect(wait_for(flash::erase(0), 100 * ms).error() == hal::Error::bus);
      fresh();
      fault = dw::progerr;
      std::array<std::byte, dw::program_size> in{};
      expect(wait_for(flash::program(0, in), 100 * ms).error() ==
             hal::Error::bus);
      expect(sr_now == 0U);
    };

  "busy past the timeout: timeout"_test = [] {
    fresh(dw::bsy);
    mock::on_store.erase(addr<dw::sr>()); // BSY doesn't clear
    time_passes();
    expect(wait_for(flash::erase(0)).error() == hal::Error::timeout);
  };

  "CFGBSY (C0, G0, U0, WB) holds operations off too"_test = [] {
    if constexpr (d::has_field<"flash", dw::sr, "cfgbsy", fl>) {
      fresh(dw::cfgbsy);
      mock::on_store.erase(addr<dw::sr>());
      time_passes();
      expect(wait_for(flash::erase(0)).error() == hal::Error::timeout);
      expect(stores(addr<dw::cr>()).empty());
    }
  };
}
