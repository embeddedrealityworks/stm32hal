// The option bytes on mock registers: a RAM buffer that OPTER | STRT erases
// (F0, F1, F3), or OPTCR (F2, F4, F7).
#include <hal/platform/flash.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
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
using hal::readout_protection;

namespace {
constexpr auto             fl     = mcu::flash;
constexpr std::string_view family = mcu::config::mcu_family;
constexpr bool memory = family == "f0" or family == "f1" or family == "f3";

static_assert(hal::option_bytes<hal::options<fl>>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  if constexpr (d::has_reg<"flash", R, fl>) {
    return d::clk::reg_address<decltype(fl), "flash", R>;
  } else {
    return 0; // the other kind's
  }
}

template <stdx::ct_string R>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == addr<R>()) {
      v.push_back(a.value);
    }
  }
  return v;
}

alignas(4) std::array<std::uint16_t, 8> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

constexpr auto pair(unsigned v) -> std::uint16_t {
  return static_cast<std::uint16_t>(v | (~v & 0xFFU) << 8U);
}

constexpr unsigned open = family == "f1" ? 0xA5 : 0xAA; // read-out allowed

// A template, so that each family compiles its own kind only.
template <auto G>
void memory_tests() {
  if constexpr (memory) {
    using options            = hal::ip::option_bytes_v1<G, ram>;
    static auto const before = std::to_array<std::uint16_t>(
      {pair(open), pair(0x57), pair(0x12), pair(0x34), 0xFFFF, 0xFFFF, 0xFFFF,
       0xFFFF});
    static auto const chip = [] {
      mock::reset();
      buf                          = before;
      mock::regs[addr<"cr">()]     = options::lock;
      mock::on_store[addr<"cr">()] = [](std::uint32_t &cr) {
        if ((cr & 0x60U) == 0x60U) { // OPTER, STRT
          buf.fill(0xFFFF);
        }
      };
    };

    "read: the settings, and garbage as erased"_test = [] {
      chip();
      expect(options::read() == hal::option_settings{});
      buf = {pair(open), pair(0x02), 0,          0,
             pair(0xFE), pair(0xFF), pair(0xFF), pair(0x7F)};
      expect(options::read() ==
             hal::option_settings{.hardware_watchdog = true,
                                  .reset_in_standby  = true,
                                  .write_protected   = 0x8000'0001U});
      buf[0] = static_cast<std::uint16_t>(open); // no complement: protected
      expect(options::protection() == readout_protection::level1);
    };

    "write: unlock, erase all, all back, the protection first"_test = [] {
      chip();
      auto s              = options::read();
      s.write_protected   = options::write_bit(0) | options::write_bit(0x3F000);
      s.hardware_watchdog = true;
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(buf == std::array<std::uint16_t, 8>{
                      pair(open), pair(0x56), pair(0x12), pair(0x34),
                      pair(0xFE), 0xFFFF, 0xFFFF, pair(0x7F)});
      std::vector<std::uint32_t> const keys{0x4567'0123, 0xCDEF'89AB};
      expect(stores<"keyr">() == keys and stores<"optkeyr">() == keys);
      expect(stores<"cr">() ==
             std::vector<std::uint32_t>{0x220, 0x260, 0x210, 0x80});
    };

    "write: nothing when it is stored already"_test = [] {
      chip();
      expect(options::write(options::read(), 0 * ms).has_value());
      expect(options::protect(readout_protection::none, 0 * ms).has_value());
      expect(mock::log.empty() and buf == before);
    };

    "protect: level 1, never level 2"_test = [] {
      chip();
      expect(options::protect(readout_protection::level1, 0 * ms).has_value());
      expect(options::protection() == readout_protection::level1);
      expect(buf[0] != pair(0xCC) and buf[0] != pair(open));
      expect(buf[1] == before[1] and buf[2] == before[2]);
      if (family != "f1") {
        chip();
        buf[0] = pair(0xCC);
        expect(options::protection() == readout_protection::level1);
        expect(options::protect(readout_protection::none, 0 * ms).error() ==
               hal::Error::denied);
        expect(buf[0] == pair(0xCC) and stores<"cr">().empty());
      }
    };

    "write: the flash's errors, and locked again"_test = [] {
      chip();
      mock::regs[addr<"sr">()] = 1U; // BSY for ever
      auto s                   = options::read();
      s.reset_in_stop          = true;
      expect(options::write(s, 0 * ms).error() == hal::Error::timeout);
      expect(buf == before and stores<"cr">() == std::vector{0x80U});
      chip();
      mock::on_store[addr<"optkeyr">()] = [](std::uint32_t &) {
        mock::regs[addr<"sr">()] = 1U << 4U; // WRPRTERR
      };
      expect(options::write(s, 0 * ms).error() == hal::Error::denied);
      expect(stores<"cr">().back() == options::lock);
      chip();
      mock::on_store[addr<"cr">()] = [](std::uint32_t &cr) {
        if (cr == options::lock) {
          buf[3] = pair(0x35); // not what was written
        }
      };
      expect(options::write(s, 0 * ms).error() == hal::Error::bus);
    };
  }
}

template <auto G>
void register_tests() {
  if constexpr (not memory) {
    using options                       = hal::options<G>;
    // Read-out allowed, nothing protected, BOR off, OPTLOCK, a reserved bit.
    static constexpr std::uint32_t free = 0x6000'AAEDU | options::nwrp;
    static auto const              chip = [](std::uint32_t v) {
      mock::reset();
      mock::regs[addr<"optcr">()] = v;
      if (addr<"optcr1">() != 0 and family == "f4") {
        mock::regs[addr<"optcr1">()] = 0x0FFF'0000U;
      }
    };

    "read"_test = [] {
      chip(free);
      expect(options::read() == hal::option_settings{});
      chip(free & ~(1U << 5U | 1U << 7U | 1U << 18U));
      expect(options::read() == hal::option_settings{.hardware_watchdog = true,
                                                     .reset_in_standby  = true,
                                                     .write_protected   = 4U});
      chip((free & ~0xFF00U) | 0x3300U); // any other value
      expect(options::protection() == readout_protection::level1);
    };

    "write: keys, value, start, lock; the rest stays"_test = [] {
      chip(free);
      auto s            = options::read();
      s.write_protected = options::write_bit(0) | options::write_bit(0x20000);
      s.reset_in_stop   = true;
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(stores<"optkeyr">() ==
             std::vector<std::uint32_t>{0x0819'2A3B, 0x4C5D'6E7F});
      auto const v = free & ~(1U << 6U | 1U << 16U |
                              options::write_bit(0x20000) << 16U | 1U);
      expect(stores<"optcr">() ==
             std::vector<std::uint32_t>{v, v | 2U, v | 1U});
    };

    "write: nothing when it is stored already"_test = [] {
      chip(free);
      expect(options::write(options::read(), 0 * ms).has_value());
      expect(stores<"optcr">().empty() and stores<"optkeyr">().empty());
    };

    "protect: level 1, never level 2"_test = [] {
      chip(free);
      expect(options::protect(readout_protection::level1, 0 * ms).has_value());
      expect(options::protection() == readout_protection::level1);
      for (auto const v : stores<"optcr">()) {
        expect((v >> 8U & 0xFFU) == 0x55U);
      }
    };

    "write: refused at level 2, with SPRMOD, for a missing sector"_test = [] {
      auto const refused = [](std::uint32_t v, hal::option_settings const &s) {
        chip(v);
        expect(options::write(s, 0 * ms).error() == hal::Error::denied);
        expect(stores<"optcr">().empty());
      };
      refused((free & ~0xFF00U) | 0xCC00U, {});
      if (family == "f7") {     // no SPRMOD; two banks have other sectors
        chip(free | 1U << 31U); // IWDG_STOP, as from the factory
        expect(options::read() == hal::option_settings{});
        expect(options::write({.write_protected = 1}, 0 * ms).has_value());
        chip(free & ~(1U << 29U));
        expect(options::write({.write_protected = 1}, 0 * ms).has_value() ==
               (options::ndbank == 0));
        chip(free);
        expect(family != "f7" or options::write_bit(0x40000) ==
                                   1U << (options::line >= "f74" ? 5U : 6U));
      } else {
        refused(free | 1U << 31U, {});
      }
      refused(free, {.write_protected = 1U << 28U});
    };

    "two banks: a bit for each sector of bank 2, or for two on F7"_test = [] {
      if constexpr (options::sectors::f4_banks) {
        auto const one = free & ~(1U << 30U), two = free | 1U << 30U; // DB1M
        chip(two);
        expect(options::write_bit(0x07'FFFF) == 1U << 7U);
        expect(options::write_bit(0x08'0000) == 1U << 12U);
        expect(options::write_bit(0x0F'FFFF) == 1U << 19U);
        chip(one);
        expect(options::write_bit(0x0F'FFFF) == 1U << 11U);
        expect(options::write_bit(0x10'0000) == 1U << 12U);
        expect(options::write_bit(0x1F'FFFF) == 1U << 23U);
        hal::option_settings const s{.write_protected =
                                       1U << 23U | 1U << 12U | 1U << 11U};
        expect(options::write(s, 0 * ms).has_value());
        expect(options::read() == s);
        expect(stores<"optcr1">() == std::vector<std::uint32_t>{0x07FE'0000U});
        expect((stores<"optcr">().at(1) & 0x0FFF'0002U) == 0x07FF'0002U);
        // OPTCR1 before the start.
        auto const at = [](std::uintptr_t a, std::uint32_t v) {
          return std::ranges::find(mock::log, mock::access{a, v, true});
        };
        expect(at(addr<"optcr1">(), 0x07FE'0000U) <
               at(addr<"optcr">(), stores<"optcr">().at(1)));
      }
      if constexpr (options::ndbank != 0) {
        using whole = hal::options<G, 2048>;
        using half  = hal::options<G, 1024>;
        chip(free & ~(1U << 29U));
        expect(whole::write_bit(0x00'7FFF) == 1U);
        expect(whole::write_bit(0x0F'FFFF) == 1U << 5U);
        expect(whole::write_bit(0x10'0000) == 1U << 6U);
        expect(whole::write_bit(0x1F'FFFF) == 1U << 11U);
        expect(half::write_bit(0x08'0000) == 1U << 6U);
        expect(half::write_bit(0x0F'FFFF) == 1U << 9U);
        expect(
          whole::write({.write_protected = 1U << 11U}, 0 * ms).has_value());
        expect((stores<"optcr">().at(1) & 0x0FFF'0000U) == 0x07FF'0000U);
      }
    };

    "write: the flash's errors, and locked again"_test = [] {
      chip(free);
      mock::regs[addr<"sr">()] = 1U << 16U; // BSY for ever
      hal::option_settings const s{.reset_in_stop = true};
      expect(options::write(s, 0 * ms).error() == hal::Error::timeout);
      expect(stores<"optcr">().empty());
      chip(free);
      mock::on_store[addr<"optcr">()] = [](std::uint32_t &v) {
        if ((v & 2U) != 0) {
          mock::regs[addr<"sr">()] = 1U << 4U; // WRPERR
        }
      };
      expect(options::write(s, 0 * ms).error() == hal::Error::denied);
      expect((stores<"optcr">().back() & 3U) == 1U);
    };
  }
}
} // namespace

auto main() -> int {
  memory_tests<fl>();
  register_tests<fl>();

  "boot: the pin decides"_test = [] {
    using options = hal::options<fl>;
    expect(not options::boot_from_flash());
    expect(options::set_boot_from_flash(false, 0 * ms).has_value());
    expect(options::set_boot_from_flash(true, 0 * ms).error() ==
           hal::Error::absent);
  };
}
