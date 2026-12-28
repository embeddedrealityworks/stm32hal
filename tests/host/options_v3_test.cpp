// The option bytes of G, H and L on mock registers: OPTR and page ranges (G0,
// G4, L4, L5), a RAM buffer of words (L0, L1), _CUR and _PRG pairs (H5, H7).
#include <hal/platform/flash.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <string_view>
#include <utility>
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
constexpr std::string_view family = mcu::config::mcu_family,
                           line   = mcu::config::mcu_line;
constexpr bool             optr =
  family == "g0" or family == "g4" or family == "l4" or family == "l5";
constexpr bool pecr = family == "l0" or family == "l1";
constexpr bool h5   = family == "h5";

template <auto G, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "flash", R>;
}

template <auto G, stdx::ct_string R>
auto now() -> std::uint32_t & {
  return mock::regs[addr<G, R>()];
}

template <auto G, stdx::ct_string R>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == addr<G, R>()) {
      v.push_back(a.value);
    }
  }
  return v;
}

using values = std::vector<std::uint32_t>;

// 512 KB: 16 KB units, 16 for each bank of the dual-bank parts. 64 KB where the
// registers have one bank only: 2 KB units. L4+ has 4 KB pages, the others 2
// KB.
template <auto G>
void optr_tests() {
  if constexpr (optr) {
    static constexpr std::uint32_t kb =
      d::has_reg<"flash", "wrp2ar", G> ? 512 : 64;
    using options = hal::options<G, kb>;
    static_assert(hal::option_bytes<options>);
    static_assert(options::write_unit == kb * 32);
    static constexpr bool     dual = options::dual;
    static constexpr unsigned n    = options::unit_pages;
    static_assert(n * options::flash_type::page == kb * 32);
    // As from the factory, both kinds of dual-bank bit set.
    static constexpr std::uint32_t free = family == "g0"   ? 0xFFFF'FEAA
                                          : family == "l5" ? 0x7FEF'F8AA
                                                           : 0xFFEF'F8AA;
    static constexpr std::uint32_t none = 0xFF00'FFFF; // first FF, last 00
    static constexpr auto          cr   = options::cr;
    static constexpr auto          sr   = options::sr;
    // First page and last page, in a WRPxxR with every reserved bit set.
    static constexpr auto range = [](std::uint32_t first, std::uint32_t last) {
      return 0xFF00'FF00U | first | last << 16U;
    };
    static auto const chip = [](std::uint32_t v = free) {
      mock::reset();
      hal::ip::flash_detail::swap_in_force<G>.reset();
      now<G, "optr">()   = v;
      now<G, "wrp1ar">() = now<G, "wrp1br">() = none;
      if constexpr (dual) {
        now<G, "wrp2ar">() = now<G, "wrp2br">() = none;
      }
      now<G, cr>() = 3U << 30U;
      now<G, sr>() = 1U << 15U; // OPTVERR, as a new chip has it
      mock::on_store[addr<G, sr>()] = [](std::uint32_t &x) {
        x = 0;
      };
    };

    "optr: read"_test = [] {
      chip();
      expect(options::write_bit(options::write_unit) == 2U);
      expect(options::write_bit(kb * 1024 - 1) == 1U << 31);
      expect(options::read() == hal::option_settings{});
      std::uint32_t const stop = family == "g0" ? 13 : 12;
      chip((free & ~(1U << 16U | 1U << stop | 1U << (stop + 1) | 0xFFU)) |
           0x11U);
      expect(options::read() ==
             hal::option_settings{.protection = readout_protection::level1,
                                  .hardware_watchdog = true,
                                  .reset_in_stop     = true,
                                  .reset_in_standby  = true});
    };

    "optr: write a range, in order"_test = [] {
      chip();
      auto s             = options::read();
      s.write_protected  = 3;
      s.reset_in_standby = true;
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(now<G, "wrp1ar">() == (2 * n - 1) << 16U);
      expect(now<G, "wrp1br">() == options::bank_units * n - 1); // none
      expect(stores<G, "optkeyr">() == values{0x0819'2A3B, 0x4C5D'6E7F});
      expect(now<G, "optr">() == (free & ~(1U << (family == "g0" ? 14 : 13))));
      expect(stores<G, cr>() == values{1U << 17U, 3U << 30U});
      bool started = false; // all is in place when it starts
      for (auto const &a : mock::log) {
        started = started or (a.store and a.address == addr<G, cr>());
        expect(not(started and a.store and
                   (a.address == addr<G, "optr">() or
                    a.address == addr<G, "wrp1ar">())));
      }
    };

    "optr: two ranges a bank, no more"_test = [] {
      chip();
      hal::option_settings s{.write_protected = dual ? 0x8003'0101U : 0x0101U};
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(now<G, "wrp1br">() == (8 * n | (9 * n - 1) << 16U));
      chip();
      s.write_protected = 1U << (options::bank_units - 1); // bank 1's last
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      auto const last = options::bank_units * n - 1;
      expect(now<G, "wrp1ar">() == (last - n + 1 | last << 16U));
      chip();
      s.write_protected = 0x15U;
      expect(options::write(s, 0 * ms).error() == hal::Error::denied);
      expect(stores<G, "optr">().empty() and stores<G, cr>().empty());
    };

    "optr: a range that is not whole units stays"_test = [] {
      chip();
      now<G, "wrp1ar">() = range(1, 1);
      auto s             = options::read();
      expect(s.write_protected ==
             options::write_bit(options::flash_type::page)); // page 1
      s.reset_in_stop = true;
      expect(options::write(s, 0 * ms).has_value());
      expect(now<G, "wrp1ar">() == range(1, 1) and
             stores<G, "wrp1ar">().empty());
      s.write_protected = 0;
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read().write_protected == 0U);
    };

    "optr: nothing when it is stored, or at level 2"_test = [] {
      chip();
      expect(options::write(options::read(), 0 * ms).has_value());
      expect(stores<G, cr>().empty());
      chip((free & ~0xFFU) | 0xCCU);
      expect(options::write({}, 0 * ms).error() == hal::Error::denied);
      expect(
        options::set_boot_from_flash(not options::boot_from_flash(), 0 * ms)
          .has_value() == false);
      expect(stores<G, "optr">().empty());
    };

    "optr: level 1, never 2"_test = [] {
      chip();
      expect(options::protect(readout_protection::level1, 0 * ms).has_value());
      expect(options::protection() == readout_protection::level1);
      expect(stores<G, "optr">() == values{(free & ~0xFFU) | 0xBBU});
    };

    "optr: one bank by its option byte: no write protection"_test = [] {
      if (dual) {
        chip(free & ~(3U << 21U));
        expect(options::write({.write_protected = 1}, 0 * ms).error() ==
               hal::Error::denied);
        expect(options::write({.reset_in_stop = true}, 0 * ms).has_value());
      }
    };

    "optr: errors, and locked again"_test = [] {
      chip();
      mock::on_store[addr<G, cr>()] = [](std::uint32_t &v) {
        if ((v & 1U << 17U) != 0) {
          now<G, sr>() = 1U << 4U; // WRPERR
        }
      };
      hal::option_settings const s{.reset_in_stop = true};
      expect(options::write(s, 0 * ms).error() == hal::Error::denied);
      expect(stores<G, cr>().back() == 3U << 30U);
      chip();
      mock::on_store.clear();
      now<G, sr>()                  = 1U << 16U;
      mock::on_store[addr<G, sr>()] = [](std::uint32_t &x) {
        x = 1U << 16U;
      };
      expect(options::write(s, 0 * ms).error() == hal::Error::timeout);
      expect(stores<G, "optr">().empty());
    };

    "optr: boot"_test = [] {
      chip();
      // G0 leaves the factory with the option byte in charge, the others with
      // the pin.
      if (not options::has_boot) {
        expect(not options::boot_from_flash());
        expect(options::set_boot_from_flash(true, 0 * ms).error() ==
               hal::Error::absent);
        return;
      }
      expect(options::boot_from_flash() == (family == "g0"));
      expect(options::set_boot_from_flash(false, 0 * ms).has_value());
      expect(not options::boot_from_flash());
      expect(options::set_boot_from_flash(true, 0 * ms).has_value());
      expect(options::boot_from_flash());
      std::uint32_t const bit = family == "g0" ? 24 : 26;
      expect((now<G, "optr">() >> bit & 1U) == (family == "g0" ? 1U : 0U));
      expect((now<G, "optr">() | 1U << bit) == (free | 1U << bit));
    };
  }
}

// A flash whose second bank has a program, but for what a test changes.
alignas(4) std::array<std::uint32_t, 512 * 1024> chip2{};

struct ram2 {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(chip2.data());
  }
};

template <typename Options>
void images(auto const &chip) {
  static constexpr std::size_t half = Options::flash_type::size / 8;
  chip();
  chip2.fill(~0U);
  chip2[half]     = 0x2000'8000;
  chip2[half + 1] = 0x0800'01C1;
}

// One program after the other that must not be started.
template <typename Options>
void bad_images(auto const &chip, auto const &untouched) {
  static constexpr std::size_t half = Options::flash_type::size / 8;
  for (auto const &[stack, reset] : {
         std::pair{         ~0U,                                                            ~0U},
         std::pair{          0U,                                                   0x0800'01C1U},
         std::pair{0x2000'8000U,                                                   0x0800'01C0U}, // not Thumb
         std::pair{0x2000'8000U, // linked for the second bank
 0x0800'01C1U + Options::flash_type::size / 2                  }
  }) {
    images<Options>(chip);
    chip2[half]     = stack;
    chip2[half + 1] = reset;
    expect(Options::swap_banks(0 * ms).error() == hal::Error::denied);
    expect(untouched());
  }
}

template <auto G>
void optr_swap_tests() {
  if constexpr (optr) {
    static constexpr std::uint32_t kb = line == "l4r5"           ? 2048
                                        : line.starts_with("l4") ? 1024
                                        : d::has_reg<"flash", "wrp2ar", G> ? 512
                                                                           : 64;
    using options                     = hal::options<G, kb, ram2>;
    static constexpr bool g0          = family == "g0";
    static constexpr bool fb          = family == "g4" or family == "l4";
    static_assert(options::flash_type::swaps ==
                  (line == "g0b1" or line == "g474" or line == "l476" or
                   line == "l496" or line == "l4r5" or line == "l552"));
    if constexpr (options::flash_type::swaps) {
      static constexpr std::uint32_t bit   = 1U << 20U;
      static constexpr std::uint32_t bank1 = 0xFFEF'F8AAU | (g0 ? bit : 0U);
      static constexpr std::uint32_t bank2 = bank1 ^ bit;
      static auto const              start = [](std::uint32_t v, bool swapped) {
        mock::reset();
        hal::ip::flash_detail::swap_in_force<G>.reset(); // RAM after a reset
        now<G, "optr">()                       = v;
        now<G, options::cr>()                  = 3U << 30U;
        mock::on_store[addr<G, options::sr>()] = [](std::uint32_t &x) {
          x = 0;
        };
        if (fb) {
          mock::regs[0x4001'0000] = swapped ? 0x100U : 0U; // SYSCFG MEMRMP
        }
      };

      "optr: swap the banks, and back"_test = [] {
        images<options>([] {
          start(bank1, false);
        });
        expect(not options::flash_type::swapped());
        expect(options::swap_banks(0 * ms).has_value());
        expect(stores<G, "optr">() == values{bank2});
        expect(stores<G, options::cr>() == values{1U << 17U, 3U << 30U});
        // Not before the reset, and asked again it stays so.
        expect(not options::flash_type::swapped());
        expect(options::write_bit(0) == 1U);
        expect(options::swap_banks(0 * ms).has_value());
        expect(stores<G, "optr">() == values{bank2});

        images<options>([] {
          start(bank2, true);
        });
        expect(options::flash_type::swapped());
        constexpr unsigned units = kb * 1024 / options::write_unit;
        expect(options::write_bit(0) == 1U << units / 2);
        expect(options::write_bit(kb * 512) == 1U);
        expect(options::swap_banks(0 * ms).has_value());
        expect(stores<G, "optr">() == values{bank1});
      };

      "optr: no swap"_test = [] {
        auto const untouched = [] {
          return stores<G, "optr">().empty();
        };
        bad_images<options>(
          [] {
            start(bank1, false);
          },
          untouched);
        images<options>([] {
          start((bank1 & ~0xFFU) | 0xCCU, false);
        });
        expect(options::swap_banks(0 * ms).error() == hal::Error::denied);
        expect(untouched());
        if (options::dual_bit != 0 and not g0) { // one bank
          images<options>([] {
            start(bank1 & ~options::dual_bit, false);
          });
          expect(options::swap_banks(0 * ms).error() == hal::Error::denied);
          expect(untouched());
        }
      };
    }
  }
}

template <auto G>
void pair_swap_tests() {
  if constexpr (not optr and not pecr) {
    static constexpr std::uint32_t kb = line == "h503"   ? 128
                                        : line == "h723" ? 1024
                                                         : 2048;
    using options                     = hal::options<G, kb, ram2>;
    static_assert(options::flash_type::swaps ==
                  (h5 or line == "h743" or line == "h7a3"));
    if constexpr (options::flash_type::swaps) {
      static constexpr auto          cur   = options::template reg<"optsr_cur">;
      static constexpr std::uint32_t free  = h5 ? 0x0030'EDD8U : 0x0006'AAD0U;
      static constexpr std::uint32_t bit   = 1U << 31U;
      static auto const              start = [](bool swapped) {
        mock::reset();
        now<G, cur>()                      = free | (swapped ? bit : 0U);
        now<G, "optcr">()                  = (swapped ? bit : 0U) | 1U;
        mock::on_store[addr<G, "optcr">()] = [](std::uint32_t &x) {
          if ((x & 2U) != 0) {
            now<G, cur>()  = now<G, "optsr_prg">();
            x             &= ~2U;
          }
        };
      };

      "pair: swap the banks, and back"_test = [] {
        images<options>([] {
          start(false);
        });
        expect(options::swap_banks(0 * ms).has_value());
        expect(now<G, cur>() == (free | bit));
        expect(not options::flash_type::swapped()); // before the reset
        auto const n = mock::log.size();
        expect(options::swap_banks(0 * ms).has_value()); // stored already
        for (auto i = n; i < mock::log.size(); ++i) {
          expect(not mock::log[i].store);
        }

        images<options>([] {
          start(true);
        });
        constexpr unsigned units = kb * 1024 / options::write_unit;
        expect(options::write_bit(0) == (h5 ? 1U << units / 2 : 1U));
        expect(options::swap_banks(0 * ms).has_value());
        expect(now<G, cur>() == free);
      };

      "pair: the other bank of 1 MB is behind the gap"_test = [] {
        if constexpr (not h5) {
          using small = hal::options<G, 1024, ram2>;
          images<options>([] {
            start(false);
          }); // at 0x100000
          expect(small::swap_banks(0 * ms).has_value());
          images<small>([] {
            start(false);
          }); // at 0x80000
          expect(small::swap_banks(0 * ms).error() == hal::Error::denied);
        }
      };

      "pair: no swap"_test = [] {
        bad_images<options>(
          [] {
            start(false);
          },
          [] {
            return stores<G, "optsr_prg">().empty();
          });
        images<options>([] {
          start(false);
        });
        mock::on_store[addr<G, "optcr">()] = [](std::uint32_t &x) {
          x &= ~2U; // H5 with the boot address locked: nothing, and no error
        };
        expect(options::swap_banks(0 * ms).error() == hal::Error::denied);
      };
    }
  }
}

alignas(4) std::array<std::uint32_t, 6> buf{};

struct ram {
  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(buf.data());
  }
};

constexpr auto word(std::uint32_t v) -> std::uint32_t {
  return v | (~v & 0xFFFFU) << 16U;
}

// 64 KB: 16 sectors in one word. 192 KB: 8 KB units, 48 sectors in three.
template <auto G>
void pecr_tests() {
  if constexpr (pecr) {
    using options = hal::ip::option_bytes_v4<G, 64, ram>;
    using large   = hal::ip::option_bytes_v4<G, 192, ram>;
    static_assert(hal::option_bytes<hal::options<G, 64>>);
    static_assert(options::write_unit == 4096 and large::write_unit == 8192);
    static constexpr std::uint32_t user = family == "l0" ? 0x8070 : 0x00F8;
    static constexpr std::array    factory{word(0xAA), word(user), word(0),
                                           word(0),    word(0),    word(0)};
    static auto const              chip = [] {
      mock::reset();
      buf                             = factory;
      now<G, "pecr">()                = 7;
      mock::on_store[addr<G, "sr">()] = [](std::uint32_t &x) {
        x = 0;
      };
    };

    "pecr: read, and a spoilt word as the chip takes it"_test = [] {
      chip();
      expect(options::read() == hal::option_settings{});
      buf[0] = word(0x00);
      buf[1] = word(user & ~0x70U);
      buf[2] = word(0x8001);
      expect(options::read() ==
             hal::option_settings{.protection = readout_protection::level1,
                                  .hardware_watchdog = true,
                                  .reset_in_stop     = true,
                                  .reset_in_standby  = true,
                                  .write_protected   = 0x8001});
      chip();
      buf[0] = 0xAA;
      buf[1] = 0;
      expect(options::read() ==
             hal::option_settings{.protection = readout_protection::level1});
    };

    "pecr: only what changes is written, unlocked"_test = [] {
      chip();
      auto s              = options::read();
      s.write_protected   = options::write_bit(0x1000);
      s.hardware_watchdog = true;
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(buf == std::array{word(0xAA), word(user & ~0x10U), word(2),
                               word(0), word(0), word(0)});
      expect(stores<G, "pekeyr">() == values{0x89AB'CDEF, 0x0203'0405});
      expect(stores<G, "optkeyr">() == values{0xFBEA'D9C8, 0x2425'2627});
      expect(stores<G, "pecr">() == values{5});
    };

    "pecr: more than 32 sectors"_test = [] {
      chip();
      expect(large::write({.write_protected = 1U << 23U | 1U << 8U}, 0 * ms)
               .has_value());
      expect(buf[2] == word(0) and buf[3] == word(3) and
             buf[4] == word(0xC000));
      expect(large::write({.write_protected = 1U << 24U}, 0 * ms).error() ==
             hal::Error::denied);
    };

    "pecr: protect; refused at level 2 and with SPRMOD"_test = [] {
      chip();
      expect(options::protect(readout_protection::level1, 0 * ms).has_value());
      expect(buf[0] == word(0xBB));
      for (std::uint32_t const v : {0xCCU, 0x1AAU}) {
        chip();
        buf[0] = word(v);
        expect(options::write({.reset_in_stop = true}, 0 * ms).error() ==
               hal::Error::denied);
        expect(buf[1] == factory[1] and stores<G, "optkeyr">().empty());
      }
    };

    "pecr: errors, and locked again"_test = [] {
      chip();
      mock::on_store[addr<G, "optkeyr">()] = [](std::uint32_t &) {
        now<G, "sr">() = 1U << 8U; // WRPERR
      };
      expect(options::write({.reset_in_stop = true}, 0 * ms).error() ==
             hal::Error::denied);
      expect(stores<G, "pecr">() == values{5});
      expect(options::set_boot_from_flash(true, 0 * ms).error() ==
             hal::Error::absent);
    };
  }
}

template <auto G>
void pair_tests() {
  if constexpr (not optr and not pecr) {
    static constexpr std::uint32_t kb = line == "h503" ? 128 : 1024;
    using options                     = hal::options<G, kb>;
    static_assert(hal::option_bytes<options>);
    static constexpr auto cur = options::template reg<"optsr_cur">;
    static constexpr auto prg = stdx::ct_string{"optsr_prg"};
    static constexpr auto w1  = options::template wrp<0, "cur">;
    static constexpr auto p1  = options::template wrp<0, "prg">;
    static constexpr auto wn =
      options::template wrp<std::tuple_size_v<typename options::masks> - 1,
                            "cur">;
    static constexpr auto pn =
      options::template wrp<std::tuple_size_v<typename options::masks> - 1,
                            "prg">;
    static constexpr std::uint32_t free = h5 ? 0x0030'EDD8U : 0x1006'AAD0U;
    static constexpr std::uint32_t wdg = 1U << (h5 ? 3 : 4), stop = 1U << 6,
                                   stdby = 1U << 7;
    static auto const              chip  = [](std::uint32_t v = free) {
      mock::reset();
      now<G, cur>() = v;
      now<G, w1>() = now<G, wn>()        = 0xFFFF'FFFFU;
      now<G, "optcr">()                  = 1U << 31U | 1U; // swapped, locked
      mock::on_store[addr<G, "optcr">()] = [](std::uint32_t &x) {
        if ((x & 2U) != 0) {
          now<G, cur>()  = now<G, prg>() | (h5 ? 0U : 1U << 28U);
          now<G, w1>()   = now<G, p1>();
          now<G, wn>()   = now<G, pn>();
          x             &= ~2U;
        }
      };
    };

    "pair: read"_test = [] {
      chip();
      expect(options::read() == hal::option_settings{});
      chip((free & ~(wdg | stop | stdby | 0xFF00U)) | (h5 ? 0x7200U : 0x1100U));
      expect(options::read() ==
             hal::option_settings{.protection = readout_protection::level1,
                                  .hardware_watchdog = true,
                                  .reset_in_stop     = true,
                                  .reset_in_standby  = true});
    };

    "pair: write, start, lock; SWAP_BANK stays"_test = [] {
      chip();
      auto s          = options::read();
      s.reset_in_stop = true;
      s.write_protected =
        options::write_bit(0) | options::write_bit(kb * 1024 - 1);
      expect(options::write(s, 0 * ms).has_value());
      expect(options::read() == s);
      expect(stores<G, "optkeyr">() == values{0x0819'2A3B, 0x4C5D'6E7F});
      // PERSO_OK is a flag.
      expect(now<G, prg>() == (free & ~stop & (h5 ? ~0U : ~(1U << 28U))));
      auto const optcr = stores<G, "optcr">();
      expect(optcr == values{1U << 31U, 1U << 31U | 1U} or
             optcr == values{1U << 31U | 2U, 1U << 31U | 1U});
      // The first and the last sector (group) of the flash.
      if (options::write_unit == options::group) {
        // The banks are swapped here: H5's registers stay with them.
        auto const top = 1U << ((options::bank_groups - 1) % 32);
        expect((now<G, w1>() & (h5 ? top : 1U)) == 0);
        expect((now<G, wn>() & (h5 ? 1U : top)) == 0);
      }
    };

    "pair: refused and failed"_test = [] {
      chip((free & ~0xFF00U) | 0xCC00U);
      if (not h5) {
        expect(options::write({.reset_in_stop = true}, 0 * ms).error() ==
               hal::Error::denied);
      }
      expect(stores<G, "optcr">().empty());
      chip();
      auto const r = options::protect(readout_protection::level1, 0 * ms);
      if (h5) { // the product state is not ours
        expect(r.error() == hal::Error::absent and stores<G, prg>().empty());
      } else {
        expect(r.has_value() and (now<G, prg>() >> 8U & 0xFFU) == 0xBBU);
      }
      chip();
      if constexpr (h5) {
        mock::on_store[addr<G, "optcr">()] = [](std::uint32_t &x) {
          now<G, "nssr">() = (x & 2U) != 0 ? 1U << 23U : 0U;
        };
      } else {
        mock::on_store[addr<G, "optcr">()] = [](std::uint32_t &x) {
          now<G, cur>() = free | ((x & 2U) != 0 ? 1U << 30U : 0U);
        };
      }
      expect(options::write({.reset_in_stop = true}, 0 * ms).error() ==
             hal::Error::denied);
      expect((stores<G, "optcr">().back() & 3U) == 1U);
      chip(h5 ? free : free | 1U);
      if constexpr (h5) {
        now<G, "nssr">() = 1;
      }
      expect(options::write({.reset_in_stop = true}, 0 * ms).error() ==
             hal::Error::timeout);
      expect(stores<G, prg>().empty());
    };
  }
}

// Which register and bit a sector has.
template <auto G>
void map_tests() {
  if constexpr (not optr and not pecr) {
    "pair: sectors of a 2 MB flash"_test = [] {
      using options              = hal::options<G, line == "h503" ? 128 : 2048>;
      constexpr auto expect_unit = [](std::uint32_t unit, unsigned banks) {
        expect(options::write_unit == unit and options::banks == banks);
      };
      if (line == "h743") {
        expect_unit(0x20000, 2);
      } else if (line == "h503") {
        expect_unit(0x2000, 2);
      } else if (line == "h563" or line == "h7a3") {
        expect_unit(0x10000, 2);
      }
    };
  }
}
} // namespace

auto main() -> int {
  optr_tests<fl>();
  optr_swap_tests<fl>();
  pecr_tests<fl>();
  pair_tests<fl>();
  pair_swap_tests<fl>();
  map_tests<fl>();
}
