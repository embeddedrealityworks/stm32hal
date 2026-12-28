#pragma once

/// @defgroup flash_v1 flash_v1
/// @ingroup ip
/// Internal flash, the two register sets: pages (KEYR/SR/CR/AR: F0, F1, F3)
/// and sectors (KEYR/SR/CR with SNB, OPTCR: F2, F4, F7). Polled, with time
/// limits on hal::clock. Code runs from the same bank, so the CPU stalls during
/// each erase and program; nothing else needs doing for that.
#include <hal/flash.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>

#include <stm32/mcu.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup flash_v1
/// @{

/// Where flash is mapped (0x08000000). Host tests pass a buffer instead.
struct mapped_flash {
  /// The first byte's address.
  static auto base() -> std::uintptr_t {
    return 0x0800'0000U;
  }
};

namespace flash_detail {
  /// The longest a block's erase and one program unit may take: above every
  /// datasheet's maximum.
  /// shortcut: the CPU waits for the flash, which it runs from; use the
  /// end-of-operation interrupt when a dual-bank part must work meanwhile.
  inline constexpr milliseconds erase_limit =
    5000 * mp_units::si::milli<mp_units::si::second>;
  inline constexpr milliseconds program_limit =
    100 * mp_units::si::milli<mp_units::si::second>;

  inline constexpr std::uint32_t key1 = 0x4567'0123U;
  inline constexpr std::uint32_t key2 = 0xCDEF'89ABU;

  /// CR, SR, KEYR, or the non-secure ones TrustZone parts use (L5, U5:
  /// NSCR; WBA: NSCR1). Same bits.
  template <auto G, stdx::ct_string R>
  constexpr auto reg = [] {
    constexpr auto ns = stdx::ct_string{"ns"} + R;
    if constexpr (detail::has_reg<"flash", ns + stdx::ct_string{"1"}, G>) {
      return ns + stdx::ct_string{"1"};
    } else if constexpr (detail::has_reg<"flash", ns, G>) {
      return ns;
    } else {
      return R;
    }
  }();

  /// Unlocks CR, unless it is unlocked already (a second key sequence would
  /// lock it until reset).
  template <auto G, std::uint32_t Lock>
  void unlock() {
    if ((detail::get_reg<"flash", reg<G, "cr">>(G) & Lock) != 0U) {
      detail::set_reg<"flash", reg<G, "keyr">>(G, key1);
      detail::set_reg<"flash", reg<G, "keyr">>(G, key2);
    }
  }

  /// Waits for BSY to clear, then reports and clears the error flags.
  template <auto G, std::uint32_t Bsy, std::uint32_t Denied, std::uint32_t Bad>
  auto wait(milliseconds timeout) -> result<> {
    auto const    expired = clock{}.deadline(timeout);
    std::uint32_t sr      = 0;
    while (((sr = detail::get_reg<"flash", reg<G, "sr">>(G)) & Bsy) != 0U) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    if ((sr & (Denied | Bad)) != 0U) {
      detail::set_reg<"flash", reg<G, "sr">>(G, Denied | Bad); // rc_w1
      return std::unexpected((sr & Denied) != 0U ? Error::denied : Error::bus);
    }
    return {};
  }

  /// The ART caches (F2, F4, F7, G4, L4, WB) may hold what was there before
  /// (RM0383 3.4.2, RM0351 3.3.7): off, reset, back as they were.
  template <auto G>
  void flush_caches() {
    constexpr std::uint32_t en  = 3U << 9;  // ICEN, DCEN
    constexpr std::uint32_t rst = 3U << 11; // ICRST, DCRST
    auto const              acr = detail::get_reg<"flash", "acr">(G);
    detail::set_reg<"flash", "acr">(G, acr & ~en);
    detail::set_reg<"flash", "acr">(G, (acr & ~en) | rst);
    detail::set_reg<"flash", "acr">(G, acr & ~rst);
  }

  /// Where a flash address is mapped, from Mem::base(): bank 2 may not follow
  /// right behind a bank 1 that is smaller than the line's largest.
  /// @tparam Size the flash size.
  /// @tparam Gap the bytes between the banks.
  template <std::uint32_t Size, std::uint32_t Gap>
  constexpr auto mapped(std::uint32_t addr) -> std::uint32_t {
    return addr >= Size / 2 ? addr + Gap : addr;
  }

  /// Whether the program in the second bank can start at 0x08000000: its stack
  /// is in RAM below ram_end, which the boot ROMs look at, and its reset
  /// handler in the first bank.
  template <typename Mem, std::uint32_t Gap = 0>
  auto startable(std::uint32_t bank, std::uint32_t ram_end) -> bool {
    std::array<std::uint32_t, 2> v{};
    std::memcpy(v.data(),
                reinterpret_cast<void const *>(Mem::base() + bank + Gap),
                sizeof(v));
    return v[0] > 0x2000'0000U and v[0] <= ram_end and (v[1] & 1U) != 0 and
           v[1] > 0x0800'0000U and v[1] < 0x0800'0000U + bank;
  }

  template <typename Mem, std::uint32_t Gap = 0>
  auto read(std::uint32_t size, std::uint32_t addr, std::span<std::byte> out)
    -> result<> {
    if (addr > size or out.size() > size - addr) {
      return std::unexpected(Error::denied);
    }
    if (auto const half = size / 2;
        Gap != 0 and addr < half and out.size() > half - addr) {
      (void) read<Mem>(size, addr, out.first(half - addr));
      out  = out.subspan(half - addr);
      addr = half;
    }
    auto const at = Gap != 0 and addr >= size / 2 ? addr + Gap : addr;
    std::memcpy(out.data(), reinterpret_cast<void const *>(Mem::base() + at),
                out.size());
    return {};
  }
} // namespace flash_detail

/// Page flash (F0, F1, F3): 1 KB pages up to 128 KB on F0/F1, 2 KB above and
/// on F3; programmed in half-words.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size (the cross file's stm32_flash_kb).
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_pages {
  static constexpr std::uint32_t size         = Kb * 1024U; ///< Bytes.
  static constexpr std::uint32_t program_size = 2;          ///< Half-words.
  /// Erase page bytes.
  static constexpr std::uint32_t page         = [] {
    constexpr std::string_view f = mcu::config::mcu_family;
    return (f == "f0" or f == "f1") and Kb <= 128 ? 1024U : 2048U;
  }();

  // SR and CR bits.
  static constexpr std::uint32_t bsy = 1U << 0, pgerr = 1U << 2,
                                 wrprterr = 1U << 4;
  static constexpr std::uint32_t pg = 1U << 0, per = 1U << 1, strt = 1U << 6,
                                 lock = 1U << 7;

  /// The page holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / page * page, page};
  }

  /// Erases the page holding addr.
  /// @return a sender; fails with Error::denied (write-protected, or past the
  /// end), Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      flash_detail::unlock<G, lock>();
      detail::set_reg<"flash", "cr">(G, per);
      detail::set_reg<"flash", "ar">(G, 0x0800'0000U +
                                          addr); // the bus address, not Mem's
      detail::set_reg<"flash", "cr">(G, per | strt);
      auto const r =
        flash_detail::wait<G, bsy, wrprterr, pgerr>(flash_detail::erase_limit);
      detail::set_reg<"flash", "cr">(G, lock);
      return r;
    });
  }

  /// Programs half-words into erased flash.
  /// @return a sender; fails with Error::denied (protected, misaligned, past
  /// the end), Error::bus (not erased), Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % 2 != 0 or in.size() % 2 != 0 or addr > size or
          in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      flash_detail::unlock<G, lock>();
      detail::set_reg<"flash", "cr">(G, pg);
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += 2) {
        auto const v = static_cast<std::uint16_t>(
          std::to_integer<unsigned>(in[i]) |
          std::to_integer<unsigned>(in[i + 1]) << 8U);
        *reinterpret_cast<std::uint16_t volatile *>(Mem::base() + addr + i) = v;
        r = flash_detail::wait<G, bsy, wrprterr, pgerr>(
          flash_detail::program_limit);
      }
      detail::set_reg<"flash", "cr">(G, lock);
      return r;
    });
  }

  /// Reads flash as memory.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return result_of([addr, out]() -> result<> {
      return flash_detail::read<Mem>(size, addr, out);
    });
  }
};

/// Sector flash (F2, F4, F7): 4 x 16 KB, 64 KB, then 128 KB sectors; twice that
/// on F74x to F77x. Programmed in words (PSIZE x32: VDD 2.7-3.6 V).
///
/// Two banks start over with the small sectors in bank 2, and code in one runs
/// on while the other is erased: F42x, F43x, F469 and F479 with 2 MB, or with
/// 1 MB and the option bit DB1M set; F76x and F77x with nDBANK cleared, which
/// also makes their sectors the smaller ones. Both option bits are looked at
/// when erasing.
///
/// The 2 MB parts can swap their banks (hal::options::swap_banks()): the
/// running program's is then always the first, and its addresses stay. The
/// sectors' numbers belong to the banks, so erase() looks at which is first.
/// shortcut: not on 1 MB parts, where the manuals don't say where the other
/// bank is after a swap; erase() is refused there when a swap may be on.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size (the cross file's stm32_flash_kb): the chip's
/// whole, as F7's bank 2 starts in the middle.
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_sectors {
  /// The first four sectors' size, F7 in one bank.
  static constexpr std::uint32_t small = [] {
    constexpr std::string_view l = mcu::config::mcu_line;
    return l.starts_with("f7") and l[2] >= '4' ? 0x8000U : 0x4000U;
  }();
  /// F42x, F43x, F469, F479: OPTCR1 has bank 2's write protection.
  static constexpr bool f4_banks = [] {
    constexpr std::string_view l = mcu::config::mcu_line;
    return l.starts_with("f4") and detail::has_reg<"flash", "optcr1", G>;
  }();
  /// F76x, F77x.
  static constexpr bool f7_banks = [] {
    constexpr std::string_view l = mcu::config::mcu_line;
    return l.starts_with("f76") or l.starts_with("f77");
  }();
  /// Its banks can be swapped.
  static constexpr bool swaps = (f4_banks or f7_banks) and Kb == 2048;
  static_assert(
    Kb <=
      [] {
        constexpr std::string_view l = mcu::config::mcu_line;
        return f4_banks                     ? 2048U
               : l == "f413" or l == "f423" ? 1536U
                                            : small / 16;
      }(),
    "hal: more flash than this part has");
  static constexpr std::uint32_t size         = Kb * 1024U; ///< Bytes.
  static constexpr std::uint32_t program_size = 4;          ///< Words.

  // SR and CR bits.
  static constexpr std::uint32_t operr = 1U << 1, wrperr = 1U << 4,
                                 pgaerr = 1U << 5, pgperr = 1U << 6,
                                 pgserr = 1U << 7, bsy = 1U << 16;
  static constexpr std::uint32_t pg = 1U << 0, ser = 1U << 1, psize32 = 2U << 8,
                                 strt = 1U << 16, lock = 1U << 31;
  // OPTCR bits.
  static constexpr std::uint32_t bfb2 = 1U << 4, ndboot = 1U << 28,
                                 ndbank = 1U << 29, db1m = 1U << 30;
  static constexpr std::uint32_t bad = operr | pgaerr | pgperr | pgserr;

  /// How the flash is cut up.
  struct layout {
    std::uint32_t small; ///< The first four sectors' size.
    std::uint32_t bank;  ///< Where bank 2 starts; one bank: past the end.
  };

  /// The layout with the option bytes as from the factory.
  static constexpr layout shipped{small, f4_banks ? 0x10'0000U : ~0U};

  /// The chip's layout, from its option bytes.
  static auto current() -> layout {
    if constexpr (f7_banks) {
      if ((detail::get_reg<"flash", "optcr">(G) & ndbank) == 0) {
        return {0x4000, size / 2};
      }
    } else if constexpr (f4_banks and Kb <= 1024) {
      if ((detail::get_reg<"flash", "optcr">(G) & db1m) != 0) {
        return {small, 0x80000};
      }
    }
    return shipped;
  }

  /// The sector holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    auto const l    = current();
    auto const from = addr < l.bank ? 0U : l.bank;
    auto const at   = addr - from;
    if (at < 4 * l.small) {
      return {from + at / l.small * l.small, l.small};
    }
    if (at < 8 * l.small) {
      return {from + 4 * l.small, 4 * l.small};
    }
    return {from + at / (8 * l.small) * (8 * l.small), 8 * l.small};
  }

  /// SNB for addr: the number in its bank, and bit 4 for bank 2.
  static constexpr auto sector(std::uint32_t addr, layout l = shipped)
    -> std::uint32_t {
    auto const at = addr < l.bank ? addr : addr - l.bank;
    return (addr < l.bank ? 0U : 0x10U) + (at < 4 * l.small ? at / l.small
                                           : at < 8 * l.small
                                             ? 4U
                                             : 4U + at / (8 * l.small));
  }

  /// Bank 2 is mapped first: SYSCFG's FB_MODE, which the boot ROM sets.
  static auto swapped() -> bool {
    if constexpr (f4_banks or f7_banks) {
      enable_clock<mcu::exticr>();
      return [](auto syscfg) {
        return detail::get<"syscfg", "memrm", "fb_mode">(syscfg) != 0;
      }(mcu::exticr);
    } else {
      return false;
    }
  }

  /// Where addr is when the banks are not swapped, as sector() wants it.
  static auto unswapped(std::uint32_t addr, layout l) -> std::uint32_t {
    return l.bank != ~0U and swapped() ? addr ^ l.bank : addr;
  }

  /// Erases the sector holding addr (up to 2 s for 128 KB).
  /// @return a sender; fails with Error::denied (write-protected, past the
  /// end, or a 1 MB part's banks may be swapped), Error::bus, Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      auto const l = current();
      if (not swaps and l.bank < size and may_swap()) {
        return std::unexpected(Error::denied);
      }
      flash_detail::unlock<G, lock>();
      auto const cr = ser | (sector(unswapped(addr, l), l) << 3U) | psize32;
      detail::set_reg<"flash", "cr">(G, cr);
      detail::set_reg<"flash", "cr">(G, cr | strt);
      auto const r =
        flash_detail::wait<G, bsy, wrperr, bad>(flash_detail::erase_limit);
      detail::set_reg<"flash", "cr">(G, lock);
      flash_detail::flush_caches<G>();
      return r;
    });
  }

  /// Programs words into erased flash.
  /// @return a sender; fails with Error::denied (protected, misaligned, past
  /// the end), Error::bus, Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % 4 != 0 or in.size() % 4 != 0 or addr > size or
          in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      flash_detail::unlock<G, lock>();
      detail::set_reg<"flash", "cr">(G, pg | psize32);
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += 4) {
        std::uint32_t v = 0;
        std::memcpy(&v, in.data() + i, 4);
        *reinterpret_cast<std::uint32_t volatile *>(Mem::base() + addr + i) = v;
        r =
          flash_detail::wait<G, bsy, wrperr, bad>(flash_detail::program_limit);
      }
      detail::set_reg<"flash", "cr">(G, lock);
      flash_detail::flush_caches<G>();
      return r;
    });
  }

  /// Reads flash as memory.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return result_of([addr, out]() -> result<> {
      return flash_detail::read<Mem>(size, addr, out);
    });
  }

  /// Booting from bank 2 is on (F4 BFB2, F7 nDBOOT 0), which may map bank 2
  /// first.
  static auto may_swap() -> bool {
    auto const v = detail::get_reg<"flash", "optcr">(G);
    return f7_banks ? (v & ndboot) == 0 : (v & bfb2) != 0;
  }
};

/// @}
} // namespace erworks::hal::ip
