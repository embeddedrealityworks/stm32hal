#pragma once

/// @defgroup options_v3 options_v3
/// @ingroup ip
/// Option bytes behind registers: OPTR and page ranges (G0, G4, L4, L5), the
/// words that PECR unlocks (L0, L1), and pairs of a current and a programmed
/// register (H5, H7).
///
/// As in options_v1, what can never be undone is not written: level 2 of the
/// read-out protection, and H5's product states.
#include <hal/platform/ip/flash_v2.hpp>
#include <hal/platform/ip/flash_v3.hpp>
#include <hal/platform/ip/flash_v4.hpp>
#include <hal/platform/ip/options_v1.hpp>

#include <stm32/mcu.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup options_v3
/// @{

/// @cond INTERNAL
namespace options_detail {
  inline constexpr std::uint32_t key1 = 0x0819'2A3BU, key2 = 0x4C5D'6E7FU;
  inline constexpr std::uint32_t level0 = 0xAA, level1 = 0xBB, level2 = 0xCC;

  /// Where the three switches are; each is on when its bit is 0.
  struct switches {
    std::uint32_t wdg_sw, nrst_stop, nrst_stdby;

    [[nodiscard]] constexpr auto all() const -> std::uint32_t {
      return wdg_sw | nrst_stop | nrst_stdby;
    }

    constexpr void read(std::uint32_t v, option_settings &s) const {
      s.hardware_watchdog = (v & wdg_sw) == 0;
      s.reset_in_stop     = (v & nrst_stop) == 0;
      s.reset_in_standby  = (v & nrst_stdby) == 0;
    }

    [[nodiscard]] constexpr auto bits(option_settings const &s) const
      -> std::uint32_t {
      return (s.hardware_watchdog ? 0U : wdg_sw) |
             (s.reset_in_stop ? 0U : nrst_stop) |
             (s.reset_in_standby ? 0U : nrst_stdby);
    }
  };

  constexpr auto protection_of(std::uint32_t rdp) -> readout_protection {
    return rdp == level0 ? readout_protection::none
                         : readout_protection::level1;
  }

  /// The byte for p: the old one where that is p already.
  constexpr auto rdp_for(readout_protection p, std::uint32_t old)
    -> std::uint32_t {
    return p == protection_of(old)         ? old
           : p == readout_protection::none ? level0
                                           : level1;
  }

  /// Bytes for each bit of write_protected: a 32nd of the flash, at least
  /// Least.
  template <std::uint32_t Kb, std::uint32_t Least>
  constexpr std::uint32_t unit = [] {
    static_assert(Kb != 0, "hal: these option bytes need the flash size: "
                           "hal::options<mcu::flash, kb>");
    return std::max(Least, std::bit_ceil(Kb * 1024U / 32U));
  }();

  /// The bits that stand for flash.
  template <std::uint32_t Kb, std::uint32_t Unit>
  constexpr std::uint32_t units =
    Kb * 1024U / Unit >= 32 ? ~0U : (1U << (Kb * 1024U / Unit)) - 1U;
} // namespace options_detail

/// @endcond

/// Option bytes in OPTR and the WRPxxR page ranges (G0, G4, L4, L5).
///
/// There are two ranges for each bank, so write_protected takes at most two
/// runs of ones in each half of a dual-bank flash. A range that covers a unit
/// in part reads as the whole unit, and stays as it is until write_protected
/// changes.
///
/// shortcut: a flash set to one bank by its option bytes where flash_dwords
/// takes two: write_protected reads wrong and is not changed; see there.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size.
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct option_bytes_v3 : options_base<option_bytes_v3<G, Kb, Mem>> {
  /// Bytes for each bit of write_protected.
  static constexpr std::uint32_t write_unit =
    options_detail::unit<Kb, flash_dwords<G, Kb == 0 ? 1 : Kb>::page>;

  /// write_protected's bit for a flash address, counted from 0. It goes with
  /// the bank, so where banks can be swapped this looks at which is first, and
  /// not at compile time.
  static constexpr auto write_bit(std::uint32_t addr) -> std::uint32_t {
    if constexpr (flash_type::swaps) {
      addr = flash_type::unswapped(addr);
    }
    return 1U << addr / write_unit;
  }

  /// @cond INTERNAL
  static constexpr std::string_view family = mcu::config::mcu_family,
                                    line   = mcu::config::mcu_line;
  static constexpr bool             g0 = family == "g0", l5 = family == "l5";
  static constexpr auto             cr   = flash_detail::reg<G, "cr">;
  static constexpr auto             sr   = flash_detail::reg<G, "sr">;
  static constexpr std::uint32_t    lock = 1U << 31, optlock = 1U << 30,
                                    launch = 1U << 27, optstrt = 1U << 17;
  // G0: a second BSY and CFGBSY. Bit 17 is PEMPTY on L4+.
  static constexpr std::uint32_t bsy = (g0 ? 7U : 1U) << 16, wrperr = 1U << 4,
                                 bad = l5 ? 0x20EAU // to PGSERR, OPTWERR
                                          : 0x3EAU; // to FASTERR
  static constexpr std::uint32_t stale =
    bad | wrperr | 1U | 1U << 15 | (l5 ? 0U : 1U << 14); // OPTVERR, RDERR
  static constexpr options_detail::switches sw =
    g0 ? options_detail::switches{1U << 16, 1U << 13, 1U << 14}
       : options_detail::switches{1U << 16, 1U << 12, 1U << 13};
  /// BOOT0 comes from the option byte, not from the pin; which it is there.
  static constexpr bool has_boot =
    not line.starts_with("l47") and not line.starts_with("l48");
  static constexpr std::uint32_t nboot0    = 1U << (g0 ? 26 : 27),
                                 swboot    = 1U << (g0 ? 24 : 26);
  /// swboot's value for the option byte (nBOOT_SEL 1, nSWBOOT0 0).
  static constexpr std::uint32_t by_option = g0 ? swboot : 0U;

  using flash_type               = flash_dwords<G, Kb == 0 ? 1 : Kb>;
  static constexpr bool     dual = flash_type::dual_bank;
  static constexpr unsigned bank_units =
    Kb * 1024U / write_unit / (dual ? 2 : 1);
  static constexpr unsigned      unit_pages = write_unit / flash_type::page;
  /// The option bit that makes two banks; 0: always two. The parts with less
  /// than the line's most have a bit of their own.
  static constexpr std::uint32_t dual_bit =
    g0               ? 1U << 21
    : family == "g4" ? 1U << 22
    : l5             ? 1U << (Kb >= 512 ? 22 : 21)
    : line.starts_with("l4r") or line.starts_with("l4s")
      ? 1U << (Kb >= 2048 ? 22 : 21)
    : line.starts_with("l4p") or line.starts_with("l4q")
      ? 1U << (Kb >= 1024 ? 22 : 21)
    : Kb >= 1024 ? 0U
                 : 1U << 21;
  /// @endcond

  /// What is stored, in force since the last reset or from the next one on.
  static auto read() -> option_settings {
    auto const      v = detail::get_reg<"flash", "optr">(G);
    option_settings s{.protection = options_detail::protection_of(v & 0xFFU)};
    sw.read(v, s);
    s.write_protected = protected_in<"wrp1ar">() | protected_in<"wrp1br">();
    if constexpr (dual) {
      s.write_protected |= (protected_in<"wrp2ar">() | protected_in<"wrp2br">())
                           << bank_units;
    }
    return s;
  }

  /// Stores s, in force after apply(); the option bytes that s doesn't have
  /// stay. Does nothing when s is what is stored already.
  /// @param s what to store; protection none where it was level1 erases the
  /// whole flash.
  /// @param timeout for the whole.
  /// @return nothing; Error::denied at level 2, for a write_protected that two
  /// ranges for each bank cannot hold or past the flash, or when the flash
  /// refuses; Error::bus; Error::timeout.
  static auto write(option_settings const &s, milliseconds timeout)
    -> result<> {
    auto const now = read();
    if (now == s) {
      return {};
    }
    auto const old  = detail::get_reg<"flash", "optr">(G);
    bool const move = s.write_protected != now.write_protected;
    if ((s.write_protected & ~options_detail::units<Kb, write_unit>) != 0 or
        (move and dual and dual_bit != 0 and (old & dual_bit) == 0)) {
      return std::unexpected(Error::denied);
    }
    constexpr std::uint32_t half =
      bank_units >= 32 ? ~0U : (1U << bank_units) - 1U;
    ranges const one = ranges_of(s.write_protected & half);
    ranges const two =
      ranges_of(dual ? s.write_protected >> (bank_units % 32) : 0U);
    if (move and (not one.fit or not two.fit)) {
      return std::unexpected(Error::denied);
    }
    auto const optr = (old & ~(sw.all() | 0xFFU)) | sw.bits(s) |
                      options_detail::rdp_for(s.protection, old & 0xFFU);
    return store(old, optr, timeout, [&] {
      if (move) {
        set_range<"wrp1ar">(one.a);
        set_range<"wrp1br">(one.b);
        if constexpr (dual) {
          set_range<"wrp2ar">(two.a);
          set_range<"wrp2br">(two.b);
        }
      }
    });
  }

  /// Whether the option bytes make the chip boot from flash whatever the BOOT0
  /// pin says (not on L47x and L48x).
  static auto boot_from_flash() -> bool {
    return has_boot and (detail::get_reg<"flash", "optr">(G) &
                         (swboot | nboot0)) == (by_option | nboot0);
  }

  /// Stores where BOOT0 comes from: true the option byte, for flash; false the
  /// pin. In force after apply().
  /// @return as write(); Error::absent for true on L47x and L48x.
  static auto set_boot_from_flash(bool on, milliseconds timeout) -> result<> {
    if (on == boot_from_flash()) {
      return {};
    }
    if constexpr (has_boot) {
      auto const old = detail::get_reg<"flash", "optr">(G);
      return store(
        old, (old & ~swboot) | (on ? by_option : swboot ^ by_option) | nboot0,
        timeout, [] {});
    } else {
      return std::unexpected(Error::absent);
    }
  }

  /// Makes the other bank the first one after apply(), and the bank after that
  /// one, and so on: a program writes its successor to the upper half of the
  /// flash, checks it, and calls this. Does nothing when that is stored
  /// already. On G4 and L4 the boot ROM does the swap, with BOOT0 low, and
  /// starts bank 1 when bank 2's stack pointer is not in SRAM; the first G47x
  /// and G48x ROM (V13.3) cannot.
  /// @param timeout for the whole.
  /// @return nothing; Error::denied with one bank only, no program in the
  /// other one that can start at 0x08000000, or at read-out protection level
  /// 2, or when the flash refuses; Error::bus; Error::timeout.
  static auto swap_banks(milliseconds timeout) -> result<> {
    static_assert(flash_type::swaps,
                  "hal: banks can be swapped on G47x, G48x, L47x to "
                  "L4Ax (1 MB), L4+, L5, G0B1 and G0C1 with two banks");
    auto const old = detail::get_reg<"flash", "optr">(G);
    if ((dual_bit != 0 and (old & dual_bit) == 0 and not(g0 and Kb == 512)) or
        not flash_detail::startable<Mem, flash_type::gap>(Kb * 512U,
                                                          0x2020'0000U)) {
      return std::unexpected(Error::denied);
    }
    bool const now = flash_type::swapped();
    auto const next =
      now == g0 ? old | flash_type::swap : old & ~flash_type::swap;
    if (next == old) {
      return {};
    }
    if constexpr (flash_type::swap_bit) {
      flash_detail::swap_in_force<G> = now;
    }
    return store(old, next, timeout, [] {});
  }

  /// Resets the chip, which puts what is stored into force.
  [[noreturn]] static void apply() {
    unlock();
    detail::set_reg<"flash", cr>(G, launch);
    system_reset(); // the launch resets before
  }

private:
  /// Pages first to last; none: first > last.
  struct range {
    std::uint32_t first = bank_units * unit_pages - 1, last = 0;
  };

  struct ranges {
    range a{}, b{};
    bool  fit = true;
  };

  /// The runs of ones in a bank's units.
  static constexpr auto ranges_of(std::uint32_t mask) -> ranges {
    ranges r{};
    auto   take = [&](range &x) {
      if (mask != 0) {
        auto const from = static_cast<unsigned>(std::countr_zero(mask));
        auto const n    = static_cast<unsigned>(std::countr_one(mask >> from));
        x               = {from * unit_pages, (from + n) * unit_pages - 1};
        mask = from + n >= 32 ? 0U : mask >> (from + n) << (from + n);
      }
    };
    take(r.a);
    take(r.b);
    r.fit = mask == 0;
    return r;
  }

  template <stdx::ct_string R>
  static auto protected_in() -> std::uint32_t {
    auto const    v     = detail::get_reg<"flash", R>(G);
    auto const    first = v & pages, last = v >> 16U & pages;
    std::uint32_t mask = 0;
    for (unsigned u = 0; u < bank_units and first <= last; ++u) {
      if (first < (u + 1) * unit_pages and last >= u * unit_pages) {
        mask |= 1U << u;
      }
    }
    return mask;
  }

  /// A page number's bits, by the flash size: SVDs are wrong (G0B1: 6 bits).
  static constexpr std::uint32_t pages =
    std::bit_ceil(bank_units * unit_pages) - 1U;

  template <stdx::ct_string R>
  static void set_range(range r) {
    detail::set_reg<"flash", R>(G, r.first | r.last << 16U);
  }

  static void unlock() {
    flash_detail::unlock<G, lock>();
    if ((detail::get_reg<"flash", cr>(G) & optlock) != 0) {
      detail::set_reg<"flash", "optkeyr">(G, options_detail::key1);
      detail::set_reg<"flash", "optkeyr">(G, options_detail::key2);
    }
  }

  static auto wait(milliseconds timeout) -> result<> {
    return flash_detail::wait<G, bsy, wrperr, bad>(timeout);
  }

  /// OPTR and what more() writes, then the start.
  static auto store(std::uint32_t old,
                    std::uint32_t optr,
                    milliseconds  timeout,
                    auto          more) -> result<> {
    if ((old & 0xFFU) == options_detail::level2) {
      return std::unexpected(Error::denied);
    }
    detail::set_reg<"flash", sr>(G, stale);
    if (auto r = wait(timeout); not r) {
      return r;
    }
    unlock();
    detail::set_reg<"flash", "optr">(G, optr);
    more();
    detail::set_reg<"flash", cr>(G, optstrt);
    auto const r = wait(timeout);
    detail::set_reg<"flash", cr>(G, lock | optlock);
    return r;
  }
};

/// Where L0 and L1 map the option bytes. Host tests pass a buffer instead.
struct mapped_option_words {
  /// The read-out protection word's address.
  static auto base() -> std::uintptr_t {
    return 0x1FF8'0000U;
  }
};

/// Option bytes in words of a half-word and its complement (L0, L1), each
/// erased and programmed by one write.
///
/// Without power in the moment that the read-out protection is stored the chip
/// is left with it on.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size.
/// @tparam Mem where the option bytes are mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_option_words>
struct option_bytes_v4 : options_base<option_bytes_v4<G, Kb, Mem>> {
  static constexpr std::uint32_t sector =
    4096; ///< What the chip protects at once.
  /// Bytes for each bit of write_protected.
  static constexpr std::uint32_t write_unit = options_detail::unit<Kb, sector>;

  /// write_protected's bit for a flash address, counted from 0.
  static constexpr auto write_bit(std::uint32_t addr) -> std::uint32_t {
    return 1U << addr / write_unit;
  }

  /// @cond INTERNAL
  static constexpr std::uint32_t            pelock = 1U << 0, optlock = 1U << 2,
                                            launch = 1U << 18;
  static constexpr std::uint32_t            bsy = 1U << 0, wrperr = 1U << 8,
                                            bad = 7U << 9; // PGAERR, SIZERR, OPTVERR
  static constexpr std::uint32_t            sprmod = 1U << 8;
  // In the second word: WDG_SW, nRST_STOP, nRST_STDBY.
  static constexpr options_detail::switches sw{1U << 4, 1U << 5, 1U << 6};
  static constexpr unsigned                 sectors = Kb * 1024U / sector;
  /// Read-out protection, user, then a bit for each sector.
  using words              = std::array<std::uint16_t, 2 + (sectors + 15) / 16>;
  static constexpr bool l0 = std::string_view{mcu::config::mcu_family} == "l0";
  /// @endcond

  /// What is stored, in force since the last reset or from the next one on.
  static auto read() -> option_settings {
    return settings(load());
  }

  /// Stores s, in force after apply(); the option bytes that s doesn't have
  /// stay. Does nothing when s is what is stored already.
  /// @param s what to store; protection none where it was level1 erases the
  /// whole flash and the data EEPROM.
  /// @param timeout for each word.
  /// @return nothing; Error::denied at level 2, with sectors protected from
  /// being read as data (SPRMOD, WPRMOD), past the flash, or when the flash
  /// refuses; Error::bus when a word doesn't read back as written;
  /// Error::timeout.
  static auto write(option_settings const &s, milliseconds timeout)
    -> result<> {
    auto const old = load();
    auto const now = settings(old);
    if (now == s) {
      return {};
    }
    if ((old[0] & 0xFFU) == options_detail::level2 or (old[0] & sprmod) != 0 or
        (s.write_protected & ~options_detail::units<Kb, write_unit>) != 0) {
      return std::unexpected(Error::denied);
    }
    auto next = old;
    next[0]   = static_cast<std::uint16_t>(
      (old[0] & ~0xFFU) |
      options_detail::rdp_for(s.protection, old[0] & 0xFFU));
    next[1] = static_cast<std::uint16_t>((old[1] & ~sw.all()) | sw.bits(s));
    for (unsigned i = 0;
         i < sectors and s.write_protected != now.write_protected; ++i) {
      unsigned const bit = 1U << (i % 16);
      auto          &w   = next[2 + i / 16];
      w                  = static_cast<std::uint16_t>(
        (s.write_protected & write_bit(i * sector)) != 0 ? w | bit : w & ~bit);
    }

    detail::set_reg<"flash", "sr">(G, wrperr | bad);
    unlock();
    result<> r{};
    for (std::size_t i = 0; i < next.size() and r; ++i) {
      if (next[i] != old[i]) {
        at(i) = next[i] | (~std::uint32_t{next[i]} & 0xFFFFU) << 16U;
        r     = flash_detail::wait<G, bsy, wrperr, bad>(timeout);
      }
    }
    detail::set_reg<"flash", "pecr">(G, pelock | optlock);
    if (r and load() != next) {
      return std::unexpected(Error::bus);
    }
    return r;
  }

  /// Resets the chip, which puts what is stored into force.
  [[noreturn]] static void apply() {
    unlock();
    detail::set_reg<"flash", "pecr">(G, launch);
    system_reset(); // the launch resets before
  }

private:
  static auto at(std::size_t i) -> std::uint32_t volatile & {
    return reinterpret_cast<std::uint32_t volatile *>(Mem::base())[i];
  }

  static auto settings(words const &w) -> option_settings {
    option_settings s{.protection =
                        options_detail::protection_of(w[0] & 0xFFU)};
    sw.read(w[1], s);
    // With SPRMOD a 0 protects.
    unsigned const flip = (w[0] & sprmod) != 0 ? 1U : 0U;
    for (unsigned i = 0; i < sectors; ++i) {
      if (((w[2 + i / 16] >> (i % 16) & 1U) ^ flip) != 0) {
        s.write_protected |= write_bit(i * sector);
      }
    }
    return s;
  }

  /// The words; one whose complement is wrong counts as the chip takes it:
  /// protected from being read, and else as from the factory.
  static auto load() -> words {
    words w{};
    for (std::size_t i = 0; i < w.size(); ++i) {
      std::uint32_t const v = at(i);
      w[i]                  = ((v ^ v >> 16U) & 0xFFFFU) == 0xFFFFU
                                ? static_cast<std::uint16_t>(v)
                              : i == 1 ? std::uint16_t{l0 ? 0x8070 : 0x00F8}
                                       : std::uint16_t{0};
    }
    return w;
  }

  static void unlock() {
    using pecr = flash_pecr<G, Kb>;
    if ((detail::get_reg<"flash", "pecr">(G) & pelock) != 0) {
      detail::set_reg<"flash", "pekeyr">(G, pecr::pekey1);
      detail::set_reg<"flash", "pekeyr">(G, pecr::pekey2);
    }
    if ((detail::get_reg<"flash", "pecr">(G) & optlock) != 0) {
      detail::set_reg<"flash", "optkeyr">(G, 0xFBEA'D9C8U);
      detail::set_reg<"flash", "optkeyr">(G, 0x2425'2627U);
    }
  }
};

/// Option bytes in pairs of registers, one with what is in force (_CUR) and one
/// to program (_PRG): H5, H7 but for H7R and H7S.
///
/// H5 has product states in place of the read-out protection, which lead to a
/// chip that opens again only with keys stored in it before: protection()
/// tells whether the state is Open, and protect() doesn't change it.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size.
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct option_bytes_v5 : options_base<option_bytes_v5<G, Kb, Mem>> {
  /// @cond INTERNAL
  using flash_type                         = flash_words<G, Kb == 0 ? 1 : Kb>;
  static constexpr std::string_view family = mcu::config::mcu_family,
                                    line   = mcu::config::mcu_line;
  static constexpr bool             h5     = family == "h5";
  /// Flash for each bit of the registers: one sector, or a group of four on H5
  /// (not H503) and H7A3, H7B0, H7B3.
  static constexpr std::uint32_t    group =
    flash_type::sector * (flash_type::snb8 or line == "h503" ? 1 : 4);
  /// @endcond

  /// Bytes for each bit of write_protected.
  static constexpr std::uint32_t write_unit = options_detail::unit<Kb, group>;

  /// write_protected's bit for a flash address, counted from 0. On H5 it goes
  /// with the bank, so this looks at which is first, and not at compile time;
  /// on H7 with the address: read again after a swap.
  static constexpr auto write_bit(std::uint32_t addr) -> std::uint32_t {
    if constexpr (h5) {
      addr = flash_type::swapped() ? (addr + Kb * 512U) % (Kb * 1024U) : addr;
    }
    return 1U << addr / write_unit;
  }

  /// @cond INTERNAL
  static constexpr std::uint32_t optlock = 1U << 0, optstrt = 1U << 1;
  static constexpr options_detail::switches sw{1U << (h5 ? 3 : 4), 1U << 6,
                                               1U << 7};
  /// OPTSR's flags, which are not option bytes: OPT_BUSY, PERSO_OK (H745),
  /// OPTCHANGEERR.
  static constexpr std::uint32_t flags = h5 ? 0U : 1U | 1U << 28 | 1U << 30;
  static constexpr std::uint32_t open  = h5 ? 0xEDU : options_detail::level0;

  static constexpr unsigned banks       = flash_type::two_banks ? 2 : 1;
  /// Groups in a bank, and the registers that hold them.
  static constexpr unsigned bank_groups = Kb * 1024U / group / banks;
  static constexpr unsigned bank_regs   = (bank_groups + 31) / 32;
  using masks = std::array<std::uint32_t, std::size_t{banks} * bank_regs>;

  /// OPTSR_CUR and OPTCCR, with a further '_' in some H7 SVDs.
  template <stdx::ct_string R>
  static constexpr auto reg = [] {
    if constexpr (detail::has_reg<"flash", R, G>) {
      return R;
    } else {
      return R + stdx::ct_string{"_"};
    }
  }();

  /// Write protection register I, as Which: "cur" or "prg".
  template <unsigned I, stdx::ct_string Which>
  static constexpr auto wrp = [] {
    constexpr auto bank = [] {
      if constexpr (I / bank_regs == 0) {
        return stdx::ct_string{"1"};
      } else {
        return stdx::ct_string{"2"};
      }
    }();
    constexpr auto nth = [] {
      if constexpr (I % bank_regs == 0) {
        return stdx::ct_string{"1"};
      } else {
        return stdx::ct_string{"2"};
      }
    }();
    constexpr auto tail = stdx::ct_string{"r_"} + Which;
    if constexpr (detail::has_reg<"flash", "wpsn_cur", G>) { // H723
      return stdx::ct_string{"wpsn_"} + Which;
    } else if constexpr (detail::has_reg<"flash", "wpsn_cur1r", G>) { // H743
      return stdx::ct_string{"wpsn_"} + Which + bank + stdx::ct_string{"r"};
    } else if constexpr (detail::has_reg<"flash", "wpsgn_cur1r", G>) { // H7A3
      return stdx::ct_string{"wpsgn_"} + Which + bank + stdx::ct_string{"r"};
    } else if constexpr (detail::has_reg<"flash", "wrpsgn1r_cur", G>) { // H503
      return stdx::ct_string{"wrpsgn"} + bank + tail;
    } else if constexpr (detail::has_reg<"flash", "wrp11r_cur",
                                         G>) { // H5E, H5F
      return stdx::ct_string{"wrp"} + bank + nth + tail;
    } else {
      return stdx::ct_string{"wrp"} + bank + tail;
    }
  }();
  /// @endcond

  /// What is stored, in force since the last reset or from the next one on.
  static auto read() -> option_settings {
    auto const      v = detail::get_reg<"flash", reg<"optsr_cur">>(G);
    option_settings s{.protection = (v >> 8U & 0xFFU) == open
                                      ? readout_protection::none
                                      : readout_protection::level1};
    sw.read(v, s);
    auto const m = load();
    for (unsigned g = 0; g < banks * bank_groups; ++g) {
      if ((m[reg_of(g)] & bit_of(g)) == 0) {
        s.write_protected |= unit_bit(g);
      }
    }
    return s;
  }

  /// Stores s, in force from the next reset on (the read-out protection: a
  /// power-on one); the option bytes that s doesn't have stay. Does nothing
  /// when s is what is in force already.
  /// @param s what to store; H7: protection none where it was level1 erases
  /// the whole flash.
  /// @param timeout for the whole: allow 2 s.
  /// @return nothing; Error::absent for another protection on H5;
  /// Error::denied at level 2, past the flash, or when the flash refuses;
  /// Error::timeout.
  static auto write(option_settings const &s, milliseconds timeout)
    -> result<> {
    auto const now = read();
    if (now == s) {
      return {};
    }
    if (h5 and s.protection != now.protection) {
      return std::unexpected(Error::absent);
    }
    auto const old = detail::get_reg<"flash", reg<"optsr_cur">>(G) & ~flags;
    auto const rdp = old >> 8U & 0xFFU;
    if ((not h5 and rdp == options_detail::level2) or
        (s.write_protected & ~options_detail::units<Kb, write_unit>) != 0) {
      return std::unexpected(Error::denied);
    }
    auto const next = (old & ~(sw.all() | 0xFF00U)) | sw.bits(s) |
                      (h5 ? rdp : options_detail::rdp_for(s.protection, rdp))
                        << 8U;
    auto       m    = load();
    for (unsigned g = 0;
         g < banks * bank_groups and s.write_protected != now.write_protected;
         ++g) {
      auto &w = m[reg_of(g)];
      w =
        (s.write_protected & unit_bit(g)) != 0 ? w & ~bit_of(g) : w | bit_of(g);
    }
    return store(next, m, timeout);
  }

  /// Makes the other bank the first one from the next reset on (see apply()),
  /// and the bank after that one, and so on: a program writes its successor to
  /// the upper half of the flash, checks it, and calls this. Does nothing when
  /// that is stored already. The chip does the swap itself; the boot address
  /// has to be 0x08000000, as from the factory.
  /// @param timeout for the whole: allow 2 s.
  /// @return nothing; Error::denied for no program in the other bank that can
  /// start at 0x08000000, or when the flash refuses (H5: with the boot address
  /// locked); Error::timeout.
  static auto swap_banks(milliseconds timeout) -> result<> {
    static_assert(flash_type::swaps,
                  "hal: banks can be swapped on H5, H742, H743, H753, H7A3 "
                  "and H7B3 with two banks");
    if (not flash_detail::startable<Mem, flash_type::gap>(Kb * 512U,
                                                          0x3FFF'FFFFU)) {
      return std::unexpected(Error::denied);
    }
    auto const stored = [] {
      return detail::get_reg<"flash", reg<"optsr_cur">>(G) & ~flags;
    };
    // SWAP_BANK has the same place in OPTSR (to come) and OPTCR (in force).
    auto const want = flash_type::swapped() ? 0U : flash_type::swap;
    auto const old  = stored();
    if ((old & flash_type::swap) == want) {
      return {};
    }
    if (auto r = store(old ^ flash_type::swap, load(), timeout); not r) {
      return r;
    }
    if ((stored() & flash_type::swap) != want) { // H5's lock gives no error
      return std::unexpected(Error::denied);
    }
    return {};
  }

  /// Resets the chip, which puts what is stored into force, but for the
  /// read-out protection: that takes a power cycle.
  [[noreturn]] static void apply() {
    system_reset();
  }

private:
  /// Programs OPTSR and the write protection.
  static auto store(std::uint32_t next, masks const &m, milliseconds timeout)
    -> result<> {
    clear_error();
    if (auto r = wait(timeout); not r) {
      return r;
    }
    if ((detail::get_reg<"flash", "optcr">(G) & optlock) != 0) {
      detail::set_reg<"flash", "optkeyr">(G, options_detail::key1);
      detail::set_reg<"flash", "optkeyr">(G, options_detail::key2);
    }
    // Read back: SWAP_BANK is in it.
    auto const optcr =
      detail::get_reg<"flash", "optcr">(G) & ~(optlock | optstrt);
    detail::set_reg<"flash", "optsr_prg">(G, next);
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      (detail::set_reg<"flash", wrp<I, "prg">>(G, m[I]), ...);
    }(std::make_index_sequence<std::tuple_size_v<masks>>{});
    detail::set_reg<"flash", "optcr">(G, optcr | optstrt);
    auto const r = wait(timeout);
    detail::set_reg<"flash", "optcr">(G, optcr | optlock);
    return r;
  }

  /// write_protected's bit for a group, as the registers count them.
  static constexpr auto unit_bit(unsigned g) -> std::uint32_t {
    return 1U << g * group / write_unit;
  }

  static constexpr auto reg_of(unsigned g) -> std::size_t {
    return std::size_t{g / bank_groups} * bank_regs + g % bank_groups / 32;
  }

  static constexpr auto bit_of(unsigned g) -> std::uint32_t {
    return 1U << (g % bank_groups % 32);
  }

  /// The write protection in force, a 0 for a protected group.
  static auto load() -> masks {
    return []<std::size_t... I>(std::index_sequence<I...>) {
      return masks{detail::get_reg<"flash", wrp<I, "cur">>(G)...};
    }(std::make_index_sequence<std::tuple_size_v<masks>>{});
  }

  // H5: NSSR and NSCCR, OPTCHANGEERR 23; H7: OPTSR_CUR and OPTCCR, 30.
  static constexpr std::uint32_t error = 1U << (h5 ? 23 : 30);
  static constexpr std::uint32_t busy  = h5 ? 0xBU : 1U; // H5: BSY, WBNE, DBNE

  static auto status() -> std::uint32_t {
    if constexpr (h5) {
      return detail::get_reg<"flash", "nssr">(G);
    } else {
      return detail::get_reg<"flash", reg<"optsr_cur">>(G);
    }
  }

  static void clear_error() {
    if constexpr (h5) {
      detail::set_reg<"flash", "nsccr">(G, error);
    } else {
      detail::set_reg<"flash", reg<"optccr">>(G, error);
    }
  }

  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((status() & busy) != 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    if ((status() & error) != 0) {
      clear_error();
      return std::unexpected(Error::denied);
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
