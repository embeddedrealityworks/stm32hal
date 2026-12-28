#pragma once

/// @defgroup options_v1 options_v1
/// @ingroup ip
/// Option bytes: in memory, erased and programmed together (F0, F1, F3), or in
/// a register (OPTCR: F2, F4, F7). The others are in options_v3.
///
/// Level 2 of the read-out protection, which can never be undone, is never
/// written; on a chip that has it nothing can be changed any more.
#include <hal/flash.hpp>
#include <hal/platform/boot.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/flash_v1.hpp>

#include <stm32/mcu.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace erworks::hal {
/// @addtogroup options_v1
/// @{

/// What the option bytes hold.
struct option_settings {
  readout_protection protection = readout_protection::none; ///< Read-out.
  bool               hardware_watchdog = false; ///< IWDG on from reset.
  bool               reset_in_stop     = false; ///< Entering stop resets.
  bool               reset_in_standby  = false; ///< Entering standby resets.
  /// Write-protected flash, a bit for each unit: see write_bit().
  std::uint32_t      write_protected   = 0;

  /// Field by field.
  friend constexpr auto operator==(option_settings const &,
                                   option_settings const &) -> bool = default;
};

namespace ip {
  /// @addtogroup options_v1
  /// @{

  /// Where F0, F1 and F3 map the option bytes. Host tests pass a buffer
  /// instead.
  struct mapped_options {
    /// The read-out protection byte's address.
    static auto base() -> std::uintptr_t {
      return 0x1FFF'F800U;
    }
  };

  /// What both kinds do with read() and write().
  /// @tparam Options the kind.
  template <typename Options>
  struct options_base {
    /// The stored read-out protection; level 2 reads as level1.
    static auto protection() -> readout_protection {
      return Options::read().protection;
    }

    /// Stores the read-out protection.
    /// Going from level1 back to none ERASES THE WHOLE FLASH, this program
    /// included.
    /// @return as write().
    static auto protect(readout_protection p, milliseconds timeout)
      -> result<> {
      auto s       = Options::read();
      s.protection = p;
      return Options::write(s, timeout);
    }

    /// Whether the option bytes make the chip boot from flash whatever the
    /// BOOT0 pin says: these families cannot, the pin decides.
    /// @return false.
    static auto boot_from_flash() -> bool {
      return false;
    }

    /// @return nothing for false; Error::absent for true.
    static auto set_boot_from_flash(bool on, milliseconds /*timeout*/)
      -> result<> {
      if (on) {
        return std::unexpected(Error::absent);
      }
      return {};
    }
  };

  /// Option bytes in memory (F0, F1, F3): each a byte and its complement.
  ///
  /// They are erased together, so write() stores all of them again. Without
  /// power in that moment (some 50 ms) the chip is left with read-out
  /// protection on, and a debugger can only free it by erasing the flash.
  ///
  /// shortcut: F04x and F09x can take BOOT0 from an option byte (BOOT_SEL);
  /// set_boot_from_flash() doesn't; add it with a board that needs it.
  /// @tparam G the instance (`mcu::flash`).
  /// @tparam Mem where the option bytes are mapped.
  template <auto G, typename Mem = mapped_options>
  struct option_bytes_v1 : options_base<option_bytes_v1<G, Mem>> {
    /// @cond INTERNAL
    static constexpr bool f1 =
      std::string_view{mcu::config::mcu_family} == "f1";
    static constexpr std::uint8_t  level0 = f1 ? 0xA5 : 0xAA, level1 = 0xBB,
                                   level2 = 0xCC; // F1: no level 2
    static constexpr std::uint32_t optpg = 1U << 4, opter = 1U << 5,
                                   strt = 1U << 6, lock = 1U << 7,
                                   optwre = 1U << 9, launch = 1U << 13;
    static constexpr std::uint32_t bsy = 1U << 0, pgerr = 1U << 2,
                                   wrprterr = 1U << 4;
    // RDP, USER, two of the user's own, WRP0-3.
    using bytes                             = std::array<std::uint8_t, 8>;
    /// @endcond

    /// write_protected's bit for a flash address, counted from 0: 4 KB each,
    /// the last one for all from 124 KB on.
    static constexpr auto write_bit(std::uint32_t addr) -> std::uint32_t {
      return 1U << std::min<std::uint32_t>(addr / 4096U, 31U);
    }

    /// What is stored, in force since the last reset or from the next one on.
    static auto read() -> option_settings {
      auto const b = load();
      return {.protection        = b[0] == level0 ? readout_protection::none
                                                  : readout_protection::level1,
              .hardware_watchdog = (b[1] & 1U) == 0,
              .reset_in_stop     = (b[1] & 2U) == 0,
              .reset_in_standby  = (b[1] & 4U) == 0,
              .write_protected =
                ~(b[4] | std::uint32_t{b[5]} << 8U |
                  std::uint32_t{b[6]} << 16U | std::uint32_t{b[7]} << 24U)};
    }

    /// Stores s, in force from the next reset on (F0, F3: a power-on one, or
    /// apply()); the option bytes that s doesn't have stay. Does nothing when s
    /// is what is stored already.
    /// @param s what to store; protection none where it was level1 erases the
    /// whole flash.
    /// @param timeout for each step: the erase, and up to eight bytes.
    /// @return nothing; Error::denied at level 2, or when the flash refuses;
    /// Error::bus when the bytes don't read back as written; Error::timeout.
    static auto write(option_settings const &s, milliseconds timeout)
      -> result<> {
      if (read() == s) {
        return {};
      }
      auto b = load();
      if (not f1 and b[0] == level2) {
        return std::unexpected(Error::denied);
      }
      b[0] = s.protection == readout_protection::none ? level0 : level1;
      b[1] = static_cast<std::uint8_t>(
        (b[1] & ~7U) | (s.hardware_watchdog ? 0U : 1U) |
        (s.reset_in_stop ? 0U : 2U) | (s.reset_in_standby ? 0U : 4U));
      for (unsigned i = 0; i < 4; ++i) {
        b[4 + i] = static_cast<std::uint8_t>(~s.write_protected >> (8U * i));
      }

      unlock();
      auto const r = store(b, timeout);
      detail::set_reg<"flash", "cr">(G, lock); // and OPTWRE off
      if (r and load() != b) {
        return std::unexpected(Error::bus);
      }
      return r;
    }

    /// Resets the chip, which puts what is stored into force.
    [[noreturn]] static void apply() {
      if constexpr (not f1) {
        unlock();
        detail::set_reg<"flash", "cr">(G, optwre | launch);
      }
      system_reset();
    }

  private:
    static auto at(std::size_t i) -> std::uint16_t volatile & {
      return reinterpret_cast<std::uint16_t volatile *>(Mem::base())[i];
    }

    /// The bytes; one whose complement is wrong counts as erased, as it does
    /// for the chip.
    static auto load() -> bytes {
      bytes b{};
      for (std::size_t i = 0; i < b.size(); ++i) {
        unsigned const v = at(i);
        b[i] = ((v ^ v >> 8U) & 0xFFU) == 0xFFU ? static_cast<std::uint8_t>(v)
                                                : std::uint8_t{0xFF};
      }
      return b;
    }

    static void unlock() {
      flash_detail::unlock<G, lock>();
      detail::set_reg<"flash", "optkeyr">(G, flash_detail::key1);
      detail::set_reg<"flash", "optkeyr">(G, flash_detail::key2);
    }

    static auto wait(milliseconds timeout) -> result<> {
      return flash_detail::wait<G, bsy, wrprterr, pgerr>(timeout);
    }

    /// Erases, then programs: the read-out protection first, as it is on
    /// meanwhile.
    static auto store(bytes const &b, milliseconds timeout) -> result<> {
      if (auto r = wait(timeout); not r) {
        return r;
      }
      detail::set_reg<"flash", "cr">(G, optwre | opter);
      detail::set_reg<"flash", "cr">(G, optwre | opter | strt);
      if (auto r = wait(timeout); not r) {
        return r;
      }
      detail::set_reg<"flash", "cr">(G, optwre | optpg);
      for (std::size_t i = 0; i < b.size(); ++i) {
        if (b[i] == 0xFF) {
          continue; // as erased
        }
        at(i) = static_cast<std::uint16_t>(b[i] | (~b[i] & 0xFFU) << 8U);
        if (auto r = wait(timeout); not r) {
          return r;
        }
      }
      return {};
    }
  };

  /// Option bytes in OPTCR (F2, F4, F7), which the flash stores when told to.
  /// @tparam G the instance (`mcu::flash`).
  /// @tparam Kb the flash size in KB; only F76x and F77x in two banks and
  /// swap_banks() need it.
  /// @tparam Mem where the flash is mapped.
  template <auto G, std::uint32_t Kb = 0, typename Mem = mapped_flash>
  struct option_bytes_v2 : options_base<option_bytes_v2<G, Kb, Mem>> {
    /// @cond INTERNAL
    static constexpr std::uint32_t level0 = 0xAA, level1 = 0x55, level2 = 0xCC;
    static constexpr std::uint32_t optlock = 1U << 0, optstrt = 1U << 1,
                                   wdg_sw = 1U << 5, nrst_stop = 1U << 6,
                                   nrst_stdby = 1U << 7, rdp = 0xFFU << 8U;
    static constexpr std::string_view line = mcu::config::mcu_line;
    static constexpr bool             f7   = line.starts_with("f7");
    /// F76x, F77x: 12 sectors, or 24 smaller ones with nDBANK 0.
    using sectors    = flash_sectors<G, Kb == 0 ? 1024 : Kb, Mem>;
    using flash_type = sectors;
    static constexpr bool          f7_big = sectors::f7_banks;
    static constexpr std::uint32_t ndbank = f7_big ? 1U << 29U : 0U;
    /// F7 has IWDG_STOP there.
    static constexpr std::uint32_t sprmod = f7 ? 0U : 1U << 31U;
    /// Some F7 SVDs give the 8 sector parts 12 bits.
    static constexpr std::uint32_t nwrp   = [] {
      if constexpr (f7) {
        return (f7_big ? 0xFFFU : 0xFFU) << 16U;
      } else {
        return detail::field_mask<"flash", "optcr", "nwrp", G>;
      }
    }();
    static constexpr std::uint32_t nwrp1 = 0xFFFU << 16U; ///< OPTCR1.
    static constexpr std::uint32_t ours =
      wdg_sw | nrst_stop | nrst_stdby | rdp | nwrp;
    /// What write_protected can have: bank 2's 12 sectors in OPTCR1 on top.
    static constexpr std::uint32_t protectable =
      nwrp >> 16U | (sectors::f4_banks ? 0xFF'F000U : 0U);
    /// @endcond

    /// write_protected's bit for a flash address, counted from 0: one for each
    /// sector, bank 2's from bit 12 on; F76x and F77x in two banks: one for
    /// two sectors, bank 2's from bit 6 on. Where the chip can have two banks
    /// this looks at its option bytes, so not at compile time.
    static constexpr auto write_bit(std::uint32_t addr) -> std::uint32_t {
      if constexpr (sectors::f4_banks) {
        auto const l = sectors::current();
        auto const n = sectors::sector(sectors::unswapped(addr, l), l);
        return 1U << ((n & 0xFU) + (n >= 0x10U ? 12U : 0U));
      } else if constexpr (f7_big) {
        auto const l = sectors::current();
        auto const n = sectors::sector(sectors::unswapped(addr, l), l);
        return 1U << (l.small == sectors::small
                        ? n
                        : (n & 0xFU) / 2 + (n >= 0x10U ? 6U : 0U));
      } else {
        return 1U << sectors::sector(addr);
      }
    }

    /// What is stored, in force since the last reset or from the next one on.
    static auto read() -> option_settings {
      auto const    v    = detail::get_reg<"flash", "optcr">(G);
      // With SPRMOD a 1 protects (from reads as data too).
      auto const    flip = (v & sprmod) != 0 ? 0U : ~0U;
      std::uint32_t wp   = ((v ^ flip) & nwrp) >> 16U;
      if constexpr (sectors::f4_banks) {
        wp |= ((detail::get_reg<"flash", "optcr1">(G) ^ flip) & nwrp1) >> 4U;
      }
      return {.protection        = (v & rdp) >> 8U == level0
                                     ? readout_protection::none
                                     : readout_protection::level1,
              .hardware_watchdog = (v & wdg_sw) == 0,
              .reset_in_stop     = (v & nrst_stop) == 0,
              .reset_in_standby  = (v & nrst_stdby) == 0,
              .write_protected   = wp};
    }

    /// Stores s, in force from the next reset on (the read-out protection: a
    /// power-on one); the option bytes that s doesn't have stay. Does nothing
    /// when s is what is stored already.
    /// @param s what to store; protection none where it was level1 erases the
    /// whole flash: allow that 30 s.
    /// @param timeout for the whole.
    /// @return nothing; Error::denied at level 2, with SPRMOD (sectors
    /// protected from being read as data) on, for a sector the chip doesn't
    /// have or a flash in two banks without Kb (F76x, F77x), or when the flash
    /// refuses;
    /// Error::bus; Error::timeout.
    static auto write(option_settings const &s, milliseconds timeout)
      -> result<> {
      if (read() == s) {
        return {};
      }
      auto const old = detail::get_reg<"flash", "optcr">(G);
      if ((old & rdp) >> 8U == level2 or (old & sprmod) != 0 or
          (s.write_protected & ~protectable) != 0 or
          (ndbank != 0 and Kb == 0 and (old & ndbank) == 0 and
           s.write_protected != read().write_protected)) {
        return std::unexpected(Error::denied);
      }
      auto const next =
        (old & ~(ours | optstrt | optlock)) |
        (s.protection == readout_protection::none ? level0 : level1) << 8U |
        (s.hardware_watchdog ? 0U : wdg_sw) |
        (s.reset_in_stop ? 0U : nrst_stop) |
        (s.reset_in_standby ? 0U : nrst_stdby) |
        (~(s.write_protected << 16U) & nwrp);

      return store<sectors::f4_banks ? nwrp1 : 0U>(
        next, ~(s.write_protected << 4U), timeout);
    }

    /// Makes the other bank the first one from the next reset on (see apply()),
    /// and the bank after that one, and so on: a program writes its successor
    /// to `flash::current().bank` and up, checks it, and calls this. Does
    /// nothing when that is stored already. The boot ROM does the swap, before
    /// the program starts: on F4 with BOOT0 low; on F7 from BOOT_ADD0 (nDBOOT
    /// is cleared too).
    ///
    /// F4 starts bank 1 when bank 2's stack pointer is not in SRAM. F7 stays in
    /// the ROM's loader when the bank asked for has none.
    /// @param timeout for the whole.
    /// @return nothing; Error::denied with one bank only, no program in the
    /// other one that can start at 0x08000000, or at read-out protection level
    /// 2, or when the flash refuses; Error::bus; Error::timeout.
    static auto swap_banks(milliseconds timeout) -> result<> {
      static_assert(sectors::swaps,
                    "hal: banks can be swapped on F42x, F43x, F469, F479, F76x "
                    "and F77x with 2 MB: hal::options<mcu::flash, 2048>");
      auto const old  = detail::get_reg<"flash", "optcr">(G);
      auto const bank = sectors::current().bank;
      if ((old & rdp) >> 8U == level2 or bank >= sectors::size or
          not flash_detail::startable<Mem>(bank, 0x2008'0000U)) {
        return std::unexpected(Error::denied);
      }
      bool const second = not sectors::swapped();
      auto const next =
        f7 ? old & ~sectors::ndboot
           : (old & ~sectors::bfb2) | (second ? sectors::bfb2 : 0U);
      // F7: BOOT_ADD0, in 16 KB from address 0: 0x08000000, or a bank further.
      constexpr std::uint32_t add0 = f7 ? 0xFFFFU : 0U;
      std::uint32_t const     at   = 0x2000U + (second ? bank / 0x4000U : 0U);
      if (next == old and
          ((detail::get_reg<"flash", "optcr1">(G) ^ at) & add0) == 0) {
        return {};
      }
      return store<add0>(next & ~(optstrt | optlock), at, timeout);
    }

    /// Resets the chip, which puts what is stored into force, but for the
    /// read-out protection: that takes a power cycle.
    [[noreturn]] static void apply() {
      system_reset();
    }

  private:
    /// Programs OPTCR, and the bits Mask1 of OPTCR1.
    template <std::uint32_t Mask1>
    static auto store(std::uint32_t next,
                      std::uint32_t next1,
                      milliseconds  timeout) -> result<> {
      if (auto r = wait(timeout); not r) {
        return r;
      }
      if ((detail::get_reg<"flash", "optcr">(G) & optlock) != 0) {
        detail::set_reg<"flash", "optkeyr">(G, 0x0819'2A3BU);
        detail::set_reg<"flash", "optkeyr">(G, 0x4C5D'6E7FU);
      }
      if constexpr (Mask1 != 0) {
        detail::set_reg<"flash", "optcr1">(
          G,
          (detail::get_reg<"flash", "optcr1">(G) & ~Mask1) | (next1 & Mask1));
      }
      detail::set_reg<"flash", "optcr">(G, next);
      detail::set_reg<"flash", "optcr">(G, next | optstrt);
      auto const r = wait(timeout);
      detail::set_reg<"flash", "optcr">(G, next | optlock);
      return r;
    }

    static auto wait(milliseconds timeout) -> result<> {
      return flash_detail::wait<G, sectors::bsy, sectors::wrperr, sectors::bad>(
        timeout);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
