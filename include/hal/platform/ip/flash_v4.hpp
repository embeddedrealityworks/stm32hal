#pragma once

/// @defgroup flash_v4 flash_v4
/// @ingroup ip
/// Internal sector flash with flash words and a clear register (CCR): H5,
/// H7. Sector erase (SER, START), program a flash word at a time, errors
/// cleared through CCR. The layouts, told apart by their registers:
///   H743/H753/H745 (CR1/CR2 per bank, SNB 10:8, START 7, PSIZE): 128 KB
///     sectors, 32-byte words;
///   H723/H730 (CR, one bank): the same bits;
///   H7A3/H7B3 (CR1/CR2, SSN 12:6, START 5): 8 KB sectors, 16-byte words;
///   H5 (NSCR, SNB 12:6, START 5, BKSEL 31 for bank 2): 8 KB sectors,
///     16-byte words;
///   H7R/H7S (CR, SSN 7:6, START 5; errors in ISR, cleared through ICR):
///     four sectors, 16-byte words.
/// Polled, time limits on hal::clock (RM0433 4.3, RM0468 5.3, RM0455 4.3,
/// RM0481 7.3). The bit positions come from the parts' register data.
///
/// The banks can be swapped (hal::options::swap_banks()) on H5, and on H742,
/// H743, H753, H7A3 and H7B3. H7's register sets change places with
/// the banks (RM0433 table 20), so the second one is always for the upper half;
/// H5's BKSEL goes by the bank (RM0481 7.3.11), so erase() looks at which is
/// first.
///
/// Addresses count without a gap, but bank 2 of H7 is always mapped at
/// 0x08100000 (RM0433 table 16, RM0455 table 15), behind a gap with 1 MB.
///
/// shortcut: H7's PSIZE is x32 (any supply voltage).
#include <hal/platform/ip/flash_v1.hpp> // mapped_flash, flash_detail

#include <array>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup flash_v4
/// @{

/// Sector flash with flash words and CCR.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size (the cross file's stm32_flash_kb).
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_words {
  /// A register of bank B (0, 1): R1/R2 (H743, H7A3), NSR (H5), or R.
  template <stdx::ct_string R, int B>
  static constexpr auto name = [] {
    if constexpr (detail::has_reg<"flash", R + stdx::ct_string{"1"}, G>) {
      if constexpr (B == 0) {
        return R + stdx::ct_string{"1"};
      } else {
        return R + stdx::ct_string{"2"};
      }
    } else if constexpr (detail::has_reg<"flash", stdx::ct_string{"ns"} + R,
                                         G>) {
      return stdx::ct_string{"ns"} + R;
    } else {
      return R;
    }
  }();

  /// Two register sets (H743, H7A3); H5 picks bank 2 with BKSEL.
  static constexpr bool per_bank =
    detail::has_reg<"flash", "cr1", G> or detail::has_reg<"flash", "cr2", G>;
  static constexpr bool bksel =
    detail::has_field<"flash", name<"cr", 0>, "bksel", G>;
  /// SNB at 8 with START 7 and PSIZE (H743, H723), else at 6 with START 5.
  static constexpr bool snb8 =
    detail::has_field<"flash", name<"cr", 0>, "psize", G> or
    detail::has_field<"flash", name<"cr", 0>, "psize1", G>;

  /// H7R/S: error flags in ISR, cleared through ICR; SR has only BSY/QW.
  static constexpr bool isr =
    detail::has_reg<"flash", "icr", G> and detail::has_reg<"flash", "isr", G>;
  template <int B>
  static constexpr auto flags_reg = [] {
    if constexpr (isr) {
      return stdx::ct_string{"isr"};
    } else {
      return name<"sr", B>;
    }
  }();
  template <int B>
  static constexpr auto clear_reg = [] {
    if constexpr (isr) {
      return stdx::ct_string{"icr"};
    } else {
      return name<"ccr", B>;
    }
  }();

  static constexpr std::uint32_t size = Kb * 1024U; ///< Bytes.
  static constexpr std::uint32_t program_size =
    snb8 ? 32 : 16; ///< One flash word.
  static constexpr std::uint32_t sector    = snb8  ? 128U * 1024U
                                             : isr ? size / 4 // SSN: two bits
                                                   : 8192U;
  /// H5 always; H750 and H7B0 (128 KB) have bank 1 only.
  static constexpr bool          two_banks = bksel or (per_bank and Kb > 128);

  /// Bytes between the banks.
  static constexpr std::uint32_t gap =
    two_banks and per_bank ? 0x10'0000U - size / 2 : 0U;
  /// Its banks can be swapped: not on H745, H747, H755 and H757, where bank 2
  /// has the other core's program.
  static constexpr bool swaps = [] {
    constexpr std::string_view l = mcu::config::mcu_line;
    return bksel or (per_bank and two_banks and
                     (l == "h742" or l == "h743" or l == "h753" or
                      l == "h7a3" or l == "h7b3"));
  }();
  static constexpr std::uint32_t swap = 1U << 31; ///< SWAP_BANK in OPTCR.

  /// Bank 2 is mapped first.
  static auto swapped() -> bool {
    if constexpr (swaps) {
      return (detail::get_reg<"flash", "optcr">(G) & swap) != 0;
    } else {
      return false;
    }
  }

  // CR, SR (and CCR, same positions) bits.
  static constexpr std::uint32_t lock = 1U << 0, pg = 1U << 1, ser = 1U << 2,
                                 start     = snb8 ? 1U << 7 : 1U << 5,
                                 psize32   = snb8 ? 2U << 4 : 0U,
                                 bank2     = 1U << 31;
  static constexpr unsigned      snb_shift = snb8 ? 8 : 6;
  static constexpr std::uint32_t
    bsy = 1U << 0,
    qw = 1U << 2, wrperr = 1U << 17,
    bad   = 0x7CU << 16, // PGSERR, STRBERR, INCERR (20 or 21), OPERR
    clear = 0x1FFFU << 16;

  /// The sector holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / sector * sector, sector};
  }

  /// Erases the sector holding addr.
  /// @return a sender; fails with Error::denied (write-protected, or past the
  /// end), Error::bus, Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      bool const upper = two_banks and addr >= size / 2;
      auto const n     = (upper ? addr - size / 2 : addr) / sector;
      auto const cr    = ser | psize32 | n << snb_shift |
                         (bksel and upper != swapped() ? bank2 : 0U);
      return upper and per_bank ? erase_in<1>(cr, flash_detail::erase_limit)
                                : erase_in<0>(cr, flash_detail::erase_limit);
    });
  }

  /// Programs flash words into erased flash.
  /// @return a sender; fails with Error::denied (protected, misaligned, past
  /// the end), Error::bus, Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % program_size != 0 or in.size() % program_size != 0 or
          addr > size or in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += program_size) {
        auto const a = addr + static_cast<std::uint32_t>(i);
        r = two_banks and per_bank and a >= size / 2
              ? program_in<1>(a, in.data() + i, flash_detail::program_limit)
              : program_in<0>(a, in.data() + i, flash_detail::program_limit);
      }
      return r;
    });
  }

  /// Reads flash as memory.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return result_of([addr, out]() -> result<> {
      return flash_detail::read<Mem, gap>(size, addr, out);
    });
  }

private:
  template <int B>
  static auto erase_in(std::uint32_t cr, milliseconds timeout) -> result<> {
    if (auto r = ready<B>(timeout); not r) {
      return r;
    }
    detail::set_reg<"flash", name<"cr", B>>(G, cr);
    detail::set_reg<"flash", name<"cr", B>>(G, cr | start);
    auto const r = wait<B>(timeout);
    detail::set_reg<"flash", name<"cr", B>>(G, lock);
    return r;
  }

  template <int B>
  static auto program_in(std::uint32_t    addr,
                         std::byte const *in,
                         milliseconds     timeout) -> result<> {
    if (auto r = ready<B>(timeout); not r) {
      return r;
    }
    detail::set_reg<"flash", name<"cr", B>>(G, pg | psize32);
    std::array<std::uint32_t, program_size / 4> v{};
    std::memcpy(v.data(), in, program_size);
    auto *const p = reinterpret_cast<std::uint32_t volatile *>(
      Mem::base() + flash_detail::mapped<size, gap>(addr));
    for (std::size_t k = 0; k < v.size(); ++k) {
      p[k] = v[k]; // the word's last write starts programming
    }
    auto const r = wait<B>(timeout);
    detail::set_reg<"flash", name<"cr", B>>(G, lock);
    return r;
  }

  // Unlocked (only when locked: a second key sequence locks until reset),
  // idle, old flags cleared.
  template <int B>
  static auto ready(milliseconds timeout) -> result<> {
    if ((detail::get_reg<"flash", name<"cr", B>>(G) & lock) != 0U) {
      detail::set_reg<"flash", name<"keyr", B>>(G, flash_detail::key1);
      detail::set_reg<"flash", name<"keyr", B>>(G, flash_detail::key2);
    }
    if (auto r = idle<B>(timeout); not r) {
      return r;
    }
    detail::set_reg<"flash", clear_reg<B>>(G, clear);
    return {};
  }

  template <int B>
  static auto idle(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while ((detail::get_reg<"flash", name<"sr", B>>(G) & (bsy | qw)) != 0U) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

  template <int B>
  static auto wait(milliseconds timeout) -> result<> {
    if (auto r = idle<B>(timeout); not r) {
      return r;
    }
    auto const sr = detail::get_reg<"flash", flags_reg<B>>(G);
    if ((sr & (wrperr | bad)) != 0U) {
      detail::set_reg<"flash", clear_reg<B>>(G, clear);
      return std::unexpected((sr & wrperr) != 0U ? Error::denied : Error::bus);
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
