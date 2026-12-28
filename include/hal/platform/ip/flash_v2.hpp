#pragma once

/// @defgroup flash_v2 flash_v2
/// @ingroup ip
/// Internal page flash, PNB in CR: C0, G0, G4, L4, L5, U0, WB, WL with
/// 64-bit programming, U3, U5 and WBA with 128-bit (quad words; 8 KB pages,
/// 4 KB on U3). Pages
/// of 2 KB (4 KB on L4+ and WB, but 2 KB on WB1x); dual-bank parts (CR has
/// BKER) split the flash in two equal banks. TrustZone parts use the non-secure
/// NSCR/NSSR/NSKEYR. Polled, with time limits on hal::clock. The bit positions
/// are the same on all of them (RM0440, RM0444, RM0351, RM0434); some SVDs
/// leave STRT out, so CR is written whole.
///
/// shortcut: dual-bank G0B/G0C number bank 2's pages on from bank 1 (PNB
/// 256+, BKER set); L4/G4 restart PNB at 0. The default DBANK/DUALBANK
/// option bytes are assumed (G4 cat. 3: dual bank, 2 KB pages); a part set
/// single-bank needs Page = 4096 and no bank split.
///
/// Addresses count without a gap, but bank 2 of G47x and G48x is always mapped
/// at 0x08040000 (RM0440 table 7), behind a gap with 256 KB or less.
///
/// The banks can be swapped (hal::options::swap_banks()) on G47x, G48x, L47x to
/// L4Ax (1 MB), L4+, L5, G0B1 and G0C1. BKER goes by the bank, not by where it
/// is mapped, so erase() looks at which is first.
#include <hal/platform/ip/flash_v1.hpp> // mapped_flash, flash_detail

#include <stm32/mcu.hpp>

#include <array>
#include <optional>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup flash_v2
/// @{

/// @cond INTERNAL
namespace flash_detail {
  /// G0, L5: whether the banks were swapped when the option bit for it was
  /// written, as OPTR shows the new one before the reset puts it into force.
  template <auto G>
  inline std::optional<bool> swap_in_force{};
} // namespace flash_detail

/// @endcond

/// Page flash, 64- or 128-bit programming.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size (the cross file's stm32_flash_kb).
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_dwords {
  static constexpr auto cr = flash_detail::reg<G, "cr">; ///< CR, NSCR or NSCR1.
  static constexpr auto sr = flash_detail::reg<G, "sr">; ///< SR or NSSR.
  /// U5, WBA: quad words (SR.WDW, "wait data to write", only there).
  static constexpr bool quad = detail::has_field<"flash", sr, "wdw", G>;
  static constexpr std::uint32_t size = Kb * 1024U; ///< Bytes.
  static constexpr std::uint32_t program_size =
    quad ? 16 : 8; ///< Double or quad words.
  /// By line where the registers don't tell.
  static constexpr std::string_view line = mcu::config::mcu_line;
  /// L4P, L4Q, L4R, L4S.
  static constexpr bool l4_plus = line.starts_with("l4") and line[2] >= 'p';
  /// Erase page bytes: U5/WBA (NSCR) 8 KB; U3 (plain CR, quad words), L4+,
  /// WB3x and WB5x 4 KB; the others 2 KB (WB1x and WL too).
  static constexpr std::uint32_t page =
    quad ? (std::string_view{cr} == "cr" ? 4096U : 8192U)
    : l4_plus or (line.starts_with("wb") and not line.starts_with("wb1"))
      ? 4096U
      : 2048U;
  /// Two banks of size / 2, each numbering its pages from 0 (L4, G4, L5,
  /// U5) or on from bank 1 (G0). L5 names it NSBKER.
  /// L41x to L46x have a single bank, whatever their SVD says; G0C1's SVD lacks
  /// BKER. shortcut: L5 assumes DBANK=1 (the default: 2 KB pages, two banks).
  static constexpr bool dual_bank =
    (detail::has_field<"flash", cr, "bker", G> or
     detail::has_field<"flash", cr, "nsbker", G> or line == "g0c1") and
    not(line.starts_with("l4") and line[2] <= '6') and
    (Kb > 128 or line.starts_with("g4"));
  /// Bytes between the banks.
  static constexpr std::uint32_t gap =
    dual_bank and line.starts_with("g4") ? 0x40000U - size / 2 : 0U;
  static constexpr bool g0_banks =
    dual_bank and detail::has_field<"flash", sr, "cfgbsy", G>;
  /// SYSCFG's FB_MODE tells which bank is first (G4, L4).
  static constexpr bool fb_mode =
    dual_bank and (line.starts_with("g4") or line.starts_with("l4"));
  /// OPTR does: SWAP_BANK, or nSWAP_BANK (G0).
  static constexpr bool swap_bit = g0_banks or line.starts_with("l5");
  /// Its banks can be swapped. shortcut: not on L47x to L4Ax with 512 KB or
  /// less, where the manual says that the other bank is not at the middle of
  /// the flash then.
  static constexpr bool swaps =
    dual_bank and
    (swap_bit or l4_plus or line.starts_with("g4") or (fb_mode and Kb == 1024));
  /// BFB2, SWAP_BANK or nSWAP_BANK in OPTR.
  static constexpr std::uint32_t swap = 1U << 20;

  // SR and CR bits.
  static constexpr std::uint32_t progerr = 1U << 3, wrperr = 1U << 4,
                                 bad = 0x3E2U, // OPERR, PGAERR..FASTERR
    bsy = 1U << 16, cfgbsy = 1U << 18;
  static constexpr std::uint32_t pg = 1U << 0, per = 1U << 1, strt = 1U << 16,
                                 lock = 1U << 31,
                                 bker = 1U << (g0_banks ? 13 : 11);

  /// The page holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / page * page, page};
  }

  /// Bank 2 is mapped first.
  static auto swapped() -> bool {
    if constexpr (dual_bank and fb_mode) {
      enable_clock<mcu::exticr>();
      return [](auto syscfg) {
        return detail::get<"syscfg", "memrmp", "fb_mode">(syscfg) != 0;
      }(mcu::exticr);
    } else if constexpr (dual_bank and swap_bit) {
      return flash_detail::swap_in_force<G>.value_or(
        ((detail::get_reg<"flash", "optr">(G) & swap) != 0) != g0_banks);
    } else {
      return false;
    }
  }

  /// Where addr is when the banks are not swapped, as erase_cr() wants it.
  static auto unswapped(std::uint32_t addr) -> std::uint32_t {
    return swapped() ? (addr + size / 2) % size : addr;
  }

  /// CR for erasing the page at addr: PNB and the bank.
  static constexpr auto erase_cr(std::uint32_t addr) -> std::uint32_t {
    auto       n     = addr / page;
    bool const bank2 = dual_bank and addr >= size / 2;
    if (bank2 and not g0_banks) {
      n -= size / 2 / page;
    }
    return per | n << 3 | (bank2 ? bker : 0U);
  }

  /// Erases the page holding addr (about 25 ms).
  /// @return a sender; fails with Error::denied (write-protected, or past the
  /// end), Error::bus, Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      if (auto r = ready(flash_detail::erase_limit); not r) {
        return r;
      }
      auto const v = erase_cr(unswapped(addr));
      detail::set_reg<"flash", cr>(G, v);
      detail::set_reg<"flash", cr>(G, v | strt);
      auto const r = flash_detail::wait<G, bsy, wrperr, bad | progerr>(
        flash_detail::erase_limit);
      detail::set_reg<"flash", cr>(G, lock);
      if constexpr (detail::has_field<"flash", "acr", "dcrst", G>) {
        flash_detail::flush_caches<G>();
      }
      return r;
    });
  }

  /// Programs double (quad) words into erased flash.
  /// @return a sender; fails with Error::denied (protected, misaligned, past
  /// the end), Error::bus (not erased, or a sequence error), Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % program_size != 0 or in.size() % program_size != 0 or
          addr > size or in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      if (auto r = ready(flash_detail::program_limit); not r) {
        return r;
      }
      detail::set_reg<"flash", cr>(G, pg);
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += program_size) {
        std::array<std::uint32_t, program_size / 4> v{};
        std::memcpy(v.data(), in.data() + i, program_size);
        auto *const p = reinterpret_cast<std::uint32_t volatile *>(
          Mem::base() + flash_detail::mapped<size, gap>(
                          addr + static_cast<std::uint32_t>(i)));
        for (std::size_t k = 0; k < v.size(); ++k) {
          p[k] = v[k]; // in address order; the last write starts programming
        }
        r = flash_detail::wait<G, bsy, wrperr, bad | progerr>(
          flash_detail::program_limit);
      }
      detail::set_reg<"flash", cr>(G, lock);
      if constexpr (detail::has_field<"flash", "acr", "dcrst", G>) {
        flash_detail::flush_caches<G>();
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
  // Unlocked, idle (CFGBSY too, where there is one), and old errors cleared:
  // a PGSERR left over blocks the next operation.
  static auto ready(milliseconds timeout) -> result<> {
    flash_detail::unlock<G, lock>();
    auto const expired = clock{}.deadline(timeout);
    while ((detail::get_reg<"flash", sr>(G) & (bsy | cfgbsy)) != 0U) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    detail::set_reg<"flash", sr>(G, bad | progerr | wrperr | 1U); // and EOP
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
