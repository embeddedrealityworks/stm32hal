#pragma once

/// @defgroup flash_v3 flash_v3
/// @ingroup ip
/// Internal flash with PECR (L0, L1): pages of 128 bytes (L0) or 256 (L1),
/// word programming, two-stage unlock (PEKEYR, then PRGKEYR). Polled,
/// time limits on hal::clock (RM0377 3.3, RM0038 3.4).
///
/// Erased flash reads 0x00 here, not 0xFF: hal::flash_memory users that
/// look for 0xFF (settings::store, fwupdate's erased check) need that
/// handled before they run on L0/L1.
/// shortcut: no inversion in the driver (firmware images must stay as
/// written); add an erased-value constant to flash_memory when an L0/L1
/// board stores settings.
#include <hal/platform/ip/flash_v1.hpp> // mapped_flash, flash_detail

namespace erworks::hal::ip {
/// @addtogroup flash_v3
/// @{

/// PECR page flash, word programming.
/// @tparam G the instance (`mcu::flash`).
/// @tparam Kb the flash size (the cross file's stm32_flash_kb).
/// @tparam Mem where the flash is mapped.
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_pecr {
  static constexpr std::uint32_t size         = Kb * 1024U; ///< Bytes.
  static constexpr std::uint32_t program_size = 4;          ///< Words.
  /// Erase page bytes: L0 (OPTR) 128, L1 (OBR) 256.
  static constexpr std::uint32_t page =
    detail::has_reg<"flash", "optr", G> ? 128U : 256U;

  // PECR, SR bits.
  static constexpr std::uint32_t pelock = 1U << 0, prglock = 1U << 1,
                                 prog = 1U << 3, erase_bit = 1U << 9;
  static constexpr std::uint32_t
                                 bsy    = 1U << 0,
                                 wrperr = 1U << 8,
                                 bad = 1U << 9 | 1U << 10 | 1U << 16 |
                                       1U << 17; // PGAERR, SIZERR, NOTZEROERR, FWWERR
  static constexpr std::uint32_t pekey1 = 0x89AB'CDEFU, pekey2 = 0x0203'0405U;
  static constexpr std::uint32_t prgkey1 = 0x8C9D'AEBFU, prgkey2 = 0x1314'1516U;

  /// The page holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / page * page, page};
  }

  /// Erases the page holding addr (to 0x00).
  /// @return a sender; fails with Error::denied (write-protected, or past the
  /// end), Error::bus, Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      unlock();
      detail::set_reg<"flash", "pecr">(G, erase_bit | prog);
      *reinterpret_cast<std::uint32_t volatile *>(
        Mem::base() + addr / page * page) = 0; // starts the erase
      auto const r =
        flash_detail::wait<G, bsy, wrperr, bad>(flash_detail::erase_limit);
      lock();
      return r;
    });
  }

  /// Programs words into erased flash.
  /// @return a sender; fails with Error::denied (protected, misaligned, past
  /// the end), Error::bus (not erased, or a size error), Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % 4 != 0 or in.size() % 4 != 0 or addr > size or
          in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      unlock();
      detail::set_reg<"flash", "pecr">(G, 0U);
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += 4) {
        std::uint32_t v = 0;
        std::memcpy(&v, in.data() + i, 4);
        *reinterpret_cast<std::uint32_t volatile *>(Mem::base() + addr + i) = v;
        r =
          flash_detail::wait<G, bsy, wrperr, bad>(flash_detail::program_limit);
      }
      lock();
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

private:
  // PELOCK off with PEKEYR, then PRGLOCK with PRGKEYR; a wrong sequence
  // locks until reset, so each only when still locked. Old errors cleared.
  static void unlock() {
    if ((detail::get_reg<"flash", "pecr">(G) & pelock) != 0U) {
      detail::set_reg<"flash", "pekeyr">(G, pekey1);
      detail::set_reg<"flash", "pekeyr">(G, pekey2);
    }
    if ((detail::get_reg<"flash", "pecr">(G) & prglock) != 0U) {
      detail::set_reg<"flash", "prgkeyr">(G, prgkey1);
      detail::set_reg<"flash", "prgkeyr">(G, prgkey2);
    }
    detail::set_reg<"flash", "sr">(G, wrperr | bad);
  }

  static void lock() {
    detail::set_reg<"flash", "pecr">(G, pelock);
  }
};

/// @}
} // namespace erworks::hal::ip
