#pragma once

/// @defgroup flash_cmd flash_cmd
/// @ingroup ip
/// Command-driven flash (FLASH_CTRL: WB05, WB06, WB07, WB09, WL3x): ADDRESS
/// takes the word offset from the start of flash, DATA0 the word, COMMAND
/// starts it (ERASE 0x11 for a 2 KB page, WRITE 0x33 for one word), and
/// IRQRAW.CMDDONE says it ended. Flash is mapped at 0x1004_0000. Erased
/// flash reads 0xFF.
///
/// shortcut: WL3x's UNLOCK012/UNLOCK3 are left at reset; if its pages turn
/// out locked there, write them before erase(). Command codes from ST's
/// drivers; neither part checked on hardware.
#include <hal/platform/ip/flash_v1.hpp> // mapped_flash, flash_detail

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

namespace erworks::hal::ip {
/// @addtogroup flash_cmd
/// @{

/// Where FLASH_CTRL parts map flash.
struct mapped_flash_ctrl {
  static auto base() -> std::uintptr_t {
    return 0x1004'0000U;
  }
};

/// FLASH_CTRL flash: a hal::flash_memory.
/// @tparam G the instance (`mcu::flash_ctrl`).
/// @tparam Kb the flash size.
/// @tparam Mem where flash is mapped (the default: 0x1004_0000).
template <auto G, std::uint32_t Kb, typename Mem = mapped_flash>
struct flash_cmd {
  using M = std::
    conditional_t<std::is_same_v<Mem, mapped_flash>, mapped_flash_ctrl, Mem>;
  static constexpr std::uint32_t size = Kb * 1024U, program_size = 4,
                                 page      = 2048;
  static constexpr std::uint32_t erase_cmd = 0x11, write_cmd = 0x33;
  /// IRQRAW: CMDDONE 0, CMDSTART 1, CMDBUSYERR 2, ILLCMD 3; write 1 to clear.
  static constexpr std::uint32_t done = 1U << 0, errors = 3U << 2, all = 0x3FU;

  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / page * page, page};
  }

  /// Erases the page holding addr.
  /// @return a sender; fails with Error::denied (past the end), Error::bus,
  /// Error::timeout.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      return command(addr / page * page, erase_cmd, flash_detail::erase_limit);
    });
  }

  /// Programs words into erased flash.
  /// @return a sender; fails with Error::denied (misaligned, past the end),
  /// Error::bus, Error::timeout.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (addr % program_size != 0 or in.size() % program_size != 0 or
          addr > size or in.size() > size - addr) {
        return std::unexpected(Error::denied);
      }
      result<> r{};
      for (std::size_t i = 0; i < in.size() and r; i += program_size) {
        std::uint32_t w{};
        std::memcpy(&w, in.data() + i, program_size);
        detail::set_reg<"flash", "data0">(G, w);
        r = command(addr + static_cast<std::uint32_t>(i), write_cmd,
                    flash_detail::program_limit);
      }
      return r;
    });
  }

  /// Reads flash as memory.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return result_of([addr, out]() -> result<> {
      return flash_detail::read<M>(size, addr, out);
    });
  }

private:
  static auto command(std::uint32_t addr,
                      std::uint32_t cmd,
                      milliseconds  timeout) -> result<> {
    detail::set_reg<"flash", "irqraw">(G, all);
    detail::set_reg<"flash", "address">(G, addr / 4);
    detail::set_reg<"flash", "command">(G, cmd);
    auto const expired = clock{}.deadline(timeout);
    while (true) {
      auto const raw = detail::get_reg<"flash", "irqraw">(G);
      if ((raw & errors) != 0U) {
        detail::set_reg<"flash", "irqraw">(G, all);
        return std::unexpected(Error::bus);
      }
      if ((raw & done) != 0U) {
        detail::set_reg<"flash", "irqraw">(G, all);
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::ip
