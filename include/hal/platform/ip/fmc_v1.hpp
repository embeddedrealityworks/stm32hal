#pragma once

/// @defgroup fmc_v1 fmc_v1
/// @ingroup ip
/// FSMC/FMC (F1, F2, F3, F4, F7, G4, H5, H7, L1, L4, L5, U5): memory-mapped
/// banks as hal::memory_bank. NOR/PSRAM/SRAM sub-banks NE1-NE4 at
/// 0x60000000 + 64 MB each, asynchronous mode 1, timings from
/// memory_config in kernel (AHB) clocks; SDRAM banks SDNE0/SDNE1 at
/// 0xC0000000/0xD0000000 (F42x, F7, H5, H7) through the JEDEC init
/// sequence, SDCLK = HCLK / 2. The application sets the pins.
///
/// shortcut: no NAND, synchronous (burst) NOR/PSRAM, extended mode or
/// N6's FMC; FMCEN is set where the part data names it (H5, H7, U5).
#include <hal/memory.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <cstddef>
#include <cstdint>
#include <expected>

namespace erworks::hal::ip {
/// @addtogroup fmc_v1
/// @{

/// @cond INTERNAL
namespace fmc_detail {
  /// BCR1's address (the registers' base), by group and prefix.
  template <auto G>
  constexpr auto regs() -> std::uintptr_t {
    if constexpr (detail::has_reg<"fsmc", "bcr1", G>) {
      return detail::reg_address<"fsmc", "bcr1">(G);
    } else if constexpr (detail::has_reg<"fmc", "bcr1", G>) {
      return detail::reg_address<"fmc", "bcr1">(G);
    } else if constexpr (detail::has_reg<"fmc", "fmc_bcr1", G>) {
      return detail::reg_address<"fmc", "fmc_bcr1">(G);
    } else {
      return 0;
    }
  }

  template <auto G>
  constexpr bool has_fmcen = detail::has_field<"fmc", "bcr1", "fmcen", G> or
                             detail::has_field<"fmc", "fmc_bcr1", "fmcen", G>;
  template <auto G>
  constexpr bool has_sdram =
    detail::has_reg<"fmc", "sdcr1", G> or detail::has_reg<"fsmc", "sdcr1", G> or
    detail::has_reg<"fmc", "fmc_sdcr1", G>;
  /// N6: SDCR1 has SDEN; a different SDRAM controller.
  template <auto G>
  constexpr bool n6_style = detail::has_field<"fmc", "fmc_sdcr1", "sden", G>;

  /// Clocks covering ns at hz, at least lo, at most hi.
  constexpr auto clocks(std::uint32_t ns,
                        std::uint32_t hz,
                        std::uint32_t lo,
                        std::uint32_t hi) -> std::uint32_t {
    auto const c = static_cast<std::uint32_t>(
      (std::uint64_t{ns} * hz + 999'999'999U) / 1'000'000'000U);
    return c < lo ? lo : (c > hi ? hi : c);
  }

  /// The 2-bit width code: 8, 16, 32 bits.
  constexpr auto width_code(std::uint8_t w) -> std::uint32_t {
    return w == 8 ? 0U : (w == 16 ? 1U : 2U);
  }

  constexpr auto log2(std::uint32_t v) -> std::uint32_t {
    std::uint32_t n = 0;
    while (v > 1) {
      v >>= 1;
      ++n;
    }
    return n;
  }

  /// BTR: ADDSET, ADDHLD 1, DATAST, BUSTURN, access mode A.
  constexpr auto btr(memory_config const &c, std::uint32_t hz)
    -> std::uint32_t {
    return clocks(c.bus_turnaround, hz, 0, 15) << 16 |
           clocks(c.data_setup, hz, 1, 255) << 8 | 1U << 4 |
           clocks(c.address_setup, hz, 0, 15);
  }

  /// BCR: MBKEN, MTYP, MWID, FACCEN for NOR, WREN.
  constexpr auto bcr(memory_config const &c) -> std::uint32_t {
    std::uint32_t const mtyp =
      c.kind == MemoryKind::nor ? 2U : (c.kind == MemoryKind::psram ? 1U : 0U);
    return 1U << 12 | (c.kind == MemoryKind::nor ? 1U << 6 : 0U) |
           width_code(c.width) << 4 | mtyp << 2 | 1U;
  }

  /// SDCR bank fields: NC, NR, MWID, 4 internal banks, CAS; common (SDCR1
  /// only): SDCLK HCLK/2, RBURST.
  constexpr auto sdcr(memory_config const &c) -> std::uint32_t {
    return (c.cas_latency & 3U) << 7 | 1U << 6 | width_code(c.width) << 4 |
           (log2(c.rows) - 11U) << 2 | (log2(c.columns) - 8U);
  }

  inline constexpr std::uint32_t sdcr_common = 1U << 12 | 2U << 10;

  /// SDTR from sdclk: TMRD 2, TXSR, TRAS, TRC, TWR, TRP, TRCD (each n - 1).
  constexpr auto sdtr(memory_config const &c, std::uint32_t sdclk)
    -> std::uint32_t {
    auto f = [sdclk](std::uint32_t ns) {
      return clocks(ns, sdclk, 1, 16) - 1U;
    };
    return f(c.data_setup) << 24 | f(c.bus_turnaround) << 20 |
           f(c.write_recovery) << 16 | f(c.row_cycle) << 12 | f(c.ras) << 8 |
           f(c.self_refresh_exit) << 4 | 1U;
  }

  /// SDRTR.COUNT: one row refreshed every refresh/rows, less 20 clocks of
  /// margin.
  constexpr auto refresh_count(memory_config const &c, std::uint32_t sdclk)
    -> std::uint32_t {
    return static_cast<std::uint32_t>(std::uint64_t{c.refresh_us} *
                                      (sdclk / 1'000'000U) / c.rows) -
           20U;
  }
} // namespace fmc_detail

/// @endcond

/// A NOR/PSRAM/SRAM sub-bank.
/// @tparam G the instance (`mcu::fsmc`, `mcu::fmc`).
/// @tparam Bank 1 to 4 (NE1-NE4).
/// @tparam C kind, width, timings.
/// @tparam Mem register access (mapped_words on the chip).
template <auto G, unsigned Bank, memory_config C, typename Mem = mapped_words>
struct fmc_sram_v1 {
  static_assert(Bank >= 1 and Bank <= 4, "hal: FMC NOR/SRAM banks are 1 to 4");
  static_assert(C.kind != MemoryKind::sdram, "hal: SDRAM is hal::sdram_bank");
  static_assert(C.width == 8 or C.width == 16 or C.width == 32,
                "hal: FMC widths are 8, 16, 32");
  static constexpr std::uintptr_t regs = fmc_detail::regs<G>();
  static_assert(regs != 0, "hal: not an FSMC/FMC instance");
  static constexpr std::uintptr_t bcr       = 8U * (Bank - 1U),
                                  btr       = bcr + 4U; ///< Offsets.
  static constexpr std::uint32_t  btr_value = fmc_detail::btr(C, bus_hz<G>);
  static constexpr std::size_t    size = 64U << 20U; ///< The sub-bank's window.

  /// Timings, then the bank on (and the FMC, where it has FMCEN).
  static auto init(milliseconds) -> result<> {
    enable_clock<G>();
    Mem::store(regs + btr, btr_value);
    Mem::store(regs + bcr,
               fmc_detail::bcr(C) |
                 (fmc_detail::has_fmcen<G> and Bank == 1 ? 1U << 31 : 0U));
    if constexpr (fmc_detail::has_fmcen<G> and Bank != 1) {
      Mem::store(regs, Mem::load(regs) | 1U << 31);
    }
    return {};
  }

  /// The sub-bank: 0x60000000 + 64 MB per bank.
  static auto base() -> std::byte * {
    return reinterpret_cast<std::byte *>(0x6000'0000U + (Bank - 1U) * size);
  }
};

/// An SDRAM bank.
/// @tparam G the instance (`mcu::fmc`).
/// @tparam Bank 1 (SDNE0, at 0xC0000000) or 2 (SDNE1, at 0xD0000000).
/// @tparam C width, geometry, timings, CAS latency, refresh.
/// @tparam Mem register access (mapped_words on the chip).
template <auto G, unsigned Bank, memory_config C, typename Mem = mapped_words>
struct fmc_sdram_v1 {
  static_assert(Bank == 1 or Bank == 2, "hal: FMC SDRAM banks are 1 and 2");
  static_assert(fmc_detail::has_sdram<G> and not fmc_detail::n6_style<G>,
                "hal: no (supported) FMC SDRAM controller here");
  static_assert(C.width == 8 or C.width == 16 or C.width == 32,
                "hal: FMC widths are 8, 16, 32");
  static_assert(C.cas_latency >= 1 and C.cas_latency <= 3,
                "hal: SDRAM CAS latency 1 to 3");
  static_assert(C.columns >= 256 and C.columns <= 2048 and C.rows >= 2048 and
                  C.rows <= 8192,
                "hal: SDRAM 256-2048 columns, 2048-8192 rows");
  static constexpr std::uintptr_t regs  = fmc_detail::regs<G>();
  /// Offsets.
  static constexpr std::uintptr_t sdcr1 = 0x140, sdcr2 = 0x144, sdtr1 = 0x148,
                                  sdtr2 = 0x14C, sdcmr = 0x150, sdrtr = 0x154,
                                  sdsr  = 0x158;
  static constexpr std::uint32_t  sdclk = bus_hz<G> / 2;
  static constexpr std::size_t    size  = std::size_t{C.rows} * C.columns * 4U *
                                          (C.width / 8U); ///< 4 internal banks.
  /// SDCMR: the target bank (CTB1 bit 4, CTB2 bit 3).
  static constexpr std::uint32_t  target = Bank == 1 ? 1U << 4 : 1U << 3;
  /// The mode register: burst 1, sequential, CAS latency, single-location
  /// writes.
  static constexpr std::uint32_t  mode = 1U << 9 | std::uint32_t{C.cas_latency}
                                                     << 4;

  /// Controller set up, then clock on, precharge all, 8 auto-refreshes,
  /// mode register, refresh rate.
  /// @return Error::timeout when the controller stays busy past t.
  static auto init(milliseconds t) -> result<> {
    enable_clock<G>();
    if constexpr (Bank == 1) {
      Mem::store(regs + sdcr1, fmc_detail::sdcr_common | fmc_detail::sdcr(C));
      Mem::store(regs + sdtr1, fmc_detail::sdtr(C, sdclk));
    } else { // SDCLK, RBURST, TRC, TRP come from bank 1's registers
      Mem::store(regs + sdcr1, (Mem::load(regs + sdcr1) & ~0x7000U) |
                                 fmc_detail::sdcr_common);
      Mem::store(regs + sdcr2, fmc_detail::sdcr(C));
      Mem::store(regs + sdtr1, (Mem::load(regs + sdtr1) & ~0x00F0'F000U) |
                                 (fmc_detail::sdtr(C, sdclk) & 0x00F0'F000U));
      Mem::store(regs + sdtr2, fmc_detail::sdtr(C, sdclk));
    }
    if constexpr (fmc_detail::has_fmcen<G>) {
      Mem::store(regs, Mem::load(regs) | 1U << 31);
    }
    auto const expired = clock{}.deadline(t);
    auto       cmd     = [&expired](std::uint32_t v) -> result<> {
      Mem::store(regs + sdcmr, v | target);
      while ((Mem::load(regs + sdsr) & 1U << 5) != 0) { // BUSY
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return {};
    };
    if (auto r = cmd(1U); not r) { // clock configuration enable
      return r;
    }
    clock{}.delay(
      1 *
      mp_units::si::milli<mp_units::si::second>); // 100 us of clock at least
    for (auto v :
         {2U, 3U | 7U << 5,
          4U | mode << 9}) { // PALL, 8 auto-refresh, load mode register
      if (auto r = cmd(v); not r) {
        return r;
      }
    }
    Mem::store(regs + sdrtr, fmc_detail::refresh_count(C, sdclk) << 1);
    return {};
  }

  /// The bank: 0xC0000000 or 0xD0000000.
  static auto base() -> std::byte * {
    return reinterpret_cast<std::byte *>(Bank == 1 ? 0xC000'0000U
                                                   : 0xD000'0000U);
  }
};

/// @}
} // namespace erworks::hal::ip
