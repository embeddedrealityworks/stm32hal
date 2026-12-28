#pragma once

/// @defgroup octospi_v1 octospi_v1
/// @ingroup ip
/// OCTOSPI (L4+, L5, U5, H5, H7, U3), XSPI (H7R/S, N6) and HSPI (U5): one
/// register map, a polled hal::qspi_bus. Indirect transfers through the
/// FIFO a byte at a time, and memory-mapped reads; single to octal lines,
/// SDR. The kernel clock is taken as the AHB clock (L4+/L5/U5 reset to
/// SYSCLK, the same without an AHB prescaler; H7 HCLK3).
///
/// Where an I/O manager sits in front (OCTOSPIM: L4+, U5, H7; XSPIM: H7R/S,
/// N6) its reset routing (port n from instance n) is kept; the application
/// enables its clock, and sets the pins.
///
/// shortcut: no DTR, DQS, HyperBus, alternate bytes, auto-polling, DMA or
/// memory-mapped writes; add them when a board needs them.
#include <hal/platform/ip/quadspi_v1.hpp>

namespace erworks::hal::ip {
/// @addtogroup octospi_v1
/// @{

/// @cond INTERNAL
namespace octospi_detail {
  /// CR's address (offset 0): the group and register prefix differ by layout.
  template <auto G>
  constexpr auto regs() -> std::uintptr_t {
    if constexpr (detail::has_reg<"octospi", "cr", G>) {
      return detail::reg_address<"octospi", "cr">(G);
    } else if constexpr (detail::has_reg<"octospi", "octospi_cr", G>) {
      return detail::reg_address<"octospi", "octospi_cr">(G);
    } else if constexpr (detail::has_reg<"octospi", "octospi1_cr", G>) {
      return detail::reg_address<"octospi", "octospi1_cr">(G);
    } else if constexpr (detail::has_reg<"xspi", "xspi_cr", G>) {
      return detail::reg_address<"xspi", "xspi_cr">(G);
    } else if constexpr (detail::has_reg<"hspi", "hspi_cr", G>) {
      return detail::reg_address<"hspi", "hspi_cr">(G);
    } else {
      return 0;
    }
  }

  /// DCR1 has DLYBYP (bit 3): the delay block is bypassed then.
  template <auto G>
  constexpr bool has_dlyb =
    detail::has_field<"octospi", "dcr1", "dlybyp", G> or
    detail::has_field<"octospi", "octospi_dcr1", "dlybyp", G> or
    detail::has_field<"octospi", "octospi1_dcr1", "dlybyp", G> or
    detail::has_field<"hspi", "hspi_dcr1", "dlybyp", G>;
} // namespace octospi_detail

/// @endcond

/// OCTOSPI, XSPI or HSPI.
/// @tparam G the instance (`mcu::octospi1`, `mcu::octospi`, `mcu::xspi1`,
/// `mcu::hspi1`).
/// @tparam C clock limit and flash size.
/// @tparam Mem register access (mapped_words on the chip).
/// @tparam Dma no_dma, or a hal::dma for read() and write().
template <auto        G,
          qspi_config C = qspi_config{},
          typename Mem  = mapped_words,
          typename Dma  = no_dma>
struct octospi_v1 :
  qspi_detail::streams_for<octospi_v1<G, C, Mem, Dma>, G, Mem, Dma> {
  /// Register offsets.
  static constexpr std::uintptr_t cr = 0x000, dcr1 = 0x008, dcr2 = 0x00C,
                                  sr = 0x020, fcr = 0x024, dlr = 0x040,
                                  ar = 0x048, dr = 0x050, ccr = 0x100,
                                  tcr = 0x108, ir = 0x110;
  static constexpr std::uintptr_t regs = octospi_detail::regs<G>();
  static_assert(regs != 0, "hal: not an OCTOSPI/XSPI/HSPI instance");
  static constexpr std::uintptr_t window =
    qspi_detail::window(std::string_view{decltype(G)::name});
  /// DCR2.PRESCALER for C.max_speed from the kernel clock.
  static constexpr std::uint32_t prescaler = qspi_detail::prescaler(
    kernel_hz<G>,
    static_cast<std::uint32_t>(
      C.max_speed.numerical_value_in(mp_units::si::hertz)));

  /// Clock, device size, 2-cycle chip select high time, delay block bypassed,
  /// on.
  static auto init() -> result<> {
    enable_clock<G>();
    wr(cr, 0);
    wr(dcr1, (C.size_log2 - 1U) << 16 | 1U << 8 |
               (octospi_detail::has_dlyb<G> ? 1U << 3 : 0U)); // DEVSIZE, CSHT
    wr(dcr2, prescaler);
    wr(cr, 1U); // EN
    return {};
  }

  /// One indirect command; tx writes, rx reads (one of them, or neither).
  /// @return Error::denied (both tx and rx, a bad address size),
  /// Error::timeout, Error::bus (TEF).
  static auto transfer(qspi_command const           &c,
                       std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t>       rx,
                       milliseconds                  t) -> result<> {
    return flow::transfer(c, tx, rx, t);
  }

  /// Memory-mapped reads with the read command (its address is ignored).
  static auto map(qspi_command const &c) -> result<> {
    if (auto r = flow::idle(
          clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>));
        not r) {
      return r;
    }
    return setup(c, 3U, c.data_lines != QspiLines::none);
  }

  /// The mapped memory.
  static auto base() -> std::byte const * {
    return reinterpret_cast<std::byte const *>(window);
  }

  /// @cond INTERNAL
  /// CR.FMODE (0 write, 1 read, 3 mapped), TCR, CCR, then IR, which starts
  /// a command without an address.
  static auto setup(qspi_command const &c, std::uint32_t fmode, bool data)
    -> result<> {
    using qspi_detail::lines;
    if (c.address_bytes == 0 or c.address_bytes > 4) {
      return std::unexpected(Error::denied);
    }
    wr(cr, (rd(cr) & ~(3U << 28)) | fmode << 28);
    wr(tcr, 1U << 30 | (c.dummy_cycles & 0x1FU)); // SSHIFT, DCYC
    wr(ccr, (data ? lines(c.data_lines) : 0U) << 24 |
              (c.address_lines != QspiLines::none ? c.address_bytes - 1U : 0U)
                << 12 |
              lines(c.address_lines) << 8 |
              lines(c.instruction_lines)); // ISIZE 8 bits
    wr(ir, c.instruction); // mapped mode keeps it for each access
    return {};
  }

  /// AR starts a command with an address.
  static void start(qspi_command const &c) {
    if (c.address_lines != QspiLines::none) {
      wr(ar, c.address);
    }
  }

  /// @endcond

private:
  using flow = qspi_detail::flow<octospi_v1, Mem>;

  static auto rd(std::uintptr_t o) -> std::uint32_t {
    return Mem::load(regs + o);
  }

  static void wr(std::uintptr_t o, std::uint32_t v) {
    Mem::store(regs + o, v);
  }
};

/// @}
} // namespace erworks::hal::ip
