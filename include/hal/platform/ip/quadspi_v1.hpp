#pragma once

/// @defgroup quadspi_v1 quadspi_v1
/// @ingroup ip
/// QUADSPI (F4, F7, G4, H7, L4, WB): a polled hal::qspi_bus. Indirect
/// transfers through the FIFO a byte at a time, and memory-mapped reads.
/// The kernel clock is taken as the AHB clock (the reset choice; H7's
/// QSPISEL 0 is HCLK3). The application sets the pins.
///
/// With a Dma, read() and write() are senders that leave the CPU free and
/// complete from the QUADSPI's interrupt.
///
/// F412, F413, F446, F469 and F479: while the DMA2 stream here runs, no other
/// DMA2 stream may serve an APB2 peripheral (ES0305 2.1.8: corrupt data).
///
/// shortcut: no dual-flash, DDR, alternate bytes or auto-polling; add them when
/// a board needs them.
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/detail/with_irq.hpp>
#include <hal/platform/ip/dma_v1.hpp> // no_dma, DmaDir
#include <hal/platform/ip/mapped_words.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/qspi.hpp>
#include <hal/sender.hpp>

#include <async/concepts.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <string_view>
#include <type_traits>

namespace erworks::hal::ip {
/// @addtogroup quadspi_v1
/// @{

/// @cond INTERNAL
namespace qspi_detail {
  /// Clock / (p + 1) at or under max; 255 at most.
  constexpr auto prescaler(std::uint32_t clk, std::uint32_t max)
    -> std::uint32_t {
    auto const p = (clk + max - 1) / max;
    return p == 0 ? 0 : (p > 256 ? 255 : p - 1);
  }

  /// The memory-mapped window by instance name: the first instance at
  /// 0x90000000, the second 0x70000000, XSPI3 0x80000000, HSPI1 0xA0000000.
  /// shortcut: from the reference manuals, not the part data (it has none).
  constexpr auto window(std::string_view name) -> std::uintptr_t {
    if (name.starts_with("hspi")) {
      return 0xA000'0000U;
    }
    if (name.find('2') != std::string_view::npos) {
      return 0x7000'0000U;
    }
    if (name.find('3') != std::string_view::npos) {
      return 0x8000'0000U;
    }
    return 0x9000'0000U;
  }

  /// A phase's line count as the IPs encode it (0 none ... 4 octal).
  constexpr auto lines(QspiLines l) -> std::uint32_t {
    return static_cast<std::uint32_t>(l);
  }

  /// SR/FCR bits, the same on QUADSPI and OCTOSPI.
  inline constexpr std::uint32_t tef = 1U << 0, tcf = 1U << 1, ftf = 1U << 2,
                                 busy = 1U << 5;

  /// The indirect transfer both IPs share. Ip gives the offsets (sr, fcr,
  /// dlr, dr, cr), regs, and setup(cmd, fmode) / start(cmd); Mem the access.
  template <typename Ip, typename Mem>
  struct flow {
    static auto rd(std::uintptr_t o) -> std::uint32_t {
      return Mem::load(Ip::regs + o);
    }

    static void wr(std::uintptr_t o, std::uint32_t v) {
      Mem::store(Ip::regs + o, v);
    }

    /// Out of memory-mapped mode (ABORT) when the IP is busy.
    template <typename E>
    static auto idle(E const &expired) -> result<> {
      if ((rd(Ip::sr) & busy) != 0) {
        wr(Ip::cr, rd(Ip::cr) | 1U << 1); // ABORT
      }
      while ((rd(Ip::sr) & busy) != 0) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return {};
    }

    static auto transfer(qspi_command const           &c,
                         std::span<std::uint8_t const> tx,
                         std::span<std::uint8_t>       rx,
                         milliseconds                  t) -> result<> {
      if (not tx.empty() and not rx.empty()) {
        return std::unexpected(Error::denied); // half duplex
      }
      auto const expired = clock{}.deadline(t);
      if (auto r = idle(expired); not r) {
        return r;
      }
      bool const        reading = not rx.empty();
      std::size_t const n =
        c.data_lines == QspiLines::none ? 0 : (reading ? rx.size() : tx.size());
      wr(Ip::fcr, tef | tcf);
      if (n != 0) {
        wr(Ip::dlr, static_cast<std::uint32_t>(n - 1));
      }
      if (auto r = Ip::setup(c, reading ? 1U : 0U, n != 0); not r) {
        return r;
      }
      Ip::start(c);
      for (std::size_t i = 0; i < n; ++i) {
        while ((rd(Ip::sr) & (ftf | tef)) == 0) {
          if (expired()) {
            return abort(Error::timeout);
          }
        }
        if ((rd(Ip::sr) & tef) != 0) {
          return abort(Error::bus);
        }
        if (reading) {
          rx[i] = Mem::load8(Ip::regs + Ip::dr);
        } else {
          Mem::store8(Ip::regs + Ip::dr, tx[i]);
        }
      }
      while ((rd(Ip::sr) & (tcf | tef)) == 0) {
        if (expired()) {
          return abort(Error::timeout);
        }
      }
      auto const s = rd(Ip::sr);
      wr(Ip::fcr, tef | tcf);
      return (s & tef) != 0 ? std::unexpected(Error::bus) : result<>{};
    }

    static auto abort(Error e) -> result<> {
      wr(Ip::cr, rd(Ip::cr) | 1U << 1);
      wr(Ip::fcr, tef | tcf);
      return std::unexpected(e);
    }
  };

  /// read() and write() with a Dma, for both IPs.
  template <typename Ip, auto G, typename Mem, typename Dma>
  struct streams : detail::with_irq<Ip, G> {
    static_assert(
      requires { Dma::instance; },
      "hal: QSPI's Dma is a hal::dma with its request");

    /// The most one command moves: every DMA counts that many bytes.
    static constexpr std::size_t most = 0x8000;

    /// One indirect read. More than 32 KiB goes in several commands, each
    /// further on, so c needs an address then.
    /// @param c the command, with data lines.
    /// @param rx filled; it must live until the sender completes.
    /// @return completes with the last byte; fails with Error::denied (no data
    /// lines, too long, a bad command), Error::bus. Give it a timeout.
    [[nodiscard]] static auto read(qspi_command const     &c,
                                   std::span<std::uint8_t> rx) -> async::sender
      auto {
      struct state {
        qspi_command            c;
        std::span<std::uint8_t> left;
        bool                    more = true;
      };

      return repeat_while(
        state{c, rx},
        [](state const &s) {
          return s.more;
        },
        [](state &s) {
          auto const now = s.c;
          bool const part =
            s.left.size() > most and s.c.address_lines != QspiLines::none;
          auto const rx  = part ? s.left.first(most) : s.left;
          s.left         = s.left.subspan(rx.size());
          s.c.address   += static_cast<std::uint32_t>(rx.size());
          s.more         = not s.left.empty();
          return detail::finish_on<trigger>(
            [now, rx] {
              begin(now, rx.data(), rx.size(), true);
            },
            stopped);
        });
    }

    /// One indirect write, or with no tx a command alone (write enable).
    /// @param c the command.
    /// @param tx up to 32 KiB, for a flash a page; it must live until the
    /// sender completes.
    /// @return as read().
    [[nodiscard]] static auto write(qspi_command const           &c,
                                    std::span<std::uint8_t const> tx = {})
      -> async::sender auto {
      return detail::finish_on<trigger>(
        [c, tx] {
          begin(c, tx.data(), tx.size(), false);
        },
        stopped);
    }

    /// Transfer complete, or an error.
    static void on_irq() {
      auto const s = flow::rd(Ip::sr);
      if ((flow::rd(Ip::cr) & tcie) == 0 or (s & (tcf | tef)) == 0) {
        return;
      }
      flow::wr(Ip::cr, flow::rd(Ip::cr) & ~(tcie | teie)); // DMAEN stays
      result<> r{};
      if ((s & tef) != 0) {
        r = std::unexpected(Error::bus);
      } else if (reading) {
        // The DMA is still taking the last bytes from the FIFO.
        r = detail::poll([]() -> result<bool> {
          auto const end = Dma::finished();
          if (end and not *end) {
            return std::unexpected(end->error());
          }
          return end.has_value();
        });
      }
      if (r) { // or the next command would abort this one
        r = detail::poll([] {
          return (flow::rd(Ip::sr) & busy) == 0;
        });
      }
      off();
      if (not r) {
        static_cast<void>(flow::abort(r.error()));
      }
      detail::finish<trigger>(r);
    }

  private:
    using flow = qspi_detail::flow<Ip, Mem>;
    static constexpr auto trigger =
      decltype(G)::name + stdx::ct_string{"_qspi"};
    /// CR: DMAEN, FTHRES (bytes less one), TEIE, TCIE.
    static constexpr std::uint32_t dmaen = 1U << 2, fthres = 0x1FU << 8,
                                   teie = 1U << 16, tcie = 1U << 17;
    static inline bool             reading = false;

    static void
      begin(qspi_command const &c, void const *p, std::size_t n, bool in) {
      if (auto r = start(c, p, n, in); not r) {
        off();
        detail::finish<trigger>(r);
      }
    }

    static auto
      start(qspi_command const &c, void const *p, std::size_t n, bool in)
        -> result<> {
      if (n > most or (n != 0) != (c.data_lines != QspiLines::none)) {
        return std::unexpected(Error::denied);
      }
      if (auto r = flow::idle(
            clock{}.deadline(10 * mp_units::si::milli<mp_units::si::second>));
          not r) {
        return r;
      }
      reading = in;
      flow::wr(Ip::fcr, tef | tcf);
      // Words where the span is: a request for each four bytes in the FIFO.
      bool const words =
        n % 4 == 0 and reinterpret_cast<std::uintptr_t>(p) % 4 == 0;
      if (n != 0) {
        flow::wr(Ip::cr, (flow::rd(Ip::cr) & ~fthres) | (words ? 3U << 8 : 0U));
        flow::wr(Ip::dlr, static_cast<std::uint32_t>(n - 1));
        Dma::init();
        auto const dir = in ? DmaDir::to_memory : DmaDir::to_peripheral;
        auto const dr  = static_cast<std::uint32_t>(Ip::regs + Ip::dr);
        if (words) {
          Dma::template start<4>(dir, dr, p, static_cast<std::uint16_t>(n / 4));
        } else {
          Dma::template start<1>(dir, dr, p, static_cast<std::uint16_t>(n));
        }
      }
      if (auto r = Ip::setup(c, in ? 1U : 0U, n != 0); not r) {
        return r;
      }
      Ip::start(c);
      // DMAEN last, as ST's HAL.
      flow::wr(Ip::cr, flow::rd(Ip::cr) | (n != 0 ? dmaen : 0U) | teie | tcie);
      return {};
    }

    /// The DMA and the interrupts off; the FIFO threshold back to a byte, as
    /// transfer() has it.
    static void off() {
      flow::wr(Ip::cr, flow::rd(Ip::cr) & ~(dmaen | fthres | teie | tcie));
      Dma::stop();
      flow::wr(Ip::fcr, tef | tcf);
    }

    /// Stopped (a timeout): the span is free again.
    static void stopped() {
      off();
      static_cast<void>(flow::abort(Error::timeout));
    }
  };

  /// What an IP adds to transfer() for Dma.
  template <typename Ip, auto G, typename Mem, typename Dma>
  using streams_for = std::conditional_t<std::is_same_v<Dma, no_dma>,
                                         detail::no_irq,
                                         streams<Ip, G, Mem, Dma>>;
} // namespace qspi_detail

/// @endcond

/// QUADSPI.
/// @tparam G the instance (`mcu::quadspi`).
/// @tparam C clock limit and flash size.
/// @tparam Mem register access (mapped_words on the chip).
/// @tparam Dma no_dma, or a hal::dma for read() and write().
template <auto        G,
          qspi_config C = qspi_config{},
          typename Mem  = mapped_words,
          typename Dma  = no_dma>
struct quadspi_v1 :
  qspi_detail::streams_for<quadspi_v1<G, C, Mem, Dma>, G, Mem, Dma> {
  /// Register offsets.
  static constexpr std::uintptr_t cr = 0x00, dcr = 0x04, sr = 0x08, fcr = 0x0C,
                                  dlr = 0x10, ccr = 0x14, ar = 0x18, dr = 0x20;
  static constexpr std::uintptr_t regs = [] {
    if constexpr (detail::has_reg<"quadspi", "cr", G>) {
      return detail::reg_address<"quadspi", "cr">(G);
    } else {
      return detail::reg_address<"quadspi", "quadspi_cr">(G);
    }
  }();
  static constexpr std::uintptr_t window =
    qspi_detail::window(std::string_view{decltype(G)::name});
  /// CR.PRESCALER for C.max_speed from the kernel clock.
  static constexpr std::uint32_t prescaler = qspi_detail::prescaler(
    kernel_hz<G>,
    static_cast<std::uint32_t>(
      C.max_speed.numerical_value_in(mp_units::si::hertz)));

  /// Clock, flash size, 2-cycle chip select high time, half-cycle sample shift,
  /// on.
  static auto init() -> result<> {
    enable_clock<G>();
    wr(cr, 0);
    wr(dcr, (C.size_log2 - 1U) << 16 | 1U << 8); // FSIZE, CSHT 2 cycles
    wr(cr, prescaler << 24 | 1U << 4 | 1U);      // PRESCALER, SSHIFT, EN
    return {};
  }

  /// One indirect command; tx writes, rx reads (one of them, or neither).
  /// @return Error::denied (octal lines, both tx and rx), Error::timeout,
  /// Error::bus (TEF).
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

  /// The mapped flash.
  static auto base() -> std::byte const * {
    return reinterpret_cast<std::byte const *>(window);
  }

  /// @cond INTERNAL
  /// CCR for c in fmode (0 write, 1 read, 3 mapped): starts the command when it
  /// has neither address nor data.
  static auto setup(qspi_command const &c, std::uint32_t fmode, bool data)
    -> result<> {
    using qspi_detail::lines;
    if (c.instruction_lines == QspiLines::octal or
        c.address_lines == QspiLines::octal or
        c.data_lines == QspiLines::octal or c.address_bytes == 0 or
        c.address_bytes > 4) {
      return std::unexpected(Error::denied);
    }
    wr(ccr, fmode << 26 | (data ? lines(c.data_lines) : 0U) << 24 |
              (c.dummy_cycles & 0x1FU) << 18 |
              (c.address_lines != QspiLines::none ? c.address_bytes - 1U : 0U)
                << 12 |
              lines(c.address_lines) << 10 | lines(c.instruction_lines) << 8 |
              c.instruction);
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
  using flow = qspi_detail::flow<quadspi_v1, Mem>;

  static void wr(std::uintptr_t o, std::uint32_t v) {
    Mem::store(regs + o, v);
  }
};

/// @}
} // namespace erworks::hal::ip
