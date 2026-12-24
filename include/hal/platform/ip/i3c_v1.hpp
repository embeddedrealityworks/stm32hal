#pragma once

/// @defgroup i3c_v1 i3c_v1
/// @ingroup ip
/// I3C controller (H5, U3, N6) as a polled hal::i3c_bus: ENTDAA dynamic
/// address assignment, private SDR transfers, broadcast and direct CCCs, and
/// in-band interrupts from the targets assign() found (the first four, in
/// DEVR1-4). Each message is a control word in CR; data goes byte by byte
/// through TDR/RDR; the frame ends with FCF, or ERRF and SER says why.
///
/// Timing from the kernel clock (the APB clock at reset) for a pure I3C bus:
/// 12.5 MHz push-pull, 200 ns open-drain low, 1 us bus available, 40 ns bus
/// free.
///
/// shortcut: pure I3C bus timings (legacy I2C targets need slower open-drain
/// and bus free times), SDR only, no DMA, no target mode, no hot-join; a direct
/// CCC reads when its code is a GET (0x8B to 0x95), else writes. Add a config
/// with the first mixed bus.
#include <hal/i3c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup i3c_v1
/// @{

/// @cond INTERNAL
namespace i3c_detail {
  /// The register name prefix: "i3c_cr" (H5), "i3c1_cr", "i3c2_cr".
  template <auto G>
  constexpr auto prefix() {
    if constexpr (detail::has_reg<"i3c", "i3c1_cr", G>) {
      return stdx::ct_string{"i3c1_"};
    } else if constexpr (detail::has_reg<"i3c", "i3c2_cr", G>) {
      return stdx::ct_string{"i3c2_"};
    } else {
      return stdx::ct_string{"i3c_"};
    }
  }

  /// Kernel clock cycles, minus one, for at least ns nanoseconds.
  constexpr auto cycles(std::uint32_t hz, std::uint32_t ns) -> std::uint32_t {
    auto const c = (std::uint64_t{hz} * ns + 999'999'999U) / 1'000'000'000U;
    return c == 0 ? 0U : static_cast<std::uint32_t>(c - 1);
  }

  /// Message types (CR.MTYPE).
  enum mtype : std::uint32_t { mt_private = 2, mt_direct = 3, mt_ccc = 6 };

  /// A control word: MEND, MTYPE, address (or CCC code) with RNW, DCNT.
  constexpr auto word(mtype         t,
                      std::uint32_t addr_or_code,
                      bool          read,
                      std::size_t   n,
                      bool          end) -> std::uint32_t {
    auto const target = t == mt_ccc
                          ? addr_or_code << 16
                          : (addr_or_code << 1 | (read ? 1U : 0U)) << 16;
    return (end ? 1U << 31 : 0U) | std::uint32_t{t} << 27 | target |
           static_cast<std::uint32_t>(n & 0xFFFF);
  }

  /// EVR flags (CEVR clears the same bits).
  constexpr std::uint32_t cfnff = 1U << 2, txfnff = 1U << 4, rxfnef = 1U << 5,
                          fcf = 1U << 9, errf = 1U << 11, ibif = 1U << 15;
  /// SER: DNACK, ANACK, COVR, DOVR.
  constexpr std::uint32_t dnack = 1U << 9, anack = 1U << 8, overruns = 3U << 6;

  /// A direct CCC that reads from its target.
  constexpr auto is_get(std::uint8_t code) -> bool {
    return code >= 0x8B and code <= 0x95;
  }

  constexpr std::uint8_t broadcast = 0x7E, entdaa = 0x07;
} // namespace i3c_detail

/// @endcond

/// I3C controller.
/// @tparam G the instance (`mcu::i3c1`, H5 `mcu::i3c`).
template <auto G>
struct i3c_v1 {
  static constexpr auto pre = i3c_detail::prefix<G>();
  static_assert(detail::has_reg<"i3c", pre + stdx::ct_string{"cr"}, G>,
                "hal: not an I3C instance");
  static constexpr std::uint32_t kernel = bus_hz<G>;
  /// TIMINGR0: SCLH_I2C, SCLL_OD, SCLH_I3C, SCLL_PP. TIMINGR1: FREE, AVAL.
  static constexpr std::uint32_t pp     = i3c_detail::cycles(kernel, 40),
                                 od     = i3c_detail::cycles(kernel, 200),
                                 aval   = i3c_detail::cycles(kernel, 1000),
                                 free   = i3c_detail::cycles(kernel, 40);
  static_assert(od <= 0xFF and aval <= 0xFF and free <= 0x7F,
                "hal: I3C kernel clock too fast for the timing fields");
  static constexpr std::uint32_t timingr0 = od << 24 | od << 16 | pp << 8 | pp;
  static constexpr std::uint32_t timingr1 = free << 16 | aval;
  /// The controller's own dynamic address; assign() hands out the ones after
  /// it.
  static constexpr std::uint8_t  own      = 0x08;

  /// Clock, controller role, timings, own address, on.
  static auto init() -> result<> {
    enable_clock<G>();
    set<"cfgr">(0);
    set<"timingr0">(timingr0);
    set<"timingr1">(timingr1);
    set<"devr0">(std::uint32_t{own} << 1 | 1U); // DA, DAVAL
    set<"cfgr">(1U << 1);                       // CRINIT
    set<"cfgr">(1U << 1 | 1U);                  // EN
    next = own + 1;
    return {};
  }

  /// ENTDAA: each target that answers gets the next free dynamic address; the
  /// first four may raise in-band interrupts.
  /// @return the number of targets assigned this time, Error::timeout or
  /// Error::bus.
  static auto assign(milliseconds t) -> result<std::uint8_t> {
    std::uint8_t found = 0;
    unsigned     id    = 0; // bytes of the current target's PID, BCR, DCR read
    auto const r = run({i3c_detail::word(i3c_detail::mt_ccc, i3c_detail::entdaa,
                                         false, 0, true)},
                       t, [&](std::uint32_t evr) {
                         if ((evr & i3c_detail::rxfnef) != 0) {
                           static_cast<void>(get<"rdr">());
                           ++id;
                         }
                         if ((evr & i3c_detail::txfnff) != 0 and id >= 8) {
                           set<"tdr">(std::uint32_t{next} << 1);
                           if (found < 4) {
                             set_dev(found + 1, next);
                           }
                           ++next;
                           ++found;
                           id = 0;
                         }
                       });
    // The address NACK that ends ENTDAA when nobody (else) answers.
    if (not r and r.error() != Error::nack) {
      return std::unexpected(r.error());
    }
    return found;
  }

  /// A private write then read, either part empty; a repeated start between.
  /// @return Error::nack (address or data), Error::overrun, Error::bus,
  /// Error::timeout.
  static auto transfer(std::uint8_t               addr,
                       std::span<std::byte const> tx,
                       std::span<std::byte>       rx,
                       milliseconds               t) -> result<> {
    using namespace i3c_detail;
    if (rx.empty()) {
      return io({word(mt_private, addr, false, tx.size(), true)}, tx, rx, t);
    }
    if (tx.empty()) {
      return io({word(mt_private, addr, true, rx.size(), true)}, tx, rx, t);
    }
    return io({word(mt_private, addr, false, tx.size(), false),
               word(mt_private, addr, true, rx.size(), true)},
              tx, rx, t);
  }

  /// A common command: broadcast (addr 0x7E: data written to all) or direct
  /// (data read from addr for a GET, else written to it).
  static auto ccc(std::uint8_t         code,
                  std::uint8_t         addr,
                  std::span<std::byte> data,
                  milliseconds         t) -> result<> {
    using namespace i3c_detail;
    if (addr == broadcast) {
      return io({word(mt_ccc, code, false, data.size(), true)}, data, {}, t);
    }
    auto const head = word(mt_ccc, code, false, 0, false);
    if (is_get(code)) {
      return io({head, word(mt_direct, addr, true, data.size(), true)}, {},
                data, t);
    }
    return io({head, word(mt_direct, addr, false, data.size(), true)}, data, {},
              t);
  }

  /// Until a target raises an in-band interrupt (its payload is dropped).
  /// @return its dynamic address, or Error::timeout.
  static auto ibi(milliseconds t) -> result<std::uint8_t> {
    auto const expired = clock{}.deadline(t);
    while ((get<"evr">() & i3c_detail::ibif) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    auto const who = static_cast<std::uint8_t>(get<"rmr">() >> 17 & 0x7FU);
    static_cast<void>(get<"ibidr">());
    set<"cevr">(i3c_detail::ibif);
    return who;
  }

  /// The next dynamic address assign() hands out.
  static inline std::uint8_t next = own + 1;

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"i3c", pre + R>(G, v);
  }

  template <stdx::ct_string R>
  static auto get() -> std::uint32_t {
    return detail::get_reg<"i3c", pre + R>(G);
  }

  /// DEVRn: DA, IBIACK (n 1 to 4).
  static void set_dev(unsigned n, std::uint8_t da) {
    auto const v = 1U << 16 | std::uint32_t{da} << 1;
    switch (n) {
    case 1:
      set<"devr1">(v);
      break;
    case 2:
      set<"devr2">(v);
      break;
    case 3:
      set<"devr3">(v);
      break;
    default:
      set<"devr4">(v);
      break;
    }
  }

  /// The control words, tx fed and rx filled as the frame asks.
  static auto io(std::initializer_list<std::uint32_t> words,
                 std::span<std::byte const>           tx,
                 std::span<std::byte>                 rx,
                 milliseconds                         t) -> result<> {
    std::size_t i = 0, o = 0;
    return run(words, t, [&](std::uint32_t evr) {
      if ((evr & i3c_detail::txfnff) != 0 and i < tx.size()) {
        set<"tdr">(std::to_integer<std::uint32_t>(tx[i++]));
      }
      if ((evr & i3c_detail::rxfnef) != 0) {
        auto const b = static_cast<std::byte>(get<"rdr">());
        if (o < rx.size()) {
          rx[o++] = b;
        }
      }
    });
  }

  /// Queues words as the control FIFO takes them, calls step with EVR until
  /// FCF, an error or the timeout; flushes the FIFOs on failure.
  static auto run(std::initializer_list<std::uint32_t> words,
                  milliseconds                         t,
                  auto                               &&step) -> result<> {
    using namespace i3c_detail;
    set<"cevr">(~0U);
    auto const expired = clock{}.deadline(t);
    auto       w       = words.begin();
    while (true) {
      auto const evr = get<"evr">();
      if ((evr & errf) != 0) {
        auto const ser = get<"ser">();
        set<"cevr">(errf);
        return fail((ser & (anack | dnack)) != 0 ? Error::nack
                    : (ser & overruns) != 0      ? Error::overrun
                                                 : Error::bus);
      }
      if (w != words.end() and (evr & cfnff) != 0) {
        set<"cr">(*w++);
      }
      step(evr);
      // Done once the frame is and the RX FIFO is empty (step took at most one
      // byte).
      if ((evr & fcf) != 0 and (evr & rxfnef) == 0 and w == words.end()) {
        set<"cevr">(fcf);
        return {};
      }
      if (expired()) {
        return fail(Error::timeout);
      }
    }
  }

  /// CFLUSH, TXFLUSH, RXFLUSH; the error.
  static auto fail(Error e) -> result<> {
    set<"cfgr">(1U << 21 | 1U << 13 | 1U << 9 | 1U << 1 | 1U);
    return std::unexpected(e);
  }
};

/// @}
} // namespace erworks::hal::ip
