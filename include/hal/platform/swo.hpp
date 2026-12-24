#pragma once

/// @defgroup swo SWO
/// SWO output for cib logging: ITM stimulus port 0 through the TPIU in NRZ
/// (UART) mode at Hz baud, from HCLK. A cib component, listed next to
/// hal::system; it is a destination for cib's binary (string catalog) logger,
/// its iterator a sink for the text logger hal::log::config:
///
/// @code
/// using swo = hal::swo<>;  // 2 MHz
/// template <> inline auto logging::config<> = logging::binary::config{swo{}};
/// // or hal::log::config{swo::iterator{}}
/// cib::components<hal::system, swo, app>
/// @endcode
///
/// Needs an ITM (Cortex-M3/M4/M7) and the SWO pin (PB3 on F1/F4) left to the
/// debug unit; the reader (ST-LINK, CubeProgrammer SWV, OpenOCD, probe-rs) must
/// use the same baud and the HCLK as trace clock.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/system.hpp>

#include <stm32/clock.hpp>
#include <stm32/common/bittypes.hpp>
#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <groov/groov.hpp>
#include <stdx/span.hpp>

#include <cstddef>
#include <cstdint>
#include <iterator>

namespace erworks::hal {
/// @addtogroup swo
/// @{

/// SWO trace output, a cib component: ITM port 0 through the TPIU at Hz baud.
/// @tparam Hz the SWO baud; must divide HCLK exactly.
template <std::uint32_t Hz = 2'000'000>
struct swo {
  /// The trace clock: HCLK.
  static constexpr std::uint32_t hclk = mcu::config::clocks::hclk_hz;
  static_assert(hclk % Hz == 0, "hal: SWO baud must divide HCLK exactly");
  /// TPIU ACPR: HCLK / Hz - 1.
  static constexpr std::uint32_t prescaler = (hclk / Hz) - 1;
  static_assert(prescaler < (1U << 13U), "hal: SWO baud too slow for HCLK");

  /// A 4-byte ITM packet is 5 bytes on the wire, 50 bit times; each poll takes
  /// at least one HCLK cycle, so this many polls outlast two packets.
  static constexpr std::uint32_t ready_polls = 2 * 50 * (hclk / Hz);

  /// Tracing on, port 0 enabled and the FIFO taking data; writes are dropped
  /// otherwise. Logging runs with interrupts off (cib's critical section), so
  /// a trace port that stops draining must not hang the program: unlike CMSIS
  /// ITM_SendChar, the FIFOREADY wait is bounded.
  static auto ready() -> bool {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    if (groov::sync_read(mcu::itm / "tcr.itmena"_f) != bit_enable::ENABLE or
        (groov::sync_read(mcu::itm / "ter.ter"_f) & 1U) == 0) {
      return false;
    }
    for (std::uint32_t i = 0; i < ready_polls; ++i) {
      if (groov::sync_read(mcu::itm / "u8.u8"_f) != 0) { // FIFOREADY
        return true;
      }
    }
    return false;
  }

  /// Sends one character on port 0; dropped when tracing is off or stalled.
  /// @param c the character.
  static void put(char c) {
    using namespace groov::literals;
    if (ready()) {
      groov::sync_write(mcu::itm("u8.u8"_f = static_cast<std::uint8_t>(c)));
    }
  }

  /// Binary log destination (logging::binary::config{swo{}}): each MIPI Sys-T
  /// word goes out as one 4-byte ITM packet.
  /// @param packet the words.
  template <std::size_t N>
  auto operator()(stdx::span<std::uint32_t const, N> packet) const -> void {
    using namespace groov::literals;
    for (std::uint32_t const w : packet) {
      if (not ready()) {
        return;
      }
      groov::sync_write(mcu::itm("u32.u32"_f = w));
    }
  }

  /// An output iterator writing to SWO, for fmt::format_to and
  /// hal::log::config.
  struct iterator {
    /// @cond INTERNAL
    using iterator_category = std::output_iterator_tag;
    using value_type        = void;
    using difference_type   = std::ptrdiff_t;
    using pointer           = void;
    using reference         = void;

    auto operator*() -> iterator & {
      return *this;
    }

    auto operator++() -> iterator & {
      return *this;
    }

    auto operator++(int) -> iterator {
      return *this;
    }

    /// @endcond
    /// Writes c to SWO (put()).
    auto operator=(char c) -> iterator & {
      put(c);
      return *this;
    }
  };

  /// Turns tracing on: TRCENA, async SWO pin, TPIU NRZ at Hz, ITM port 0.
  static constexpr auto start = flow::action<"hal_swo">([] {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    // Trace on: ITM and TPIU need TRCENA before they take writes.
    groov::sync_write(mcu::coredebug("demcr.trcena"_f = bit_enable::ENABLE));
    // Asynchronous trace (mode 0) on the SWO pin.
    detail::set<"dbgmcu", "cr">(mcu::debug, detail::value<"trace_ioen">{1},
                                detail::value<"trace_mode">{0});
    groov::sync_write(mcu::tpiu("sppr.txmode"_f = std::uint8_t{2})); // NRZ
    groov::sync_write(
      mcu::tpiu("acpr.prescaler"_f = static_cast<std::uint16_t>(prescaler)));
    // Formatter off: ITM bytes go out as they are.
    groov::sync_write(mcu::tpiu("ffcr.trigin"_f  = bit_enable::ENABLE,
                                "ffcr.enfcont"_f = bit_enable::DISABLE));
    groov::sync_write(mcu::itm("lar.lar"_f = 0xC5AC'CE55U)); // unlock
    groov::sync_write(mcu::itm("tcr.tracebusid"_f = std::uint8_t{1},
                               "tcr.itmena"_f     = bit_enable::ENABLE));
    groov::sync_write(mcu::itm("ter.ter"_f = 1U)); // stimulus port 0
  });

  /// After the clock tree: the baud divides its HCLK.
  constexpr static auto config = cib::config(
    cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *start));
};

/// @}
} // namespace erworks::hal
