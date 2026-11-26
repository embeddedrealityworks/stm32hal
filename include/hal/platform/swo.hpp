#pragma once

// SWO output for cib logging: ITM stimulus port 0 through the TPIU in NRZ
// (UART) mode at Hz baud, from HCLK. A cib component, listed next to
// hal::system; its iterator is the sink for hal::log::config:
//
//   using swo = hal::swo<>;  // 2 MHz
//   template <> inline auto logging::config<> = hal::log::config{swo::iterator{}};
//   cib::components<hal::system, swo, app>
//
// Needs an ITM (Cortex-M3/M4/M7) and the SWO pin (PB3 on F1/F4) left to the
// debug unit; the reader (ST-LINK, CubeProgrammer SWV, OpenOCD, probe-rs) must
// use the same baud and the HCLK as trace clock.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/system.hpp>

#include <stm32/clock.hpp>
#include <stm32/common/bittypes.hpp>
#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <groov/groov.hpp>

#include <cstddef>
#include <cstdint>
#include <iterator>

namespace erworks::hal {

template <std::uint32_t Hz = 2'000'000>
struct swo {
  static constexpr std::uint32_t hclk = mcu::config::clocks::hclk_hz;
  static_assert(hclk % Hz == 0, "hal: SWO baud must divide HCLK exactly");
  static constexpr std::uint32_t prescaler = (hclk / Hz) - 1;
  static_assert(prescaler < (1U << 13U), "hal: SWO baud too slow for HCLK");

  // Drops the character when tracing is off, like CMSIS ITM_SendChar.
  static void put(char c) {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    if (groov::sync_read(mcu::itm / "tcr.itmena"_f) != bit_enable::ENABLE or
        (groov::sync_read(mcu::itm / "ter.ter"_f) & 1U) == 0) {
      return;
    }
    while (groov::sync_read(mcu::itm / "u8.u8"_f) == 0) {} // FIFOREADY
    groov::sync_write(mcu::itm("u8.u8"_f = static_cast<std::uint8_t>(c)));
  }

  // An output iterator writing to SWO, for fmt::format_to.
  struct iterator {
    using iterator_category = std::output_iterator_tag;
    using value_type        = void;
    using difference_type   = std::ptrdiff_t;
    using pointer           = void;
    using reference         = void;

    auto operator*() -> iterator & { return *this; }
    auto operator++() -> iterator & { return *this; }
    auto operator++(int) -> iterator { return *this; }
    auto operator=(char c) -> iterator & {
      put(c);
      return *this;
    }
  };

  static constexpr auto start = flow::action<"hal_swo">([] {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    // Trace on: ITM and TPIU need TRCENA before they take writes.
    groov::sync_write(mcu::coredebug("demcr.trcena"_f = bit_enable::ENABLE));
    // Asynchronous trace (mode 0) on the SWO pin.
    detail::set<"dbgmcu", "cr">(mcu::debug, detail::value<"trace_ioen">{1},
                                detail::value<"trace_mode">{0});
    groov::sync_write(mcu::tpiu("sppr.txmode"_f = std::uint8_t{2})); // NRZ
    groov::sync_write(mcu::tpiu("acpr.prescaler"_f = static_cast<std::uint16_t>(prescaler)));
    // Formatter off: ITM bytes go out as they are.
    groov::sync_write(mcu::tpiu("ffcr.trigin"_f  = bit_enable::ENABLE,
                                "ffcr.enfcont"_f = bit_enable::DISABLE));
    groov::sync_write(mcu::itm("lar.lar"_f = 0xC5AC'CE55U)); // unlock
    groov::sync_write(mcu::itm("tcr.tracebusid"_f = std::uint8_t{1},
                               "tcr.itmena"_f     = bit_enable::ENABLE));
    groov::sync_write(mcu::itm("ter.ter"_f = 1U)); // stimulus port 0
  });

  // After the clock tree: the baud divides its HCLK.
  constexpr static auto config =
    cib::config(cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *start));
};

} // namespace erworks::hal
