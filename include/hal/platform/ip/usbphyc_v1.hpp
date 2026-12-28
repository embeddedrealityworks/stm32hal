#pragma once

/// @defgroup usbphyc_v1 usbphyc_v1
/// @ingroup ip
/// USBPHYC: the high-speed PHY inside F723, F730 and F733, on the OTG HS core
/// (pins PB14 and PB15, no pin setup). Its PLL runs from HSE. The address is
/// ST's headers': only F730's SVD has the block.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup usbphyc_v1
/// @{

/// The PHY.
/// @tparam Mem word access (mapped_words on the chip).
template <typename Mem>
struct usbphyc_v1 {
  static constexpr std::uintptr_t pll = 0x4001'7C00, tune = 0x4001'7C0C,
                                  ldo = 0x4001'7C18; ///< Registers.

  /// PLL1.SEL for an HSE frequency; -1: the PHY can't use it.
  static constexpr auto pll_select(std::uint32_t hse) -> int {
    switch (hse) {
    case 12'000'000:
      return 0;
    case 12'500'000:
      return 2;
    case 16'000'000:
      return 3;
    case 24'000'000:
      return 4;
    case 25'000'000:
      return 5;
    case 32'000'000:
      return 7;
    default:
      return -1;
    }
  }

  /// The OTG HS core's ULPI clock and the PHY's own.
  static void enable_clocks() {
    [](auto rcc) {
      detail::set<"rcc", "ahb1enr">(rcc, detail::value<"otghsulpien">{1});
      detail::set<"rcc", "apb2enr">(rcc, detail::value<"usbphycen">{1});
    }(mcu::rcc);
  }

  /// The regulator, then the PLL, which takes 2 ms.
  /// @tparam Hse its frequency; 0 when it doesn't run.
  template <std::uint32_t Hse>
  static void start() {
    static_assert(pll_select(Hse) >= 0,
                  "hal: the high-speed USB PHY needs HSE as the clock's "
                  "source, at 12, 12.5, 16, 24, 25 or 32 MHz");
    Mem::store(ldo, Mem::load(ldo) | 1U << 2); // on, though SVDs say "disable"
    for (std::uint32_t i = 0; i < 100'000 and (Mem::load(ldo) & 1U << 1) == 0;
         ++i) {}
    constexpr auto sel = static_cast<std::uint32_t>(pll_select(Hse)) << 1;
    Mem::store(pll, sel);
    Mem::store(tune, Mem::load(tune) | 0xF13U); // ST's USB_HS_PHYC_TUNE_VALUE
    Mem::store(pll, sel | 1U);
    clock{}.delay(3 * mp_units::si::milli<mp_units::si::second>);
  }
};

/// @}
} // namespace erworks::hal::ip
