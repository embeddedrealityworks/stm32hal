#pragma once

/// @file
/// Peripheral clock enable and bus frequency, found by name in the part's RCC:
/// "i2c1" is apb1enr.i2c1en on F1 and F4, "gpioa" is apb2enr.iopaen on F1 and
/// ahb1enr.gpioaen on F4.
#include <hal/platform/detail/regs.hpp>

#include <stm32/clock.hpp>
#include <stm32/mcu.hpp>

#include <stdx/ct_string.hpp>
#include <stdx/type_traits.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal {
namespace detail {

  using rcc_t = decltype(mcu::rcc);

  enum class Bus : std::uint8_t { ahb, apb1, apb2, none };

  struct enable_bit {
    Bus bus;
    int reg;   ///< index into enable_regs
    int field; ///< index into the candidate names
  };

  /// Enable registers: F1 to F4 (AHB2: F2/F4 OTG FS, RNG), G4/L4/WB
  /// (APB1ENR1/2, AHB2/3), C0/G0/U0 (APBENR1/2, IOPENR: one APB), WBA
  /// (AHB4ENR: PWR). Add a
  /// family's names here.
  inline constexpr std::string_view enable_regs[] = {
    "apb1enr", "apb2enr", "ahb1enr", "ahbenr",  "ahb2enr", "apb1enr1",
    "apb1enr2", "ahb3enr", "apbenr1", "apbenr2", "iopenr", "ahb4enr"};
  inline constexpr Bus enable_buses[] = {Bus::apb1, Bus::apb2, Bus::ahb,  Bus::ahb,
                                         Bus::ahb,  Bus::apb1, Bus::apb1, Bus::ahb,
                                         Bus::apb1, Bus::apb1, Bus::ahb,  Bus::ahb};

  template <int I>
  constexpr auto enable_reg = [] {
    constexpr auto                s = enable_regs[I];
    stdx::ct_string<s.size() + 1> out{s.data(), s.size()};
    return out;
  }();

  /// <name>en, and the F1 spellings: GPIO ports are iop<x>en, the single CAN
  /// is canen; F3 ADC pairs share one bit (adc12en, adc34en); F3's usb_fs is usben,
  /// its syscfg_comp_opamp syscfgen.
  template <stdx::ct_string Name>
  constexpr auto enable_names() {
    constexpr std::string_view n{Name};
    constexpr auto             en = Name + stdx::ct_string{"en"};
    if constexpr (n.starts_with("gpio") and n.size() == 5) {
      char const s[] = {'i', 'o', 'p', n[4], 'e', 'n', 0};
      return std::pair{
        en, stdx::ct_string<7>{s, 6}
      };
    } else if constexpr (n == "can1") {
      return std::pair{en, stdx::ct_string{"canen"}};
    } else if constexpr (n == "adc1" or n == "adc2") {
      return std::pair{en, stdx::ct_string{"adc12en"}};
    } else if constexpr (n == "adc3" or n == "adc4") {
      return std::pair{en, stdx::ct_string{"adc34en"}};
    } else if constexpr (n == "usb_fs") {
      return std::pair{en, stdx::ct_string{"usben"}};
    } else if constexpr (n.starts_with("otg_fs")) {
      return std::pair{en, stdx::ct_string{"otgfsen"}};
    } else if constexpr (n.starts_with("syscfg_")) {
      return std::pair{en, stdx::ct_string{"syscfgen"}};
    } else {
      return std::pair{en, en};
    }
  }

  /// The third try: the name without its number (L4's adc1 is adcen).
  template <stdx::ct_string Name>
  constexpr auto stem_en = clk::stem_name<Name> + stdx::ct_string{"en"};

  template <stdx::ct_string Name, int Reg = 0>
  constexpr auto find_enable() -> enable_bit {
    if constexpr (Reg == std::size(enable_regs)) {
      return {Bus::none, -1, -1};
    } else {
      constexpr auto names = enable_names<Name>();
      if constexpr (clk::has_field<rcc_t, "rcc", enable_reg<Reg>,
                                   names.first>) {
        return {enable_buses[Reg], Reg, 0};
      } else if constexpr (clk::has_field<rcc_t, "rcc", enable_reg<Reg>,
                                          names.second>) {
        return {enable_buses[Reg], Reg, 1};
      } else if constexpr (clk::has_field<rcc_t, "rcc", enable_reg<Reg>, stem_en<Name>>) {
        return {enable_buses[Reg], Reg, 2};
      } else {
        return find_enable<Name, Reg + 1>();
      }
    }
  }

  /// G has a clock enable bit (WB's SYSCFG and a few others are always clocked).
  template <auto G>
  constexpr bool has_enable = [] {
    if constexpr (group<G>) {
      return find_enable<decltype(G)::name>().bus != Bus::none;
    } else {
      return false; // not on this part, or not in stm32_peripherals
    }
  }();

  template <auto G>
  constexpr auto enable_of = [] {
    static_assert(group<G>, "hal: peripheral not in the stm32 peripherals "
                            "option (see <stm32/config.hpp>)");
    constexpr auto e = find_enable<decltype(G)::name>();
    static_assert(e.bus != Bus::none, "hal: no RCC enable bit found for this "
                                      "peripheral (add its register to "
                                      "enable_regs in hal/rcc.hpp)");
    return e;
  }();

} // namespace detail

/// Turns on the peripheral's clock. The read back gives the two cycles the
/// clock needs before the first access (F4 errata 2.2.12).
/// @tparam G the instance (`mcu::i2c1`...).
template <auto G>
void enable_clock() {
  constexpr auto e     = detail::enable_of<G>;
  constexpr auto reg   = detail::enable_reg<e.reg>;
  constexpr auto names = detail::enable_names<decltype(G)::name>();
  constexpr auto field = [&] {
    if constexpr (e.field == 0) {
      return names.first;
    } else if constexpr (e.field == 1) {
      return names.second;
    } else {
      return detail::stem_en<decltype(G)::name>;
    }
  }();
  detail::set<"rcc", reg>(mcu::rcc, detail::value<field>{1});
  static_cast<void>(detail::get<"rcc", reg, field>(mcu::rcc));
}

/// Frequency of the bus clocking G, from the clock options.
/// @tparam G the instance.
template <auto G>
constexpr std::uint32_t bus_hz = [] {
  using clocks = mcu::config::clocks;
  switch (detail::enable_of<G>.bus) {
  case detail::Bus::apb1:
    return std::uint32_t{clocks::pclk1_hz};
  case detail::Bus::apb2:
    return std::uint32_t{clocks::pclk2_hz};
  default:
    return std::uint32_t{clocks::hclk_hz};
  }
}();

} // namespace erworks::hal

namespace erworks::hal {

/// Frequency of the timer clock of G: its APB clock, doubled when that APB's
/// prescaler isn't 1 (RM: "TIMxCLK = 2 x PCLKx" then).
/// @tparam G the timer instance.
template <auto G>
constexpr std::uint32_t timer_hz = [] {
  using clocks  = mcu::config::clocks;
  auto const bus = detail::enable_of<G>.bus;
  auto const div = bus == detail::Bus::apb1 ? clocks::apb1_div
                   : bus == detail::Bus::apb2 ? clocks::apb2_div
                                              : 1U;
  return div == 1 ? bus_hz<G> : 2 * bus_hz<G>;
}();

} // namespace erworks::hal
