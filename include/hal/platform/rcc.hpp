#pragma once

/// @defgroup rcc RCC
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
/// @addtogroup rcc
/// @{
namespace detail {

  using rcc_t = decltype(mcu::rcc);

  enum class Bus : std::uint8_t { ahb, apb1, apb2, apb3, none };

  struct enable_bit {
    Bus bus;
    int reg;   ///< index into enable_regs
    int field; ///< index into the candidate names
  };

  /// Enable registers: F1 to F4 (AHB2: F2/F4 OTG FS, RNG), G4/L4/WB
  /// (APB1ENR1/2, AHB2/3), C0/G0/U0 (APBENR1/2, IOPENR: one APB), WBA
  /// (AHB4ENR: PWR). Add a
  /// family's names here.
  /// H5/H7/N6 (APB1LENR/HENR, APB3-5, APB4LENR/HENR, AHB5), U3/U5 (AHB1ENR1/2,
  /// AHB2ENR1/2, APB3), WBA (AHB5, APB7). shortcut: APB4, APB5, APB7 are
  /// clocked as APB3 here (pclk3); true on reset dividers, wrong once H7's
  /// D3PPRE or WBA's PPRE7 differ from PPRE3.
  inline constexpr std::string_view enable_regs[] = {
    "apb1enr",  "apb2enr",  "ahb1enr",  "ahbenr",   "ahb2enr",  "apb1enr1",
    "apb1enr2", "ahb3enr",  "apbenr1",  "apbenr2",  "iopenr",   "ahb4enr",
    "ahb5enr",  "apb1lenr", "apb1henr", "apb3enr",  "apb4enr",  "apb5enr",
    "apb7enr",  "ahb1enr1", "ahb1enr2", "ahb2enr1", "ahb2enr2", "apb4lenr",
    "apb4henr", "apb0enr"};
  inline constexpr Bus enable_buses[] =
    {Bus::apb1, Bus::apb2, Bus::ahb,  Bus::ahb,  Bus::ahb,  Bus::apb1,
     Bus::apb1, Bus::ahb,  Bus::apb1, Bus::apb1, Bus::ahb,  Bus::ahb,
     Bus::ahb,  Bus::apb1, Bus::apb1, Bus::apb3, Bus::apb3, Bus::apb3,
     Bus::apb3, Bus::ahb,  Bus::ahb,  Bus::ahb,  Bus::ahb,  Bus::apb3,
     Bus::apb3, Bus::ahb}; // WB0x/WL3x APB0 runs at HCLK
  static_assert(std::size(enable_regs) == std::size(enable_buses));

  template <int I>
  constexpr auto enable_reg = [] {
    constexpr auto                s = enable_regs[I];
    stdx::ct_string<s.size() + 1> out{s.data(), s.size()};
    return out;
  }();

  /// A name without its trailing digits: lpuart1 -> lpuart.
  template <stdx::ct_string Name>
  constexpr auto stem_name = [] {
    constexpr std::string_view s{Name};
    constexpr auto v = s.substr(0, s.find_last_not_of("0123456789") + 1);
    return stdx::ct_string<v.size() + 1>{v.data(), v.size()};
  }();

  /// The enable bit's candidate names, tried in order K = 0 to 3: <name>en;
  /// a family's spelling (F1: GPIO ports iop<x>en, the single CAN canen; F3:
  /// ADC pairs adc12en/adc34en, G4 adc345en, usb_fs usben, quadspi qspien,
  /// octospi1 ospi1en, otg_hs otghsen, H7's otg1_hs usb1otghsen,
  /// syscfg_comp_opamp syscfgen; hdmi_cec cecen (F446: cec); rtc rtcapben
  /// (F412: rtcapb); spdif_rx spdifrxen (F446: spdifen); dcmi, pssi dcmi_pssien
  /// (N6's dcmi: pssien); WL's spi3 subghzspien; H7 swpmi swpen; comp comp12en
  /// (H7), else syscfgen; opamp compen (L1), else syscfgen (G4); vrefbuf
  /// vrefen, else syscfgen; sdadcN sdadNen (F37x); hrtim_* hrtim1en, H7
  /// hrtimen; tamp rtcapben; aes, L0/F423 crypen; cryp, H7 crypten; dac1en for
  /// dac; H5: fdcan12en, usbfsen; F7: lptmi1en; L0: touchen for tsc); a second
  /// one (L1: gpiop<x>en; H503: dac12en; an unnumbered name numbered 1: C0's
  /// dma is dma1en, U3's usb usb1en; H5/U5 otg_fs otgen, H72x otg1_hs
  /// usb1otgen); the name without its number (L4's adc1 is adcen). A K with no
  /// spelling repeats <name>en.
  template <stdx::ct_string Name, int K>
  constexpr auto enable_name = [] {
    constexpr std::string_view n{Name};
    constexpr auto             en   = Name + stdx::ct_string{"en"};
    constexpr bool             gpio = n.starts_with("gpio") and n.size() == 5;
    if constexpr (K == 3 and n == "usb") {
      return stdx::ct_string{"usbrst"}; // F0's SVD spelling of APB1ENR.USBEN
    } else if constexpr (K == 3) {
      return stem_name<Name> + stdx::ct_string{"en"};
    } else if constexpr (K == 1 and gpio) {
      char const s[] = {'i', 'o', 'p', n[4], 'e', 'n', 0};
      return stdx::ct_string<7>{s, 6};
    } else if constexpr (K == 2 and gpio) {
      char const s[] = {'g', 'p', 'i', 'o', 'p', n[4], 'e', 'n', 0};
      return stdx::ct_string<9>{s, 8};
    } else if constexpr (K == 1 and n == "can1") {
      return stdx::ct_string{"canen"};
    } else if constexpr (K == 1 and (n == "adc1" or n == "adc2")) {
      return stdx::ct_string{"adc12en"};
    } else if constexpr (K == 1 and (n == "adc3" or n == "adc4")) {
      return stdx::ct_string{"adc34en"};
    } else if constexpr (K == 2 and
                         (n == "adc3" or n == "adc4" or n == "adc5")) {
      return stdx::ct_string{"adc345en"}; // G4
    } else if constexpr (K == 1 and n.starts_with("usb_fs")) {
      return stdx::ct_string{"usben"}; // F3, L0; G4's usb_fs_device
    } else if constexpr (K == 2 and n == "usb_fs") {
      return stdx::ct_string{"usbf"}; // L4's SVD spelling
    } else if constexpr (K == 1 and (n.starts_with("otg_fs") or
                                     n.starts_with("usb_otg"))) {
      return stdx::ct_string{"otgfsen"}; // usb_otg_global: F107
    } else if constexpr (K == 2 and n.starts_with("otg_fs")) {
      return stdx::ct_string{"otgen"}; // H5, U5
    } else if constexpr (K == 1 and n.starts_with("otg_hs")) {
      return stdx::ct_string{"otghsen"};
    } else if constexpr (K == 1 and (n.starts_with("otg1_hs") or
                                     n.starts_with("otg2_hs"))) {
      char const s[] = {'u', 's', 'b', n[3], 'o', 't',
                        'g', 'h', 's', 'e',  'n', 0};
      return stdx::ct_string<12>{s, 11}; // H7 usb1otghsen, usb2otghsen
    } else if constexpr (K == 2 and (n.starts_with("otg1_hs") or
                                     n.starts_with("otg2_hs"))) {
      char const s[] = {'u', 's', 'b', n[3], 'o', 't', 'g', 'e', 'n', 0};
      return stdx::ct_string<10>{s, 9}; // H72x/H73x usb1otgen
    } else if constexpr (K == 1 and n.starts_with("syscfg_")) {
      return stdx::ct_string{"syscfgen"};
    } else if constexpr (K == 1 and n == "dac") {
      return stdx::ct_string{"dac1en"};
    } else if constexpr (K == 2 and n == "dac") {
      return stdx::ct_string{"dac12en"};
    } else if constexpr (K == 1 and n.starts_with("fdcan")) {
      return stdx::ct_string{"fdcan12en"};
    } else if constexpr (K == 1 and n == "spi") {
      return stdx::ct_string{"spi1en"}; // WL3x
    } else if constexpr (K == 1 and n == "adc") {
      return stdx::ct_string{"adcdigen"}; // WB0x/WL3x; adc_v4 sets ADCANAEN too
    } else if constexpr (K == 1 and n == "usb") {
      return stdx::ct_string{"usbfsen"};
    } else if constexpr (K == 1 and (n == "ethernet_mac" or n == "eth")) {
      return stdx::ct_string{"ethmacen"}; // F1, F2, F4, F7
    } else if constexpr (K == 2 and (n == "ethernet_mac" or n == "eth")) {
      return stdx::ct_string{"eth1macen"}; // H7 (H5's eth: ethen)
    } else if constexpr (K == 1 and n == "fmc") {
      return stdx::ct_string{"fsmcen"}; // U5
    } else if constexpr (K == 1 and n == "quadspi") {
      return stdx::ct_string{"qspien"};
    } else if constexpr (K == 1 and (n == "octospi1" or n == "octospi2")) {
      char const s[] = {'o', 's', 'p', 'i', n[7], 'e', 'n', 0};
      return stdx::ct_string<8>{s, 7}; // L4+, L5, H7 ospi1en
    } else if constexpr (K == 1 and n == "hdmi_cec") {
      return stdx::ct_string{"cecen"}; // F446, G0
    } else if constexpr (K == 2 and n == "hdmi_cec") {
      return stdx::ct_string{"cec"}; // F446's SVD spelling
    } else if constexpr (K == 1 and n == "spdif_rx") {
      return stdx::ct_string{"spdifrxen"}; // F446, F74x
    } else if constexpr (K == 2 and n == "spdif_rx") {
      return stdx::ct_string{"spdifen"}; // F446
    } else if constexpr (K == 1 and n == "spi3") {
      return stdx::ct_string{"subghzspien"}; // WL: spi3 is SUBGHZSPI
    } else if constexpr (K == 1 and (n == "dcmi" or n == "pssi")) {
      return stdx::ct_string{
        "dcmi_pssien"}; // H5, H7A/B, H72x/73x, U5: one clock for both
    } else if constexpr (K == 2 and n == "dcmi") {
      return stdx::ct_string{"pssien"}; // N6: DCMI on the PSSI clock (ST's
                                        // __HAL_RCC_DCMI_PSSI_CLK_ENABLE)
    } else if constexpr (K == 1 and n == "swpmi") {
      return stdx::ct_string{"swpen"}; // H742/H743/H75x
    } else if constexpr (K == 1 and (n == "comp" or n == "comp1")) {
      return stdx::ct_string{"comp12en"}; // H7
    } else if constexpr (K == 2 and n == "comp") {
      return stdx::ct_string{
        "syscfgen"}; // G0, G4, L4, L5, WB, WL: COMP on the SYSCFG clock
    } else if constexpr (K == 1 and n == "opamp") {
      return stdx::ct_string{"compen"}; // L1: OPAMP on the COMP clock
    } else if constexpr (K == 2 and n == "opamp") {
      return stdx::ct_string{"syscfgen"}; // G4
    } else if constexpr (K == 1 and n == "vrefbuf") {
      return stdx::ct_string{"vrefen"}; // H5, H7, U3, U5
    } else if constexpr (K == 2 and n == "vrefbuf") {
      return stdx::ct_string{"syscfgen"}; // G0, G4, L4, L5, U0, WL
    } else if constexpr (K == 1 and n.starts_with("sdadc") and n.size() == 6) {
      char const s[] = {'s', 'd', 'a', 'd', n[5], 'e', 'n', 0};
      return stdx::ct_string<8>{s, 7}; // F37x's SVD spelling sdad1en
    } else if constexpr (K == 1 and n.starts_with("hrtim_")) {
      return stdx::ct_string{
        "hrtim1en"}; // F334, G4: one clock for every HRTIM part
    } else if constexpr (K == 2 and n.starts_with("hrtim_")) {
      return stdx::ct_string{"hrtimen"}; // H7
    } else if constexpr (K == 2 and n == "aes") {
      return stdx::ct_string{"crypen"}; // L0, F423
    } else if constexpr (K == 2 and n == "cryp") {
      return stdx::ct_string{"crypten"}; // H7
    } else if constexpr (K == 1 and (n == "tamp" or n == "rtc")) {
      return stdx::ct_string{"rtcapben"}; // both on the RTC's APB clock
    } else if constexpr (K == 2 and n == "rtc") {
      return stdx::ct_string{"rtcapb"}; // F412's SVD spelling
    } else if constexpr (K == 1 and n == "tsc") {
      return stdx::ct_string{"touchen"}; // L0's SVD spelling
    } else if constexpr (K == 1 and n == "lptim1") {
      return stdx::ct_string{"lptmi1en"}; // F7's SVD spelling
    } else if constexpr (K == 2 and
                         n.find_last_not_of("0123456789") == n.size() - 1) {
      return Name +
             stdx::ct_string{
               "1en"}; // C0 dma, WBA i2c, gpdma, L0 lptim, L1 adc, U3 usb
    } else {
      return en;
    }
  }();

  template <stdx::ct_string Name, int Reg = 0, int K = 0>
  constexpr auto find_enable() -> enable_bit {
    if constexpr (Reg == std::size(enable_regs)) {
      return {Bus::none, -1, -1};
    } else if constexpr (K == 4) {
      return find_enable<Name, Reg + 1, 0>();
    } else if constexpr (clk::has_field<rcc_t, "rcc", enable_reg<Reg>,
                                        enable_name<Name, K>>) {
      return {enable_buses[Reg], Reg, K};
    } else {
      return find_enable<Name, Reg, K + 1>();
    }
  }

  /// G has a clock enable bit (WB's SYSCFG and a few others are always
  /// clocked).
  template <auto G>
  constexpr bool has_enable = [] {
    if constexpr (group<G>) {
      return find_enable<decltype(G)::name>().bus != Bus::none;
    } else {
      return false; // not on this part
    }
  }();

  template <auto G>
  constexpr auto enable_of = [] {
    static_assert(group<G>, "hal: peripheral not on this part");
    constexpr auto e = find_enable<decltype(G)::name>();
    static_assert(e.bus != Bus::none, "hal: no RCC enable bit found for this "
                                      "peripheral (add its register to "
                                      "enable_regs in hal/rcc.hpp)");
    return e;
  }();

  /// Sets the enable bit of the peripheral called Name, for one that works
  /// through another. The read back gives the two cycles the clock needs before
  /// the first access (F4 errata 2.2.12).
  template <stdx::ct_string Name>
  void enable_by_name() {
    constexpr auto e = find_enable<Name>();
    static_assert(e.bus != Bus::none, "hal: no RCC enable bit of that name");
    constexpr auto reg   = enable_reg<e.reg>;
    constexpr auto field = enable_name<Name, e.field>;
    set<"rcc", reg>(mcu::rcc, value<field>{1});
    static_cast<void>(get<"rcc", reg, field>(mcu::rcc));
  }

  /// L0's SYSCFG (exticr's group) switches VREFINT, which HSI48 needs.
  constexpr bool l0_vrefint = [] {
    if constexpr (group<mcu::exticr>) {
      return has_field<"syscfg", "cfgr3", "enref_rc48mhz", mcu::exticr>;
    } else {
      return false;
    }
  }();

} // namespace detail

/// The kernel clock of G (<stm32/clock/kernel.hpp>): chosen by
/// stm32_kernel_clocks or from what runs. has_mux false: it has no selector.
/// @tparam G the instance.
template <auto G>
constexpr detail::clk::kernel_choice kernel_clock =
  detail::clk::kernel_of<mcu::config::clocks, detail::rcc_t, decltype(G)::name>;

/// Turns on the peripheral's clock, after selecting its kernel clock where it
/// has a selector.
/// @tparam G the instance (`mcu::i2c1`...).
template <auto G>
void enable_clock() {
  static_assert(detail::enable_of<G>.bus != detail::Bus::none);
  if constexpr (kernel_clock<G>.has_mux) {
    if constexpr (kernel_clock<G>.from == detail::clk::source::hsi48 and
                  detail::l0_vrefint) {
      // L0: HSI48 runs from VREFINT: EN_VREFINT and its buffer.
      enable_clock<mcu::exticr>();
      detail::set_reg<"syscfg", "cfgr3">(
        mcu::exticr,
        detail::get_reg<"syscfg", "cfgr3">(mcu::exticr) | 1U << 13 | 1U);
    }
    detail::clk::enable_kernel<mcu::config::clocks, decltype(G)::name>(
      mcu::rcc);
  }
  detail::enable_by_name<decltype(G)::name>();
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
  case detail::Bus::apb3:
    return std::uint32_t{clocks::pclk3_hz};
  default:
    return std::uint32_t{clocks::hclk_hz};
  }
}();

/// Frequency G works at: its kernel clock, or its bus clock without a selector.
/// 0: nothing it can select runs.
/// @tparam G the instance.
template <auto G>
constexpr std::uint32_t kernel_hz = [] {
  if constexpr (kernel_clock<G>.has_mux) {
    return kernel_clock<G>.hz;
  } else {
    return bus_hz<G>;
  }
}();

/// @}
} // namespace erworks::hal

namespace erworks::hal {
/// @addtogroup rcc
/// @{

/// Frequency of the timer clock of G: its APB clock, doubled when that APB's
/// prescaler isn't 1 (RM: "TIMxCLK = 2 x PCLKx" then).
/// @tparam G the timer instance.
template <auto G>
constexpr std::uint32_t timer_hz = [] {
  using clocks   = mcu::config::clocks;
  auto const bus = detail::enable_of<G>.bus;
  auto const div = bus == detail::Bus::apb1   ? clocks::apb1_div
                   : bus == detail::Bus::apb2 ? clocks::apb2_div
                   : bus == detail::Bus::apb3 ? clocks::apb3_div
                                              : 1U;
  return div == 1 ? bus_hz<G> : 2 * bus_hz<G>;
}();

/// @}
} // namespace erworks::hal
