// The M24 IPs of the odd families on mock registers, one section per
// family (HOST_FAMILY_*, and the part's line where a family splits):
// WB0x (ADC v4, FLASH_CTRL, PWRC, SYSTEM_CTRL pin interrupts), WL3x (DAC
// v2, SSP-named SPI, TIMING-named I2C, PWRC's shutdown pin), N6 (ADC v3
// without a regulator, PWR CPUCR, a basic timer as periodic), H7R/S (flash
// words with ISR/ICR, PWR CSR3) and G4 (LPTIM as periodic).
#include <hal/platform/adc.hpp>
#include <hal/platform/dac.hpp>
#include <hal/platform/exti.hpp>
#include <hal/platform/flash.hpp>
#include <hal/platform/i2c.hpp>
#include <hal/platform/power.hpp>
#include <hal/platform/spi.hpp>
#include <hal/platform/timer.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
template <auto G, stdx::ct_string P, stdx::ct_string R>
auto addr() {
  return d::clk::reg_address<decltype(G), P, R>;
}

auto stores(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &x : mock::log) {
    if (x.store and x.address == a) {
      v.push_back(x.value);
    }
  }
  return v;
}

[[maybe_unused]] auto last(std::uintptr_t a) -> std::uint32_t {
  auto const v = stores(a);
  return v.empty() ? 0xDEAD'BEEFU : v.back();
}
} // namespace

// WB0x and WL3x, not the WB/WL parts with the classic flash and PWR (WB55,
// WL5x).
#if defined(HOST_HEADER_STM32WB05) || defined(HOST_HEADER_STM32WB06) ||        \
  defined(HOST_HEADER_STM32WB07) || defined(HOST_HEADER_STM32WB09)
#define WB0X 1
#endif
#if defined(HOST_HEADER_STM32WL33)
#define WL3X 1
#endif

auto main() -> int {
  "every part here builds the selectors it has"_test = [] {
    expect(true);
  };

#if defined(WB0X) || defined(WL3X)
  "FLASH_CTRL: page erase and word write as commands, CMDDONE polled"_test =
    [] {
      using flash            = hal::flash<mcu::flash_ctrl, 192>;
      constexpr auto G       = mcu::flash_ctrl;
      auto const     command = addr<G, "flash", "command">();
      auto const     irqraw  = addr<G, "flash", "irqraw">();
      mock::reset();
      mock::on_store[command] = [irqraw](std::uint32_t &) {
        mock::regs[irqraw] = 1U;
      };
      expect(wait_for(flash::erase(0x1234), 10 * ms).has_value());
      expect(stores(addr<G, "flash", "address">()) ==
             std::vector<std::uint32_t>{0x1000U / 4});
      expect(stores(command) == std::vector<std::uint32_t>{0x11});
      std::array<std::byte, 8> w{std::byte{1}, std::byte{2}, std::byte{3},
                                 std::byte{4}, std::byte{5}, std::byte{6},
                                 std::byte{7}, std::byte{8}};
      mock::log.clear();
      expect(wait_for(flash::program(0x800, w), 10 * ms).has_value());
      expect(stores(command) == std::vector<std::uint32_t>{0x33, 0x33});
      expect(stores(addr<G, "flash", "data0">()) ==
             std::vector<std::uint32_t>{0x0403'0201U, 0x0807'0605U});
      expect(stores(addr<G, "flash", "address">()) ==
             std::vector<std::uint32_t>{0x200, 0x201});
      expect(wait_for(flash::program(0x802, w), 10 * ms).error() ==
             hal::Error::denied);
      mock::on_store[command] = [irqraw](std::uint32_t &) {
        mock::regs[irqraw] = 1U << 3;
      }; // ILLCMD
      expect(wait_for(flash::erase(0), 10 * ms).error() == hal::Error::bus);
    };

  "PWRC: standby wake flags read and cleared"_test = [] {
    using power      = hal::power<mcu::pwrc>;
    constexpr auto G = mcu::pwrc;
    static_assert(hal::power_control<power>);
    mock::reset();
    expect(not power::woke_from_standby());
    mock::regs[addr<G, "pwrc", power::flag_reg>()] = 1U;
    expect(power::woke_from_standby());
    expect(last(addr<G, "pwrc", power::flag_reg>()) == 1U);
  };
#endif

#if defined(WB0X)
  "WB0x ADC: one conversion through SEQ0, EOC, DS_DATAOUT"_test = [] {
    using adc          = hal::adc<mcu::adc>;
    constexpr auto G   = mcu::adc;
    auto const     irq = addr<G, "adc", "irq_status">();
    mock::reset();
    expect(adc::init().has_value());
    expect(last(addr<G, "adc", "ctrl">()) == (1U | adc::ldo));
    mock::on_store[irq] = [](std::uint32_t &v) {
      v = 0;
    }; // a write clears the flags
    bool converts                            = true;
    mock::on_store[addr<G, "adc", "ctrl">()] = [irq,
                                                &converts](std::uint32_t &v) {
      if ((v & adc::start_conv) != 0U and converts) {
        mock::regs[irq] = adc::eoc;
      }
    };
    mock::regs[addr<G, "adc", "ds_dataout">()] = 0x7FF;
    expect(adc::convert(5, 10 * ms).value() == 0x7FF);
    expect(stores(addr<G, "adc", "seq_1">()) == std::vector<std::uint32_t>{5});
    converts = false;
    expect(adc::convert(5, 0 * ms).error() == hal::Error::timeout);
  };

  "SYSTEM_CTRL pin interrupt: PB3 is bit 19, edges set, pending cleared"_test =
    [] {
      constexpr hal::pin<mcu::gpiob, 3> p{};
      using irq        = hal::pin_irq<p, hal::Edge::rising>;
      constexpr auto G = mcu::system_ctrl;
      static_assert(irq::bit == 1U << 19);
      auto const iscr = addr<G, "system_ctrl", "io_iscr">();
      mock::reset();
      mock::on_store[iscr] = [](std::uint32_t &v) {
        v = 0;
      }; // a write clears the flags
      irq::enable();
      expect(last(addr<G, "system_ctrl", "io_ievr">()) == 1U << 19);
      expect(last(addr<G, "system_ctrl", "io_iber">()) == 0U);
      expect(last(addr<G, "system_ctrl", "io_ier">()) == 1U << 19);
      expect(irq::wait(0 * ms).error() == hal::Error::timeout);
      mock::regs[addr<G, "system_ctrl", "io_iscr">()] = 1U << 19;
      expect(irq::wait(0 * ms).has_value());
    };
#endif

#if defined(WL3X)
  "WL3x DAC: 6 bits in DHR, buffer on"_test = [] {
    using dac        = hal::dac<mcu::dac>;
    constexpr auto G = mcu::dac;
    mock::reset();
    dac::init();
    expect(last(addr<G, "dac", "cr">()) == 3U);
    expect(wait_for(dac::write(0, 0x7F), 0 * ms).has_value());
    expect(last(addr<G, "dac", "dhr">()) == 0x3FU);
    static_assert(dac::bits == 6);
  };

  "WL3x SPI and I2C: the SSP and TIMING names resolve"_test = [] {
    static_assert(std::string_view{hal::ip::ssp<mcu::spi, "cr1">} == "sspcr1");
    static_assert(std::string_view{hal::ip::timingr<mcu::i2c1>} == "timing");
  };
#endif

#if defined(HOST_FAMILY_N6)
  "N6 ADC: no regulator, no CKMODE, VREFEN set"_test = [] {
    using adc = hal::adc<mcu::adc1>;
    static_assert(not adc::regulator and adc::bits == 12);
    mock::reset();
    mock::on_store[addr<mcu::adc1, "adc", "cr">()] = [](std::uint32_t &v) {
      if ((v & 1U) != 0U) {
        mock::regs[addr<mcu::adc1, "adc", "isr">()] = 1U; // ADRDY
      }
      v &= ~(1U << 31); // calibration done at once
    };
    expect(adc::init().has_value());
    expect(last(addr<mcu::adc_common, "adc", "ccr">()) == 1U << 22);
  };

  "N6 PWR: CPUCR, PDDS bit 0, SBF 9, CSSF 1"_test = [] {
    using power = hal::ip::pwr_v3<mcu::pwr>;
    static_assert(power::down == 1U and power::sbf == 1U << 9 and
                  power::cssf == 1U << 1);
  };

  "N6 basic timer TIM6 as periodic"_test = [] {
    using tick = hal::periodic<mcu::tim6, 1000 * Hz>;
    static_assert(hal::periodic_timer<tick>);
    mock::reset();
    tick::start();
    expect(last(addr<mcu::tim6, "tim", "cr1">()) == 1U);
  };
#endif

#if defined(HOST_HEADER_STM32H7S) || defined(HOST_HEADER_STM32H7R)
  "H7R/S flash: four sectors, errors from ISR cleared through ICR"_test = [] {
    using flash = hal::ip::flash_words<mcu::flash, 64>;
    static_assert(flash::isr and flash::sector == 16 * 1024 and
                  flash::program_size == 16);
    static_assert(std::string_view{flash::clear_reg<0>} == "icr");
    mock::reset();
    mock::regs[addr<mcu::flash, "flash", "isr">()] = flash::wrperr;
    expect(wait_for(flash::erase(0x4000), 10 * ms).error() ==
           hal::Error::denied);
    auto const cr = stores(addr<mcu::flash, "flash", "cr">());
    expect(cr.size() >= 2 and cr[0] == (flash::ser | 1U << 6));
  };

  "H7R/S PWR: CSR3"_test = [] {
    using power = hal::power<mcu::pwr>;
    static_assert(std::string_view{power::ctl} == "csr3" and
                  power::sbf == 1U << 9);
  };
#endif

#if defined(HOST_FAMILY_G4)
  "LPTIM as periodic: PRESC, ARR while enabled, ARRM polled"_test = [] {
    using tick       = hal::periodic<mcu::lptim1, 1000 * Hz>;
    constexpr auto G = mcu::lptim1;
    static_assert(hal::periodic_timer<tick>);
    mock::reset();
    if constexpr (tick::has_arrok) {
      mock::regs[addr<G, "lptim", tick::isr>()] = tick::arrok;
    }
    tick::start();
    expect(stores(addr<G, "lptim", "cr">()) ==
           std::vector<std::uint32_t>{0, 1, 5});
    expect(last(addr<G, "lptim", "arr">()) == tick::div.arr);
    mock::regs[addr<G, "lptim", tick::isr>()] = tick::arrm;
    expect(tick::wait(0 * ms).has_value());
  };

  "G4 basic timer TIM6 as periodic"_test = [] {
    static_assert(hal::periodic_timer<hal::periodic<mcu::tim6, 100 * Hz>>);
  };
#endif
}
