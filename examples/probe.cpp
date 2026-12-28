// M24 probe: every core class the part has, used through its hal concept,
// so each selector is instantiated and linked for the cross file's family.
// One class per probe_<class>.cpp, so no single compile holds them all;
// examples/meson.build builds those whose instance (PROBE_*) the part has,
// from cross/probe/<family>.ini. GPIO and the pin interrupt are here. Never
// run, only built.
#include "probe.hpp"

#include <hal/platform/exti.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/system.hpp>
#include <hal/platform/time.hpp>

#include <cib/top.hpp>

namespace {
void run() {
  constexpr hal::pin<mcu::gpioa, 1> out{};
  static_assert(hal::gpio_output_driver<decltype(out)>);
  out.output();
  out.toggle();
  using button = hal::pin_irq<hal::pin<mcu::gpioa, 0>{}, hal::Edge::rising>;
  static_assert(hal::pin_interrupt<button>);
  button::enable();
  sink = button::wait(1 * ms).has_value();

#ifdef PROBE_USART
  probe_usart();
#endif
#ifdef PROBE_SPI
  probe_spi();
#endif
#ifdef PROBE_I2C
  probe_i2c();
#endif
#ifdef PROBE_ADC
  probe_adc();
#endif
#ifdef PROBE_DAC
  probe_dac();
#endif
#ifdef PROBE_DMA
  probe_dma();
#endif
#ifdef PROBE_TIM
  probe_tim();
#endif
#ifdef PROBE_BASIC_TIM
  probe_basic_tim();
#endif
#ifdef PROBE_LPTIM
  probe_lptim();
#endif
#ifdef PROBE_FLASH
  probe_flash();
#endif
#ifdef PROBE_PWR
  probe_pwr();
#endif
#ifdef PROBE_CAN
  probe_can();
#endif
#ifdef PROBE_USB
  probe_usb();
#endif
#ifdef PROBE_USB_HS
  probe_usb_hs();
#endif
#ifdef PROBE_USB_HOST
  probe_usb_host();
#endif
#ifdef PROBE_SD
  probe_sd();
#endif
#ifdef PROBE_QSPI
  probe_qspi();
#endif
#ifdef PROBE_FMC
  probe_fmc();
#endif
#ifdef PROBE_ETH
  probe_eth();
#endif
#ifdef PROBE_ADC3
  probe_adc3();
#endif
#ifdef PROBE_LIN
  probe_lin();
#endif
#ifdef PROBE_RTC
  probe_rtc();
#endif
#ifdef PROBE_I2S
  probe_i2s();
#endif
#ifdef PROBE_SAI
  probe_sai();
#endif
#ifdef PROBE_I3C
  probe_i3c();
#endif
#ifdef PROBE_UCPD
  probe_ucpd();
#endif
#ifdef PROBE_CEC
  probe_cec();
#endif
#ifdef PROBE_SPDIFRX
  probe_spdifrx();
#endif
#ifdef PROBE_SWPMI
  probe_swpmi();
#endif
#ifdef PROBE_MDIOS
  probe_mdios();
#endif
#ifdef PROBE_COMP
  probe_comp();
#endif
#ifdef PROBE_OPAMP
  probe_opamp();
#endif
#ifdef PROBE_VREFBUF
  probe_vrefbuf();
#endif
#ifdef PROBE_SDADC
  probe_sdadc();
#endif
#ifdef PROBE_PDM
  probe_pdm();
#endif
#ifdef PROBE_HRTIM
  probe_hrtim();
#endif
#ifdef PROBE_RNG
  probe_rng();
#endif
#ifdef PROBE_CRS
  probe_crs();
#endif
#ifdef PROBE_TAMP
  probe_tamp();
#endif
#ifdef PROBE_TAMPER
  probe_tamper();
#endif
#ifdef PROBE_LCD
  probe_lcd();
#endif
#ifdef PROBE_DTS
  probe_dts();
#endif
#ifdef PROBE_MATH
  probe_math();
#endif
#ifdef PROBE_HSEM
  probe_hsem();
#endif
#ifdef PROBE_IPCC
  probe_ipcc();
#endif
#ifdef PROBE_CACHE
  probe_cache();
#endif
#ifdef PROBE_ICACHE
  probe_icache();
#endif
#ifdef PROBE_DCACHE
  probe_dcache();
#endif
#ifdef PROBE_RAM_ECC
  probe_ram_ecc();
#endif
#ifdef PROBE_AES
  probe_aes();
#endif
#ifdef PROBE_HASH
  probe_hash();
#endif
#ifdef PROBE_PKA
  probe_pka();
#endif
#ifdef PROBE_OTFDEC
  probe_otfdec();
#endif
#ifdef PROBE_TRUSTZONE
  probe_trustzone();
#endif
#ifdef PROBE_LTDC
  probe_ltdc();
#endif
#ifdef PROBE_DMA2D
  probe_dma2d();
#endif
#ifdef PROBE_GFXMMU
  probe_gfxmmu();
#endif
#ifdef PROBE_GFXTIM
  probe_gfxtim();
#endif
#ifdef PROBE_SUBGHZ
  probe_subghz();
#endif
#ifdef PROBE_JPEG
  probe_jpeg();
#endif
#ifdef PROBE_DSI
  probe_dsi();
#endif
#ifdef PROBE_DCMI
  probe_dcmi();
#endif
#ifdef PROBE_PSSI
  probe_pssi();
#endif
#ifdef PROBE_DCMIPP
  probe_dcmipp();
#endif
}

struct probe {
  constexpr static auto go = flow::action<"probe">([] -> void {
    run();
  });
  constexpr static auto config =
    cib::config(cib::extend<cib::RuntimeInit>(*go));
};

struct app {
  constexpr static auto config =
    cib::components<hal::system,
                    hal::clock,
                    hal::interrupts<hal::clock::irq, hal::clock::timer_irq>,
                    probe>;
};
} // namespace

auto main() -> int {
  cib::top<app>{}.main();
}
