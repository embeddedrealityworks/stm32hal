#pragma once

// M24 probe: what the per-class files share. Each probe_<class>.cpp defines
// probe_<class>(), and probe.cpp calls the ones meson built.
#include <hal/error.hpp>
#include <hal/platform/time.hpp>
#include <hal/units.hpp>

#include <async/just_result_of.hpp>
#include <async/let_error.hpp>
#include <async/start_detached.hpp>
#include <async/then.hpp>

#include <utility>

namespace hal = erworks::hal;
using namespace hal::units;

// Keeps every result alive, so nothing is optimised away.
inline bool volatile sink{};

// Starts s, once in the image; its outcome goes to sink.
void start(auto s) {
  sink = bool{std::move(s) | async::then([](auto const &...) {
                sink = true;
              }) |
              async::let_error([](hal::Error) {
                return async::just_result_of([] {
                  sink = false;
                });
              }) |
              async::start_detached()};
}

template <typename T>
void init() {
  if constexpr (requires { T::init(); }) {
    (void) T::init();
  }
}

void probe_usart();
void probe_spi();
void probe_i2c();
void probe_adc();
void probe_dac();
void probe_dma();
void probe_tim();
void probe_basic_tim();
void probe_lptim();
void probe_flash();
void probe_pwr();
void probe_can();
void probe_usb();
void probe_usb_hs();
void probe_usb_host();
void probe_sd();
void probe_qspi();
void probe_fmc();
void probe_eth();
void probe_i2s();
void probe_sai();
void probe_i3c();
void probe_ucpd();
void probe_cec();
void probe_spdifrx();
void probe_swpmi();
void probe_mdios();
void probe_comp();
void probe_opamp();
void probe_vrefbuf();
void probe_sdadc();
void probe_pdm();
void probe_hrtim();
void probe_rng();
void probe_crs();
void probe_tamp();
void probe_tamper();
void probe_lcd();
void probe_dts();
void probe_math();
void probe_hsem();
void probe_ipcc();
void probe_cache();
void probe_icache();
void probe_dcache();
void probe_ram_ecc();
void probe_aes();
void probe_hash();
void probe_pka();
void probe_otfdec();
void probe_trustzone();
void probe_ltdc();
void probe_dma2d();
void probe_gfxmmu();
void probe_gfxtim();
void probe_subghz();
void probe_jpeg();
void probe_rtc();
void probe_lin();
void probe_adc3();
void probe_dsi();
void probe_dcmi();
void probe_pssi();
void probe_dcmipp();
