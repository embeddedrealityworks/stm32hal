#pragma once
// Force-included before every header in the host tests: stm32's mock bus
// (registers in a map, every access logged, on_store hooks play the hardware),
// swapped in for the groups the HAL tests touch.
#include <groov/test.hpp>

#include <async/just_result_of.hpp>

// shortcut: renames stm32's group list so this one can replace it; give
// stm32's mock_bus.hpp an opt-out macro and drop this.
#define test_bus_list stm32_test_bus_list
#include "../../subprojects/stm32/tests/host/mock_bus.hpp"
#undef test_bus_list

namespace groov::test {
template <stdx::ct_string... Names>
using mocks = make_test_bus_list<test_bus<Names, mock::bus<Names>>...>;

using test_bus_list = mocks<"rcc",
                            "flash",
                            "crc",
                            "rtc",
                            "bkp",
                            "pwr",
                            "afio",
                            "gpioa",
                            "gpiob",
                            "gpioc",
                            "gpiod",
                            "gpioe",
                            "i2c1",
                            "spi1",
                            "spi2",
                            "dma1",
                            "dma2",
                            "dmamux", "dmamux1", "dmamux2", "bdma", "mdma", "gpdma1", "lpdma1",
                            "tim6", "lptim1", "flash_ctrl", "pwrc", "system_ctrl", "spi", "i2c2", "adc12",
                            "usart1", "usart2", "lpuart1",
                            "can1", "fdcan1", "fdcan", "usb", "sai1", "sai", "i3c1", "i3c", "ucpd1", "ucpd", "cec", "hdmi_cec", "spdifrx", "spdif_rx", "gpdma", "swpmi1", "swpmi", "mdios",
                            "can",
                            "adc", "adc1", "adc12_common", "adc123_common",
                            "adc2",
                            "adc_common",
                            "c_adc",
                            "adc1_2",
                            "dac", "dac1", "dac3",
                            "iwdg",
                            "tsc",
                            "tim1",
                            "tim3",
                            "tim4",
                            "tim5",
                            "exti",
                            "syscfg",
                            "sbs",
                            "syscfg_comp_opamp",
                            "syscfg_vrefbuf",
                            "syscfg_comp",
                            "comp", "comp1", "opamp", "opamp1", "vrefbuf", "sdadc1",
                            "dfsdm", "dfsdm1", "mdf", "mdf1", "adf", "adf1",
                            "hrtim_tima", "hrtim_master", "hrtim_common", "rng", "crs", "tamp", "lcd", "dts", "cordic", "fmac", "hsem", "ipcc", "icache", "dcache", "dcache1", "art", "ramcfg", "ramecc", "ramecc1", "aes", "aes1", "saes", "cryp", "hash", "pka", "otfdec1", "otfdec2", "gtzc1_tzsc", "gtzc_tzsc", "ltdc", "dma2d", "gfxmmu", "jpeg", "dsi", "dsihost", "dcmi", "pssi", "dcmipp", "gfxtim", "spi3",
                            "wwdg">;
} // namespace groov::test
