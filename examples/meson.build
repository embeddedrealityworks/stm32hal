# The examples use stm32 instance names and pins.
# Target programs, also a check that the HAL builds with the cross toolchain.
objcopy = find_program('objcopy')

# probe.cpp: per M24 class, the first instance the part has as PROBE_<CLASS>; a class it lacks is skipped.
probe_classes = {
  'USART': 'usart2|usart1|usart|lpuart1',
  'SPI': 'spi1|spi|spi2',
  'I2C': 'i2c1|i2c|i2c1_i3c1',
  'ADC': 'adc1|adc|adc4',
  'DAC': 'dac1|dac',
  'DMA': 'dma1|gpdma1|gpdma|dma|hpdma1|hpdma|lpdma1',
  'TIM': 'tim2|tim3',
  'BASIC_TIM': 'tim6',
  'LPTIM': 'lptim1|lptim',
  'FLASH': 'flash|flash_ctrl',
  'PWR': 'pwr|pwrc',
  'CAN': 'fdcan1|can1|can',
  'USB': 'usb_otg_global|usb|usb_fs|usb_fs_device|otg_fs_global|otg_fs|otg1_hs_global|otg_hs_global',
  # The high-speed PHY inside, from HSE.
  'USB_HS': part['mcu_line'] in ['f723', 'f730', 'f733'] and oscillator == 'hse' ? 'otg_hs_global' : '',
  'USB_HOST': 'otg_fs_global|otg_fs|usb_otg_global|otg1_hs_global|otg_hs_global',
  'SD': 'sdio|sdmmc1',
  'QSPI': 'quadspi|octospi1|octospi|xspi1|hspi1',
  'FMC': 'fmc|fsmc',
  'ETH': 'ethernet_mac|eth',
  'SAI': 'sai1|sai',
  'I3C': 'i3c1|i3c',
  'UCPD': 'ucpd1|ucpd',
  'CEC': 'cec|hdmi_cec',
  'SPDIFRX': 'spdifrx|spdif_rx',
  'SWPMI': 'swpmi1|swpmi',
  'MDIOS': 'mdios',
  'COMP': 'comp|comp1|syscfg_comp_opamp|syscfg_comp',
  'OPAMP': 'opamp|opamp1|syscfg_comp_opamp',
  'VREFBUF': 'vrefbuf|syscfg_vrefbuf',
  'SDADC': 'sdadc1',
  'PDM': 'dfsdm1|dfsdm|mdf1|mdf|adf1|adf',
  'HRTIM': 'hrtim_tima',
  'RNG': 'rng',
  'CRS': 'crs',
  'TAMP': 'tamp',
  'TAMPER': part['mcu_family'] in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5'] and part['mcu_line'] not in ['l412', 'l422', 'l4p5', 'l4q5', 'h7r3', 'h7r7', 'h7s3', 'h7s7'] ? 'tamp|bkp|rtc' : '',
  'LCD': 'lcd',
  'DTS': 'dts',
  'MATH': 'cordic',
  'HSEM': 'hsem',
  'IPCC': 'ipcc',
  'CACHE': 'flash',
  'ICACHE': 'icache',
  'DCACHE': 'dcache1|dcache',
  'RAM_ECC': 'ramcfg|ramecc1|ramecc',
  'AES': 'aes|aes1|cryp|saes',
  'HASH': 'hash',
  'PKA': 'pka',
  'OTFDEC': 'otfdec1',
  'TRUSTZONE': 'gtzc1_tzsc|gtzc_tzsc',
  'LTDC': 'ltdc',
  'DMA2D': 'dma2d',
  'GFXMMU': 'gfxmmu',
  'GFXTIM': 'gfxtim',
  'JPEG': 'jpeg',
  'DSI': 'dsi|dsihost',
  'DCMI': 'dcmi',
  'PSSI': 'pssi',
  'DCMIPP': 'dcmipp',
}
probe_srcs = ['probe.cpp']
probe_args = ['-DPROBE_FLASH_KB=@0@'.format(meson.get_external_property('stm32_flash_kb'))]
foreach cls, alts : probe_classes
  picked = ''
  foreach a : alts.split('|')
    if picked == '' and a in instances
      picked = a
    endif
  endforeach
  if picked != ''
    probe_args += '-DPROBE_' + cls + '=' + picked
    probe_srcs += 'probe_' + cls.to_lower() + '.cpp'
  endif
endforeach

# The dual-role USB: `usb` is a device only elsewhere.
if part['mcu_family'] in ['c0', 'g0', 'h5', 'u3'] and 'usb' in instances and 'probe_usb_host.cpp' not in probe_srcs
  probe_args += '-DPROBE_USB_HOST=usb'
  probe_srcs += 'probe_usb_host.cpp'
endif

# Sample time, injected conversions and the watchdog.
if part['mcu_family'] in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5'] and not part['mcu_line'].startswith('h7r') and not part['mcu_line'].startswith('h7s')
  probe_args += '-DPROBE_ADC_MORE'
endif

# QSPI with a DMA: its request by family.
if part['mcu_family'] in ['f4', 'f7'] and 'dma2' in instances
  probe_args += '-DPROBE_QSPI_DMA=hal::dma<mcu::dma2,7,3>'
elif part['mcu_family'] in ['g4', 'l5'] or (part['mcu_family'] == 'l4' and 'dma1' in instances)
  probe_args += '-DPROBE_QSPI_DMA=hal::dma<mcu::dma1,5,@0@>'.format({'g4': 40, 'l5': 41}.get(part['mcu_family'], 'quadspi' in instances ? 5 : 40))
elif part['mcu_family'] == 'h5' and 'gpdma1' in instances
  probe_args += '-DPROBE_QSPI_DMA=hal::dma<mcu::gpdma1,0,57>'
elif part['mcu_family'] == 'h7' and 'mdma' in instances
  probe_args += '-DPROBE_QSPI_DMA=hal::dma<mcu::mdma,0,22>'
endif

# The SD card with a DMA: its channel, or the SDMMC's own.
sd_v2 = part['mcu_family'] in ['h5', 'h7', 'l5'] or part['mcu_line'].startswith('l4p') or part['mcu_line'].startswith('l4q') or part['mcu_line'].startswith('l4r') or part['mcu_line'].startswith('l4s')
if sd_v2
  probe_args += '-DPROBE_SD_DMA=hal::sd_idma'
elif part['mcu_family'] in ['f2', 'f4', 'f7'] and 'dma2' in instances
  probe_args += '-DPROBE_SD_DMA=hal::dma<mcu::dma2,3,4>'
elif part['mcu_family'] in ['f1', 'l1', 'l4'] and 'dma2' in instances
  probe_args += '-DPROBE_SD_DMA=hal::dma<mcu::dma2,4,@0@>'.format(part['mcu_family'] == 'l4' ? 7 : 0)
endif

# LIN, on the families whose USART1 has it.
if part['mcu_family'] in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5'] and 'usart1' in instances
  probe_args += '-DPROBE_LIN'
  probe_srcs += 'probe_lin.cpp'
endif

# ADC3 to ADC5 have their own common block; scans too, but on H72x and H73x.
if (part['mcu_family'] in ['f3', 'g4'] or part['mcu_line'] in ['h742', 'h743', 'h745', 'h747', 'h750', 'h753', 'h755', 'h757', 'l471', 'l475', 'l476', 'l486', 'l496', 'l4a6']) and 'adc3' in instances
  probe_args += '-DPROBE_ADC3=' + ('adc4' in instances ? 'adc4' : 'adc3')
  probe_srcs += 'probe_adc3.cpp'
endif

# RTC and supply monitor; F1 and F0x0 have no wakeup timer, F0x0 and some G0x0 no PVD.
if part['mcu_family'] in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5'] and part['mcu_line'] not in ['f0x0', 'f030', 'f070', 'f031', 'f042', 'f051']
  probe_args += '-DPROBE_RTC'
  probe_srcs += 'probe_rtc.cpp'
  if part['mcu_family'] == 'f1'
    probe_args += '-DPROBE_RTC_F1'
  endif
  if part['mcu_line'] not in ['l0x0', 'g030', 'g050', 'g070', 'g0b0']
    probe_args += '-DPROBE_PVD'
  endif
endif

# I2S: the SPIs that have it, which the SVDs do not tell (hal::detail::has_i2s).
i2s_spi = part['mcu_family'] == 'g0' ? 'spi1' : 'spi2'
if part['mcu_family'] in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1'] and i2s_spi in instances and part['mcu_line'] not in ['f0x0', 'f410']
  probe_args += '-DPROBE_I2S=' + i2s_spi
  probe_srcs += 'probe_i2s.cpp'
endif

# The WL's SUBGHZ radio sits on spi3, a name other families use for a plain SPI.
if part['mcu_family'] == 'wl' and part['mcu_line'] != 'wl33' and 'spi3' in instances
  probe_args += '-DPROBE_SUBGHZ'
  probe_srcs += 'probe_subghz.cpp'
endif

# name: [instances it needs, cpp_args, sources]
examples = {
  'empty': [[], [], ['empty.cpp']],
  'probe': [[], probe_args, probe_srcs],
}

foreach name, ex : examples
  need_ok = true
  foreach n : ex[0]
    need_ok = need_ok and n in instances
  endforeach
  if need_ok
    exe = executable(name, ex[2], dependencies: stm32hal_dep, cpp_args: ex[1], name_suffix: 'elf')
    custom_target(name + '.bin',
      input: exe,
      output: name + '.bin',
      command: [objcopy, '-O', 'binary', '@INPUT@', '@OUTPUT@'],
      build_by_default: true,
    )
  endif
endforeach
