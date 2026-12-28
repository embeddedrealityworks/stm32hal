project('stm32hal', 'cpp',
  version: '0.1.0',
  default_options: [
    'cpp_std=c++23',
    'cpp_eh=none',
    'cpp_rtti=false',
    'optimization=s',
  ],
  meson_version: '>=1.12',
)

hal_dep = subproject('hal').get_variable('hal_dep')

stm32_sub = subproject('stm32', default_options: {'build-tests': false})
stm32_dep = stm32_sub.get_variable('stm32_dep')
part = stm32_sub.get_variable('part')

subdir('linker')
subdir('src') # startup, vector tables

# fmt (cib logging): its assert prints to stderr, which bare metal lacks;
# startup.cpp defines a trapping fmt::assert_fail instead.
fmt_args = ['-DFMT_CUSTOM_ASSERT_FAIL', '-DFMT_OPTIMIZE_SIZE=2', '-DFMT_BUILTIN_TYPES=0', '-DFMT_THROW(x)=(static_cast<void>(sizeof((x))), __builtin_trap())']

stm32hal_lib = static_library('stm32hal', stm32hal_src,
  include_directories: include_directories('include'), # startup: hal/platform/boot.hpp
  dependencies: [hal_dep, stm32_dep],
  cpp_args: fmt_args,
)

stm32hal_dep = declare_dependency(
  include_directories: include_directories('include', 'src'), # src: irq_numbers.hpp
  sources: irqs_hpp,
  dependencies: [hal_dep, stm32_dep],
  compile_args: fmt_args,
  link_with: stm32hal_lib,
  # -n: no page alignment, so the ELF headers are not mapped into flash
  # (behind a bootloader they would land in its sector when a probe loads the ELF).
  link_args: ['-T' + ld_script.full_path(), '-Wl,-n'],
)

# The same platform linked into the bootloader's part of flash
# (stm32_app_offset_kb > 0; a disabler otherwise).
stm32hal_boot_dep = disabler()
if app_offset_kb > 0
  stm32hal_boot_dep = declare_dependency(
    include_directories: include_directories('include', 'src'),
    sources: irqs_hpp,
    dependencies: [hal_dep, stm32_dep],
    compile_args: fmt_args,
    link_with: stm32hal_lib,
    link_args: ['-T' + boot_ld_script.full_path(), '-Wl,-n'],
  )
endif

# host_tests names it in a subproject too.
sysclk = meson.get_external_property('stm32_sysclk_source', 'reset')
# The SPI to test I2S on, which the SVDs do not tell (hal::detail::has_i2s);
# none on F04x, and F101 and F103 have it from 256 KB on.
i2s_spi = part['mcu_family'] == 'g0' ? 'spi1' : 'spi2'
if part['mcu_family'] not in ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1'] or part['mcu_line'] in ['f0x0', 'f100', 'f102'] or part['mcu_name'].startswith('STM32F04') or (part['mcu_line'] in ['f101', 'f103'] and part['mcu_name'].substring(10, 11) not in ['C', 'D', 'E', 'F', 'G'])
  i2s_spi = ''
endif

if not meson.is_subproject()
  test('ioc2cross', find_program('python3'), args: files('tests/ioc2cross_test.py'))
  test('irq_numbers', find_program('python3'), args: files('tests/irq_numbers_test.py'))
  test('instances', find_program('python3'), args: files('tests/instances_test.py'))

  # The instances the part has: they pick the host tests and the probe's classes.
  # Not these: [lines, instances].
  left_out = []
  foreach which : [
    # Only the SVD has them: it covers a line's siblings too.
    [['f103'], ['ethernet_mac', 'otg_fs_global']],
    [['f407'], ['cryp', 'hash']],
    [['l100', 'l151', 'l152'], ['aes']],
    [['l4p5', 'l4q5', 'l4r5', 'l4r7', 'l4r9', 'l4s5', 'l4s7', 'l4s9'], ['swpmi1']],
    # The SVD lacks their clock enable bit.
    [['l162'], ['aes']],
    [['f767', 'f768', 'f769', 'f777', 'f778', 'f779'], ['mdios', 'dfsdm']],
    # The SVD has only their interrupt registers.
    [['h7r3', 'h7r7', 'h7s3', 'h7s7', 'wba50', 'wba52', 'wba54', 'wba55'], ['lptim1']],
    # No driver: SHA-1 only, HS PHY, another RNG or HSEM, FDCAN message RAM not
    # known and another DTS.
    [['f215', 'f217'], ['hash']],
    [['h7r3', 'h7r7', 'h7s3', 'h7s7'], ['otg_fs', 'otg_hs']],
    [['wl33'], ['rng']],
    [['wba50', 'wba52', 'wba54', 'wba55'], ['hsem']],
    [['n645', 'n647', 'n655', 'n657'], ['fdcan1', 'dts']],
  ]
    if part['mcu_line'] in which[0]
      left_out += which[1]
    endif
  endforeach
  # Nor FDCAN without a kernel clock: HSE, or PCLK on the families listed.
  oscillator = sysclk == 'pll' ? meson.get_external_property('stm32_pll_source', 'hsi') : sysclk
  if part['mcu_family'] not in ['c0', 'g0', 'g4', 'gb'] and oscillator != 'hse'
    left_out += ['fdcan', 'fdcan1']
  endif
  instances = []
  foreach n : run_command(
    find_program('python3'), files('scripts/instances.py'),
    meson.project_source_root() / 'subprojects/stm32' / stm32_sub.get_variable('family_header'),
    part['stm32_mcu'],
    check: true,
  ).stdout().strip().split(',')
    if n not in left_out
      instances += n
    endif
  endforeach
endif

if not meson.is_subproject() and meson.is_cross_build()
  subdir('examples')
endif

if not meson.is_subproject()
  subdir('docs')
endif

# Host tests of the drivers the configured part has, on stm32's mock
# registers (tests/host/mock.hpp, force-included before every groov header),
# built with the native compiler like stm32's own host test.
# name: [instance, families or lines (all when empty; '!x' leaves x out)], one IP each; 'a|b' takes the
# first instance the part has, as HOST_INSTANCE in the test.
host_tests = {
  'can': ['can1|can', []],
  'can2': ['can2', ['f107', 'f2', 'f4', 'f7', 'l496', 'l4a6']], # other SVDs list one the chip doesn't have
  'fdcan': ['fdcan1|fdcan', ['c0', 'g0', 'g4', 'gb', 'h5', 'l5', 'u3', 'u5', 'h7', '!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'adc': ['adc1', ['f1', 'f2', 'f4']],
  'adc_v3': ['adc2|adc', ['f3', 'g4', 'l4']],
  'adc_upper': ['adc3', ['f3', 'g4', 'h742', 'h743', 'h745', 'h747', 'h750', 'h753', 'h755', 'h757', 'l471', 'l475', 'l476', 'l486', 'l496', 'l4a6']], # the L43x to L46x SVDs list an ADC3 the chips don't have
  'adc_more': ['adc1|adc', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5', '!h7r3', '!h7r7', '!h7s3', '!h7s7']], # sample time, injected, watchdog
  'adc_scan': ['adc1|adc', ['f0', 'g0', 'h5', 'h7', 'l0', 'l1', 'l5', '!h7r3', '!h7r7', '!h7s3', '!h7s7']], # the others in adc, adc_v3
  'dac': ['dac|dac1|dac3', ['!wl33']], # dac3: G4's on-chip DAC
  'dac_wave': ['dac|dac1', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5', '!l412', '!l422']],
  'dma': ['dma1', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7']], # fixed requests or CHSEL; and adc1
  'dma_families': ['dma1|gpdma1', ['g4', 'h5', 'h7', 'l4', 'u5']],
  'families': ['rcc', ['g4', 'h7', 'n6', 'wb', 'wl']],
  'i2c': ['i2c1', ['f1', 'f2', 'f4', 'l1']],
  'i2c_v2': ['i2c1', ['f0', 'f3']],
  'i2s_ports': [sysclk == 'pll' or part['mcu_family'] not in ['f2', 'f4', 'f7'] ? i2s_spi : '', ['!l031', '!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'i2s': [sysclk == 'pll' ? 'spi2' : '', ['f2', 'f4', 'f7', '!f410']], # PLLI2S
  'i3c': ['i3c1|i3c', ['h5', 'u3', 'n6']],
  'mdios': ['mdios', []],
  'comp': ['comp|comp1|syscfg_comp_opamp|syscfg_comp', []],
  'opamp': ['opamp|opamp1|syscfg_comp_opamp', []],
  'vrefbuf': ['vrefbuf|syscfg_vrefbuf', []],
  'sdadc': ['sdadc1', []],
  'pdm': ['dfsdm1|dfsdm|mdf1|mdf|adf1|adf', []],
  'hrtim': ['hrtim_tima', []],
  'rng': ['rng', ['!wb05', '!wb06', '!wb07', '!wb09', '!wl33']], # WB0x, WL3x: another IP
  'crs': ['crs', []],
  'tamp': ['tamp', []],
  'tamper': ['tamp|bkp|rtc', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5', '!l412', '!l422', '!l4p5', '!l4q5', '!h7r3', '!h7r7', '!h7s3', '!h7s7']], # no TAMP in the part data; line not known
  'backup_sram': ['pwr', ['f2', 'f405', 'f407', 'f415', 'f417', 'f427', 'f429', 'f437', 'f439', 'f446', 'f469', 'f479', 'f7', 'h5', '!h503', '!h523', '!h533', 'h7', 'u5']], # the test has the 4 KB H5s
  'lcd': ['lcd', ['!l0']], # L0: no LCDEN in the part data
  'dts': ['dts', ['!n6']],  # N6: another IP
  'math': ['cordic', []], # and fmac
  'multicore': ['hsem', ['!wba', '!wl33']], # and ipcc on WB, WL; WBA's HSEM refused
  'ram_ecc': ['ramcfg|ramecc1|ramecc', []],
  'hash': ['hash', []],
  'pka': ['pka', ['!wb0']], # WB0x: another PKA IP
  'otfdec': ['otfdec1', []],
  'trustzone': ['gtzc1_tzsc|gtzc_tzsc', []],
  'ltdc': ['ltdc', []],
  'dma2d': ['dma2d', []],
  'gfxmmu': ['gfxmmu', []],
  'gfxtim': ['gfxtim', []],
  'jpeg': ['jpeg', []],
  'dsi': ['dsi|dsihost', []],
  'camera': ['dcmi|pssi|dcmipp', []],
  'subghz': ['spi3', ['wl', '!wl33']], # WL's SUBGHZSPI (WL3x: another radio)
  'aes': ['aes|aes1|cryp|saes', []],
  'cache': ['flash', ['!h7', '!n6', '!l5']], # ART in FLASH ACR (none on H7, N6, L5); icache, dcache where present
  'swpmi': ['swpmi1|swpmi', []],
  'spdifrx': ['spdifrx|spdif_rx', []],
  'cec': ['cec|hdmi_cec', []],
  'ucpd': ['ucpd1|ucpd', []],
  'sai': ['sai1|sai', ['f427', 'f429', 'f437', 'f439', 'f446', 'f469', 'f479', 'f7', 'g4', 'h5', 'h7', 'l4', 'l5', 'u3', 'u5', 'wb', '!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'spi': ['spi1', ['f1', 'f2', 'f4', 'l1']],
  'spi_fifo': ['spi1', ['f0', 'f3']],
  'spi_v2': ['spi1', ['h5', 'h7', 'n6', 'u3', 'u5', 'wba']],
  'tsc': ['tsc', []],
  'tim_layout': ['tim5', ['g4']], # registers named tim2_*
  'tim32': ['tim2', ['f0', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l4', 'l5']], # the 32-bit ones
  'tim': ['tim3', ['!l0', '!l1']], # and tim1 (advanced)
  'exti': ['exti', []],
  'gpio': ['gpioa', []],
  'watchdog': ['iwdg', []], # and wwdg
  'flash': ['flash', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7']],
  'options': ['flash', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7']],
  'options_v3': ['flash', ['g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5', '!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'crc': ['crc', []],
  'rtc': [part['mcu_line'] in ['f0x0', 'f030', 'f070', 'f031', 'f042', 'f051'] ? '' : 'rtc', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5']],
  'pvd': ['pwr', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5', '!f0x0', '!l0x0', '!g030', '!g050', '!g070', '!g0b0']], # those have none
  'power': ['pwr', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7']],
  'chip': ['rcc', ['f1', 'f2', 'f3', 'f4']],
  'internal_sensors': ['rcc', ['f1', 'f3', 'f4']],
  'usart_line': ['usart2|usart1', []],
  'onewire': ['usart2|usart1', []],
  'lin': ['usart1', ['f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'h5', 'h7', 'l0', 'l1', 'l4', 'l5']],
  'spi_async': ['spi1|spi2', ['c0', 'f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'l0', 'l1', 'l4', 'l5', 'u0', 'wb', 'wl']], # spi_v1 families
  'targets': ['spi1|spi2', ['c0', 'f0', 'f1', 'f2', 'f3', 'f4', 'f7', 'g0', 'g4', 'l0', 'l1', 'l4', 'l5', 'u0', 'wb', 'wl']], # and i2c1; spi_v1 families
  'otg_fs': ['otg_fs_global|otg_fs|usb_otg_global|otg1_hs_global|otg_hs_global', ['!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'otg_hs': ['otg_hs_global', ['f723', 'f730', 'f733']], # needs HSE
  'otg_host': ['otg_fs_global|otg_fs|usb_otg_global|otg1_hs_global|otg_hs_global', ['!h7r3', '!h7r7', '!h7s3', '!h7s7']],
  'usb_drd_host': ['usb', ['c0', 'g0', 'h5', 'u3']],
  'usb_fs': ['usb|usb_fs|usb_fs_device', ['f0', 'f1', 'f3', 'g4', 'gb', 'l0', 'l1', 'l4', 'l5']],
  'usb_drd': ['usb', ['c0', 'g0', 'h5', 'u0', 'u3']],
  'sd': ['sdio|sdmmc1|sdmmc', []],
  'qspi': ['quadspi|octospi1|octospi|xspi1|hspi1', []],
  'qspi_dma': ['quadspi|octospi1|octospi', ['f4', 'f7', 'g4', 'h5', 'h7', 'l4', 'l5']],
  'fmc': ['fmc|fsmc', ['!n6']],
  'eth': ['ethernet_mac|eth', ['!n6']],
  'flash_pecr': ['flash', ['l0', 'l1']],
  'flash_words': ['flash', ['h5', 'h7', '!h7r3', '!h7r7', '!h7s3', '!h7s7']], # H7R/S in families_test
  'flash_v2': ['flash', ['c0', 'g0', 'g4', 'l4', 'l5', 'u0', 'u5', 'wb', 'wba', 'wl']],
  'lpuart': ['lpuart1', []],
  'adc_families': ['adc|adc1', ['c0', 'g0', 'g4', 'l4', 'u0', 'u5', 'wb55']],
  'pwr_v3': ['exti', ['h5', 'h7', 'n6']],
  'pwr_v2': ['exti', ['c0', 'g0', 'g4', 'l4', 'l5', 'u0', 'u3', 'u5', 'wb', 'wba', 'wl']],
}
if not meson.is_subproject() and add_languages('cpp', native: true, required: false)
  ut_dep = subproject('ut').get_variable('boostut_dep')
  # Optional blocks a test checks too when the part has them.
  host_has = []
  host_i2c = ''
  foreach n : ['icache', 'fmac', 'wwdg', 'dmamux1', 'gpdma']
    if n in instances
      host_has += '-DHOST_HAS_' + n.to_upper()
    endif
  endforeach
  foreach n : ['i2c1', 'i2c'] # C031: i2c
    if n in instances and host_i2c == ''
      host_i2c = n
    endif
  endforeach
  host_has += '-DHOST_I2C=' + host_i2c
  foreach n : ['dcache1', 'dcache']
    if n in instances and '-DHOST_HAS_DCACHE' not in host_has
      host_has += ['-DHOST_HAS_DCACHE', '-DHOST_DCACHE=' + n]
    endif
  endforeach
  foreach name, which : host_tests
    inst = ''
    foreach alt : which[0].split('|')
      if inst == '' and alt in instances
        inst = alt
      endif
    endforeach
    # families or lines ('wb55'); '!x' leaves one out, a list of only those means the rest
    picked = which[1].length() == 0
    foreach f : which[1]
      if not f.startswith('!')
        picked = picked or f == part['mcu_family'] or f == part['mcu_line']
      endif
    endforeach
    if which[1].length() > 0 and which[1][0].startswith('!')
      picked = true
    endif
    foreach f : which[1]
      if f.startswith('!') and (f.substring(1) == part['mcu_family'] or f.substring(1) == part['mcu_line'])
        picked = false
      endif
    endforeach
    if inst != '' and picked
      test(name, executable(name + '_test', 'tests/host/' + name + '_test.cpp', irqs_hpp,
        include_directories: include_directories('include', 'src'),
        dependencies: [hal_dep, stm32_dep, ut_dep],
        cpp_args: [
          '-include', meson.current_source_dir() / 'tests' / 'host' / 'mock.hpp',
          '-USIMULATE_FREESTANDING',
          '-DHOST_INSTANCE=' + inst,
          '-DHOST_FAMILY_' + part['mcu_family'].to_upper(),
          '-DHOST_HEADER_' + part['stm32_mcu'].to_upper(), # STM32H7S, STM32WB05...
          '-Wno-missing-braces',
          '-U_GLIBCXX_ASSERTIONS',
        ] + host_has + meson.get_compiler('cpp', native: true).get_supported_arguments(
          '-Wno-subobject-linkage', '-Wno-unused-template',
        ),
        override_options: ['b_lto=false', 'cpp_std=c++23'],
        native: true,
      ))
    endif
  endforeach
endif
