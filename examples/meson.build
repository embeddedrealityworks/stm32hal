# The examples use stm32 instance names and pins.
# Target programs, also a check that the HAL builds with the cross toolchain.
objcopy = find_program('objcopy')
instances = part['instances'].split(',')

# probe.cpp: per M24 class, the first instance the part has (cross/probe/*.ini
# list them in stm32_peripherals) as PROBE_<CLASS>; a class it lacks is skipped.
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
}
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
  endif
endforeach

examples = {
  'empty': [[], []],
  'probe': [[], probe_args],
}

foreach name, ex : examples
  need_ok = true
  foreach n : ex[0]
    need_ok = need_ok and n in instances
  endforeach
  if need_ok
    exe = executable(name, name + '.cpp', dependencies: stm32hal_dep, cpp_args: ex[1], name_suffix: 'elf')
    custom_target(name + '.bin',
      input: exe,
      output: name + '.bin',
      command: [objcopy, '-O', 'binary', '@INPUT@', '@OUTPUT@'],
      build_by_default: true,
    )
  endif
endforeach
