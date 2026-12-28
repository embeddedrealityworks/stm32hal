# Memory layout from the cross file's stm32_* properties. With
# stm32_app_offset_kb > 0 the flash is split: stm32_boot.ld gets the first
# offset KB (a bootloader), stm32.ld the rest (the app).
ld_config = configuration_data()
foreach key : ['ram_origin', 'ram_kb']
    ld_config.set(key, '@0@'.format(meson.get_external_property('stm32_' + key)))
endforeach
ld_config.set('stack_size', meson.get_external_property('stm32_stack_size', 1024))
flash_origin = '@0@'.format(meson.get_external_property('stm32_flash_origin'))
flash_kb     = meson.get_external_property('stm32_flash_kb')
# Bank 2 is mapped behind a gap on these, so a program has bank 1 only.
if part['mcu_line'] in ['g471', 'g473', 'g474', 'g483', 'g484'] and flash_kb <= 256
    flash_kb = flash_kb / 2
elif part['mcu_line'] in ['h742', 'h743', 'h745', 'h747', 'h753', 'h755', 'h757', 'h7a3', 'h7b3'] and flash_kb == 1024
    flash_kb = 512
endif
app_offset_kb = meson.get_external_property('stm32_app_offset_kb', 0)

app_config = configuration_data()
app_config.merge_from(ld_config)
app_config.set('flash_origin', '(@0@ + @1@ * 1024)'.format(flash_origin, app_offset_kb))
app_config.set('flash_kb', '(@0@ - @1@)'.format(flash_kb, app_offset_kb))
ld_script = configure_file(input: 'stm32.ld.in', output: 'stm32.ld', configuration: app_config)

boot_ld_script = disabler()
if app_offset_kb > 0
    boot_config = configuration_data()
    boot_config.merge_from(ld_config)
    boot_config.set('flash_origin', flash_origin)
    boot_config.set('flash_kb', app_offset_kb)
    boot_ld_script = configure_file(input: 'stm32.ld.in', output: 'stm32_boot.ld',
                                    configuration: boot_config)
endif
