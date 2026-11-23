# Each setting from its stm32_* property, or from the part.
ld_config = configuration_data()
foreach key : ['flash_origin', 'flash_kb', 'ram_origin', 'ram_kb']
    ld_config.set(key, '@0@'.format(meson.get_external_property('stm32_' + key, part[key])))
endforeach
ld_config.set('stack_size', meson.get_external_property('stm32_stack_size', 1024))

ld_script = configure_file(
    input: 'stm32.ld.in',
    output: 'stm32.ld',
    configuration: ld_config,
)
