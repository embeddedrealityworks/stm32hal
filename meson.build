project('stm32hal', 'cpp',
  version: '0.1.0',
  default_options: [
    'cpp_std=c++23',
    'cpp_eh=none',
    'cpp_rtti=false',
  ],
  meson_version: '>=1.12',
)

hal_dep = subproject('hal').get_variable('hal_dep')

stm32_sub = subproject('stm32', default_options: {'build-tests': false})
stm32_dep = stm32_sub.get_variable('stm32_dep')
part = stm32_sub.get_variable('part')

subdir('linker')
subdir('src') # startup, vector tables

stm32hal_lib = static_library('stm32hal', stm32hal_src, dependencies: stm32_dep)

stm32hal_dep = declare_dependency(
  include_directories: include_directories('include'),
  dependencies: [hal_dep, stm32_dep],
  link_with: stm32hal_lib,
  link_args: ['-T' + ld_script.full_path()],
)

if not meson.is_subproject()
  test('ioc2cross', find_program('python3'), args: files('tests/ioc2cross_test.py'))
endif

if not meson.is_subproject() and meson.is_cross_build()
  subdir('examples')
endif
