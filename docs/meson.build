# API reference from the headers' Doxygen comments: ninja docs, then
# docs/html/index.html in the build directory.
doxygen = find_program('doxygen', required: false)
if doxygen.found()
    src = meson.project_source_root()
    cdata = configuration_data()
    cdata.set('PROJECT_NAME', meson.project_name())
    cdata.set('PROJECT_VERSION', meson.project_version())
    cdata.set('PROJECT_BRIEF', 'STM32 implementation of the hal interfaces')
    cdata.set('PROJECT_BUNDLE_ID', 'com.embeddedrealityworks.stm32hal')
    cdata.set('PROJECT_PUBLISHER_ID', 'com.embeddedrealityworks')
    cdata.set('PROJECT_INPUT', ' '.join([src / 'include', src / 'README.md']))
    cdata.set('PROJECT_MAINPAGE', src / 'README.md')
    cdata.set('PROJECT_OUTPUT', meson.current_build_dir())
    dot = find_program('dot', required: false)
    cdata.set('PROJECT_HAVE_DOT', dot.found() ? 'YES' : 'NO')
    cdata.set('PROJECT_DOT_PATH', dot.found() ? dot.full_path() : '')
    doxyfile = configure_file(input: 'Doxyfile.in', output: 'Doxyfile', configuration: cdata)
    run_target('docs', command: [doxygen, doxyfile])
else
    message('Doxygen not found, skipping API documentation generation.')
endif
