# The vector table is generated in the application from its cib interrupt
# manager (hal/platform/interrupt.hpp); the part's irq_vector.cpp only gives
# the IRQ numbers, as irq_numbers.hpp.
stm32hal_src = files(
    'startup.cpp',
    'time.cpp',
)

irqs_hpp = custom_target(
    'irq_numbers.hpp',
    input: part['mcu_family'] / part['stm32_mcu'] / 'irq_vector.cpp',
    output: 'irq_numbers.hpp',
    command: [find_program('python3', native: true), files('../scripts/irq_numbers.py'), '@INPUT@', '@OUTPUT@'],
)
