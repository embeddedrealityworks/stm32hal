// Clock tree from the clock options (<stm32/clock.hpp>); _reset calls this
// before constructors and main().
#include <stm32/clock.hpp>
#include <stm32/mcu.hpp>

namespace erworks::stm32 {
void clockconfig();

void clockconfig() { config::clocks::apply(STM32_CLOCK_GROUPS); }
} // namespace erworks::stm32
