// Blinks LD2 (PA5 on Nucleo-64 boards) and prints "tick" on USART2, the
// ST-LINK virtual COM port (PA2 TX, PA3 RX).
#include <hal/platform/gpio.hpp>
#include <hal/platform/usart.hpp>

#include <array>
#include <cstdint>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
constexpr hal::pin<mcu::gpioa, 5>                         led{};
constexpr hal::pin<mcu::gpioa, 2>                         tx_pin{};
constexpr hal::usart<mcu::usart2, {.baud = 11'5200 * Hz}> uart{};
constexpr std::array<std::uint8_t, 5> tick{'t', 'i', 'c', 'k', '\n'};

void delay() {
  for (std::uint32_t volatile i = 0; i < 100'0000; i = i + 1) {}
}
} // namespace

auto main() -> int {
  led.output();
  tx_pin.alternate(7); // AF7 on F4; F1 ignores it (USART2 TX is PA2 by default)
  uart.init();
  for (bool on = true;; on = !on) {
    led.write(on);
    static_cast<void>(uart.write_now(tick));
    delay();
  }
}
