// CAN1 self test in silent loopback (no transceiver or pins needed): sends a
// frame, receives it back, and lights LD2 (PA5) if it matches; blinks fast
// on any error.
#include <hal/platform/can.hpp>
#include <hal/platform/gpio.hpp>

#include <cstdint>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
constexpr hal::pin<mcu::gpioa, 5> led{};
constexpr hal::
  can<mcu::can1, {.bitrate = 500 * kHz, .mode = hal::can_mode::silent_loopback}>
    can1{};

[[noreturn]] void fail() {
  for (bool on = true;; on = !on) {
    led.write(on);
    for (std::uint32_t volatile i = 0; i < 20'0000; i = i + 1) {}
  }
}
} // namespace

auto main() -> int {
  led.output();
  if (!can1.init()) {
    fail();
  }
  hal::can_frame const out{
    .id = 0x321, .dlc = 3, .data = {1, 2, 3}
  };
  if (!can1.send_now(out)) {
    fail();
  }
  auto const in = can1.receive_now();
  if (!in or *in != out) {
    fail();
  }
  led.write(true);
  while (true) {}
}
