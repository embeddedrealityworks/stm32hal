// M24 probe: every core class the part has, used through its hal concept,
// so each selector is instantiated and linked for the cross file's family.
// examples/meson.build picks the instances (PROBE_*) from stm32_peripherals;
// the cross/probe/<family>.ini overlays list them. Never run, only built.
#include <hal/platform/adc.hpp>
#include <hal/platform/dac.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/exti.hpp>
#include <hal/platform/flash.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/i2c.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/power.hpp>
#include <hal/platform/spi.hpp>
#include <hal/platform/system.hpp>
#include <hal/platform/time.hpp>
#include <hal/platform/timer.hpp>
#include <hal/platform/usart.hpp>

#include <cib/top.hpp>

#include <array>
#include <cstdint>

namespace hal = erworks::hal;
using namespace hal::units;

namespace {
bool volatile sink{};

template <typename T> void init() {
  if constexpr (requires { T::init(); }) {
    (void)T::init();
  }
}

void run() {
  std::array<std::uint8_t, 2> tx{0x55, 0xAA};
  std::array<std::uint8_t, 2> rx{};

  constexpr hal::pin<mcu::gpioa, 1> out{};
  static_assert(hal::output_pin<decltype(out)>);
  out.output();
  out.toggle();
  using button = hal::pin_irq<hal::pin<mcu::gpioa, 0>{}, hal::Edge::rising>;
  static_assert(hal::pin_interrupt<button>);
  button::enable();
  sink = button::wait(1 * ms).has_value();

#ifdef PROBE_USART
  using usart = hal::usart<mcu::PROBE_USART>;
  static_assert(hal::serial_port<usart>);
  init<usart>();
  sink = usart{}.try_put(0x55);
  sink = usart{}.try_get().has_value();
#endif
#ifdef PROBE_SPI
  using spi = hal::spi<mcu::PROBE_SPI>;
  static_assert(hal::spi_bus<spi>);
  init<spi>();
  sink = spi{}.transfer(tx, rx, 1 * ms).has_value();
#endif
#ifdef PROBE_I2C
  using i2c = hal::i2c<mcu::PROBE_I2C>;
  static_assert(hal::i2c_bus<i2c>);
  init<i2c>();
  sink = i2c{}.transfer(0x3C, tx, rx, 1 * ms).has_value();
#endif
#ifdef PROBE_ADC
  using adc = hal::adc<mcu::PROBE_ADC>;
  static_assert(hal::adc_device<adc>);
  init<adc>();
  sink = adc{}.convert(1, 1 * ms).has_value();
#endif
#ifdef PROBE_DAC
  using dac = hal::dac<mcu::PROBE_DAC>;
  static_assert(hal::dac_device<dac>);
  init<dac>();
  sink = dac{}.write(0, 0x123, 1 * ms).has_value();
#endif
#ifdef PROBE_DMA
  using dma = hal::dma<mcu::PROBE_DMA, 1>;
  init<dma>();
  sink = dma::wait(1 * ms).has_value();
#endif
#ifdef PROBE_TIM
  using tim = hal::periodic<mcu::PROBE_TIM, 1'000 * Hz>;
  static_assert(hal::periodic_timer<tim>);
  tim::start();
  sink = tim::wait(1 * ms).has_value();
#endif
#ifdef PROBE_BASIC_TIM
  using basic = hal::periodic<mcu::PROBE_BASIC_TIM, 1'000 * Hz>;
  basic::start();
  sink = basic::wait(1 * ms).has_value();
#endif
#ifdef PROBE_LPTIM
  using lptim = hal::periodic<mcu::PROBE_LPTIM, 1'000 * Hz>;
  static_assert(hal::periodic_timer<lptim>);
  lptim::start();
  sink = lptim::wait(1 * ms).has_value();
#endif
#ifdef PROBE_FLASH
  using flash = hal::flash<mcu::PROBE_FLASH, PROBE_FLASH_KB>;
  static_assert(hal::flash_memory<flash>);
  std::array<std::byte, 16> page{};
  auto const at = flash::block_at(flash::size - 1).start; // last block
  sink = flash::erase(at, 10 * ms).has_value();
  sink = flash::program(at, page, 10 * ms).has_value();
  sink = flash::read(at, page, 10 * ms).has_value();
#endif
#ifdef PROBE_PWR
  using power = hal::power<mcu::PROBE_PWR>;
  static_assert(hal::power_control<power>);
  sink = power::woke_from_standby();
  power::sleep();
#endif
}

struct probe {
  constexpr static auto go = flow::action<"probe">([] -> void { run(); });
  constexpr static auto config = cib::config(cib::extend<cib::RuntimeInit>(*go));
};

struct app {
  constexpr static auto config =
    cib::components<hal::system, hal::clock, hal::interrupts<hal::clock::irq>, probe>;
};
} // namespace

auto main() -> int { cib::top<app>{}.main(); }
