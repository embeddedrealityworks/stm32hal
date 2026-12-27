// Probe, LIN: a commander and a responder (built when PROBE_LIN is set).
#include "probe.hpp"

#include <hal/platform/lin.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>

#include <async/start_detached.hpp>
#include <async/then.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace {
struct lamp {
  static inline std::uint8_t level = 0;

  static auto requested(std::uint8_t id) -> std::span<std::uint8_t const> {
    return {&level, id == 0x11 ? 1U : 0U};
  }

  static auto expected(std::uint8_t id) -> std::size_t {
    return id == 0x10 ? 1 : 0;
  }

  static void received(hal::lin_frame const &f) {
    level = f.data[0];
  }
};
} // namespace

void probe_lin() {
  using bus  = hal::lin<mcu::usart1>;
  using node = hal::lin<mcu::usart1, {.baud = 9600 * Hz}, lamp>;
  static_assert(hal::lin_commander<bus>);
  static_assert(sizeof(bus::irq) > 0 and sizeof(node::irq) > 0);
  bus::init();
  static_cast<void>(bus::send({.id = 0x10, .size = 1, .data = {1}}) |
                    async::start_detached());
  static_cast<void>(bus::request(0x11, 1) | async::then([](hal::lin_frame f) {
                      sink = f.data[0];
                    }) |
                    async::start_detached());
  bus::on_irq();
  node::init();
  node::on_irq();
}
