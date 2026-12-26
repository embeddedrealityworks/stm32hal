// A transfer's ISR on mock registers, either SPI kind: the first byte at the
// start, one per RXNE interrupt after, the interrupt off at the end. The
// mock's DR keeps what was written: a loopback.
#include <hal/platform/spi.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
using spi_t = hal::spi_controller<mcu::HOST_INSTANCE>;
constexpr spi_t bus{};
static_assert(hal::spi_driver<spi_t>);

template <stdx::ct_string R>
constexpr auto at = d::clk::reg_address<decltype(mcu::HOST_INSTANCE), "spi", R>;
constexpr std::uint32_t rxneie = 1U << 6, rxne = 1, txe = 2;

std::vector<std::uint8_t> out;

void record() {
  mock::reset();
  out.clear();
  mock::regs[at<"sr">]     = txe; // BSY clear
  mock::on_store[at<"dr">] = [](std::uint32_t &v) {
    out.push_back(static_cast<std::uint8_t>(v));
    mock::regs[at<"sr">] |= rxne;
  };
  mock::on_load[at<"dr">] = [](std::uint32_t &) {
    mock::regs[at<"sr">] &= ~rxne;
  };
}

auto raised() -> bool {
  return (mock::regs[at<"cr2">] & rxneie) != 0 and
         (mock::regs[at<"sr">] & rxne) != 0;
}
} // namespace

auto main() -> int {
  "transfer: a byte per interrupt, padded, looped back"_test = [] {
    record();
    std::array const         tx{std::byte{0xA1}, std::byte{0xB2}};
    std::array<std::byte, 3> rx{};
    outcome                  o;
    start(bus.transfer(tx, rx), o);
    expect(out == std::vector<std::uint8_t>{0xA1});
    for (int i = 0; i < 3; ++i) {
      expect(raised() and o.pending());
      spi_t::on_rxne_irq();
    }
    expect(o.ok() and (mock::regs[at<"cr2">] & rxneie) == 0U);
    expect(out == std::vector<std::uint8_t>{0xA1, 0xB2, 0xFF});
    expect(rx == std::array{std::byte{0xA1}, std::byte{0xB2}, std::byte{0xFF}});
  };

  "write: what comes back is dropped"_test = [] {
    record();
    std::array const tx{std::byte{1}, std::byte{2}};
    expect(run(bus.write(tx), raised, [] {
             spi_t::on_rxne_irq();
           }).ok());
    expect(out == std::vector<std::uint8_t>{1, 2} and
           (mock::regs[at<"sr">] & rxne) == 0U);
  };

  "nothing to move completes at once"_test = [] {
    record();
    expect(run(bus.write({}), raised, [] {}).ok());
    expect(out.empty() and (mock::regs[at<"cr2">] & rxneie) == 0U);
  };

  "stopped: the interrupt is off, the byte on its way dropped"_test = [] {
    record();
    std::array<std::byte, 4> rx{};
    outcome                  o;
    stoppable                op{bus.read(rx), o};
    op.stop();
    expect(o.stopped and (mock::regs[at<"cr2">] & rxneie) == 0U and
           (mock::regs[at<"sr">] & rxne) == 0U);
    expect(rx == std::array<std::byte, 4>{});
  };

  "an interrupt still pending when it stopped touches nothing"_test = [] {
    record();
    std::array<std::byte, 4> rx{};
    outcome                  o;
    stoppable                op{bus.read(rx), o};
    op.stop();
    mock::regs[at<"dr">] = 0x5A;
    out.clear();
    spi_t::on_rxne_irq();
    expect(rx == std::array<std::byte, 4>{} and out.empty());
  };
}
