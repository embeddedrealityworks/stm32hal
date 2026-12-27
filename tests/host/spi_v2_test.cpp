// spi_v2 (CFG1/CFG2): the configuration bits, and transfers against a model
// that loops TXDR back to RXDR inverted and raises EOT after TSIZE frames;
// writes by DMA; the target.
#include <hal/platform/dma.hpp>
#include <hal/platform/spi.hpp>

#include "kernel_clock.hpp"
#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <type_traits>
#include <vector>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
using bus = hal::spi_controller<mcu::spi1,
                                {.max_speed = 1'000'000 * Hz,
                                 .mode      = hal::SpiMode::mode3}>;

template <stdx::ct_string R>
auto addr() {
  return d::reg_address<"spi", R>(mcu::spi1);
}

struct model {
  std::uint32_t             sent = 0, starts = 0;
  bool                      eot_cleared = false;
  std::vector<std::uint8_t> out;
} chip;

void install() {
  chip                          = {};
  mock::on_store[addr<"cr1">()] = [](std::uint32_t &v) {
    if ((v & bus::cstart) != 0) {
      ++chip.starts;
      chip.sent                = 0;
      mock::regs[addr<"sr">()] = bus::txp;
    }
  };
  mock::on_store[addr<"txdr">()] = [](std::uint32_t &v) {
    chip.out.push_back(static_cast<std::uint8_t>(v));
    mock::regs[addr<"rxdr">()] = ~v & 0xFFU;
    ++chip.sent;
    auto const done = chip.sent == (mock::regs[addr<"cr2">()] & 0xFFFFU);
    mock::regs[addr<"sr">()] = bus::rxp | (done ? bus::eot : bus::txp);
  };
  mock::on_load[addr<"rxdr">()] = [](std::uint32_t &) {
    mock::regs[addr<"sr">()] &= ~bus::rxp;
  };
  mock::on_store[addr<"ifcr">()] = [](std::uint32_t &v) {
    chip.eot_cleared = (v & bus::eotc) != 0;
    if (chip.eot_cleared) {
      mock::regs[addr<"sr">()] &= ~bus::eot;
    }
  };
}

auto raised() -> bool {
  return (mock::regs[addr<"sr">()] & mock::regs[addr<"ier">()]) != 0;
}

auto finish(auto t) -> outcome {
  return run(std::move(t), raised, [] {
    bus::on_irq();
  });
}

constexpr bus port{};

// --- Writes by DMA

// H7 but for H7R/S: streams, else GPDMA.
#if defined(HOST_FAMILY_H7) && !defined(HOST_HAS_GPDMA)
using tx_dma = hal::dma<mcu::dma1, 1, 38>;

template <typename D = tx_dma>
struct dma_regs {
  static auto reg(auto r) -> std::uint32_t & {
    return mock::regs[r];
  }

  static auto on() -> bool {
    return (reg(d::reg_address<"dma", D::cr>(D::instance)) & 1U) != 0;
  }

  static auto count() -> std::uint32_t {
    return reg(d::reg_address<"dma", D::ndtr>(D::instance));
  }

  static auto from() -> std::uint32_t {
    return reg(d::reg_address<"dma", D::m0ar>(D::instance));
  }

  static auto to() -> std::uint32_t {
    return reg(d::reg_address<"dma", D::par>(D::instance));
  }

  static void raise(bool error) { // stream 1: TEIF, TCIF from bit 6
    reg(d::reg_address<"dma", "lisr">(D::instance)) =
      error ? 8U << 6U : 0x20U << 6U;
  }
};
#else
#if defined(HOST_HAS_GPDMA) // H7R/S
using tx_dma = hal::dma<mcu::gpdma, 1, 7>;
#else
using tx_dma = hal::dma<mcu::gpdma1, 1, 7>;
#endif

template <typename D = tx_dma>
struct dma_regs {
  static auto reg(auto r) -> std::uint32_t & {
    return mock::regs[r];
  }

  static auto on() -> bool {
    return (reg(d::reg_address<"gpdma", D::cr>(D::instance)) & 1U) != 0;
  }

  static auto count() -> std::uint32_t {
    return reg(d::reg_address<"gpdma", D::br1>(D::instance));
  }

  static auto from() -> std::uint32_t {
    return reg(d::reg_address<"gpdma", D::sar>(D::instance));
  }

  static auto to() -> std::uint32_t {
    return reg(d::reg_address<"gpdma", D::dar>(D::instance));
  }

  static void raise(bool error) {
    // The interrupts for both must be on.
    expect((reg(d::reg_address<"gpdma", D::cr>(D::instance)) & 0x1D00U) ==
           0x1D00U);
    reg(d::reg_address<"gpdma", D::sr>(D::instance)) =
      error ? 1U << 10U : D::tcf;
  }
};
#endif

using dma_bus =
  hal::spi_controller<mcu::spi1, {.max_speed = 1'000'000 * Hz}, tx_dma>;
constexpr dma_bus dma_port{};
static_assert(hal::spi_driver<dma_bus>);
static_assert(std::is_void_v<bus::dma_irq> and
              not std::is_void_v<dma_bus::dma_irq>);

struct started {
  std::uint32_t from, count, tsize;
  auto          operator==(started const &) const -> bool = default;
};

std::vector<started> blocks;

// Each start of a write by DMA, checked and logged.
void watch_dma() {
  blocks.clear();
  mock::on_store[addr<"cr1">()] = [](std::uint32_t &v) {
    if ((v & dma_bus::cstart) == 0) {
      return;
    }
    using r = dma_regs<>;
    expect(r::on() and r::to() == addr<"txdr">());
    expect(mock::regs[addr<"cfg1">()] == (dma_bus::cfg1 | 1U << 15U));
    expect(mock::regs[addr<"cfg2">()] == (dma_bus::cfg2 | 1U << 17U));
    expect(mock::regs[addr<"ier">()] == dma_bus::eot);
    blocks.push_back({r::from(), r::count(), mock::regs[addr<"cr2">()]});
  };
}

void end_of_transfer() {
  // RXP too: a write by DMA must not mind.
  mock::regs[addr<"sr">()] = dma_bus::eot | dma_bus::rxp;
  dma_bus::on_irq();
}

auto low(void const *p) -> std::uint32_t {
  return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
}

// As after init(): ready for a transfer with the interrupt.
void idle() {
  expect(mock::regs[addr<"cr1">()] == dma_bus::ssi);
  expect(mock::regs[addr<"cfg1">()] == dma_bus::cfg1);
  expect(mock::regs[addr<"cfg2">()] == dma_bus::cfg2);
  expect(mock::regs[addr<"ier">()] == 0U and not dma_regs<>::on());
}

// --- The target

std::vector<std::uint8_t> asked;

struct echo {
  static auto exchange(std::uint8_t in) -> std::uint8_t {
    asked.push_back(in);
    return static_cast<std::uint8_t>(in + 1);
  }
};
} // namespace

auto main() -> int {
  "init: controller, software chip select, mode 3, 8 bits, divider"_test = [] {
    mock::reset();
    bus::init();
    auto const cfg2 = mock::regs[addr<"cfg2">()];
    expect((cfg2 >> 22 & 1U) == 1U and (cfg2 >> 26 & 1U) == 1U); // MASTER, SSM
    expect((cfg2 >> 24 & 3U) == 3U);                             // CPHA, CPOL
    auto const cfg1 = mock::regs[addr<"cfg1">()];
    expect((cfg1 & 0x1FU) == 7U);
    expect(hal::kernel_hz<mcu::spi1> != 0 and
           kernel_clock_selected<mcu::spi1>());
    expect((hal::kernel_hz<mcu::spi1> >> ((cfg1 >> 28) + 1)) <= 1'000'000U);
    expect((mock::regs[addr<"cr1">()] & bus::spe) == 0U and
           (mock::regs[addr<"cr1">()] & bus::ssi) != 0U);
  };

  "transfer: TSIZE, bytes out and in, padding, EOT cleared, SPE off after"_test =
    [] {
      mock::reset();
      install();
      bus::init();
      std::array const         tx{std::byte{0x12}, std::byte{0x34}};
      std::array<std::byte, 3> rx{};
      expect(finish(port.transfer(tx, rx)).ok());
      expect(chip.starts == 1U and mock::regs[addr<"cr2">()] == 3U);
      expect(chip.out == std::vector<std::uint8_t>{0x12, 0x34, 0xFF});
      expect(rx ==
             std::array{std::byte{0xED}, std::byte{0xCB}, std::byte{0x00}});
      expect(chip.eot_cleared and
             (mock::regs[addr<"cr1">()] & bus::spe) == 0U and
             mock::regs[addr<"ier">()] == 0U);
    };

  "nothing to move completes at once"_test = [] {
    mock::reset();
    install();
    outcome out;
    start(port.write({}), out);
    expect(out.ok() and chip.starts == 0U);
  };

  "stopped: interrupts and SPE off"_test = [] {
    mock::reset();
    install();
    bus::init();
    std::array<std::byte, 2> rx{};
    outcome                  out;
    stoppable                op{port.read(rx), out};
    op.stop();
    expect(out.stopped and mock::regs[addr<"ier">()] == 0U and
           (mock::regs[addr<"cr1">()] & bus::spe) == 0U);
  };

  "write by DMA: transmit only, done at EOT, not at the DMA's end"_test = [] {
    mock::reset();
    dma_bus::init();
    watch_dma();
    std::array<std::byte, 5> const data{};
    outcome                        out;
    start(dma_port.write(data), out);
    expect(blocks == std::vector<started>{
                       {low(data.data()), 5, 5}
    });
    dma_regs<>::raise(false);
    dma_bus::on_dma_irq();
    expect(out.pending());
    end_of_transfer();
    expect(out.ok());
    idle();
  };

  "write by DMA: longer than TSIZE"_test = [] {
    mock::reset();
    dma_bus::init();
    watch_dma();
    static std::array<std::byte, 0x10005> const data{};
    outcome                                     out;
    start(dma_port.write(data), out);
    end_of_transfer();
    expect(out.pending());
    end_of_transfer();
    expect(out.ok());
    expect(blocks == std::vector<started>{
                       {         low(data.data()), 0xFFFF, 0xFFFF},
                       {low(data.data() + 0xFFFF),      6,      6}
    });
  };

  "write by DMA: an error, and stopped"_test = [] {
    mock::reset();
    dma_bus::init();
    watch_dma();
    std::array<std::byte, 5> const data{};
    outcome                        failed;
    start(dma_port.write(data), failed);
    dma_regs<>::raise(true);
    dma_bus::on_dma_irq();
    expect(failed.error == hal::Error::bus);
    idle();
    outcome   stopped;
    stoppable op{dma_port.write(data), stopped};
    op.stop();
    expect(stopped.stopped);
    idle();
  };

  "with a DMA channel, a read still goes by the interrupt"_test = [] {
    mock::reset();
    install();
    dma_bus::init();
    std::array<std::byte, 3> rx{};
    auto const               out = run(dma_port.read(rx), raised, [] {
      dma_bus::on_irq();
    });
    expect(out.ok() and chip.starts == 1U and rx[2] == std::byte{0});
    expect(chip.out == std::vector<std::uint8_t>{0xFF, 0xFF, 0xFF});
  };

  "limited instances: TSIZE below 1023"_test = [] {
    static_assert(bus::max_chunk == 0xFFFF);
    static_assert(hal::spi_controller<mcu::spi3>::max_chunk == 1022);
  };

  "target: hardware chip select, the answer goes out next"_test = [] {
    using t = hal::spi_target<mcu::spi1, echo, hal::SpiMode::mode3>;
    mock::reset();
    asked.clear();
    // TXDR takes nothing while SPE is off.
    static std::vector<std::uint32_t> sent;
    static std::vector<std::uint8_t>  in;
    sent.clear();
    in                             = {0x10, 0x20};
    mock::on_store[addr<"txdr">()] = [](std::uint32_t &v) {
      expect((mock::regs[addr<"cr1">()] & 1U) == 1U);
      sent.push_back(v & 0xFFU);
    };
    t::init();
    expect(sent == std::vector<std::uint32_t>{0xFF});
    expect(mock::regs[addr<"cfg2">()] == 3U << 24U); // no MASTER, no SSM
    expect((mock::regs[addr<"cfg1">()] & 0x1FFU) == 7U);
    expect(mock::regs[addr<"cr2">()] == 0U and
           mock::regs[addr<"ier">()] == 1U and
           mock::regs[addr<"udrdr">()] == 0xFFU);
    t::on_irq(); // nothing there
    expect(asked.empty());
    // Two bytes at once, after an underrun.
    mock::regs[addr<"ifcr">()]     = 0;
    mock::regs[addr<"sr">()]       = 1U | 1U << 5U;
    mock::on_store[addr<"ifcr">()] = [](std::uint32_t &v) {
      mock::regs[addr<"sr">()] &= ~v;
    };
    mock::on_load[addr<"rxdr">()] = [](std::uint32_t &v) {
      in.erase(in.begin()); // this one has been read
      if (in.empty()) {
        mock::regs[addr<"sr">()] &= ~1U;
      } else {
        v = in.front();
      }
    };
    mock::regs[addr<"rxdr">()] = in.front();
    t::on_irq();
    expect(asked == std::vector<std::uint8_t>{0x10, 0x20});
    expect(sent == std::vector<std::uint32_t>{0xFF, 0x11, 0x21});
    expect(mock::regs[addr<"sr">()] == 0U);
  };
}
