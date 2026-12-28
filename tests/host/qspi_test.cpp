// QUADSPI or OCTOSPI/XSPI/HSPI (by the part) on a model: registers kept,
// a byte FIFO behind DR, TCF once the data is all moved.
#include <hal/platform/qspi.hpp>

#include <boost/ut.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <thread>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace ip  = erworks::hal::ip;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

struct model;

namespace {
constexpr auto             inst = mcu::HOST_INSTANCE;
constexpr hal::qspi_config cfg{.max_speed = 20'000'000 * mp_units::si::hertz,
                               .size_log2 = 24};

template <typename>
struct modelled;

template <auto G, hal::qspi_config C, typename M, typename D>
struct modelled<ip::quadspi_v1<G, C, M, D>> {
  using type                 = ip::quadspi_v1<G, C, model>;
  static constexpr bool octo = false;
};

template <auto G, hal::qspi_config C, typename M, typename D>
struct modelled<ip::octospi_v1<G, C, M, D>> {
  using type                 = ip::octospi_v1<G, C, model>;
  static constexpr bool octo = true;
};

using picked = modelled<decltype(hal::detail::select_qspi<inst, cfg>())>;
using q      = picked::type;
constexpr bool           octo = picked::octo;
// OCTOSPI-only offsets (QUADSPI has none of these).
constexpr std::uintptr_t dcr1 = 0x008, dcr2 = 0x00C, tcr = 0x108, ir = 0x110;

std::map<std::uintptr_t, std::uint32_t> regs;
std::deque<std::uint8_t>                fifo;      // bytes for the host to read
std::vector<std::uint8_t>               written;   // bytes the host wrote
std::size_t                             need  = 0; // data bytes in the command
bool                                    stuck = false;
bool reads = false; // a read: done once the FIFO is empty

auto r(std::uintptr_t o) -> std::uint32_t & {
  return regs[q::regs + o];
}

void fresh() {
  mock::reset();
  regs.clear();
  fifo.clear();
  written.clear();
  need  = 0;
  stuck = false;
  reads = false;
}
} // namespace

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    if (a == q::regs + q::sr) {
      bool const reading = need != 0 and written.empty() and not fifo.empty();
      bool const done =
        not stuck and fifo.empty() and (reads or written.size() >= need);
      return (reading or (need != 0 and written.size() < need)
                ? ip::qspi_detail::ftf
                : 0U) |
             (done ? ip::qspi_detail::tcf : 0U);
    }
    return regs[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    regs[a] = v;
  }

  static auto load8(std::uintptr_t) -> std::uint8_t {
    auto const b = fifo.front();
    fifo.pop_front();
    return b;
  }

  static void store8(std::uintptr_t, std::uint8_t v) {
    written.push_back(v);
  }
};

static_assert(hal::qspi_bus<q>);
static_assert(hal::qspi_bus<hal::qspi<inst, cfg>>);
// 20 MHz at most: 170 MHz / 9; 64 / 4; at or under 1 Hz, 255.
static_assert(ip::qspi_detail::prescaler(170'000'000, 20'000'000) == 8);
static_assert(ip::qspi_detail::prescaler(64'000'000, 16'000'000) == 3);
static_assert(ip::qspi_detail::prescaler(64'000'000, 1) == 255);
static_assert(ip::qspi_detail::window("quadspi") == 0x9000'0000U and
              ip::qspi_detail::window("octospi2") == 0x7000'0000U);
static_assert(ip::qspi_detail::window("xspi3") == 0x8000'0000U and
              ip::qspi_detail::window("hspi1") == 0xA000'0000U);

auto main() -> int {
  using namespace hal::units;
  using L = hal::QspiLines;
  std::jthread ticker([](std::stop_token st) { // deadlines need time to pass
    while (not st.stop_requested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
      hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    }
  });

  "init: size, chip select high time, prescaler, on"_test = [] {
    fresh();
    expect(q::init().has_value());
    if constexpr (octo) {
      expect((r(dcr1) & 0x1F'0700U) == (23U << 16 | 1U << 8));
      expect(r(dcr2) == q::prescaler and r(q::cr) == 1U);
    } else {
      expect(r(0x04) == (23U << 16 | 1U << 8));
      expect(r(q::cr) == (q::prescaler << 24 | 1U << 4 | 1U));
    }
  };

  "quad output read: command encoding, address, the bytes"_test = [] {
    fresh();
    fifo  = {0xDE, 0xAD, 0xBE, 0xEF};
    need  = 4;
    reads = true;
    std::array<std::uint8_t, 4> rx{};
    hal::qspi_command const     c{.instruction   = 0x6B,
                                  .address       = 0x1234,
                                  .address_lines = L::single,
                                  .dummy_cycles  = 8,
                                  .data_lines    = L::quad};
    expect(q::transfer(c, {}, rx, 10 * ms).has_value());
    expect(rx == std::array<std::uint8_t, 4>{0xDE, 0xAD, 0xBE, 0xEF});
    expect(r(q::dlr) == 3U and r(q::ar) == 0x1234U);
    if constexpr (octo) {
      expect(((r(q::cr) >> 28) & 3U) == 1U);
      expect(r(q::ccr) == (3U << 24 | 2U << 12 | 1U << 8 | 1U) and
             r(tcr) == (1U << 30 | 8U) and r(ir) == 0x6BU);
    } else {
      expect(r(q::ccr) == (1U << 26 | 3U << 24 | 8U << 18 | 2U << 12 |
                           1U << 10 | 1U << 8 | 0x6BU));
    }
  };

  "page program: writes the bytes, single lines"_test = [] {
    fresh();
    need = 3;
    std::array<std::uint8_t, 3> const tx{1, 2, 3};
    hal::qspi_command const           c{.instruction   = 0x02,
                                        .address       = 0x100,
                                        .address_lines = L::single,
                                        .data_lines    = L::single};
    expect(q::transfer(c, tx, {}, 10 * ms).has_value());
    expect(written == std::vector<std::uint8_t>{1, 2, 3} and r(q::dlr) == 2U);
  };

  "write enable: instruction only"_test = [] {
    fresh();
    expect(q::transfer({.instruction = 0x06}, {}, {}, 10 * ms).has_value());
    expect(not regs.contains(q::regs + q::dlr));
    if constexpr (octo) {
      expect(r(q::ccr) == 1U and r(ir) == 0x06U);
    } else {
      expect(r(q::ccr) == (1U << 8 | 0x06U));
    }
  };

  "refused: both directions; octal on QUADSPI"_test = [] {
    fresh();
    std::array<std::uint8_t, 1> b{};
    auto const e = q::transfer({.data_lines = L::single}, b, b, 10 * ms);
    expect(not e and e.error() == hal::Error::denied);
    if constexpr (not octo) {
      auto const o =
        q::transfer({.instruction_lines = L::octal}, {}, {}, 10 * ms);
      expect(not o and o.error() == hal::Error::denied);
    }
  };

  "no transfer complete: timeout, aborted"_test = [] {
    fresh();
    stuck        = true;
    auto const e = q::transfer({.instruction = 0x06}, {}, {}, 5 * ms);
    expect(not e and e.error() == hal::Error::timeout);
    expect((r(q::cr) & 1U << 1) != 0U); // ABORT
  };

  "map: memory-mapped mode with the read command"_test = [] {
    fresh();
    expect(q::map({.instruction   = 0xEB,
                   .address_lines = L::quad,
                   .dummy_cycles  = 6,
                   .data_lines    = L::quad})
             .has_value());
    if constexpr (octo) {
      expect(((r(q::cr) >> 28) & 3U) == 3U and r(ir) == 0xEBU);
    } else {
      expect((r(q::ccr) >> 26) == 3U);
    }
    expect(q::base() == reinterpret_cast<std::byte const *>(q::window));
  };
}
