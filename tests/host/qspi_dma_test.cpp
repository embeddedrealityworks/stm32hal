// QUADSPI or OCTOSPI with a DMA, on kept registers: the test plays the DMA and
// the interrupt. Bits are ST's headers'.
#include <hal/platform/dma.hpp>
#include <hal/platform/qspi.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <span>
#include <string_view>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
namespace ip  = erworks::hal::ip;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

struct model;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

// The instance's DMA, and its flag for a finished block.
#if defined(HOST_FAMILY_F4) || defined(HOST_FAMILY_F7)
using dma_t                          = hal::dma<mcu::dma2, 7, 3>;
constexpr stdx::ct_string dma_ip     = "dma";
constexpr stdx::ct_string dma_flags  = "hisr";
constexpr stdx::ct_string dma_count  = "s7ndtr";
constexpr stdx::ct_string dma_memory = "s7m0ar";
constexpr std::uint32_t   dma_done   = 1U << 27;
#elif defined(HOST_FAMILY_H5)
using dma_t                          = hal::dma<mcu::gpdma1, 0, 57>;
constexpr stdx::ct_string dma_ip     = "gpdma";
constexpr stdx::ct_string dma_flags  = "c0sr";
constexpr stdx::ct_string dma_count  = "c0br1"; // in bytes
constexpr stdx::ct_string dma_memory = "c0dar";
constexpr std::uint32_t   dma_done   = 1U << 8;
#elif defined(HOST_FAMILY_H7)
using dma_t                          = hal::dma<mcu::mdma, 0, 22>;
constexpr stdx::ct_string dma_ip     = "mdma";
constexpr stdx::ct_string dma_flags  = "c0isr";
constexpr stdx::ct_string dma_count  = "c0bndtr"; // in bytes
constexpr stdx::ct_string dma_memory = "c0dar";
constexpr std::uint32_t   dma_done   = 1U << 1;
#else // L4 QUADSPI: channel 5, request 5; the others through DMAMUX
constexpr bool muxed = not d::has_reg<"dma", "cselr", mcu::dma1>;
using dma_t =
  hal::dma<mcu::dma1,
           5,
           not muxed                                           ? 5
           : std::string_view{mcu::config::mcu_family} == "l5" ? 41
                                                               : 40>;
constexpr stdx::ct_string dma_ip     = "dma";
constexpr stdx::ct_string dma_flags  = "isr";
constexpr stdx::ct_string dma_count  = "cndtr5";
constexpr auto            dma_memory = dma_t::cmar;
constexpr std::uint32_t   dma_done   = 1U << 17;
#endif
constexpr bool counts_bytes = dma_ip != stdx::ct_string{"dma"};

template <stdx::ct_string R>
auto dma_reg() -> std::uint32_t & {
  return mock::regs[d::reg_address<dma_ip, R>(dma_t::instance)];
}

template <typename>
struct modelled;

template <auto I, hal::qspi_config C, typename M, typename D>
struct modelled<ip::quadspi_v1<I, C, M, D>> {
  using type = ip::quadspi_v1<I, C, model, D>;
};

template <auto I, hal::qspi_config C, typename M, typename D>
struct modelled<ip::octospi_v1<I, C, M, D>> {
  using type = ip::octospi_v1<I, C, model, D>;
};

using picked = decltype(d::select_qspi<G, hal::qspi_config{}, dma_t>());
using q      = modelled<picked>::type;
using real   = hal::qspi<G, {}, dma_t>;
static_assert(hal::qspi_stream_bus<q> and hal::qspi_stream_bus<real>);
static_assert(not hal::qspi_stream_bus<hal::qspi<G>>);

std::map<std::uintptr_t, std::uint32_t> regs;
std::vector<std::uintptr_t>             stores; // offsets, in order

auto r(std::uintptr_t o) -> std::uint32_t & {
  return regs[q::regs + o];
}
} // namespace

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return regs[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    stores.push_back(a - q::regs);
    if (a == q::regs + q::fcr) {
      r(q::sr) &= ~v; // write 1 to clear
    } else {
      regs[a] = v;
    }
  }

  static auto load8(std::uintptr_t) -> std::uint8_t {
    return 0;
  }

  static void store8(std::uintptr_t, std::uint8_t) {}
};

namespace {
using L = hal::QspiLines;
constexpr hal::qspi_command quad_read{.instruction   = 0x6B,
                                      .address       = 0x1000,
                                      .address_lines = L::single,
                                      .dummy_cycles  = 8,
                                      .data_lines    = L::quad};
constexpr std::uint32_t     dmaen = 1U << 2, abort_bit = 1U << 1,
                            irqs = 3U << 16; // TEIE, TCIE
constexpr std::uint32_t     tef = 1U << 0, tcf = 1U << 1;

void fresh() {
  mock::reset();
  regs.clear();
  stores.clear();
  expect(q::init().has_value());
}

void end(std::uint32_t status) {
  dma_reg<dma_flags>()  = dma_done;
  r(q::sr)             |= status;
  q::on_irq();
}

void check_off() {
  expect((r(q::cr) & (dmaen | irqs | 0x1FU << 8)) == 0U);
  expect((r(q::cr) & 1U) != 0U); // still on
}

auto low(void const *p) -> std::uint32_t {
  return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
}
} // namespace

auto main() -> int {
  "read: words by DMA, requests on last, done at transfer complete"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 256> b{};
    outcome                                         out;
    start(q::read(quad_read, b), out);
    expect(r(q::dlr) == 255U and r(q::ar) == 0x1000U);
    // Four bytes in the FIFO a request.
    expect((r(q::cr) & (dmaen | irqs | 0x1FU << 8)) ==
           (dmaen | irqs | 3U << 8));
    expect(stores.back() == q::cr);
    expect(dma_reg<dma_memory>() == low(b.data()));
    expect(dma_reg<dma_count>() == (counts_bytes ? 256U : 64U));
    q::on_irq(); // nothing yet
    expect(out.pending());
    end(tcf);
    expect(out.ok());
    check_off();
  };

  "read: an odd span goes in bytes"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 8> b{};
    outcome                                       out;
    start(q::read(quad_read, std::span{b}.subspan(1, 4)), out);
    expect((r(q::cr) & 0x1FU << 8) == 0U);
    expect(dma_reg<dma_count>() == 4U);
    expect(dma_reg<dma_memory>() == low(b.data() + 1));
    end(tcf);
    expect(out.ok());
  };

  "read: over 32 KiB in several commands, each further on"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 0x8000 + 100> b{};
    outcome                                                  out;
    start(q::read(quad_read, b), out);
    expect(r(q::dlr) == 0x7FFFU and r(q::ar) == 0x1000U);
    end(tcf);
    expect(out.pending());
    expect(r(q::dlr) == 99U and r(q::ar) == 0x9000U);
    expect(dma_reg<dma_memory>() == low(b.data() + 0x8000));
    end(tcf);
    expect(out.ok());
  };

  "write: a page; a command alone without the DMA"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 256> const page{};
    outcome                                               out;
    start(q::write({.instruction   = 0x32,
                    .address       = 0x200,
                    .address_lines = L::single,
                    .data_lines    = L::quad},
                   page),
          out);
    expect(r(q::dlr) == 255U and r(q::ar) == 0x200U);
    expect((r(q::cr) & dmaen) != 0U);
    end(tcf);
    expect(out.ok());
    check_off();

    outcome enable;
    start(q::write({.instruction = 0x06}), enable);
    expect((r(q::cr) & (dmaen | irqs)) == irqs);
    end(tcf);
    expect(enable.ok());
  };

  "a transfer error aborts"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 16> b{};
    outcome                                        out;
    start(q::read(quad_read, b), out);
    end(tef);
    expect(out.error == hal::Error::bus);
    expect((r(q::cr) & abort_bit) != 0U);
    check_off();
  };

  "the last bytes never leave the FIFO: not a good read"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 16> b{};
    outcome                                        out;
    start(q::read(quad_read, b), out);
    r(q::sr) |= tcf; // and the DMA not done
    q::on_irq();
    expect(out.error == hal::Error::timeout);
    check_off();
  };

  "refused: no data lines, a span without one, too long for one command"_test =
    [] {
      static std::array<std::uint8_t, 0x8001> b{};
      auto                                    refused = [](auto sender) {
        fresh();
        outcome out;
        start(std::move(sender), out);
        expect(out.error == hal::Error::denied);
        check_off();
      };
      refused(q::read({.instruction = 0x9F}, std::span{b}.first(4)));
      refused(q::write({.instruction = 0x02, .data_lines = L::single}));
      refused(q::write({.instruction   = 0x02,
                        .address_lines = L::single,
                        .data_lines    = L::single},
                       b));
      refused(q::read({.instruction = 0x9F, .data_lines = L::single}, b));
    };

  "stopped: the DMA is off and the command aborted"_test = [] {
    fresh();
    alignas(4) static std::array<std::uint8_t, 16> b{};
    outcome                                        out;
    stoppable op{q::read(quad_read, b), out};
    op.stop();
    expect(out.stopped);
    expect((r(q::cr) & abort_bit) != 0U);
    check_off();
    r(q::cr) &= ~abort_bit; // the IP clears it
    outcome next;
    start(q::read(quad_read, b), next);
    end(tcf);
    expect(next.ok());
  };
}
