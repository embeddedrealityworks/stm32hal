// FDCAN (fixed message RAM) on mock registers and a modelled message RAM.
// Hooks play the hardware: a TX request completes at once.
#include <hal/platform/can.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <cstdint>
#include <map>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
namespace fd  = erworks::hal::ip::fdcan_detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto inst = mcu::HOST_INSTANCE;
using G             = decltype(inst);

/// The message RAM, word by word.
struct ram_model {
  static inline std::map<std::uintptr_t, std::uint32_t> words;

  static auto load(std::uintptr_t a) -> std::uint32_t {
    return words[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    words[a] = v;
  }
};

constexpr hal::canfd_config cfg{.bitrate      = 500 * kHz,
                                .data_bitrate = 2000 * kHz,
                                .mode         = hal::CanMode::loopback};
using fd_t      = hal::ip::fdcan_v1<inst, cfg, true, ram_model>;
using classic_t = hal::ip::fdcan_v1<inst, cfg, false, ram_model>;

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<G, "fdcan", R>];
}

void hardware(bool acked = true) {
  mock::reset();
  ram_model::words.clear();
  for (auto r : {&reg<"txbto">, &reg<"txbar">, &reg<"txbcr">, &reg<"cccr">,
                 &reg<"test">}) {
    r() = 0; // present before the hooks: a new key would move the stored value
  }
  mock::on_store[d::clk::reg_address<G, "fdcan", "txbar">] =
    [acked](std::uint32_t &v) {
      if (acked) {
        reg<"txbto">() |= v;
      }
    };
  mock::on_store[d::clk::reg_address<G, "fdcan", "test">] =
    [](std::uint32_t &v) {
      if ((reg<"cccr">() & 1U << 7U) == 0) { // locked until CCCR.TEST is set
        v = 0;
      }
    };
}

auto tx_word(unsigned n) -> std::uint32_t {
  return ram_model::words[fd_t::ram() + fd_t::tx_off + 4 * n];
}
} // namespace

// The platform types meet the interfaces drivers are written against.
static_assert(hal::canfd_bus<hal::canfd<inst>>);
static_assert(hal::can_bus<hal::can<inst>>);

// DLC codes and lengths; bit timing.
static_assert(fd::dlc_of(8) == 8 and fd::dlc_of(9) == 9 and
              fd::dlc_of(12) == 9 and fd::dlc_of(64) == 15);
static_assert(fd::nominal(16'000'000, 500'000).brp == 1 and
              fd::nominal(16'000'000, 500'000).ts1 == 27);
static_assert(fd::nominal(80'000'000, 500'000).brp == 2 and
              fd::nominal(80'000'000, 500'000).ts2 == 10);
static_assert(fd::data(16'000'000, 2'000'000).brp == 1 and
              fd::data(16'000'000, 2'000'000).ts1 == 5);
static_assert(fd::nominal(16'000'000, 300'001).brp == 0); // no exact divider
// SRAMCAN by family and FDCAN1's address; unknown ones refused.
static_assert(fd::sramcan("g4", 0x4000'6400) == 0x4000'A400 and
              fd::sramcan("g0", 0x4000'6400) == 0x4000'B400);
static_assert(fd::sramcan("u5", 0x5000'A400) == 0x5000'AC00 and
              fd::sramcan("h7", 0x4000'A000) == 0x4000'AC00);
static_assert(fd::sramcan("n6", 0x4000'A000) == 0 and
              fd::sramcan("h7", 0x4000'A400) == 0);
// Instances one after the other in it.
static_assert(fd_t::ram_at == fd_t::sramcan + fd_t::index * fd_t::ram_bytes);

auto main() -> int {
  "init: timing, loopback, FD with bit rate switch, RAM cleared"_test = [] {
    hardware();
    ram_model::words[fd_t::ram() + 0x10] = 0xDEAD'BEEFU;
    expect(wait_for(fd_t::init()).has_value());
    auto const nbtp = reg<"nbtp">();
    auto const brp  = ((nbtp >> 16U) & 0x1FFU) + 1,
               ts1 = ((nbtp >> 8U) & 0xFFU) + 1, ts2 = (nbtp & 0x7FU) + 1;
    expect(brp * (1 + ts1 + ts2) * 500'000U == fd_t::kernel_hz);
    auto const cccr = reg<"cccr">();
    expect((cccr & 3U) == 0U); // INIT, CCE cleared
    expect((cccr & (1U << 7U | 3U << 8U)) ==
           (1U << 7U | 3U << 8U));     // TEST, FDOE, BRSE
    expect(reg<"test">() == 1U << 4U); // LBCK
    expect(ram_model::words[fd_t::ram() + 0x10] == 0U);
    if constexpr (fd_t::configurable) { // H7: 8-element RX FIFO 0 and TX FIFO,
                                        // 64-byte elements
      auto const at = static_cast<std::uint32_t>(fd_t::ram_at - fd_t::sramcan);
      expect(reg<"rxf0c">() == (8U << 16U | at));
      expect(reg<"txbc">() == (8U << 24U | (at + 8 * 72)));
      expect(reg<"rxesc">() == 7U and reg<"txesc">() == 7U);
    }
  };

  "init times out when the bus never goes idle"_test = [] {
    hardware();
    mock::on_store[d::clk::reg_address<G, "fdcan", "cccr">] =
      [](std::uint32_t &v) {
        v |= 1U;
      }; // INIT stays
    expect(wait_for(fd_t::init()).error() == hal::Error::timeout);
  };

  "send an FD frame: id, DLC 64 bytes, BRS, data words"_test = [] {
    hardware();
    reg<"txfqs">() = 1U << 16U; // put index 1
    hal::canfd_frame f{.id = 0x123, .brs = true, .len = 64};
    f.data[0]  = 0x11;
    f.data[63] = 0x99;
    expect(wait_for(fd_t::send(f), 0 * ms).has_value());
    auto const at = [](unsigned n) {
      return ram_model::words[fd_t::ram() + fd_t::tx_off + fd_t::element +
                              4 * n];
    };
    expect(at(0) == 0x123U << 18U);
    expect(at(1) == (15U << 16U | 1U << 21U | 1U << 20U)); // DLC 15, FDF, BRS
    expect(at(2) == 0x11U and at(17) == 0x99U << 24U);
    expect(reg<"txbar">() == 2U);
  };

  "send a classic remote frame"_test = [] {
    hardware();
    expect(
      wait_for(classic_t::send(hal::can_frame{
                 .id = 0x1AB'CDEF, .extended = true, .remote = true, .dlc = 4}),
               0 * ms)
        .has_value());
    expect(tx_word(0) == (0x1AB'CDEFU | 1U << 30U | 1U << 29U)); // XTD, RTR
    expect(tx_word(1) == 4U << 16U);
  };

  "an unacknowledged frame is cancelled"_test = [] {
    hardware(false);
    expect(wait_for(classic_t::send(hal::can_frame{.id = 1}), 0 * ms).error() ==
           hal::Error::timeout);
    expect(reg<"txbcr">() == 1U);
  };

  "a full TX FIFO times out"_test = [] {
    hardware();
    reg<"txfqs">() = 1U << 21U; // TFQF
    expect(wait_for(fd_t::send(hal::canfd_frame{}), 0 * ms).error() ==
           hal::Error::timeout);
  };

  "receive reads FIFO 0's oldest element and acknowledges it"_test = [] {
    hardware();
    reg<"rxf0s">()           = 1U | 2U << 8U; // one frame, get index 2
    auto const a             = fd_t::ram() + fd_t::rx0_off + 2 * fd_t::element;
    ram_model::words[a]      = 0x7FFU << 18U;
    ram_model::words[a + 4]  = 9U << 16U | 1U << 21U; // 12 bytes, FD
    ram_model::words[a + 8]  = 0x0403'0201U;
    ram_model::words[a + 16] = 0x0C0B'0A09U;
    auto const f             = wait_for(fd_t::receive(), 0 * ms);
    expect(f.has_value());
    expect(f->id == 0x7FFU and f->fd and not f->brs and f->len == 12U);
    expect(f->data[0] == 1U and f->data[3] == 4U and f->data[11] == 12U and
           f->data[12] == 0U);
    expect(reg<"rxf0a">() == 2U);
  };

  "receive classic: an empty FIFO times out, a frame comes back"_test = [] {
    hardware();
    expect(wait_for(classic_t::receive(), 0 * ms).error() ==
           hal::Error::timeout);
    reg<"rxf0s">()          = 1U;
    auto const a            = classic_t::ram() + classic_t::rx0_off;
    ram_model::words[a]     = 0x100U << 18U;
    ram_model::words[a + 4] = 2U << 16U;
    ram_model::words[a + 8] = 0xBBAAU;
    expect(*wait_for(classic_t::receive(), 0 * ms) ==
           hal::can_frame{
             .id = 0x100, .dlc = 2, .data = {0xAA, 0xBB}
    });
  };
}
