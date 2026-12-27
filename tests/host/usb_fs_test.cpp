// USB FS device on mock registers, with EPnR (toggle bits and all) and the
// packet memory in a model that refuses halfwords the chip does not have.
#include <hal/platform/usb.hpp>

#include "kernel_clock.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto inst = mcu::HOST_INSTANCE;
using G             = decltype(inst);

struct model {
  static inline std::map<unsigned, std::uint32_t>       ep;
  static inline std::map<std::uintptr_t, std::uint16_t> pma;

  static auto base() -> std::uintptr_t {
    return d::reg_address<"usb", "ep0r">(inst);
  }

  static auto load(std::uintptr_t a) -> std::uint32_t {
    return ep[static_cast<unsigned>(a - base()) / 4];
  }

  // EPnR: CTR only clears, DTOG and STAT flip.
  static void store(std::uintptr_t a, std::uint32_t v) {
    auto                   &r     = ep[static_cast<unsigned>(a - base()) / 4];
    constexpr std::uint32_t flips = 0x7070U, ctr = 0x8080U;
    r = (v & 0x070FU) | (r & v & ctr) | ((r ^ v) & flips);
  }

  static auto load16(std::uintptr_t a) -> std::uint16_t {
    return pma[a - base()];
  }

  static void store16(std::uintptr_t a, std::uint16_t v) {
    pma[a - base()] = v;
  }
};

using usb = hal::ip::usb_fs_v1<inst, model>;

// The halfword at packet memory address a, as the USB peripheral counts.
auto packet(unsigned a) -> std::uint16_t & {
  return model::pma[0x400U + a * usb::memory.stride / 2];
}

template <stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<G, "usb", R>];
}

void reset() {
  mock::reset();
  hsi48_runs();
  model::ep.clear();
  model::pma.clear();
  usb::init();
}

constexpr auto is(std::string_view family,
                  std::string_view name,
                  unsigned         stride,
                  unsigned         size) -> bool {
  auto const m = hal::ip::usb_fs_detail::memory_of(family, name);
  return m.stride == stride and m.size == size;
}
} // namespace

static_assert(hal::usb_controller<hal::usb<inst>>);
// PMA_ACCESS 2 and 1 in ST's headers.
static_assert(is("f1", "STM32F103RBTX", 4, 512));
static_assert(is("f3", "STM32F303VCTX", 4, 512));
static_assert(is("f3", "STM32F302RBTX", 4, 512));
static_assert(is("f3", "STM32F373V8TX", 4, 512));
static_assert(is("l1", "STM32L152RETX", 4, 512));
static_assert(is("f3", "STM32F303RETX", 2, 768));
static_assert(is("f3", "STM32F302R8TX", 2, 768));
static_assert(is("f0", "STM32F072RBTX", 2, 768));
static_assert(is("g4", "STM32G474RETX", 2, 1024));
static_assert(is("l0", "STM32L053R8TX", 2, 1024));
static_assert(is("l4", "STM32L433RCTX", 2, 1024));
static_assert(is("l5", "STM32L552ZETX", 2, 1024));

auto main() -> int {
  "init leaves reset and power down"_test = [] {
    reset();
    expect(reg<"cntr">() == 0U and reg<"btable">() == 0U);
    usb::set_address(5);
    expect(reg<"daddr">() == (0x80U | 5U));
    expect(kernel_clock_selected<inst>()) << "48 MHz";
  };

  "EP0 opens both ways: buffer table and EP0R"_test = [] {
    reset();
    usb::open(0, hal::usb_ep_type::control, 64);
    expect(packet(0) == 64U);                   // ADDR_TX: after the table
    expect(packet(4) == 128U);                  // ADDR_RX
    expect(packet(6) == (0x8000U | 1U << 10U)); // 2 x 32-byte blocks
    expect((model::ep[0] & 0x7F7FU) ==
           (1U << 9U | 2U << 4U | 3U << 12U)); // control, NAK, VALID
    expect(model::pma.size() == 4U);
  };

  "write: bytes in halfwords, IN armed"_test = [] {
    reset();
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    std::array<std::uint8_t, 5> const tx{1, 2, 3, 4, 5};
    expect(usb::write(0x81, tx));
    unsigned const a = packet(8);
    expect(a == 64U);
    expect(packet(a) == 0x0201U and packet(a + 2) == 0x0403U and
           packet(a + 4) == 5U);
    expect(packet(10) == 5U);         // COUNT_TX
    expect(not usb::write(0x81, tx)); // the host hasn't taken it
  };

  "read: the count received, then VALID again"_test = [] {
    reset();
    usb::open(0x02, hal::usb_ep_type::bulk, 64);
    unsigned const a  = packet(16 + 4);
    packet(16 + 6)   |= 3U;
    packet(a)         = 0xBBAA;
    packet(a + 2)     = 0x00CC;
    model::ep[2]      = (model::ep[2] & ~0x3000U) | 2U << 12U; // NAK
    std::array<std::uint8_t, 8> rx{};
    expect(usb::read(0x02, rx) == 3U);
    expect(rx[0] == 0xAAU and rx[1] == 0xBBU and rx[2] == 0xCCU and
           rx[3] == 0U);
    expect((model::ep[2] >> 12U & 3U) == 3U);
  };

  "the memory is used to its end and not past it"_test = [] {
    reset();
    usb::open(0, hal::usb_ep_type::control, 64); // up to 192
    unsigned used = 192;
    for (std::uint8_t n = 1; n < 8; ++n) {
      usb::open(n, hal::usb_ep_type::bulk, 128);
      bool const fits = used + 128 <= usb::memory.size;
      expect((model::ep[n] != 0U) == fits) << n;
      used += fits ? 128 : 0;
    }
    expect(used + 128 > usb::memory.size);
  };

  "poll: reset, then a SETUP on EP0"_test = [] {
    reset();
    reg<"istr">() = 1U << 10U;
    expect(usb::poll().kind == hal::usb_event::reset);
    reg<"istr">() = 1U << 15U;
    model::ep[0]  = 1U << 15U | 1U << 11U | 1U << 7U; // CTR_RX, SETUP, CTR_TX
    auto const e  = usb::poll();
    expect(e.kind == hal::usb_event::setup and e.ep == 0U);
    expect((model::ep[0] & 0x8080U) == 0x80U); // only CTR_RX cleared
  };
}
