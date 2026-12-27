// The dual-role USB as a host against a model of CHEP0R, its toggling bits and
// the packet memory. A NAKed packet goes again by itself, as in the next frame.
#include "usb_host_cases.hpp"

namespace {
constexpr auto inst = mcu::HOST_INSTANCE;
using G             = decltype(inst);

std::map<std::uintptr_t, std::uint32_t> mem;
std::uintptr_t                          chep = 0, pma = 0;

template <stdx::ct_string R>
constexpr auto at = erworks::hal::detail::clk::reg_address<G, "usb", R>;

unsigned looks = 0; // the next frame begins after a few

constexpr std::uint32_t toggles = 0x7070, clears = 0x0680'8080;

// One try of the channel's side that is on (VALID, or NAK: again).
void frame() {
  auto      &r  = mem[chep];
  bool const in = (r >> 12 & 3) >= 2;
  if (not in and (r >> 4 & 3) < 2) {
    return;
  }
  unsigned const side = in ? 8 : 0;
  bus::packet    p{
    .pid   = in                    ? bus::packet::in
             : (r & 1U << 11) != 0 ? bus::packet::setup
                                   : bus::packet::out,
    .addr  = r >> 16 & 0x7F,
    .ep    = r & 0xF,
    .type  = std::array{2U, 0U, 1U, 3U}
       [r >> 9 & 3],
    .data1 = (r & 1U << (6 + side)) != 0,
    .data  = {}
  };
  auto const at_byte = [](std::uint32_t i) {
    return mem[pma + i / 4 * 4] >> (i % 4 * 8);
  };
  if (not in) {
    auto const table = mem[pma];
    for (unsigned i = 0; i < (table >> 16 & 0x3FF); ++i) {
      p.data.push_back(
        static_cast<std::uint8_t>(at_byte((table & 0xFFFF) + i)));
    }
  }
  auto const a = bus::transact(p);
  if (a == bus::answer::silence) {
    r |= 1U << (in ? 26 : 25);
    return;
  }
  r &= ~(3U << (4 + side));
  r |= 1U << (7 + side); // VTRX, VTTX
  if (a == bus::answer::nak) {
    r |= 2U << (4 + side) | 1U << 23;
  } else if (a == bus::answer::stall) {
    r |= 1U << (4 + side);
  } else {
    r ^= 1U << (6 + side); // DTOG
    if (in) {
      auto      &table = mem[pma + 4];
      auto const to    = table & 0xFFFF;
      auto const room  = (table >> 31) != 0 ? ((table >> 26 & 31) + 1) * 32
                                            : (table >> 26 & 31) * 2;
      expect(p.data.size() <= room);
      for (std::uint32_t i = 0; i < p.data.size(); ++i) {
        auto      &w = mem[pma + (to + i) / 4 * 4];
        auto const s = (to + i) % 4 * 8;
        w            = (w & ~(0xFFU << s)) | std::uint32_t{p.data[i]} << s;
      }
      table = (table & 0xFC00'FFFF) | static_cast<std::uint32_t>(p.data.size())
                                        << 16;
    }
  }
}

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    if (a == chep and ++looks == 4) {
      frame();
    }
    return mem[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    if (a != chep) {
      mem[a] = v;
      return;
    }
    auto const old = mem[a];
    mem[a] =
      (v & ~(toggles | clears)) | ((old ^ v) & toggles) | (old & v & clears);
    looks = 0;
    if ((mem[a] & 0x30) == 0x30 or (mem[a] & 0x3000) == 0x3000) {
      frame(); // VALID: at once
    }
  }
};

using host = hal::ip::usb_drd_host_v1<inst, model>;
static_assert(
  std::is_base_of_v<hal::ip::usb_drd_host_v1<inst>, hal::usb_host<inst>>);

void fresh() {
  mock::reset();
  hsi48_runs();
  mem.clear();
  chep         = host::drd::base;
  pma          = host::drd::pma;
  bus::changed = [] {
    mock::regs[at<"istr">] =
      (bus::plugged ? 1U << 29 : 0U) | (bus::low ? 1U << 30 : 0U);
  };
}
} // namespace

auto main() -> int {
  bus::run_clock();
  bus::cases<host>(fresh);

  "init: host mode, out of reset, pull-downs; the bus reset"_test = [] {
    fresh();
    host::init();
    bus::port(true, false);
    expect(mock::regs[at<"cntr">] == 1U << 31);
    expect(mock::regs[at<"bcdr">] == 1U << 15);
    mock::log.clear();
    expect(host::reset_port(5 * ms).has_value());
    bool driven = false;
    for (auto const &a : mock::log) {
      driven = driven or (a.store and a.address == at<"cntr"> and
                          a.value == (1U << 31 | 1U));
    }
    expect(driven and mock::regs[at<"cntr">] == 1U << 31);
  };
}
