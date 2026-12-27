// The OTG host against a model of its registers: channel 0, the TX and RX
// FIFOs, and the halt that ends all but a finished OUT.
#include "usb_host_cases.hpp"

using boost::ut::fatal;

namespace {
std::map<std::uintptr_t, std::uint32_t> mem;
std::vector<std::uint32_t>              tx;
std::deque<std::uint32_t>               rx_status, rx_words;
std::uintptr_t                          base  = 0;
unsigned                                want  = 0; // bytes an OUT still needs
bool                                    waits = false;

constexpr std::uint32_t chena = 1U << 31, chdis = 1U << 30;

void run() {
  auto const  c = mem[base + 0x500], t = mem[base + 0x510];
  bus::packet p{.pid   = (t >> 29) == 3        ? bus::packet::setup
                         : (c & 1U << 15) != 0 ? bus::packet::in
                                               : bus::packet::out,
                .addr  = c >> 22 & 0x7F,
                .ep    = c >> 11 & 0xF,
                .type  = c >> 18 & 3,
                .data1 = (t >> 29) == 2,
                .data  = {}};
  expect((t >> 19 & 0x3FF) == 1U and (c >> 20 & 3) == 1U);
  // Interrupt: the frame after this one, frame 6.
  expect(((c & 1U << 29) != 0) == (p.type == 3 or p.type == 1));
  if (p.pid != bus::packet::in) {
    for (unsigned i = 0; i < (t & 0x7FFFF); ++i) {
      p.data.push_back(static_cast<std::uint8_t>(tx[i / 4] >> (i % 4 * 8)));
    }
  } else {
    expect((t & 0x7FFFF) == (c & 0x7FF));
  }
  tx.clear();
  auto &flags = mem[base + 0x508];
  switch (bus::transact(p)) {
  case bus::answer::ack:
    if (p.pid == bus::packet::in) {
      auto const n = static_cast<std::uint32_t>(p.data.size());
      rx_status.push_back(n << 4 | 2U << 17);
      for (std::size_t i = 0; i < n; i += 4) {
        std::uint32_t w = 0;
        for (std::size_t k = 0; k < 4 and i + k < n; ++k) {
          w |= std::uint32_t{p.data[i + k]} << (8 * k);
        }
        rx_words.push_back(w);
      }
      rx_status.push_back(3U << 17); // complete
    } else {
      flags             |= 1U | 1U << 5;
      mem[base + 0x500] &= ~chena;
    }
    break;
  case bus::answer::stall:
    flags |= 1U << 3;
    break;
  case bus::answer::nak:
    flags |= 1U << 4;
    break;
  case bus::answer::silence:
    flags |= 1U << 7;
  }
}

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    switch (a - base) {
    case 0x014: // GINTSTS
      return rx_status.empty() ? 0U : 1U << 4;
    case 0x020: { // GRXSTSP: popping "complete" raises XFRC
      expect(fatal(not rx_status.empty()));
      auto const v = rx_status.front();
      rx_status.pop_front();
      if (v >> 17 == 3) {
        mem[base + 0x508] |= 1U;
      }
      if (v >> 17 == 7) {
        mem[base + 0x508] |= 2U; // CHH
      }
      return v;
    }
    case 0x1000: {
      expect(fatal(not rx_words.empty()));
      auto const v = rx_words.front();
      rx_words.pop_front();
      return v;
    }
    case 0x408:
      return 6;
    case 0x440: // HPRT: PCSTS, PENA after a reset, PSPD
      return (mem[a] & ~0x60000U) | (bus::plugged ? 1U : 0U) |
             (bus::low ? 2U : 1U) << 17;
    default:
      return mem[a];
    }
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    switch (a - base) {
    case 0x010: // GRSTCTL: resets and flushes finish at once
      if ((v & 1U << 5) != 0) {
        tx.clear();
      }
      if ((v & 1U << 4) != 0) {
        rx_status.clear();
        rx_words.clear();
      }
      mem[a] = 1U << 31;
      return;
    case 0x014:
      return;
    case 0x440: {
      expect((v & 1U << 2) == 0U); // would turn the port off
      expect((v & 1U << 12) != 0U);
      bool const ended = (mem[a] & 1U << 8) != 0 and (v & 1U << 8) == 0;
      mem[a]           = (mem[a] & 1U << 2) | v;
      if (ended and bus::plugged) {
        mem[a] |= 1U << 2;
      }
      return;
    }
    case 0x500: {
      bool const was = (mem[a] & chena) != 0;
      mem[a]         = v;
      if ((v & chdis) != 0) {
        expect((v & chena) != 0U);
        mem[a] &= ~(chena | chdis);
        rx_status.push_back(7U << 17); // halted
        waits = false;
      } else if ((v & chena) != 0) {
        expect(not was); // halted before it starts again
        auto const t = mem[base + 0x510];
        want         = (v & 1U << 15) != 0 ? 0 : ((t & 0x7FFFF) + 3) / 4;
        waits        = want != 0;
        if (not waits) {
          run();
        }
      }
      return;
    }
    case 0x508: // HCINT: write 1 to clear
      mem[a] &= ~v;
      return;
    case 0x1000:
      tx.push_back(v);
      if (waits and tx.size() == want) {
        waits = false;
        run();
      }
      return;
    default:
      mem[a] = v;
    }
  }
};

using host = hal::ip::otg_host_v1<mcu::HOST_INSTANCE, model>;
static_assert(std::is_base_of_v<hal::ip::otg_host_v1<mcu::HOST_INSTANCE>,
                                hal::usb_host<mcu::HOST_INSTANCE>>);

void fresh() {
  mock::reset();
  hsi48_runs();
  mem.clear();
  tx.clear();
  rx_status.clear();
  rx_words.clear();
  waits             = false;
  base              = host::otg::core;
  mem[base + 0x010] = 1U << 31; // AHBIDL
}
} // namespace

auto main() -> int {
  bus::run_clock();
  bus::cases<host>(fresh);

  "init: host mode, no VBUS sensing, FIFOs that fit, port power"_test = [] {
    fresh();
    host::init();
    expect((mem[base + 0x00C] & 7U << 29) == 1U << 29);
    expect((mem[base + 0x00C] & 1U << 6) != 0U); // the FS PHY
    expect(mem[base + 0x038] ==
           (host::otg::vbden ? 1U << 16 : 1U << 16 | 1U << 21));
    expect(mem[base + 0x024] == 128U);
    expect(mem[base + 0x028] == (96U << 16 | 128U));
    expect(mem[base + 0x100] == (64U << 16 | 224U));
    expect((mem[base + 0x440] & 1U << 12) != 0U);
  };

  "the frame's length follows the speed"_test = [] {
    fresh();
    bus::plugged = true;
    host::init();
    bus::low = true;
    expect(host::reset_port(5 * ms).has_value());
    expect(mem[base + 0x400] == 2U and mem[base + 0x404] == 6000U);
    bus::low = false;
    expect(host::reset_port(5 * ms).has_value());
    expect(mem[base + 0x400] == 1U and mem[base + 0x404] == 48000U);
  };
}
