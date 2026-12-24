// SUBGHZ (WL) against a model of the SX126x core: bytes on SUBGHZSPI's DR,
// framed by PWR SUBGHZSPICR.NSS, each frame run as a command when NSS rises;
// TX ends at once, RX delivers the packet the test queued.
#include <hal/platform/subghz.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
constexpr auto Hz = mp_units::si::hertz;

using frame = std::vector<std::uint8_t>;
std::vector<frame>                       frames;
frame                                    now;
bool                                     selected = false;
std::uint16_t                            irq      = 0;
std::array<std::uint8_t, 256>            buffer{};
std::map<std::uint16_t, std::uint8_t>    regs;
std::optional<std::vector<std::uint8_t>> incoming; // what the next RX hears
bool                                     corrupt = false;
std::vector<char>                        path; // the RF switch: 't', 'r', 'o'

struct rf_switch {
  static void tx() {
    path.push_back('t');
  }

  static void rx() {
    path.push_back('r');
  }

  static void off() {
    path.push_back('o');
  }
};

template <stdx::ct_string R>
auto spi() -> std::uintptr_t {
  return d::clk::reg_address<decltype(mcu::spi3), "spi", R>;
}

auto nss_reg() -> std::uintptr_t {
  return d::clk::reg_address<decltype(mcu::pwr), "pwr", "subghzspicr">;
}

constexpr auto nss_bit = d::field_mask<"pwr", "subghzspicr", "nss", mcu::pwr>;

// The byte the radio shifts out at position i of the frame so far.
auto answer(frame const &f, std::size_t i) -> std::uint8_t {
  switch (f[0]) {
  case 0x12:
    return i == 2 ? irq >> 8 : i == 3 ? irq & 0xFF : 0; // GetIrqStatus
  case 0x13:
    return i == 2   ? buffer[255]
           : i == 3 ? 0x80
                    : 0; // GetRxBufferStatus: length, start
  case 0x14:
    return i == 2 ? 0x50 : 0; // RssiPkt: -40 dBm
  case 0x1E:
    return i >= 3 ? buffer[(f[1] + i - 3) & 0xFF] : 0;
  case 0x1D:
    return i == 4 ? regs[static_cast<std::uint16_t>(f[1] << 8 | f[2])] : 0;
  default:
    return 0;
  }
}

void run(frame const &f) {
  switch (f[0]) {
  case 0x0E:
    std::copy(f.begin() + 2, f.end(), buffer.begin() + f[1]);
    break;
  case 0x0D:
    for (std::size_t i = 3; i < f.size(); ++i) {
      regs[static_cast<std::uint16_t>((f[1] << 8 | f[2]) + i - 3)] = f[i];
    }
    break;
  case 0x02:
    irq = 0;
    break;
  case 0x83:
    irq |= hal::subghz<>::tx_done;
    break;
  case 0x82:
    if (incoming) {
      std::copy(incoming->begin(), incoming->end(), buffer.begin() + 0x80);
      buffer[255] =
        static_cast<std::uint8_t>(incoming->size()); // the model's length slot
      irq |= hal::subghz<>::rx_done | (corrupt ? hal::subghz<>::crc_error : 0);
      incoming.reset();
    }
    break;
  default:
    break;
  }
}

void model() {
  mock::reset();
  frames.clear();
  now.clear();
  selected = false;
  irq      = 0;
  buffer   = {};
  regs.clear();
  regs[0x0889] = 0x01;
  incoming.reset();
  corrupt = false;
  path.clear();
  mock::regs[spi<"sr">()]   = 0x3; // TXE, RXNE
  mock::on_store[nss_reg()] = [](std::uint32_t &v) {
    bool const low = (v & nss_bit) == 0;
    if (low and not selected) {
      now.clear();
    } else if (not low and selected and not now.empty()) {
      frames.push_back(now);
      run(now);
    }
    selected = low;
  };
  mock::on_store[spi<"dr">()] = [](std::uint32_t &v) {
    if (selected) {
      now.push_back(static_cast<std::uint8_t>(v));
      mock::regs[spi<"dr">()] = answer(now, now.size() - 1);
    }
  };
}

auto sent(std::uint8_t op) -> std::optional<frame> {
  for (auto const &f : frames) {
    if (f[0] == op) {
      return f;
    }
  }
  return std::nullopt;
}

using radio =
  hal::subghz<7, 125, hal::subghz_pa::low, hal::subghz_tcxo::none, rf_switch>;
using tcxo =
  hal::subghz<12, 125, hal::subghz_pa::high, hal::subghz_tcxo::v1_7, rf_switch>;
} // namespace

auto main() -> int {
  "init: standby first, then LoRa at 868.1 MHz, LP PA +14, SF7/125k, public sync"_test =
    [] {
      model();
      expect(
        wait_for(radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 14}),
                 10 * ms)
          .has_value());
      expect(not frames.empty() and frames[0] == frame{0x80, 0x00});
      expect(not sent(0x97)); // no TCXO
      expect(sent(0x96) == frame{0x96, 0x00});
      expect(sent(0x8A) == frame{0x8A, 0x01});
      expect(sent(0x86) == frame{0x86, 0x36, 0x41, 0x99, 0x99});
      expect(sent(0x98) == frame{0x98, 0xD7, 0xDB});
      expect(sent(0x95) == frame{0x95, 0x04, 0x00, 0x01, 0x01});
      expect(sent(0x8E) == frame{0x8E, 14, 0x04});
      expect(sent(0x8B) == frame{0x8B, 7, 0x04, 0x01, 0x00});
      expect(regs[0x0740] == 0x34 and regs[0x0741] == 0x44 and
             sent(0x0D) == frame{0x0D, 0x07, 0x40, 0x34, 0x44});
      expect(sent(0x08) == frame{0x08, 0x02, 0x43, 0x02, 0x43, 0x00, 0x00});
      expect(sent(0x8C) == frame{0x8C, 0x00, 0x08, 0x00, 255, 0x01, 0x00});
    };

  "init with a TCXO and the HP PA; SF12 sets LDRO"_test = [] {
    model();
    expect(
      wait_for(tcxo::init({.frequency = 915'000'000 * Hz, .power_dbm = -9}),
               10 * ms)
        .has_value());
    expect(
      frames.size() > 3 and frames[1] == frame{0x97, 0x01, 0x00, 0x01, 0x40} and
      frames[2] == frame{0x89, 0x7F} and frames[3] == frame{0x07, 0x00, 0x00});
    expect(sent(0x95) == frame{0x95, 0x04, 0x07, 0x00, 0x01});
    expect(sent(0x8E) == frame{0x8E, 0xF7, 0x04});
    expect(sent(0x98) == frame{0x98, 0xE1, 0xE9});
    expect(sent(0x8B) == frame{0x8B, 12, 0x04, 0x01, 0x01});
  };

  "init refuses a carrier or a power out of range before any command"_test =
    [] {
      model();
      expect(wait_for(radio::init({.frequency = 1'000'000'000 * Hz}), 10 * ms)
               .error() == hal::Error::denied);
      expect(
        wait_for(radio::init({.frequency = 868'000'000 * Hz, .power_dbm = 15}),
                 10 * ms)
          .error() == hal::Error::denied);
      expect(
        wait_for(tcxo::init({.frequency = 868'000'000 * Hz, .power_dbm = -10}),
                 10 * ms)
          .error() == hal::Error::denied);
      expect(frames.empty());
    };

  "send: payload in the buffer, length in the packet, TX through the switch"_test =
    [] {
      model();
      expect(
        wait_for(radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 14}),
                 10 * ms)
          .has_value());
      frames.clear();
      std::array<std::byte, 3> const p{std::byte{1}, std::byte{2},
                                       std::byte{3}};
      expect(wait_for(radio::send(p), 100 * ms).has_value());
      expect(sent(0x8C) == frame{0x8C, 0x00, 0x08, 0x00, 3, 0x01, 0x00});
      expect(sent(0x0E) == frame{0x0E, 0x00, 1, 2, 3});
      expect(regs[0x0889] == 0x05); // modulation fix: bit 2 set below 500 kHz
      expect(sent(0x83) == frame{0x83, 0, 0, 0});
      expect(path == std::vector<char>{'t', 'o'});
      expect(wait_for(radio::send({}), 100 * ms).error() == hal::Error::denied);
    };

  "receive: the packet, its RSSI; a bad CRC; silence times out"_test = [] {
    model();
    expect(
      wait_for(radio::init({.frequency = 868'100'000 * Hz, .power_dbm = 14}),
               10 * ms)
        .has_value());
    incoming = std::vector<std::uint8_t>{0xAA, 0xBB, 0xCC, 0xDD};
    std::array<std::byte, 8> rx{};
    auto const               n = wait_for(radio::receive(rx), 100 * ms);
    expect(n.has_value() and *n == 4U);
    expect(rx[0] == std::byte{0xAA} and rx[3] == std::byte{0xDD});
    expect(radio::rssi() == -40);
    expect(path == std::vector<char>{'r', 'o'});

    incoming = std::vector<std::uint8_t>{1, 2};
    corrupt  = true;
    expect(wait_for(radio::receive(rx), 100 * ms).error() == hal::Error::crc);

    expect(wait_for(radio::receive(rx), 5 * ms).error() == hal::Error::timeout);
  };
}
