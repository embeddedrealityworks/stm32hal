#pragma once
// A USB device at the other end of the cable and what each host driver has to
// do with it; otg_host_test and usb_drd_host_test model their registers.
#include <hal/platform/usb_host.hpp>

#include "kernel_clock.hpp"

#include <boost/ut.hpp>

#include <sys/time.h>

#include <algorithm>
#include <array>
#include <csignal>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace bus {
using bytes = std::vector<std::uint8_t>;

// A transaction, as the device has it.
struct packet {
  enum pid_t { setup, in, out } pid;

  unsigned addr, ep, type;
  bool     data1;
  bytes    data;
};

enum class answer { ack, stall, nak, silence };

inline std::vector<packet> seen;
inline std::deque<answer>  answers; // then `otherwise`
inline answer              otherwise = answer::ack;
inline std::deque<bytes>   to_host; // then empty packets
inline bool                plugged = true, low = false;
inline void (*changed)() = [] {}; // tells the model about these two

inline void port(bool device, bool low_speed) {
  plugged = device;
  low     = low_speed;
  changed();
}

// The device's side of p; for IN it fills p.data.
inline auto transact(packet &p) -> answer {
  auto a = otherwise;
  if (not answers.empty()) {
    a = answers.front();
    answers.pop_front();
  }
  if (a == answer::ack and p.pid == packet::in and not to_host.empty()) {
    p.data = to_host.front();
    to_host.pop_front();
  }
  seen.push_back(p);
  return a;
}

inline constexpr std::array<std::uint8_t, 8> get_device{0x80, 6, 0,  1,
                                                        0,    0, 18, 0};
inline constexpr std::array<std::uint8_t, 8> set_address{0, 5, 9, 0,
                                                         0, 0, 0, 0};
inline constexpr std::array<std::uint8_t, 8> set_report{0x21, 9, 0,  2,
                                                        0,    0, 10, 0};

// hal::clock, five times as fast.
inline void run_clock() {
  std::signal(SIGALRM, [](int) {
    erworks::hal::detail::ms_ticks = erworks::hal::detail::ms_ticks + 1;
  });
  itimerval const every{
    {0, 200},
    {0, 200}
  };
  setitimer(ITIMER_REAL, &every, nullptr);
}

// fresh() empties the model's registers.
template <typename host>
void cases(void (*fresh)()) {
  static_assert(hal::usb_host_controller<host>);
  using type                = hal::usb_ep_type;
  static auto const plug_in = [=] {
    fresh();
    seen.clear();
    answers.clear();
    to_host.clear();
    otherwise = answer::ack;
    host::init();
    port(true, false);
    expect(host::reset_port(5 * ms) == hal::usb_speed::full);
  };

  "connected, reset, speed"_test = [=] {
    plug_in();
    expect(host::connected());
    port(true, true);
    expect(host::reset_port(5 * ms) == hal::usb_speed::low);
    port(false, false);
    expect(not host::connected());
    expect(host::reset_port(5 * ms).error() == hal::Error::absent);
  };

  "control read: SETUP, DATA1 first, 8 bytes each, the status stage"_test = [] {
    plug_in();
    to_host = {bytes(8, 1), bytes(8, 2), bytes(2, 3)};
    std::array<std::uint8_t, 18> data{};
    expect(host::control(5, get_device, data, 20 * ms) == 18U);
    expect(data[0] == 1 and data[8] == 2 and data[17] == 3);
    expect(seen.size() == 5U);
    expect(seen[0].pid == packet::setup and not seen[0].data1 and
           std::ranges::equal(seen[0].data, get_device));
    for (unsigned i = 1; i < 4; ++i) {
      expect(seen[i].pid == packet::in and seen[i].data1 == (i % 2 == 1));
    }
    expect(seen[4].pid == packet::out and seen[4].data1 and
           seen[4].data.empty());
    expect(std::ranges::all_of(seen, [](packet const &p) {
      return p.addr == 5 and p.ep == 0 and p.type == 0;
    }));
  };

  "control write, and one without data"_test = [] {
    plug_in();
    std::array<std::uint8_t, 10> data{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    expect(host::control(1, set_report, data, 20 * ms) == 10U);
    expect(seen.size() == 4U);
    expect(seen[1].data == bytes{1, 2, 3, 4, 5, 6, 7, 8} and seen[1].data1);
    expect(seen[2].data == bytes{9, 10} and not seen[2].data1);
    expect(seen[3].pid == packet::in and seen[3].data1);
    seen.clear();
    expect(host::control(0, set_address, {}, 20 * ms) == 0U);
    expect(seen.size() == 2U and seen[1].pid == packet::in and seen[1].data1);
    expect(host::control(0, get_device, std::span{data}, 20 * ms).error() ==
           hal::Error::denied); // 18 bytes into 10
  };

  "transfer: the PIDs go on, a short packet ends it"_test = [] {
    plug_in();
    std::array<std::uint8_t, 128> data{};
    expect(host::transfer(1, 0x82, type::bulk, data, 5 * ms).error() ==
           hal::Error::denied); // not open
    host::open(0x82, 0);
    host::open(0x82, 257);
    expect(host::transfer(1, 0x82, type::bulk, data, 5 * ms).error() ==
           hal::Error::denied); // nor now
    host::open(0x82, 64);
    host::open(0x03, 64);
    to_host = {bytes(64, 1), bytes(64, 2), bytes(3, 3)};
    expect(host::transfer(1, 0x82, type::bulk, data, 20 * ms) == 128U);
    expect(data[63] == 1 and data[64] == 2 and data[127] == 2);
    expect(host::transfer(1, 0x82, type::bulk, data, 20 * ms) == 3U);
    expect(data[2] == 3 and data[3] == 1);
    expect(not seen[0].data1 and seen[1].data1 and not seen[2].data1);
    expect(seen[0].ep == 2U and seen[0].type == 2U);
    for (std::size_t i = 0; i < data.size(); ++i) {
      data[i] = static_cast<std::uint8_t>(i);
    }
    expect(host::transfer(1, 0x03, type::bulk, data, 20 * ms) == 128U);
    expect(seen.size() == 5U and seen[3].ep == 3U and not seen[3].data1);
    expect(seen[4].data1 and seen[4].data.size() == 64U and
           seen[4].data.front() == 64 and seen[4].data.back() == 127);
    host::open(0x82, 64); // from DATA0
    static_cast<void>(host::transfer(1, 0x82, type::bulk, data, 20 * ms));
    expect(not seen[5].data1);
  };

  "stall, NAK, silence"_test = [] {
    plug_in();
    host::open(0x81, 8);
    host::open(0x01, 8);
    std::array<std::uint8_t, 16> data{};
    auto const                   get = [&](type t = type::interrupt) {
      return host::transfer(1, 0x81, t, data, 5 * ms);
    };
    answers = {answer::stall};
    expect(get().error() == hal::Error::denied);
    expect(seen.back().type == 3U);
    otherwise = answer::nak;
    expect(get().error() == hal::Error::nack);
    expect(get(type::bulk).error() == hal::Error::nack);
    // The first packet counts.
    answers = {answer::ack};
    to_host = {bytes(8, 7)};
    expect(get() == 8U and data[7] == 7);
    // Busy for a while: the same packet until it is taken.
    otherwise = answer::ack;
    for (auto const t : {type::bulk, type::interrupt}) {
      seen.clear();
      answers = {answer::nak, answer::nak};
      to_host = {bytes(2, 5)};
      expect(get(t) == 2U and data[1] == 5);
      expect(seen.size() == 3U and seen[0].data1 == seen[2].data1);
      seen.clear();
      answers = {answer::nak, answer::nak};
      expect(host::transfer(1, 0x01, t, std::span{data}.first(3), 5 * ms) ==
             3U);
      expect(seen.size() == 3U and seen[2].data == bytes{5, 5, 7} and
             seen[0].data1 == seen[2].data1);
    }
    seen.clear();
    otherwise = answer::silence;
    expect(get().error() == hal::Error::timeout);
    expect(seen.size() == 3U);
    // Lost once: again, with the same PID.
    seen.clear();
    otherwise = answer::ack;
    answers   = {answer::silence};
    to_host   = {bytes(2, 6)};
    expect(get() == 2U);
    expect(seen.size() == 2U and seen[0].data1 == seen[1].data1);
    // More than asked for.
    to_host = {bytes(8, 9)};
    expect(
      host::transfer(1, 0x81, type::interrupt, std::span{data}.first(4), 5 * ms)
        .error() == hal::Error::overrun);
    expect(data[4] != 9);
  };

  "pulled out"_test = [] {
    plug_in();
    host::open(0x81, 8);
    std::array<std::uint8_t, 8> data{};
    port(false, false);
    otherwise = answer::nak;
    expect(not host::transfer(1, 0x81, type::bulk, data, 1000 * ms));
  };
}
} // namespace bus
