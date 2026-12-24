// GFXTIM: the register sequence after ST's HAL, and wait_frame against a
// model whose frame counter moves only once the counters are started.
#include <hal/platform/gfxtim.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <thread>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto G  = mcu::HOST_INSTANCE;
using tim         = hal::gfxtim<G>;
constexpr auto ms = mp_units::si::milli<mp_units::si::second>;

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "gfxtim", R>;
}

template <stdx::ct_string R>
auto reg() -> std::uint32_t {
  return mock::regs[addr<R>()];
}

std::vector<std::uint32_t> tcr, tdr;
bool                       running = false, synced = true;
std::uint32_t              frame = 0;

void model() {
  mock::reset();
  tcr.clear();
  tdr.clear();
  running                       = false;
  synced                        = true;
  frame                         = 0;
  mock::on_store[addr<"tcr">()] = [](std::uint32_t &v) {
    tcr.push_back(v);
    if ((v & 1U << 1) != 0) {
      frame = 0;
    }
    running = running or (v & 1U) != 0;
  };
  mock::on_store[addr<"tdr">()] = [](std::uint32_t &v) {
    tdr.push_back(v);
    running = running and (v & 1U) == 0;
  };
  mock::on_load[addr<"afcr">()] =
    [](std::uint32_t &v) { // a frame every few reads while synced
      static std::uint32_t reads = 0;
      if (running and synced and ++reads % 3 == 0) {
        ++frame;
      }
      v = frame | 0xFFF0'0000U; // reserved bits set: frames() must mask them
    };
}
} // namespace

auto main() -> int {
  std::jthread ticker(
    [](std::stop_token st) { // wait_frame's timeout counts real milliseconds
      while (not st.stop_requested()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
        hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
      }
    });

  "init: stop, sources, reset, start"_test = [] {
    model();
    expect(tim::init({.sync  = 2,
                      .line  = hal::gfxtim_edge::hsync_falling,
                      .frame = hal::gfxtim_edge::te_rising})
             .has_value());
    expect(tdr == std::vector<std::uint32_t>{1U | 1U << 4});
    expect(reg<"cr">() == 2U << 8);
    expect(reg<"cgcr">() == (3U | 6U << 16));
    expect(tcr == std::vector<std::uint32_t>{
                    1U << 1 | 1U << 5, 1U | 1U << 4}); // reset before start
  };

  "a sync past 3 is refused before any write"_test = [] {
    model();
    expect(tim::init({.sync = 4}).error() == hal::Error::denied);
    expect(tcr.empty() and tdr.empty());
  };

  "wait_frame returns on the next frame; frames() masks 20 bits"_test = [] {
    model();
    expect(tim::init({}).has_value());
    auto const f = tim::frames();
    expect(f < 1U << 20);
    expect(tim::wait_frame(50 * ms).has_value());
    expect(tim::frames() != f);
  };

  "wait_frame times out with no sync"_test = [] {
    model();
    expect(tim::init({}).has_value());
    synced = false;
    expect(tim::wait_frame(5 * ms).error() == hal::Error::timeout);
  };
}
