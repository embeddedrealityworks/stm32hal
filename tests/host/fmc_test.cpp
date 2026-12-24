// FSMC/FMC banks on a model of the registers: values kept, SDRAM commands
// recorded, the controller never busy. SDRAM only where the part has it.
#include <hal/platform/memory.hpp>

#include <boost/ut.hpp>

#include <chrono>
#include <cstdint>
#include <map>
#include <thread>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace ip  = erworks::hal::ip;
namespace fd  = erworks::hal::ip::fmc_detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto inst = mcu::HOST_INSTANCE;
constexpr auto regs = fd::regs<inst>();

std::map<std::uintptr_t, std::uint32_t> mem;
std::vector<std::uint32_t>              cmds; // SDCMR stores

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return mem[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    if (a == regs + 0x150) {
      cmds.push_back(v);
    }
    mem[a] = v;
  }
};

auto r(std::uintptr_t o) -> std::uint32_t & {
  return mem[regs + o];
}

void fresh() {
  mock::reset();
  mem.clear();
  cmds.clear();
}

constexpr hal::memory_config sram{.kind           = hal::MemoryKind::sram,
                                  .width          = 16,
                                  .address_setup  = 10,
                                  .data_setup     = 50,
                                  .bus_turnaround = 5};
// IS42S16400J-like, -7 grade: 16 bits, 4096 rows, 256 columns, CAS 2.
constexpr hal::memory_config sdram{.kind              = hal::MemoryKind::sdram,
                                   .width             = 16,
                                   .data_setup        = 15,
                                   .bus_turnaround    = 15,
                                   .cas_latency       = 2,
                                   .refresh_us        = 64000,
                                   .rows              = 4096,
                                   .columns           = 256,
                                   .row_cycle         = 63,
                                   .ras               = 42,
                                   .self_refresh_exit = 70,
                                   .write_recovery    = 15};

template <bool HasSdram, auto I>
struct sdram_suite {
  static void run() {}
};

template <auto I>
struct sdram_suite<true, I> {
  static void run() {
    using b1 = ip::fmc_sdram_v1<I, 1, sdram, model>;
    using b2 = ip::fmc_sdram_v1<I, 2, sdram, model>;
    static_assert(hal::memory_bank<b1>);
    static_assert(b1::size == 8U << 20U); // 4096 x 256 x 4 banks x 2 bytes

    "SDRAM bank 1: controller, JEDEC sequence, refresh"_test = [] {
      fresh();
      expect(b1::init(100 * hal::units::ms).has_value());
      expect(r(0x140) == (fd::sdcr_common | fd::sdcr(sdram)) and
             r(0x148) == fd::sdtr(sdram, b1::sdclk));
      expect(cmds == std::vector<std::uint32_t>{1U | 1U << 4, 2U | 1U << 4,
                                                3U | 7U << 5 | 1U << 4,
                                                4U | 0x220U << 9 | 1U << 4});
      expect(r(0x154) == fd::refresh_count(sdram, b1::sdclk) << 1);
      expect(b1::base() == reinterpret_cast<std::byte *>(0xC000'0000U));
    };

    "SDRAM bank 2: geometry in SDCR2, clock and TRC/TRP in bank 1's"_test = [] {
      fresh();
      expect(b2::init(100 * hal::units::ms).has_value());
      expect(r(0x140) == fd::sdcr_common and r(0x144) == fd::sdcr(sdram));
      expect(r(0x148) == (fd::sdtr(sdram, b2::sdclk) & 0x00F0'F000U) and
             r(0x14C) == fd::sdtr(sdram, b2::sdclk));
      expect(cmds.front() == (1U | 1U << 3));
    };
  }
};
} // namespace

static_assert(regs != 0);
// 50 ns at 168 MHz: 8.4 clocks, so 9; limits held.
static_assert(fd::clocks(50, 168'000'000, 1, 255) == 9 and
              fd::clocks(0, 168'000'000, 1, 255) == 1);
static_assert(fd::clocks(1000, 168'000'000, 0, 15) == 15);
// SRAM, 16 bits; NOR adds FACCEN.
static_assert(fd::bcr(sram) == (1U << 12 | 1U << 4 | 1U));
static_assert(fd::bcr({.kind = hal::MemoryKind::nor, .width = 8}) ==
              (1U << 12 | 1U << 6 | 2U << 2 | 1U));
// SDRAM at 90 MHz SDCLK: CAS 2, 4 banks, 16 bits, 12 row bits, 8 column bits;
// TRCD/TRP/TWR 2, TRC 6, TRAS 4, TXSR 7, TMRD 2.
static_assert(fd::sdcr(sdram) == (2U << 7 | 1U << 6 | 1U << 4 | 1U << 2));
static_assert(fd::sdtr(sdram, 90'000'000) == 0x0111'5361U);
static_assert(fd::refresh_count(sdram, 90'000'000) == 1386);

auto main() -> int {
  using namespace hal::units;
  std::jthread ticker(
    [](std::stop_token st) { // init's delay needs time to pass
      while (not st.stop_requested()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
        hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
      }
    });

  using s3 = ip::fmc_sram_v1<inst, 3, sram, model>;
  static_assert(hal::memory_bank<s3> and
                hal::memory_bank<hal::sram_bank<inst, 1, sram>>);

  "SRAM on NE3: timings, bank on, FMC enabled where it has FMCEN"_test = [] {
    fresh();
    expect(s3::init(10 * ms).has_value());
    expect(r(0x10) == fd::bcr(sram) and
           r(0x14) == fd::btr(sram, hal::bus_hz<inst>));
    expect(((r(0x00) >> 31) != 0U) == fd::has_fmcen<inst>);
    expect(s3::base() == reinterpret_cast<std::byte *>(0x6800'0000U));
  };

  sdram_suite<fd::has_sdram<inst> and not fd::n6_style<inst>, inst>::run();
}
