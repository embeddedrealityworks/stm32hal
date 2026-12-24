// hal::chip on a buffer laid out like the family's system memory.
#include <hal/platform/chip.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <cstring>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;

namespace {
constexpr auto                 at = hal::detail::chip_at;
// From the lowest address used to past the highest.
constexpr std::uintptr_t       lo = std::min(at.uid, at.flash_size);
std::array<std::uint8_t, 0x40> rom{};

struct fake_rom {
  static auto at(std::uintptr_t a) -> void const * {
    return rom.data() + (a - lo);
  }
};

using chip = hal::chip<fake_rom>;
} // namespace

static_assert(hal::chip_info<chip>);
static_assert(at.system_memory != 0 and at.uid - lo + 12 <= 0x40 and
              at.flash_size - lo + 2 <= 0x40);

auto main() -> int {
  "uid and flash size from their addresses"_test = [] {
    for (std::size_t i = 0; i < 12; ++i) {
      rom[at.uid - lo + i] = static_cast<std::uint8_t>(0xA0 + i);
    }
    std::uint16_t const kb = 512;
    std::memcpy(&rom[at.flash_size - lo], &kb, 2);
    auto const id = chip::uid();
    expect(id[0] == 0xA0 and id[11] == 0xAB);
    expect(chip::flash_kb() == 512U);
  };
}
