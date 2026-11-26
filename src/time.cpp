// The millisecond count behind hal::clock (<hal/platform/time.hpp>). Linked in
// only when an image uses hal::clock; then this _systick replaces the weak one
// in startup.cpp.
#include <cstdint>

namespace erworks::hal::detail {
// Written by the handler only, read with one 32-bit load: volatile is enough
// on a single core.
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

// NOLINTNEXTLINE(*-identifier-naming): vector table name from startup.cpp
extern "C" void _systick() {
  erworks::hal::detail::ms_ticks = erworks::hal::detail::ms_ticks + 1;
}
