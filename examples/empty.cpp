// The smallest image: startup, vector tables and linker script from the
// board's cross file, and the clock tree through hal::system.
#include <hal/platform/system.hpp>

#include <cib/top.hpp>

auto main() -> int { cib::top<erworks::hal::system>{}.main(); }
