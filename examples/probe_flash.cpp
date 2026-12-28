// M24 probe, FLASH: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_FLASH is
// set).
#include "probe.hpp"

#include <hal/platform/flash.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace {
template <auto G>
void probe_options() {
  constexpr std::string_view f = mcu::config::mcu_family;
  if constexpr (f.starts_with("f") or f == "g0" or f == "g4" or f == "h5" or
                f.starts_with("l") or
                (f == "h7" and not hal::detail::has_reg<"flash", "icr", G>)) {
    using options = hal::options<G, PROBE_FLASH_KB>;
    static_assert(hal::option_bytes<options>);
    auto s             = options::read();
    s.write_protected |= options::write_bit(0);
    if (options::write(s, 1000 * ms) and
        options::set_boot_from_flash(true, 1000 * ms)) {
      options::apply();
    }
    if constexpr (requires { requires options::flash_type::swaps; }) {
      if (options::swap_banks(1000 * ms)) {
        options::apply();
      }
    }
  }
}
} // namespace

void probe_flash() {
  probe_options<mcu::PROBE_FLASH>();
  using flash = hal::flash<mcu::PROBE_FLASH, PROBE_FLASH_KB>;
  static_assert(hal::flash_memory<flash>);
  std::array<std::byte, 16> page{};
  auto const at = flash::block_at(flash::size - 1).start; // last block
  start(flash::erase(at));
  start(flash::program(at, page));
  start(flash::read(at, page));
}
