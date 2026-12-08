#pragma once

/// @file
/// stm32 register access for the implementations: stm32's clock helpers resolve
/// a register by SVD name at compile time ("mcr" or "can_mcr") and write fields
/// as numbers.
#include <hal/error.hpp>
#include <hal/platform/detail/names.hpp>

#include <stm32/clock/tree.hpp>

#include <async/sync_wait.hpp>
#include <groov/groov.hpp>
#include <stdx/ct_string.hpp>

#include <bit>
#include <concepts>
#include <cstdint>

namespace erworks::hal::detail {

namespace clk = erworks::stm32::clock;
using clk::value;

/// A groov group (a disabled instance is not one).
template <auto G>
concept group = requires { decltype(G)::name; };

template <stdx::ct_string P, stdx::ct_string R, auto G>
constexpr bool has_reg = [] {
  if constexpr (group<G>) {
    return clk::has_reg<decltype(G), P, R>;
  } else {
    return false;
  }
}();

template <stdx::ct_string P, stdx::ct_string R, stdx::ct_string F, auto G>
constexpr bool has_field = [] {
  if constexpr (group<G>) {
    return clk::has_field<decltype(G), P, R, F>;
  } else {
    return false;
  }
}();

/// One read-modify-write of fields by number:
/// `set<"i2c", "cr1">(g, value<"pe">{1}, ...)`.
using clk::set;

/// Whole-register reads and writes go straight to the group's bus, one
/// access each: groov::sync_read/sync_write's checks format the whole group
/// into a message, which on large groups (bxCAN) takes GCC 14 gigabytes.
template <stdx::ct_string P, stdx::ct_string R, class G>
void set_reg(G /*g*/, std::uint32_t v) {
  using reg = decltype(G::resolve(clk::reg_path<G, P, R>{}));
  using T   = typename reg::type_t;
  static_cast<void>(
    G::bus_t::template write<reg::name, static_cast<T>(~T{}), T{}, T{}>(
      groov::get_address<reg>(), static_cast<T>(v)) |
    async::sync_wait());
}

template <stdx::ct_string P, stdx::ct_string R, class G>
auto get_reg(G /*g*/) -> std::uint32_t {
  using reg = decltype(G::resolve(clk::reg_path<G, P, R>{}));
  using T   = typename reg::type_t;
  auto r    = G::bus_t::template read<reg::name, static_cast<T>(~T{})>(
                groov::get_address<reg>()) |
              async::sync_wait();
  return static_cast<std::uint32_t>(stdx::get<0>(*r));
}

/// A register's bus address, for a DMA channel's peripheral side.
template <stdx::ct_string P, stdx::ct_string R, class G>
constexpr auto reg_address(G /*g*/) -> std::uint32_t {
  using reg = decltype(G::resolve(clk::reg_path<G, P, R>{}));
  return static_cast<std::uint32_t>(groov::get_address<reg>());
}

/// One byte at a register's address: on an SPI with a FIFO a wider access
/// moves two frames. A full 8-bit write is a single strb on groov::mmio_bus.
template <stdx::ct_string P, stdx::ct_string R, class G>
void set_reg8(G /*g*/, std::uint8_t v) {
  using reg = decltype(G::resolve(clk::reg_path<G, P, R>{}));
  static_cast<void>(
    G::bus_t::template write<reg::name, std::uint8_t{0xFF}, std::uint8_t{},
                             std::uint8_t{}>(groov::get_address<reg>(), v) |
    async::sync_wait());
}

template <stdx::ct_string P, stdx::ct_string R, class G>
auto get_reg8(G /*g*/) -> std::uint8_t {
  using reg = decltype(G::resolve(clk::reg_path<G, P, R>{}));
  auto r    = G::bus_t::template read<reg::name, std::uint8_t{0xFF}>(
                groov::get_address<reg>()) |
              async::sync_wait();
  return stdx::get<0>(*r);
}

template <stdx::ct_string P, stdx::ct_string R, stdx::ct_string F, class G>
auto get(G g) -> std::uint32_t {
  using field = decltype(G::resolve(clk::field_path<G, P, R, F>{}));
  constexpr std::uint32_t mask = field::template mask<std::uint32_t>;
  return (get_reg<P, R>(g) & mask) >> std::countr_zero(mask);
}

/// The bits field F occupies in register R of G.
template <stdx::ct_string P, stdx::ct_string R, stdx::ct_string F, auto G>
constexpr std::uint32_t field_mask =
  decltype(decltype(G)::resolve(clk::field_path<decltype(G), P, R, F>{}))::template mask<std::uint32_t>;

// shortcut: a loop count, not time; at 168 MHz about 10 ms. Use a timer
// when a peripheral needs a real deadline.
inline constexpr std::uint32_t poll_limit = 20'0000;

/// Calls f until it returns true, an Error, or poll_limit runs out.
template <typename F>
auto poll(F f) -> result<> {
  for (std::uint32_t i = 0; i < poll_limit; ++i) {
    result<bool> const r = f();
    if (!r) {
      return std::unexpected(r.error());
    }
    if (*r) {
      return {};
    }
  }
  return std::unexpected(Error::timeout);
}

} // namespace erworks::hal::detail
