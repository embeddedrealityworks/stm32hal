#pragma once
// RCC's side of kernel clocks on the mock registers.
#include <hal/platform/rcc.hpp>

#include <cstdint>

/// HSI48 gets ready once it is switched on. After mock::reset().
inline void hsi48_runs() {
  namespace clk = erworks::hal::detail::clk;
  using G       = erworks::hal::detail::rcc_t;
  clk::kernel_detail::hsi48_at<G>([]<stdx::ct_string Reg, stdx::ct_string P> {
    mock::on_store[clk::reg_address<G, "rcc", Reg>] = [](std::uint32_t &v) {
      constexpr auto on =
        clk::bit_masks<G, "rcc", Reg, P + stdx::ct_string{"on"}>.first[0];
      constexpr auto ready =
        clk::bit_masks<G, "rcc", Reg, P + stdx::ct_string{"rdy"}>.first[0];
      v = (v & on) != 0 ? v | ready : v & ~ready;
    };
  });
}

/// RCC's selector of I is as kernel_clock<I> says; true without a selector.
template <auto I>
auto kernel_clock_selected() -> bool {
  namespace clk    = erworks::hal::detail::clk;
  using G          = erworks::hal::detail::rcc_t;
  using F          = mcu::config::clocks::family;
  constexpr auto c = erworks::hal::kernel_clock<I>;
  if constexpr (c.has_mux) {
    constexpr auto i = static_cast<std::size_t>(
      clk::kernel_detail::find<F, G, decltype(I)::name>());
    constexpr auto  r = clk::kernel_detail::text<F, i, false>;
    constexpr auto &at =
      clk::bit_masks<G, "rcc", r, clk::kernel_detail::text<F, i, true>>;
    auto const    v  = mock::regs[clk::reg_address<G, "rcc", r>];
    std::uint32_t is = 0;
    for (unsigned b = 0; b < at.second; ++b) {
      is |= ((v & at.first[b]) != 0 ? 1U : 0U) << b;
    }
    return is == c.value;
  } else {
    return true;
  }
}
