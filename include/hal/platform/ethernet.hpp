#pragma once

/// @defgroup ethernet Ethernet
/// stm32 implementation of hal::ethernet_mac and hal::mdio_bus
/// (<hal/ethernet.hpp>): ip::eth_v1 (F107, F2, F4, F7) or ip::eth_v2 (the
/// QoS MAC: H5, H7), by the instance's registers.
#include <hal/ethernet.hpp>
#include <hal/platform/ip/eth_v1.hpp>
#include <hal/platform/ip/eth_v2.hpp>

namespace erworks::hal {
/// @addtogroup ethernet
/// @{

namespace detail {
  template <auto G, std::uint8_t Phy>
  auto select_eth() {
    if constexpr (has_reg<"eth", "macmiiar", G>) {
      return ip::eth_v1<G, Phy>{};
    } else if constexpr (has_reg<"eth", "macmdioar", G> or
                         has_reg<"eth", "eth_macmdioar", G>) {
      static_assert(not has_reg<"eth", "eth_macvtcr", G>,
                    "hal: N6's Ethernet MAC not implemented yet");
      return ip::eth_v2<G, Phy>{};
    } else {
      static_assert(group<G>, "hal: Ethernet not on this part");
      static_assert(!group<G>, "hal: Ethernet IP not implemented yet");
    }
  }
} // namespace detail

/// The on-chip Ethernet MAC with its PHY.
/// @tparam G the MAC instance (`mcu::ethernet_mac` on F1/F2/F4/F7, `mcu::eth`
/// on H5/H7).
/// @tparam Phy the PHY's MDIO address.
template <auto G, std::uint8_t Phy = 0>
struct eth : decltype(detail::select_eth<G, Phy>()) {};

/// @}
} // namespace erworks::hal
