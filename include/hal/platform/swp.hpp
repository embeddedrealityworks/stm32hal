#pragma once

/// @defgroup swp SWP
/// An SWP master on SWPMI (ip::swpmi_v1: L4, H7), a hal::swp_link:
///
/// @code
/// using swp = hal::swp<mcu::swpmi1>;                // 1 Mbit/s, class B
/// swp::activate(10 * ms);
/// swp::send(frame, 10 * ms);
/// auto const n = swp::receive(reply, 10 * ms);
/// @endcode
#include <hal/platform/ip/swpmi_v1.hpp>

namespace erworks::hal {
/// @addtogroup swp
/// @{

/// An SWP master.
/// @tparam G the instance (`mcu::swpmi1`, H7 `mcu::swpmi`).
/// @tparam BitRate bits per second.
/// @tparam ClassB the transceiver's supply class: B (3 V) or C (1.8 V).
template <auto G, std::uint32_t BitRate = 1'000'000, bool ClassB = true>
struct swp : ip::swpmi_v1<G, BitRate, ClassB> {};

/// @}
} // namespace erworks::hal
