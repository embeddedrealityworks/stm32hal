#pragma once

/// @defgroup lin LIN
/// stm32 implementation of <hal/lin.hpp>, on a USART with LIN mode (the
/// datasheet's USART feature table; not the LPUARTs, nor the basic USARTs of
/// F0 and G0), behind a LIN transceiver. The application sets the pins as for
/// hal::usart and switches the transceiver on, calls init() in its RuntimeInit
/// step, and lists the bus as a cib component with its irq in
/// hal::interrupts.
/// @code
/// using bus = hal::lin<mcu::usart1>;             // the commander
/// bus::send({.id = 0x10, .size = 1, .data = {level}});
/// bus::request(0x11, 2) | hal::timeout_after(10 * ms);
///
/// struct lamp {                                  // a responder
///   static auto requested(std::uint8_t id) -> std::span<std::uint8_t const> {
///     return id == 0x11 ? std::span<std::uint8_t const>{state}
///                       : std::span<std::uint8_t const>{};
///   }
///   static auto expected(std::uint8_t id) -> std::size_t {
///     return id == 0x10 ? 1 : 0;
///   }
///   static void received(hal::lin_frame const &f) { set(f.data[0]); }
/// };
/// using node = hal::lin<mcu::usart1, {}, lamp>;
/// @endcode
///
/// shortcut: a responder's clock has to be within 1.5% (a crystal, or a
/// trimmed HSI): the baud rate isn't measured on the sync byte. No sleep and
/// wake-up signals, no response_error bit; add them when a cluster needs
/// them.
#include <hal/lin.hpp>
#include <hal/platform/ip/lin_v1.hpp>

#include <type_traits>

namespace erworks::hal {
/// @addtogroup lin
/// @{

/// A LIN bus on USART G: hal::lin_commander, or with a Handler a responder.
/// @tparam G the instance (`mcu::usart1`...).
/// @tparam C baud rate, checksum.
/// @tparam Handler void, or a responder's hal::lin_handler.
template <auto G, lin_config C = lin_config{}, typename Handler = void>
struct lin : ip::lin_v1<G, C, Handler> {
  static_assert(std::is_void_v<Handler> or lin_handler<Handler>,
                "hal: a LIN responder's Handler has requested(id), "
                "expected(id) and received(frame)");
};

/// @}
} // namespace erworks::hal
