#pragma once

/// @defgroup lin_v1 lin_v1
/// @ingroup ip
/// LIN on a USART with LINEN: it makes the 13-bit break and detects one of 11
/// bits. The rest runs on what the receiver hears: a LIN transceiver gives the
/// USART its own bytes back, and each one heard sends the next, so a byte that
/// came back different (another node, a shorted wire) is Error::bus.
#include <hal/lin.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/usart_v1.hpp>

#include <async/then.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal::ip {
/// @addtogroup lin_v1
/// @{

/// @cond INTERNAL
// The ISR step, out of the class: instantiated once the bus type is complete.
template <typename Bus>
void on_lin_irq_of() {
  Bus::on_irq();
}

/// @endcond

/// LIN v1: a hal::lin_commander, or with a Handler a responder.
/// @tparam G the instance.
/// @tparam C baud rate, checksum.
/// @tparam Handler void, or a responder's hal::lin_handler.
template <auto G, lin_config C, typename Handler>
struct lin_v1 {
  static constexpr bool responder =
    not std::is_void_v<Handler>; ///< Answers headers instead of sending them.
  /// The USART: 8N1, polled from this driver's interrupt.
  using port = usart_v1<G, {.baud = C.baud}, serial_mode::uart>;
  static_assert(not port::low_power and
                  detail::has_field<"usart", "cr2", "linen", G>,
                "hal: LIN needs a USART with LINEN");
  static_assert(hz<C.baud> <= 20000, "hal: LIN runs at 20 kbit/s at most");

  /// CR2: LINEN (14), LBDIE (6), LBDL (5): a break is 11 bits or more.
  static constexpr std::uint32_t cr2 = 1U << 14U | 1U << 6U | 1U << 5U;
  /// LBD, LBDF: a break was heard, and its end.
  static constexpr std::uint32_t lbd = 1U << 8U;

  /// The USART on, listening.
  static void init() {
    state = State::idle;
    port::init();
    auto const on = detail::get_reg<"usart", "cr1">(G);
    detail::set_reg<"usart", "cr1">(G, on & ~port::ue); // LINEN: while off
    detail::set_reg<"usart", "cr2">(G, cr2);
    detail::set_reg<"usart", "cr1">(G, on);
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "usart1".
  static constexpr auto trigger =
    name + stdx::ct_string{"_lin"}; ///< The async trigger a frame waits on.

  /// Sends a header and its response. One frame at a time.
  /// @param f the frame.
  /// @return completes once the checksum is on the bus; Error::bus when the
  /// bus carried something else, or f's id or size is out of range.
  [[nodiscard]] static auto send(lin_frame f) -> async::sender auto
  requires(not responder)
  {
    return detail::finish_on<trigger>(
      [f] {
        begin(f, true);
      },
      [] {
        state = State::idle;
      });
  }

  /// Sends a header and reads the response.
  /// @param id 0 to 63.
  /// @param size the response's bytes, 1 to 8.
  /// @return completes with the frame; Error::crc; Error::bus as send(). Never
  /// when nobody answers: add hal::timeout_after.
  [[nodiscard]] static auto request(std::uint8_t id, std::uint8_t size)
    -> async::sender auto
  requires(not responder)
  {
    return detail::finish_on<trigger>(
             [id, size] {
               begin({.id = id, .size = size}, false);
             },
             [] {
               state = State::idle;
             }) |
           async::then([] {
             return frame;
           });
  }

  /// A break starts a frame; every byte heard moves it on.
  static void on_irq() {
    if ((status() & lbd) != 0) {
      if constexpr (port::isr) {
        detail::set_reg<"usart", "icr">(G, lbd);
      } else {
        detail::set_reg<"usart", "sr">(G, ~lbd); // rc_w0
      }
      // The break also reads as a 0 with a framing error.
      static_cast<void>(port::try_get());
      static_cast<void>(port::try_get());
      on_break();
    } else if (auto const got = port::try_get(); not got) {
      if (state != State::breaking) { // its framing error comes first
        fail(Error::bus);
      }
    } else if (*got) {
      on_byte(**got);
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The USART interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_lin"}>([] {
      on_lin_irq_of<lin_v1>();
    });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));

private:
  /// What the next byte heard is.
  enum class State : std::uint8_t {
    idle,     ///< Someone else's.
    breaking, ///< This node's break, still going out.
    sync,     ///< 0x55.
    id,       ///< The protected identifier.
    sending,  ///< This node's response, coming back.
    receiving ///< Another node's response.
  };

  static constexpr std::uint8_t sync_byte = 0x55;

  static inline State                       state = State::idle;
  static inline bool                        ours  = false; ///< send().
  static inline lin_frame                   frame{};
  static inline std::uint8_t                at = 0;  ///< Response bytes heard.
  static inline std::array<std::uint8_t, 9> bytes{}; ///< Data, checksum.

  static auto status() -> std::uint32_t {
    if constexpr (port::isr) {
      return detail::get_reg<"usart", "isr">(G);
    } else {
      return detail::get_reg<"usart", "sr">(G);
    }
  }

  static void put(std::uint8_t b) {
    // Empty: the byte before it has just been heard whole.
    static_cast<void>(port::try_put(b));
  }

  static void begin(lin_frame const &f, bool sends) {
    if (f.id > 63 or f.size == 0 or f.size > 8) {
      detail::finish<trigger>(std::unexpected(Error::bus));
      return;
    }
    frame = f;
    ours  = sends;
    state = State::breaking;
    if constexpr (port::isr) {
      detail::set_reg<"usart", "rqr">(G, 1U << 1U); // SBKRQ
    } else {
      detail::set_reg<"usart", "cr1">(G, detail::get_reg<"usart", "cr1">(G) |
                                           1U); // SBK
    }
  }

  static void done(result<> outcome) {
    state = State::idle;
    if constexpr (not responder) {
      detail::finish<trigger>(outcome);
    }
  }

  static void fail(Error e) {
    if (state != State::idle) {
      done(std::unexpected(e));
    }
  }

  static void on_break() {
    if constexpr (responder) { // whatever it was doing
      state = State::sync;
    } else if (state == State::breaking) {
      state = State::sync;
      put(sync_byte);
    } else {
      fail(Error::bus); // not ours
    }
  }

  static void on_byte(std::uint8_t b) {
    switch (state) {
    case State::idle:
    case State::breaking:
      break;
    case State::sync:
      if (b != sync_byte) {
        fail(Error::bus);
        break;
      }
      state = State::id;
      if constexpr (not responder) {
        put(lin_protected_id(frame.id));
      }
      break;
    case State::id:
      on_id(b);
      break;
    case State::sending:
      if (b != bytes[at]) {
        fail(Error::bus);
      } else if (at == frame.size) {
        done({});
      } else {
        put(bytes[++at]);
      }
      break;
    case State::receiving:
      if (at < frame.size) {
        frame.data[at++] = b;
      } else if (b != checksum()) {
        fail(Error::crc);
      } else {
        done({});
        if constexpr (responder) {
          Handler::received(frame);
        }
      }
      break;
    }
  }

  static void on_id(std::uint8_t b) {
    if constexpr (responder) {
      std::uint8_t const id = b & 0x3FU;
      frame                 = {.id = id};
      ours                  = false;
      if (b != lin_protected_id(id)) {
        state = State::idle;
        return;
      }
      std::span<std::uint8_t const> const answer = Handler::requested(id);
      if (not answer.empty()) {
        ours = true;
        frame.size =
          static_cast<std::uint8_t>(std::min(answer.size(), frame.data.size()));
        std::copy_n(answer.begin(), frame.size, frame.data.begin());
      } else {
        frame.size = static_cast<std::uint8_t>(
          std::min<std::size_t>(Handler::expected(id), frame.data.size()));
      }
      if (frame.size == 0) {
        state = State::idle;
        return;
      }
    } else if (b != lin_protected_id(frame.id)) {
      fail(Error::bus);
      return;
    }
    at    = 0;
    state = ours ? State::sending : State::receiving;
    if (ours) {
      std::ranges::copy(frame.data, bytes.begin());
      bytes[frame.size] = checksum();
      put(bytes[0]);
    }
  }

  static auto checksum() -> std::uint8_t {
    return lin_checksum(frame.id, std::span{frame.data}.first(frame.size),
                        C.classic);
  }
};

/// @}
} // namespace erworks::hal::ip
