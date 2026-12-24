#pragma once

/// @defgroup tsc_v1 tsc_v1
/// @ingroup ip
/// Touch sensing controller (F0, F3, L0, L4...): one key, charge transfer
/// from the electrode (channel IO) into a sampling capacitor on another IO
/// of the same group; the transfers it takes to charge the capacitor are the
/// count, which falls when a finger adds capacitance. Polled, timeouts on
/// hal::clock; whole-register access. The app sets the pins: the sampling IO
/// alternate open drain, the channel IO alternate push-pull (AF3 on F3).
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/touch.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup tsc_v1
/// @{

/// TSC: one touch key, a hal::touch_sensor; fixed pulse timing.
/// @tparam G the instance.
/// @tparam Group the group, 1 to 8 (TSC_Gx_IOy in the datasheet).
/// @tparam SamplingIo the IO (1 to 4) with the sampling capacitor.
/// @tparam ChannelIo the IO (1 to 4) with the electrode.
template <auto G, unsigned Group, unsigned SamplingIo, unsigned ChannelIo>
struct tsc_v1 {
  static_assert(Group >= 1 and Group <= 8 and SamplingIo >= 1 and
                  SamplingIo <= 4 and ChannelIo >= 1 and ChannelIo <= 4 and
                  SamplingIo != ChannelIo,
                "hal: TSC group 1-8, two different IOs 1-4");
  static constexpr std::uint32_t sampling =
    1U << ((Group - 1) * 4 + SamplingIo - 1); ///< The sampling IO's bit.
  static constexpr std::uint32_t channel =
    1U << ((Group - 1) * 4 + ChannelIo - 1); ///< The channel IO's bit.

  /// CR: charge transfer pulses 2 + 2 cycles of HCLK/32 (0.9 us high at
  /// 72 MHz), no spread spectrum, max count 16383, TSC on.
  /// shortcut: fixed timing for HCLK 48-72 MHz; make it a config when a pad
  /// needs other pulse lengths.
  static constexpr std::uint32_t cr   = (1U << 28U)   // CTPH: 2 cycles
                                        | (1U << 24U) // CTPL: 2 cycles
                                        | (5U << 12U) // PGPSC: /32
                                        | (6U << 5U)  // MCV: 16383
                                        | 1U;         // TSCE
  /// @cond INTERNAL
  static constexpr std::uint32_t eoaf = 1U, mcef = 2U, start_bit = 2U;
  /// @endcond

  /// The group's counter register name, IOGxCR.
  static constexpr auto count_reg = [] {
    char const s[] = {'i', 'o', 'g', static_cast<char>('0' + Group),
                      'c', 'r', 0};
    return stdx::ct_string<7>{s, 6};
  }();

  /// Clock on, CR, Schmitt triggers off on both IOs, the IOs and the group
  /// selected.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"tsc", "cr">(G, cr);
    // Schmitt triggers off on both IOs (the analog swing would toggle them).
    detail::set_reg<"tsc", "iohcr">(G, ~(sampling | channel));
    detail::set_reg<"tsc", "ioscr">(G, sampling);
    detail::set_reg<"tsc", "ioccr">(G, channel);
    detail::set_reg<"tsc", "iogcsr">(G, 1U << (Group - 1));
  }

  /// One acquisition.
  /// @param timeout for the acquisition (up to about 30 ms at max count).
  /// @return the count, lower when touched; Error::bus when the max count was
  /// reached (no sampling cap, or a short), Error::timeout when it never ended.
  static auto acquire(milliseconds timeout) -> result<std::uint16_t> {
    detail::set_reg<"tsc", "icr">(G, eoaf | mcef);
    detail::set_reg<"tsc", "cr">(G, cr | start_bit);
    auto const    expired = clock{}.deadline(timeout);
    std::uint32_t isr{};
    while (((isr = detail::get_reg<"tsc", "isr">(G)) & eoaf) == 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    if ((isr & mcef) != 0) { // never charged: no sampling cap, or a short
      return std::unexpected(Error::bus);
    }
    return static_cast<std::uint16_t>(detail::get_reg<"tsc", count_reg>(G) &
                                      0x3FFFU);
  }
};

/// @}
} // namespace erworks::hal::ip
