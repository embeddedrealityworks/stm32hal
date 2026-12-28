// Tamper pins on mock registers: polarity, filter, erase, interrupt, EXTI line
// and vector. The bits are ST's headers'.
#include <hal/platform/tamp.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {

template <stdx::ct_string R>
auto exti() -> std::uint32_t & {
  return mock::regs[d::reg_address<"exti", d::exti_reg<R>>(mcu::exti)];
}

constexpr std::uint32_t line =
#if defined(HOST_FAMILY_F2) || defined(HOST_FAMILY_F4) ||                      \
  defined(HOST_FAMILY_F7) || defined(HOST_FAMILY_G0)
  1U << 21;
#elif defined(HOST_FAMILY_H7)
  1U << 18;
#else
  1U << 19;
#endif

constexpr hal::irq_num_t vector{
#if defined(HOST_FAMILY_H5) || defined(HOST_FAMILY_L5)
  16U + 4U
#else
  16U + 2U
#endif
};

static_assert(hal::tamper_input<hal::tamper<mcu::HOST_INSTANCE>>);
static_assert(hal::tamper<mcu::HOST_INSTANCE>::number == vector);

// Templates: only the part's own layout is instantiated.
template <auto G>
struct bench {
  using low = hal::tamper<G>;

  template <stdx::ct_string P, stdx::ct_string R>
  static auto reg() -> std::uint32_t & {
    return mock::regs[d::reg_address<P, R>(G)];
  }

  static void bkp() {
    "F1: low, then on; TEF tells and is cleared"_test = [] {
      mock::reset();
      static std::uint32_t before_on                 = 0;
      mock::on_store[d::reg_address<"bkp", "cr">(G)] = [](std::uint32_t &v) {
        if ((v & 1U) == 0U) {
          before_on = v;
        }
      };
      low::enable();
      expect(before_on == 2U); // TPAL first
      expect(reg<"bkp", "cr">() == 3U);
      expect(reg<"bkp", "csr">() == 4U);
      expect(not low::take());
      reg<"bkp", "csr">() = 4U | 3U << 8;
      expect(low::take());
      expect(reg<"bkp", "csr">() == 7U); // CTE, CTI; TPIE stays
      hal::tamper<G, 1, {.active_high = true}>::enable();
      expect(reg<"bkp", "cr">() == 1U);
      low::disable();
      expect((reg<"bkp", "cr">() & 1U) == 0U);
      expect(reg<"bkp", "csr">() == 0U);
    };
  }

  static void rtc() {
    static constexpr auto cr  = hal::ip::tamper_rtc<G, 1, {}>::cr;
    static constexpr bool own = d::has_field<"rtc", cr, "tamp1noerase", G>;
    static constexpr bool two = d::has_field<"rtc", cr, "tamp2e", G>;
    static constexpr bool flt = d::has_field<"rtc", cr, "tampflt", G>;
    static constexpr bool tri = d::has_field<"rtc", cr, "tamp3e", G>;
    // TAMPIE for all, or TAMP1IE.
    static constexpr std::uint32_t ie = own ? 1U << 16 : 1U << 2;

    "an edge: falling is TRG 1; the timestamp bit stays"_test = [&] {
      mock::reset();
      reg<"rtc", cr>() = 1U << 7; // TAMPTS
      low::enable();
      expect(reg<"rtc", cr>() == (1U << 7 | ie | 2U | 1U));
      expect(exti<"imr">() == line);
      if constexpr (not d::split_pending) {
        expect(exti<"rtsr">() == line);
      }
      hal::tamper<G, 1, {.active_high = true}>::enable();
      expect(reg<"rtc", cr>() == (1U << 7 | ie | 1U));
      low::disable();
      expect((reg<"rtc", cr>() & 1U) == 0U);
    };

    "held: low is TRG 0, samples at 128 Hz"_test = [&] {
      if constexpr (flt) {
        mock::reset();
        hal::tamper<G, 1, {.samples = 4}>::enable();
        expect(reg<"rtc", cr>() == (2U << 11 | 7U << 8 | ie | 1U));
        hal::tamper<G, 1, {.active_high = true, .samples = 8}>::enable();
        expect(reg<"rtc", cr>() == (3U << 11 | 7U << 8 | ie | 2U | 1U));
      }
    };

    "the second and third pins"_test = [&] {
      if constexpr (two) {
        mock::reset();
        hal::tamper<G, 2>::enable();
        expect(reg<"rtc", cr>() ==
               ((own ? 1U << 19 : 1U << 2) | 1U << 4 | 1U << 3));
        reg<"rtc", "isr">() = 1U << 13; // the first's
        expect(not hal::tamper<G, 2>::take());
        reg<"rtc", "isr">() = 1U << 14;
        expect(hal::tamper<G, 2>::take());
      }
      if constexpr (tri) {
        mock::reset();
        hal::tamper<G, 3>::enable();
        expect(reg<"rtc", cr>() ==
               ((own ? 1U << 22 : 1U << 2) | 1U << 6 | 1U << 5));
      }
    };

    "keep the backup registers"_test = [&] {
      if constexpr (own) {
        mock::reset();
        hal::tamper<G, 1, {.keep_backups = true}>::enable();
        expect(reg<"rtc", cr>() == (1U << 17 | 1U << 16 | 3U));
        low::enable(); // and erase again
        expect((reg<"rtc", cr>() & 1U << 17) == 0U);
      }
    };

    "take: only its flag goes, INIT isn't set"_test = [] {
      mock::reset();
      expect(not low::take());
      reg<"rtc", "isr">() = 1U << 13;
      expect(low::take());
      expect(reg<"rtc", "isr">() == ~(1U << 13 | 1U << 7));
    };
  }

  static void tamp() {
    "an edge: falling is TRG 1; other pins stay"_test = [] {
      mock::reset();
      reg<"tamp", "cr1">() = 2U;
      reg<"tamp", "ier">() = 2U;
      low::enable();
      expect(reg<"tamp", "cr1">() == 3U and reg<"tamp", "ier">() == 3U);
      expect(reg<"tamp", "cr2">() == 1U << 24);
      expect(exti<"imr">() == line);
      hal::tamper<G, 1, {.active_high = true}>::enable();
      expect(reg<"tamp", "cr2">() == 0U);
      low::disable();
      expect(reg<"tamp", "cr1">() == 2U and reg<"tamp", "ier">() == 2U);
    };

    "held: low is TRG 0, samples at 128 Hz"_test = [] {
      mock::reset();
      hal::tamper<G, 1, {.samples = 4}>::enable();
      expect(reg<"tamp", "fltcr">() == (2U << 3 | 7U));
      expect(reg<"tamp", "cr2">() == 0U);
      hal::tamper<G, 1, {.active_high = true, .samples = 8}>::enable();
      expect(reg<"tamp", "fltcr">() == (3U << 3 | 7U));
      expect(reg<"tamp", "cr2">() == 1U << 24);
    };

    "the second pin, keeping the backup registers; take"_test = [] {
      using second = hal::tamper<G, 2, {.keep_backups = true}>;
      mock::reset();
      second::enable();
      expect(reg<"tamp", "cr1">() == 2U);
      expect(reg<"tamp", "cr2">() == (1U << 25 | 1U << 1));
      reg<"tamp", "sr">() = 1U;
      expect(not second::take());
      reg<"tamp", "sr">() = 3U;
      expect(second::take());
      expect(reg<"tamp", "scr">() == 2U);
    };
  }
};

template <auto G>
void run() {
  constexpr std::string_view block{decltype(G)::name};
  if constexpr (block == "bkp") {
    bench<G>::bkp();
  } else if constexpr (block == "rtc") {
    bench<G>::rtc();
  } else {
    bench<G>::tamp();
  }
}
} // namespace

auto main() -> int {
  run<mcu::HOST_INSTANCE>();
}
