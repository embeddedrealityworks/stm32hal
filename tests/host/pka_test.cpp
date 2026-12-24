// ECDSA P-256 verification on PKA, against a model: the PKA RAM is a word
// map (the Mem policy), and START checks the operands the driver placed
// against ST's offsets (CMSIS PKA_ECDSA_VERIF_*), then writes the result
// word and PROCENDF. So the operand order (least significant word first),
// the end zero words, the bit sizes, MODE and the result code are checked
// for the older (L5, WB, WL) or newer (H5, U5, WBA, ...) PKA.
#include <hal/platform/crypto.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;

std::map<std::uintptr_t, std::uint32_t> ram;

struct words {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return ram[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    ram[a] = v;
  }
};

using pka = hal::ip::pka_v1<G, words>;
static_assert(hal::ecdsa_verifier<pka>);
static_assert(hal::ecdsa_verifier<hal::ecdsa<G>>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "pka", R>;
}

auto base() -> std::uintptr_t {
  return addr<"cr">();
}

auto at(std::uint32_t off, std::uint32_t word = 0) -> std::uint32_t {
  return ram[base() + off + 4 * word];
}

// NIST CAVP SigVer P-256 SHA-256 values aren't needed: the model checks
// placement, not the math.
template <std::uint8_t F>
constexpr auto fill() {
  std::array<std::byte, 32> a{};
  for (std::size_t i = 0; i < 32; ++i) {
    a[i] = std::byte(F + i);
  }
  return a;
}

constexpr hal::p256_public_key key{fill<0x10>(), fill<0x40>()};
constexpr hal::p256_signature  sig{fill<0x70>(), fill<0xA0>()};
constexpr auto                 hash = fill<0xD0>();

bool          fail_op = false; // the model sets the operation-error flag
std::uint32_t mode    = 0;

void model() {
  mock::reset();
  ram.clear();
  fail_op = false;
  if constexpr (pka::newer) {
    mock::regs[addr<"sr">()] = 1U; // INITOK
  }
  mock::on_store[addr<"cr">()] = [](std::uint32_t &v) {
    if ((v & 2U) == 0) {
      return;
    }
    mode          = v >> 8 & 0x3FU;
    auto      &sr = mock::regs[addr<"sr">()];
    auto const m  = pka::map;
    // r's last word is bytes 0x70..0x73; a valid placement of everything gives
    // a valid result.
    bool const ok = at(m.order_bits) == 256 && at(m.mod_bits) == 256 &&
                    at(m.a_sign) == 1 && at(m.a) == 3 && at(m.a, 1) == 0 &&
                    at(m.p) == 0xFFFF'FFFFU && at(m.p, 7) == 0xFFFF'FFFFU &&
                    at(m.p, 3) == 0 && at(m.gx) == 0xd898'c296U &&
                    at(m.gx, 7) == 0x6b17'd1f2U && at(m.gy) == 0x37bf'51f5U &&
                    at(m.n) == 0xfc63'2551U && at(m.n, 7) == 0xffff'ffffU &&
                    at(m.qx) == 0x2c2d'2e2fU && at(m.qx, 7) == 0x1011'1213U &&
                    at(m.qy) == 0x5c5d'5e5fU && at(m.r, 7) == 0x7071'7273U &&
                    at(m.s) == 0xbcbd'bebfU && at(m.e) == 0xeced'eeefU &&
                    at(m.e, 7) == 0xd0d1'd2d3U;
    ram[base() + m.result]  = ok ? pka::valid : 0xFFFF'FFFFU;
    sr                     |= 1U << 17 | (fail_op ? 1U << 20 : 0U);
  };
}
} // namespace

int main() {
  "init enables the PKA and clears the flags"_test = [] {
    model();
    expect(pka::init(10 * ms).has_value());
    expect((mock::regs[addr<"cr">()] & 1U) == 1U);
    expect((mock::regs[addr<"clrfr">()] & 1U << 17) != 0);
  };

  "a signature placed as ST's HAL places it verifies"_test = [] {
    model();
    expect(pka::init(10 * ms).has_value());
    auto const r = pka::verify(hash, key, sig, 100 * ms);
    expect(r.has_value() and *r);
    expect(mode == 0x26U);
    auto const end = pka::newer ? 2U : 1U;
    for (std::uint32_t i = 0; i < end; ++i) { // the zero end words
      expect(at(pka::map.qx, 8 + i) == 0 and at(pka::map.n, 8 + i) == 0);
    }
    expect(pka::newer == (pka::map.order_bits == 0x408U));
  };

  "a different key does not"_test = [] {
    model();
    expect(pka::init(10 * ms).has_value());
    auto k       = key;
    k.x[31]      = std::byte{0};
    auto const r = pka::verify(hash, k, sig, 100 * ms);
    expect(r.has_value() and not *r);
  };

  "a PKA error is Error::bus"_test = [] {
    model();
    fail_op = true;
    expect(pka::init(10 * ms).has_value());
    auto const r = pka::verify(hash, key, sig, 100 * ms);
    expect(not r.has_value() and r.error() == hal::Error::bus);
  };
}
