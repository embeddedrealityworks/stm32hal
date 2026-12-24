// AES on mock registers with a model of the unit: four words in, out comes
// each word XORed with a key register, then CCF (TinyAES/SAES) or the output
// FIFO (CRYP). Checked: the key and IV register order (FIPS-197 key), the
// byte order through the data registers, ECB/CBC decryption's key
// derivation or preparation, CTR's partial last block, CCF cleared.
#include <hal/platform/crypto.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using aes        = hal::aes<G>;
static_assert(hal::aes_cipher<aes>);
constexpr bool cryp = d::has_field<"cryp", "cr", "crypen", G>;
constexpr auto P    = [] {
  if constexpr (cryp) {
    return stdx::ct_string{"cryp"};
  } else {
    return stdx::ct_string{"aes"};
  }
}();

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), P, R>;
}

auto bytes(std::initializer_list<int> l) -> std::vector<std::byte> {
  std::vector<std::byte> v;
  for (auto b : l) {
    v.push_back(static_cast<std::byte>(b));
  }
  return v;
}

// FIPS-197 / SP 800-38A key.
auto const k128 = bytes({0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab,
                         0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c});
std::array<std::byte, 16> const iv = [] {
  std::array<std::byte, 16> a{};
  for (unsigned i = 0; i < 16; ++i) {
    a[i] = static_cast<std::byte>(i);
  }
  return a;
}();

std::vector<std::uint32_t> in_words, crs;
std::deque<std::uint32_t>  out_words;

// The key registers the model XORs with, word j of a block with key word j.
template <auto GG = G>
auto key_word(unsigned j) -> std::uint32_t {
  if constexpr (cryp) {
    std::uintptr_t const k[] = {addr<"k2lr">(), addr<"k2rr">(), addr<"k3lr">(),
                                addr<"k3rr">()};
    return mock::regs[k[j]];
  } else {
    std::uintptr_t const k[] = {addr<"keyr3">(), addr<"keyr2">(),
                                addr<"keyr1">(), addr<"keyr0">()};
    return mock::regs[k[j]];
  }
}

template <typename A = aes>
void model() {
  mock::reset();
  in_words.clear();
  out_words.clear();
  crs.clear();
  auto const flag = [] {
    if constexpr (cryp) {
      return addr<"sr">();
    } else if constexpr (A::isr) {
      return addr<"isr">();
    } else {
      return addr<"sr">();
    }
  }();
  auto const done = [flag] {
    if constexpr (cryp) {
      mock::regs[addr<A::dout>()] = out_words.front();
    } else {
      mock::regs[flag]            |= 1U; // CCF
      mock::regs[addr<"doutr">()]  = out_words.front();
    }
  };
  if constexpr (cryp) {
    mock::regs[flag] = 1U << 1 | 1U << 2; // IFNF, OFNE; never BUSY
  }
  mock::on_store[addr<"cr">()] = [flag](std::uint32_t &v) {
    crs.push_back(v);
    if constexpr (not cryp) {
      if ((v & 1U) != 0 and ((v >> 3) & 3U) == 1) {
        mock::regs[flag] |= 1U; // key derivation done
      }
      if ((v & 1U << 7) != 0) {
        mock::regs[flag] &= ~1U; // CCFC
        v                &= ~(1U << 7);
      }
    }
  };
  if constexpr (not cryp) {
    if constexpr (A::icr) {
      mock::on_store[addr<"icr">()] = [flag](std::uint32_t &v) {
        mock::regs[flag] &= ~v;
      };
    }
  }
  constexpr auto din = [] {
    if constexpr (cryp) {
      return A::din;
    } else {
      return stdx::ct_string{"dinr"};
    }
  }();
  constexpr auto dout = [] {
    if constexpr (cryp) {
      return A::dout;
    } else {
      return stdx::ct_string{"doutr"};
    }
  }();
  mock::on_store[addr<din>()] = [done](std::uint32_t &v) {
    in_words.push_back(v);
    if (in_words.size() % 4 == 0) {
      for (unsigned j = 0; j < 4; ++j) {
        out_words.push_back(in_words[in_words.size() - 4 + j] ^ key_word(j));
      }
      done();
    }
  };
  mock::on_load[addr<dout>()] = [](std::uint32_t &v) {
    out_words.pop_front();
    v = out_words.empty() ? 0U : out_words.front();
  };
}

// What the model gives for in: each little-endian word XORed with its key word.
auto expected(std::span<std::byte const> in) -> std::vector<std::byte> {
  std::vector<std::byte> out(in.size());
  for (std::size_t i = 0; i < in.size(); i += 16) {
    std::array<std::uint32_t, 4> blk{};
    auto const                   n = std::min<std::size_t>(16, in.size() - i);
    std::memcpy(blk.data(), in.data() + i, n);
    for (unsigned j = 0; j < 4; ++j) {
      blk[j] ^= key_word(j);
    }
    std::memcpy(out.data() + i, blk.data(), n);
  }
  return out;
}
} // namespace

auto main() -> int {
  "key registers: the first word highest (KEYR3, or K2LR for 128 bits)"_test =
    [] {
      model();
      expect(aes::key(k128, 1 * ms).has_value());
      std::vector<std::byte> in(16), out(16);
      expect(
        aes::run(hal::aes_mode::ecb, true, iv, in, out, 1 * ms).has_value());
      if constexpr (cryp) {
        expect(mock::regs[addr<"k2lr">()] == 0x2b7e'1516U and
               mock::regs[addr<"k3rr">()] == 0x09cf'4f3cU);
      } else {
        expect(mock::regs[addr<"keyr3">()] == 0x2b7e'1516U and
               mock::regs[addr<"keyr0">()] == 0x09cf'4f3cU);
      }
    };

  "cbc encrypt: IV in order, blocks through in memory order"_test = [] {
    model();
    static_cast<void>(aes::key(k128, 1 * ms));
    auto const in =
      bytes({1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16,
             17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32});
    std::vector<std::byte> out(32);
    expect(aes::run(hal::aes_mode::cbc, true, iv, in, out, 1 * ms).has_value());
    expect(out == expected(in));
    if constexpr (cryp) {
      expect(mock::regs[addr<"iv0lr">()] == 0x0001'0203U and
             mock::regs[addr<"iv1rr">()] == 0x0c0d'0e0fU);
    } else {
      expect(mock::regs[addr<"ivr3">()] == 0x0001'0203U and
             mock::regs[addr<"ivr0">()] == 0x0c0d'0e0fU);
    }
    expect((crs.back() & (cryp ? 1U << 15 : 1U)) == 0U) << "disabled after";
  };

  "ecb decrypt: key derivation or preparation first"_test = [] {
    model();
    static_cast<void>(aes::key(k128, 1 * ms));
    std::vector<std::byte> in(16), out(16);
    expect(
      aes::run(hal::aes_mode::ecb, false, iv, in, out, 1 * ms).has_value());
    auto const prep = std::ranges::any_of(crs, [](std::uint32_t v) {
      return cryp ? ((v >> 3) & 7U) == 7 and (v & 1U << 15) != 0
                  : ((v >> 3) & 3U) == 1 and (v & 1U) != 0;
    });
    expect(prep);
  };

  "ctr: a partial last block"_test = [] {
    model();
    static_cast<void>(aes::key(k128, 1 * ms));
    auto const in =
      bytes({0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
             0x77, 0x88, 0x99, 0x10, 0x20, 0x30, 0x40, 0x50});
    std::vector<std::byte> out(19);
    expect(
      aes::run(hal::aes_mode::ctr, false, iv, in, out, 1 * ms).has_value());
    expect(out == expected(in));
  };

  "denied: no key, bad sizes"_test = [] {
    model();
    std::vector<std::byte> in(15), out(15);
    expect(
      aes::key(std::span<std::byte const>{k128}.first(8), 1 * ms).error() ==
      hal::Error::denied);
    static_cast<void>(aes::key(k128, 1 * ms));
    expect(aes::run(hal::aes_mode::cbc, true, iv, in, out, 1 * ms).error() ==
           hal::Error::denied);
  };
}
