// SHA-256 on HASH, against a model of the unit: it collects DIN words,
// keeps NBLW from STR, and on DCAL hashes the bytes it was given (words in
// memory order, DATATYPE byte) with a software SHA-256 into HR0-HR7. So the
// driver's byte order, last-word bit count and digest order are checked
// against the FIPS 180-2 vectors.
#include <hal/platform/crypto.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using sha        = hal::sha256<G>;
static_assert(hal::hash_unit<sha>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "hash", R>;
}

// FIPS 180-2 SHA-256, plain.
auto sha256(std::vector<std::uint8_t> m) -> std::array<std::uint32_t, 8> {
  constexpr std::uint32_t k[64] = {
    0x428a'2f98, 0x7137'4491, 0xb5c0'fbcf, 0xe9b5'dba5, 0x3956'c25b,
    0x59f1'11f1, 0x923f'82a4, 0xab1c'5ed5, 0xd807'aa98, 0x1283'5b01,
    0x2431'85be, 0x550c'7dc3, 0x72be'5d74, 0x80de'b1fe, 0x9bdc'06a7,
    0xc19b'f174, 0xe49b'69c1, 0xefbe'4786, 0x0fc1'9dc6, 0x240c'a1cc,
    0x2de9'2c6f, 0x4a74'84aa, 0x5cb0'a9dc, 0x76f9'88da, 0x983e'5152,
    0xa831'c66d, 0xb003'27c8, 0xbf59'7fc7, 0xc6e0'0bf3, 0xd5a7'9147,
    0x06ca'6351, 0x1429'2967, 0x27b7'0a85, 0x2e1b'2138, 0x4d2c'6dfc,
    0x5338'0d13, 0x650a'7354, 0x766a'0abb, 0x81c2'c92e, 0x9272'2c85,
    0xa2bf'e8a1, 0xa81a'664b, 0xc24b'8b70, 0xc76c'51a3, 0xd192'e819,
    0xd699'0624, 0xf40e'3585, 0x106a'a070, 0x19a4'c116, 0x1e37'6c08,
    0x2748'774c, 0x34b0'bcb5, 0x391c'0cb3, 0x4ed8'aa4a, 0x5b9c'ca4f,
    0x682e'6ff3, 0x748f'82ee, 0x78a5'636f, 0x84c8'7814, 0x8cc7'0208,
    0x90be'fffa, 0xa450'6ceb, 0xbef9'a3f7, 0xc671'78f2};
  std::array<std::uint32_t, 8> h{0x6a09'e667, 0xbb67'ae85, 0x3c6e'f372,
                                 0xa54f'f53a, 0x510e'527f, 0x9b05'688c,
                                 0x1f83'd9ab, 0x5be0'cd19};
  auto const                   bits = std::uint64_t{m.size()} * 8;
  auto const                   rotr = [](std::uint32_t x, int n) {
    return x >> n | x << (32 - n);
  };
  m.push_back(0x80);
  while (m.size() % 64 != 56) {
    m.push_back(0);
  }
  for (int i = 7; i >= 0; --i) {
    m.push_back(static_cast<std::uint8_t>(bits >> (8 * i)));
  }
  for (std::size_t c = 0; c < m.size(); c += 64) {
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
      w[i] = std::uint32_t{m[c + 4 * i]} << 24 |
             std::uint32_t{m[c + 4 * i + 1]} << 16 |
             std::uint32_t{m[c + 4 * i + 2]} << 8 | m[c + 4 * i + 3];
    }
    for (int i = 16; i < 64; ++i) {
      auto const s0 =
        rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      auto const s1 =
        rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    auto v = h;
    for (int i = 0; i < 64; ++i) {
      auto const t1 = v[7] + (rotr(v[4], 6) ^ rotr(v[4], 11) ^ rotr(v[4], 25)) +
                      ((v[4] & v[5]) ^ (~v[4] & v[6])) + k[i] + w[i];
      auto const t2 = (rotr(v[0], 2) ^ rotr(v[0], 13) ^ rotr(v[0], 22)) +
                      ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
      v             = {t1 + t2, v[0], v[1], v[2], v[3] + t1, v[4], v[5], v[6]};
    }
    for (int i = 0; i < 8; ++i) {
      h[i] += v[i];
    }
  }
  return h;
}

std::vector<std::uint32_t> din;

void model() {
  mock::reset();
  din.clear();
  mock::regs[addr<"sr">()]      = 1U; // DINIS
  mock::on_store[addr<"din">()] = [](std::uint32_t &v) {
    din.push_back(v);
  };
  mock::on_store[addr<"str">()] = [](std::uint32_t &v) {
    if ((v & 1U << 8) == 0) {
      return;
    }
    auto const                nblw = v & 0x1F;
    std::vector<std::uint8_t> msg;
    for (auto w : din) {
      for (int b = 0; b < 4; ++b) {
        msg.push_back(static_cast<std::uint8_t>(
          w >> (8 * b))); // DATATYPE byte: memory order
      }
    }
    if (nblw != 0) {
      msg.resize(msg.size() - 4 + nblw / 8);
    }
    auto const h = sha256(msg);
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      ((mock::regs[addr<stdx::ct_string{"hr"} + d::num<I>>()] = h[I]), ...);
    }(std::make_index_sequence<8>{});
    mock::regs[addr<"sr">()] |= 1U << 1; // DCIS
  };
}

auto hex(std::array<std::byte, 32> const &d) -> std::string {
  std::string s;
  for (auto b : d) {
    constexpr char x[]  = "0123456789abcdef";
    s                  += x[std::to_integer<unsigned>(b) >> 4];
    s                  += x[std::to_integer<unsigned>(b) & 15];
  }
  return s;
}

auto digest(std::string_view m, std::size_t chunk) -> std::string {
  model();
  sha::begin();
  for (std::size_t i = 0; i < m.size(); i += chunk) {
    auto const part = m.substr(i, chunk);
    static_cast<void>(
      sha::update(std::as_bytes(std::span{part.data(), part.size()}), 1 * ms));
  }
  auto r = sha::finish(1 * ms);
  return r ? hex(*r) : "error";
}
} // namespace

auto main() -> int {
  "FIPS 180-2 vectors, fed whole and in odd pieces"_test = [] {
    expect(digest("abc", 64) ==
           "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    expect(digest("", 64) ==
           "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    constexpr std::string_view two =
      "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    expect(digest(two, 64) ==
           "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    expect(digest(two, 3) ==
           "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1")
      << "3-byte pieces";
  };

  "CR: SHA-256, byte data, INIT"_test = [] {
    model();
    sha::begin();
    expect(mock::regs[addr<"cr">()] == (sha::algo | 2U << 4 | 1U << 2));
  };
}
