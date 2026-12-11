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
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98,
    0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8,
    0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
    0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
    0xc67178f2};
  std::array<std::uint32_t, 8> h{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  auto const      bits = std::uint64_t{m.size()} * 8;
  auto const      rotr = [](std::uint32_t x, int n) { return x >> n | x << (32 - n); };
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
      w[i] = std::uint32_t{m[c + 4 * i]} << 24 | std::uint32_t{m[c + 4 * i + 1]} << 16 |
             std::uint32_t{m[c + 4 * i + 2]} << 8 | m[c + 4 * i + 3];
    }
    for (int i = 16; i < 64; ++i) {
      auto const s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      auto const s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i]          = w[i - 16] + s0 + w[i - 7] + s1;
    }
    auto v = h;
    for (int i = 0; i < 64; ++i) {
      auto const t1 = v[7] + (rotr(v[4], 6) ^ rotr(v[4], 11) ^ rotr(v[4], 25)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) +
                      k[i] + w[i];
      auto const t2 = (rotr(v[0], 2) ^ rotr(v[0], 13) ^ rotr(v[0], 22)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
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
  mock::regs[addr<"sr">()] = 1U; // DINIS
  mock::on_store[addr<"din">()] = [](std::uint32_t &v) { din.push_back(v); };
  mock::on_store[addr<"str">()] = [](std::uint32_t &v) {
    if ((v & 1U << 8) == 0) {
      return;
    }
    auto const                nblw = v & 0x1F;
    std::vector<std::uint8_t> msg;
    for (auto w : din) {
      for (int b = 0; b < 4; ++b) {
        msg.push_back(static_cast<std::uint8_t>(w >> (8 * b))); // DATATYPE byte: memory order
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
    constexpr char x[] = "0123456789abcdef";
    s += x[std::to_integer<unsigned>(b) >> 4];
    s += x[std::to_integer<unsigned>(b) & 15];
  }
  return s;
}

auto digest(std::string_view m, std::size_t chunk) -> std::string {
  model();
  sha::begin();
  for (std::size_t i = 0; i < m.size(); i += chunk) {
    auto const part = m.substr(i, chunk);
    static_cast<void>(sha::update(std::as_bytes(std::span{part.data(), part.size()}), 1 * ms));
  }
  auto r = sha::finish(1 * ms);
  return r ? hex(*r) : "error";
}
} // namespace

auto main() -> int {
  "FIPS 180-2 vectors, fed whole and in odd pieces"_test = [] {
    expect(digest("abc", 64) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    expect(digest("", 64) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    constexpr std::string_view two = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    expect(digest(two, 64) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    expect(digest(two, 3) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1") << "3-byte pieces";
  };

  "CR: SHA-256, byte data, INIT"_test = [] {
    model();
    sha::begin();
    expect(mock::regs[addr<"cr">()] == (sha::algo | 2U << 4 | 1U << 2));
  };
}
