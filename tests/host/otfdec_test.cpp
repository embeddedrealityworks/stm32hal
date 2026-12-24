// OTFDEC regions, against a model: KEYCRC follows KEYR3 (as the unit does
// it, with the CRC the driver checks against), CONFIGLOCK/KEYLOCK freeze the
// region. The driver's port of ST's key CRC is checked against a literal
// copy of HAL_OTFDEC_KeyCRCComputation.
#include <hal/platform/crypto.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using dec        = hal::otfdec<G>;
static_assert(hal::memory_decryptor<dec>);

template <stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(G), "otfdec", R>;
}

// ST's HAL_OTFDEC_KeyCRCComputation, as written there.
auto st_crc(std::uint32_t const *pKey) -> std::uint32_t {
  std::uint8_t        crc7_poly     = 0x7;
  std::uint32_t const key_strobe[4] = {0xAA55'AA55U, 0x3U, 0x18U, 0xC0U};
  std::uint8_t        crc           = 0;
  for (std::uint32_t j = 0U; j < 4U; j++) {
    std::uint32_t keyval = pKey[j];
    if (j == 0U) {
      keyval ^= key_strobe[0];
    } else {
      keyval ^= (key_strobe[j] << 24) | ((std::uint32_t) crc << 16) |
                (key_strobe[j] << 8) | crc;
    }
    crc = 0;
    for (std::uint8_t i = 0; i < (std::uint8_t) 32; i++) {
      std::uint32_t k =
        ((((std::uint32_t) crc >> 7) ^
          ((keyval >> ((std::uint8_t) 31 - i)) & ((std::uint8_t) 0xF)))) &
        1U;
      crc <<= 1;
      if (k != 0U) {
        crc ^= crc7_poly;
      }
    }
    crc ^= (std::uint8_t) 0x55;
  }
  return (std::uint32_t) crc;
}

bool bad_key = false; // the unit took the key differently

void model() {
  mock::reset();
  bad_key                           = false;
  mock::on_store[addr<"r2keyr3">()] = [](std::uint32_t &) {
    std::array<std::uint32_t, 4> k{
      mock::regs[addr<"r2keyr0">()], mock::regs[addr<"r2keyr1">()],
      mock::regs[addr<"r2keyr2">()], mock::regs[addr<"r2keyr3">()]};
    auto &cfg = mock::regs[addr<"r2cfgr">()];
    cfg = (cfg & ~0xFF00U) | (st_crc(k.data()) ^ (bad_key ? 1U : 0U)) << 8;
  };
  mock::on_store[addr<"r2cfgr">()] = [](std::uint32_t &v) {
    static std::uint32_t crc = 0;
    if ((v & 0xFF00U) != 0) {
      crc = v & 0xFF00U;
    }
    v = (v & ~0xFF00U) | crc; // KEYCRC is read-only
  };
}

constexpr hal::decrypt_region r{
  .start   = 0x9000'0000U,
  .end     = 0x9000'FFFFU,
  .nonce   = {0x1122'3344U, 0x5566'7788U},
  .version = 0x0102,
  .key     = {0x2B7E'1516U, 0x28AE'D2A6U, 0xABF7'1588U, 0x09CF'4F3CU},
  .lock    = false
};
} // namespace

int main() {
  "the key CRC is ST's"_test = [] {
    for (auto const &k : {
           r.key, std::array<std::uint32_t, 4>{},
           std::array<std::uint32_t, 4>{~0U, 1U, 2U, 3U},
           std::array<std::uint32_t, 4>{0xDEAD'BEEFU, 0xCAFE'F00DU,
                                               0x0123'4567U, 0x89AB'CDEFU}
    }) {
      expect(hal::ip::otfdec_key_crc(k) == st_crc(k.data()));
    }
  };

  "region 1 is set up and enabled"_test = [] {
    model();
    expect(dec::region(1, r).has_value());
    expect(mock::regs[addr<"r2startaddr">()] == r.start and
           mock::regs[addr<"r2endaddr">()] == r.end);
    expect(mock::regs[addr<"r2noncer0">()] == r.nonce[0] and
           mock::regs[addr<"r2noncer1">()] == r.nonce[1]);
    expect(mock::regs[addr<"r2keyr0">()] == r.key[0] and
           mock::regs[addr<"r2keyr3">()] == r.key[3]);
    auto const cfg = mock::regs[addr<"r2cfgr">()];
    expect((cfg & 0x37U) == (0x20U | 1U)); // MODE 2, REG_EN, unlocked
    expect((cfg >> 16) == r.version);
    expect(mock::regs[addr<"r1cfgr">()] == 0U); // the other regions untouched
  };

  "a key the unit took differently is Error::crc, region off"_test = [] {
    model();
    bad_key      = true;
    auto const e = dec::region(1, r);
    expect(not e.has_value() and e.error() == hal::Error::crc);
    expect((mock::regs[addr<"r2cfgr">()] & 1U) == 0U);
  };

  "lock locks; a locked region is Error::denied"_test = [] {
    model();
    auto l = r;
    l.lock = true;
    expect(dec::region(1, l).has_value());
    expect((mock::regs[addr<"r2cfgr">()] & 0x7U) == 0x7U);
    auto const e = dec::region(1, r);
    expect(not e.has_value() and e.error() == hal::Error::denied);
  };

  "disable clears REG_EN; region 4 does not exist"_test = [] {
    model();
    expect(dec::region(1, r).has_value());
    dec::disable(1);
    expect((mock::regs[addr<"r2cfgr">()] & 1U) == 0U);
    auto const e = dec::region(4, r);
    expect(not e.has_value() and e.error() == hal::Error::denied);
  };
}
