// ETH (F1/F2/F4/F7) or the QoS MAC (H5/H7), by the part, on a model: MAC
// registers kept, a PHY behind MDIO, the test playing the DMA on the
// driver's descriptor rings.
#include <hal/platform/ethernet.hpp>

#include <boost/ut.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <map>
#include <thread>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace ip  = erworks::hal::ip;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

struct model;

namespace {
template <typename>
struct modelled;

template <auto G, std::uint8_t P, typename M>
struct modelled<ip::eth_v1<G, P, M>> {
  using type                = ip::eth_v1<G, 1, model>;
  static constexpr bool qos = false;
};

template <auto G, std::uint8_t P, typename M>
struct modelled<ip::eth_v2<G, P, M>> {
  using type                = ip::eth_v2<G, 1, model>;
  static constexpr bool qos = true;
};

using picked =
  modelled<decltype(hal::detail::select_eth<mcu::HOST_INSTANCE, 0>())>;
using eth                       = picked::type; // PHY at address 1
constexpr bool           qos    = picked::qos;
// MDIO address and data registers.
constexpr std::uintptr_t mdio_a = qos ? 0x200 : 0x10,
                         mdio_d = qos ? 0x204 : 0x14;

std::map<std::uintptr_t, std::uint32_t> regs;
std::array<std::uint16_t, 32>           phy{}; // PHY 1's registers
unsigned                                phy_seen = 99;

auto r(std::uintptr_t o) -> std::uint32_t & {
  return regs[eth::regs + o];
}

void fresh() {
  mock::reset();
  regs.clear();
  phy = {};
}
} // namespace

struct model {
  static auto load(std::uintptr_t a) -> std::uint32_t {
    return regs[a];
  }

  static void store(std::uintptr_t a, std::uint32_t v) {
    auto const o = a - eth::regs;
    if (o == 0x1000) { // DMA software reset: done at once
      v &= ~1U;
    } else if (o == mdio_a and (v & 1U) != 0) {
      phy_seen         = qos ? (v >> 21) & 0x1FU : (v >> 11) & 0x1FU;
      auto const reg   = qos ? (v >> 16) & 0x1FU : (v >> 6) & 0x1FU;
      bool const write = qos ? ((v >> 2) & 3U) == 1U : (v & 2U) != 0;
      if (write) {
        phy[reg] = static_cast<std::uint16_t>(
          regs[eth::regs + mdio_d] &
          (reg == 0 ? 0x7FFFU : 0xFFFFU)); // reset self-clears
      } else {
        regs[eth::regs + mdio_d] = phy[reg];
      }
      v &= ~1U; // MB
    }
    regs[a] = v;
  }
};

namespace {
// The DMA receiving a frame into descriptor i.
void dma_receives(std::size_t i, std::size_t n, bool error = false) {
  for (std::size_t k = 0; k < n; ++k) {
    eth::rx_buf[i][k] = static_cast<std::byte>(k);
  }
  if constexpr (qos) {
    eth::rx_ring[i][3] = 1U << 29 | 1U << 28 | (error ? 1U << 15 : 0U) |
                         static_cast<std::uint32_t>(n);
  } else {
    eth::rx_ring[i][0] = static_cast<std::uint32_t>(n + 4) << 16 | 1U << 9 |
                         1U << 8 | (error ? 1U << 15 : 0U);
  }
}

auto tx_owned(std::size_t i) -> bool {
  return (eth::tx_ring[i][qos ? 3 : 0] & 1U << 31) != 0;
}

auto rx_owned(std::size_t i) -> bool {
  return (eth::rx_ring[i][qos ? 3 : 0] & 1U << 31) != 0;
}
} // namespace

static_assert(hal::ethernet_mac<eth> and hal::mdio_bus<eth>);
static_assert(hal::ethernet_mac<hal::eth<mcu::HOST_INSTANCE>>);
// MDC under 2.5 MHz: 168 MHz / 102, 72 MHz / 42, 240 MHz / 102, 280 MHz / 124.
static_assert(ip::eth_detail::mdc_range(168'000'000) == 4 and
              ip::eth_detail::mdc_range(72'000'000) == 0);
static_assert(ip::eth_detail::mdc_range(280'000'000) == 5 and
              ip::eth_detail::mdc_range(25'000'000) == 2);
// The best mode both ends have.
static_assert(ip::eth_detail::agreed(0x01E1, 0x01E1).fast and
              ip::eth_detail::agreed(0x01E1, 0x01E1).full);
static_assert(not ip::eth_detail::agreed(0x01E1, 0x0041).fast and
              ip::eth_detail::agreed(0x01E1, 0x0041).full);
static_assert(ip::eth_detail::agreed(0x01E1, 0x0081).fast and
              not ip::eth_detail::agreed(0x01E1, 0x0081).full);

auto main() -> int {
  using namespace hal::units;
  std::jthread ticker([](std::stop_token st) { // deadlines need time to pass
    while (not st.stop_requested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
      hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    }
  });
  constexpr hal::mac_address mac{0x02, 0x11, 0x22, 0x33, 0x44, 0x55};

  "init: address, MAC on, rings to the DMA, PHY reset and autonegotiating"_test =
    [&] {
      fresh();
      expect(eth::init(mac, 10 * ms).has_value());
      expect(r(qos ? 0x300 : 0x40) == (1U << 31 | 0x5544U) and
             r(qos ? 0x304 : 0x44) == 0x3322'1102U);
      expect((r(0) & eth::te) != 0U and (r(0) & eth::re) != 0U);
      expect(rx_owned(0) and rx_owned(3) and not tx_owned(0));
      expect(phy_seen == 1U and phy[0] == (1U << 12 | 1U << 9));
    };

  "link: down, then up at 10 Mbit/s full duplex, then the MAC follows"_test =
    [&] {
      fresh();
      expect(eth::init(mac, 10 * ms).has_value());
      expect(not eth::link());
      phy[1] = 1U << 2 | 1U << 5; // link, autonegotiation complete
      phy[4] = 0x01E1;
      phy[5] = 0x0041; // the partner: 10 full
      expect(eth::link());
      expect((r(0) & eth::dm) != 0U and (r(0) & eth::fes) == 0U);
    };

  "send: the frame in the buffer, the descriptor to the DMA; a full ring times out"_test =
    [&] {
      fresh();
      expect(eth::init(mac, 10 * ms).has_value());
      std::array<std::byte, 60> f{};
      f[0] = std::byte{0xFF};
      expect(eth::send(f, 10 * ms).has_value());
      expect(tx_owned(0) and eth::tx_buf[0][0] == std::byte{0xFF});
      expect((eth::tx_ring[0][qos ? 2 : 1] & 0x3FFFU) == 60U);
      expect(eth::send(f, 10 * ms).has_value());
      auto const e = eth::send(f, 3 * ms); // both still the DMA's
      expect(not e and e.error() == hal::Error::timeout);
    };

  "receive: a frame, a bad frame dropped, then nothing"_test = [&] {
    fresh();
    expect(eth::init(mac, 10 * ms).has_value());
    dma_receives(0, 64);
    std::array<std::byte, 1536> b{};
    auto const                  n = eth::receive(b, 10 * ms);
    expect(n.has_value() and *n == 64U and b[63] == std::byte{63});
    expect(rx_owned(0)); // back to the DMA
    dma_receives(1, 64, true);
    auto const bad = eth::receive(b, 10 * ms);
    expect(not bad and bad.error() == hal::Error::crc);
    auto const none = eth::receive(b, 3 * ms);
    expect(not none and none.error() == hal::Error::timeout);
  };

  "MDIO: write then read a PHY register"_test = [] {
    fresh();
    expect(eth::write(1, 4, 0x0101, 10 * ms).has_value());
    auto const v = eth::read(1, 4, 10 * ms);
    expect(v.has_value() and *v == 0x0101U);
  };
}
