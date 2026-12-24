// CORDIC and FMAC on mock registers. CORDIC: CSR per function, arguments
// in order, results from RDATA, sqrt's scaling. FMAC: a model of the unit
// (X2 load, X1 preload, FIR on each sample) behind WDATA, SR and RDATA, so
// run() is checked against the convolution.
#include <hal/platform/math.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace {
using cordic = hal::cordic<mcu::cordic>;
static_assert(hal::cordic_unit<cordic>);

template <auto I, stdx::ct_string P, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(I), P, R>;
}

std::vector<std::uint32_t> args;
std::deque<std::uint32_t>  results;

void cordic_mock() {
  mock::reset();
  args.clear();
  results.clear();
  mock::on_store[addr<mcu::cordic, "cordic", "wdata">()] =
    [](std::uint32_t &v) {
      args.push_back(v);
    };
  // on_load runs after the read: the next result goes in for the next one.
  mock::on_load[addr<mcu::cordic, "cordic", "rdata">()] = [](std::uint32_t &v) {
    results.pop_front();
    v = results.empty() ? 0U : results.front();
  };
}

void give(std::initializer_list<std::uint32_t> r) {
  results                                            = r;
  mock::regs[addr<mcu::cordic, "cordic", "rdata">()] = results.front();
}

#if defined(HOST_HAS_FMAC) // not H7R/S
using fir = hal::fir<mcu::fmac>;
static_assert(hal::filter_unit<fir>);

// The FMAC model: PARAM's FUNC routes WDATA.
std::vector<std::int16_t> x2, x1;
std::deque<std::int16_t>  y;

void sync() {
  mock::regs[addr<mcu::fmac, "fmac", "sr">()] = y.empty() ? 1U : 0U;
  mock::regs[addr<mcu::fmac, "fmac", "rdata">()] =
    y.empty() ? 0U : static_cast<std::uint16_t>(y.front());
}

void fmac_mock() {
  mock::reset();
  x2.clear();
  x1.clear();
  y.clear();
  auto const param = addr<mcu::fmac, "fmac", "param">();
  mock::on_store[addr<mcu::fmac, "fmac", "cr">()] = [](std::uint32_t &v) {
    if ((v & 1U << 16) != 0) {
      x1.clear();
      y.clear();
    }
    sync();
  };
  mock::on_store[addr<mcu::fmac, "fmac", "wdata">()] =
    [param](std::uint32_t &v) {
      auto const s = static_cast<std::int16_t>(v);
      switch ((mock::regs[param] >> 24) & 0x7F) {
      case 2:
        x2.push_back(s);
        break;
      case 1:
        x1.push_back(s);
        break;
      case 8: {
        x1.push_back(s);
        std::int32_t acc = 0;
        for (std::size_t k = 0; k < x2.size(); ++k) {
          acc += x2[k] * x1[x1.size() - 1 - k];
        }
        y.push_back(static_cast<std::int16_t>(acc >> 15));
        sync();
        break;
      }
      default:
        break;
      }
    };
  // RDATA pops on read; SR (YEMPTY) and RDATA kept current after every change.
  mock::on_load[addr<mcu::fmac, "fmac", "rdata">()] = [](std::uint32_t &) {
    y.pop_front();
    sync();
  };
}
#endif
} // namespace

auto main() -> int {
  "cordic sin_cos: SINE, angle then modulus 1, sin then cos"_test = [] {
    cordic_mock();
    give({111, 222});
    auto const r = cordic::sin_cos(0x2000'0000);
    expect(mock::regs[addr<mcu::cordic, "cordic", "csr">()] ==
           (1U << 20 | 1U << 19 | 6U << 4 | 1U));
    expect(args == std::vector<std::uint32_t>{0x2000'0000, 0x7FFF'FFFF});
    expect(r[0] == 111 and r[1] == 222);
  };

  "cordic atan2: PHASE, x then y"_test = [] {
    cordic_mock();
    give({333});
    expect(cordic::atan2(5, 7) == 333);
    expect(args == std::vector<std::uint32_t>{7, 5});
    expect(mock::regs[addr<mcu::cordic, "cordic", "csr">()] ==
           (1U << 20 | 6U << 4 | 2U));
  };

  "cordic sqrt: SCALE 1 at 0.75 and over"_test = [] {
    cordic_mock();
    give({0x5000'0000});
    expect(cordic::sqrt(0x4000'0000) == 0x5000'0000);
    expect(mock::regs[addr<mcu::cordic, "cordic", "csr">()] == (6U << 4 | 9U));
    give({0x3E00'0000});
    expect(cordic::sqrt(0x7000'0000) == 0x7C00'0000) << "result doubled";
    expect(args.back() == 0x3800'0000U) << "argument halved";
    expect(mock::regs[addr<mcu::cordic, "cordic", "csr">()] ==
           (1U << 8 | 6U << 4 | 9U));
    expect(cordic::sqrt(-5) == 0);
  };

#if defined(HOST_HAS_FMAC)
  "fir: buffers laid out, output the convolution"_test = [] {
    fmac_mock();
    std::array<std::int16_t, 3> const taps{0x4000, 0x2000,
                                           0x1000}; // 0.5, 0.25, 0.125
    expect(fir::load(taps).has_value());
    expect(mock::regs[addr<mcu::fmac, "fmac", "x2bufcfg">()] == 3U << 8);
    expect(mock::regs[addr<mcu::fmac, "fmac", "x1bufcfg">()] ==
           (11U << 8 | 3U));
    expect(mock::regs[addr<mcu::fmac, "fmac", "ybufcfg">()] == (8U << 8 | 14U));
    std::array<std::int16_t, 4> const in{0x4000, 0, 0, 0x2000};
    std::array<std::int16_t, 4>       out{};
    expect(fir::run(in, out, 10 * ms).has_value());
    expect(out == std::array<std::int16_t, 4>{0x2000, 0x1000, 0x0800, 0x1000})
      << "impulse response, then 0.5 x 0.25";
    expect(mock::regs[addr<mcu::fmac, "fmac", "cr">()] == 1U << 16)
      << "stopped";
  };

  "fir: bad sizes"_test = [] {
    fmac_mock();
    std::array<std::int16_t, 2> in{}, out2{};
    std::array<std::int16_t, 1> out1{};
    expect(fir::load({}).error() == hal::Error::denied);
    expect(fir::run(in, out1, 1 * ms).error() == hal::Error::denied);
    static_cast<void>(out2);
  };
#endif
}
