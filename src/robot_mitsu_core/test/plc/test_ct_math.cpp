// Tests of the header-only, COMPLETE parts of plc/: codec.hpp and ct_math.hpp
// (architect-owned - the plc implementer adds further test files next to this
// one and leaves it alone). Every expected value was computed with the
// reference functions of gui/PLC.py (enc_dint, enc_float32, dec_*,
// _target_regs, the Ct_Speed loop of ct_point, ct_seg_times,
// ct_seg_times_cart, ct_keep_indices, ct_downsample).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

using namespace rmc;
using namespace rmc::plc;

TEST(Codec, DintLowWordFirst) {
  EXPECT_EQ(encDint(-2), (std::array<uint16_t, 2>{65534, 65535}));
  EXPECT_EQ(encDint(305419896), (std::array<uint16_t, 2>{22136, 4660}));
  EXPECT_EQ(encDint(std::numeric_limits<int32_t>::min()), (std::array<uint16_t, 2>{0, 32768}));
  EXPECT_EQ(decDint(0xFFFE, 0xFFFF), -2);
  EXPECT_EQ(decDint(0x5678, 0x1234), 305419896);
}

TEST(Codec, Float32LowWordFirst) {
  EXPECT_EQ(encFloat32(34.72f), (std::array<uint16_t, 2>{57672, 16906}));
  EXPECT_EQ(encFloat32(-93.9f), (std::array<uint16_t, 2>{52429, 49851}));
  EXPECT_EQ(encFloat32(0.0f), (std::array<uint16_t, 2>{0, 0}));
  EXPECT_EQ(encFloat32(-0.0f), (std::array<uint16_t, 2>{0, 32768}));
  EXPECT_DOUBLE_EQ(static_cast<double>(decFloat32(57672, 16906)), 34.720001220703125);
}

TEST(Codec, WireFloatNeverSendsNegativeZeroOrDenormal) {
  EXPECT_EQ(encFloat32(wireFloat(-0.0)), (std::array<uint16_t, 2>{0, 0}));
  EXPECT_EQ(encFloat32(wireFloat(1e-39)), (std::array<uint16_t, 2>{0, 0}));    // denormal
  EXPECT_EQ(encFloat32(wireFloat(-1e-40)), (std::array<uint16_t, 2>{0, 0}));   // negative denormal
  EXPECT_EQ(encFloat32(wireFloat(1.2e-38)), (std::array<uint16_t, 2>{43806, 130}));  // smallest normals stay
  EXPECT_EQ(encFloat32(wireFloat(150.04)), (std::array<uint16_t, 2>{2621, 17174}));
  const auto regs = targetRegs({34.72, -93.9, -0.0, 1e-39, 0.0, 150.04});
  EXPECT_EQ(regs[0], 57672);
  EXPECT_EQ(regs[1], 16906);
  EXPECT_EQ(regs[2], 52429);
  EXPECT_EQ(regs[3], 49851);
  for (int i = 4; i < 10; ++i) EXPECT_EQ(regs[static_cast<size_t>(i)], 0) << i;
  EXPECT_EQ(regs[10], 2621);
  EXPECT_EQ(regs[11], 17174);
}

TEST(Codec, CtSpeedRegister) {
  EXPECT_EQ(ctSpeedReg(0.0), 600);          // floor 0.01 deg/s
  EXPECT_EQ(ctSpeedReg(0.01), 600);
  EXPECT_EQ(ctSpeedReg(0.000025), 600);
  EXPECT_EQ(ctSpeedReg(33.333333), 2000000);
  EXPECT_EQ(ctSpeedReg(12.3456789), 740741);
  EXPECT_EQ(ctSpeedReg(1e9), 2147483647);   // clamped
  EXPECT_EQ(ctSpeedReg(-5.0), 600);
  EXPECT_EQ(ctSpeedReg(std::numeric_limits<double>::quiet_NaN()), 600);
}

namespace {
const Joints6 kStart{0, 0, 0, 0, 0, 0};
const std::vector<Joints6> kPts{{1, 2, 3, 0, 0, 0}, {1.5, 2, 3, -4, 0, 0}, {1.5, 2, 3, -4, 0, 0.00001}, {10, 2, 3, -4, 0, 0}};
}  // namespace

TEST(CtMath, SegTimesBottleneckAxisAtPct) {
  const auto t = ctSegTimes(kPts, kStart, 30.0, reg::kServoMaxDpsDefault);
  ASSERT_EQ(t.size(), 4u);
  EXPECT_DOUBLE_EQ(t[0], 0.3);
  EXPECT_DOUBLE_EQ(t[1], 0.4);
  EXPECT_DOUBLE_EQ(t[2], 0.001);  // floor
  EXPECT_DOUBLE_EQ(t[3], 0.85);
  const auto lo = ctSegTimes(kPts, kStart, 0.0, reg::kServoMaxDpsDefault);  // pct clamped to 0.1
  EXPECT_DOUBLE_EQ(lo[0], 89.99999999999999);
  EXPECT_DOUBLE_EQ(lo[3], 254.99999999999994);
  const auto hi = ctSegTimes(kPts, kStart, 500.0, reg::kServoMaxDpsDefault);  // pct clamped to 100
  EXPECT_DOUBLE_EQ(hi[0], 0.09);
  EXPECT_DOUBLE_EQ(hi[1], 0.12);
  EXPECT_DOUBLE_EQ(hi[3], 0.255);
}

TEST(CtMath, SegTimesCartStretchInsteadOfOverspeed) {
  const auto c = ctSegTimesCart(kPts, kStart, 0.05, reg::kServoMaxDpsDefault);
  ASSERT_EQ(c.times_s.size(), 4u);
  EXPECT_DOUBLE_EQ(c.times_s[0], 0.09);  // stretched: 3 deg in 0.05 s would exceed the servo max
  EXPECT_DOUBLE_EQ(c.times_s[1], 0.12);
  EXPECT_DOUBLE_EQ(c.times_s[2], 0.05);  // nominal
  EXPECT_DOUBLE_EQ(c.times_s[3], 0.255);
  EXPECT_DOUBLE_EQ(c.peak_pct, 100.0);
  const auto slow = ctSegTimesCart({kPts[0]}, kStart, 2.0, reg::kServoMaxDpsDefault);
  EXPECT_DOUBLE_EQ(slow.times_s[0], 2.0);
  EXPECT_DOUBLE_EQ(slow.peak_pct, 4.5);
  EXPECT_DOUBLE_EQ(ctSegTimesCart({}, kStart, 0.1, reg::kServoMaxDpsDefault).peak_pct, 1.0);
}

TEST(CtMath, KeepIndicesAlwaysEndOnTheLastPoint) {
  EXPECT_EQ(ctKeepIndices(5, 98), (std::vector<int>{0, 1, 2, 3, 4}));
  EXPECT_EQ(ctKeepIndices(10, 4), (std::vector<int>{2, 4, 7, 9}));
  const auto k = ctKeepIndices(250);
  ASSERT_EQ(k.size(), 98u);
  EXPECT_EQ((std::vector<int>(k.begin(), k.begin() + 6)), (std::vector<int>{2, 5, 7, 10, 12, 15}));
  EXPECT_EQ((std::vector<int>(k.end() - 3, k.end())), (std::vector<int>{244, 247, 249}));
  const auto k99 = ctKeepIndices(99);
  EXPECT_EQ(k99.front(), 1);
  EXPECT_EQ(k99.back(), 98);
  EXPECT_TRUE(ctKeepIndices(0).empty());
}

TEST(CtMath, DownsampleKeepsTheTotalTime) {
  std::vector<Joints6> p10;
  std::vector<double> t10;
  for (int i = 1; i <= 10; ++i) {
    const double v = static_cast<double>(i);
    p10.push_back({v, v, v, v, v, v});
    t10.push_back(0.1 * i);
  }
  const auto [pp, tt] = ctDownsample(p10, t10, 4);
  ASSERT_EQ(pp.size(), 4u);
  EXPECT_DOUBLE_EQ(pp[0][0], 3.0);
  EXPECT_DOUBLE_EQ(pp[1][0], 5.0);
  EXPECT_DOUBLE_EQ(pp[2][0], 8.0);
  EXPECT_DOUBLE_EQ(pp[3][0], 10.0);
  EXPECT_DOUBLE_EQ(tt[0], 0.6000000000000001);
  EXPECT_DOUBLE_EQ(tt[1], 0.9);
  EXPECT_DOUBLE_EQ(tt[2], 2.1000000000000005);
  EXPECT_DOUBLE_EQ(tt[3], 1.9);
  const auto same = ctDownsample(p10, t10, 98);  // short enough: unchanged
  EXPECT_EQ(same.first.size(), 10u);
  EXPECT_EQ(same.second, t10);
}
