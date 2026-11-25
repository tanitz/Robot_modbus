// Codec / CT-math values against numbers computed by the Python reference
// (gui/PLC.py enc_dint, enc_float32, dec_float32, ct_seg_times,
// ct_seg_times_cart, ct_keep_indices, ct_downsample and the speed-register
// loop of ct_point), run on 2026-11-19 with the functions exec'd unchanged
// from gui/PLC.py. Complements the architect-owned test_ct_math.cpp.
#include <gtest/gtest.h>

#include <numeric>

#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

using namespace rmc;
using namespace rmc::plc;

TEST(PythonReference, EncodeDecode) {
  EXPECT_EQ(encDint(-123456789), (std::array<uint16_t, 2>{13035, 63652}));
  EXPECT_EQ(encDint(2147483647), (std::array<uint16_t, 2>{65535, 32767}));
  EXPECT_EQ(encFloat32(-186.25f), (std::array<uint16_t, 2>{16384, 49978}));
  EXPECT_EQ(encFloat32(static_cast<float>(33.333333)), (std::array<uint16_t, 2>{21845, 16901}));
  EXPECT_EQ(decFloat32(0x0000, 0xC33A), -186.0f);
  EXPECT_EQ(decDint(13035, 63652), -123456789);
}

namespace {
const Joints6 kStart{0, 0, 0, 0, 0, 0};
const std::vector<Joints6> kPts{{10, 0, 0, 0, 0, 0},
                                {10, -5, 2, 0, 0, 0},
                                {12.5, -5, 2, 90, 0, -30},
                                {12.5, -5, 2, 90, 0, -30.0005}};
}  // namespace

TEST(PythonReference, CtSegTimes) {
  const auto t = ctSegTimes(kPts, kStart, 37.5, reg::kServoMaxDpsDefault);
  const std::vector<double> py{0.8, 0.4, 7.2, 0.001};
  ASSERT_EQ(t.size(), py.size());
  for (size_t i = 0; i < py.size(); ++i) EXPECT_DOUBLE_EQ(t[i], py[i]) << i;
  // pct below 0.1 is clamped to 0.1
  const auto slow = ctSegTimes(kPts, kStart, 0.05, reg::kServoMaxDpsDefault);
  const std::vector<double> py_slow{299.99999999999994, 149.99999999999997, 2699.9999999999995, 0.014999999999965038};
  for (size_t i = 0; i < py_slow.size(); ++i) EXPECT_NEAR(slow[i], py_slow[i], 1e-9 * py_slow[i]) << i;
}

TEST(PythonReference, CtSegTimesCart) {
  const auto r = ctSegTimesCart(kPts, kStart, 0.12, reg::kServoMaxDpsDefault);
  const std::vector<double> py{0.3, 0.15, 2.6999999999999997, 0.12};
  ASSERT_EQ(r.times_s.size(), py.size());
  for (size_t i = 0; i < py.size(); ++i) EXPECT_DOUBLE_EQ(r.times_s[i], py[i]) << i;
  EXPECT_DOUBLE_EQ(r.peak_pct, 100.0);
}

TEST(PythonReference, KeepIndicesAndDownsample) {
  const auto keep = ctKeepIndices(250, 98);
  ASSERT_EQ(keep.size(), 98u);
  EXPECT_EQ(std::vector<int>(keep.begin(), keep.begin() + 5), (std::vector<int>{2, 5, 7, 10, 12}));
  EXPECT_EQ(std::vector<int>(keep.end() - 3, keep.end()), (std::vector<int>{244, 247, 249}));

  std::vector<Joints6> pts;
  std::vector<double> times;
  for (int i = 0; i < 200; ++i) {
    pts.push_back({0.1 * (i + 1), 0, 0, 0, 0, 0});
    times.push_back(0.01 * (1 + i % 7));
  }
  const auto ds = ctDownsample(pts, times);
  ASSERT_EQ(ds.first.size(), 98u);
  EXPECT_DOUBLE_EQ(ds.first[0][0], 0.30000000000000004);
  EXPECT_DOUBLE_EQ(ds.first[1][0], 0.5);
  EXPECT_DOUBLE_EQ(ds.first.back()[0], 20.0);
  EXPECT_DOUBLE_EQ(ds.second[0], 0.06);
  EXPECT_DOUBLE_EQ(ds.second[1], 0.09);
  EXPECT_NEAR(std::accumulate(ds.second.begin(), ds.second.end(), 0.0), 7.940000000000001, 1e-12);
}

TEST(PythonReference, CtSpeedRegister) {
  // python: max(1, min(0x7FFFFFFF, int(round(max(v, 0.01) * 60000.0))))
  EXPECT_EQ(ctSpeedReg(0.0), 600);
  EXPECT_EQ(ctSpeedReg(0.0099), 600);
  EXPECT_EQ(ctSpeedReg(1.00000833333), 60000);
  EXPECT_EQ(ctSpeedReg(33.3333333), 2000000);
  EXPECT_EQ(ctSpeedReg(36000.0), 2147483647);
  EXPECT_EQ(ctSpeedReg(1.0000250), 60002);  // 60001.5 -> round half to even
}
