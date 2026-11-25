// Integration round: resampleByTipProgress (planner.hpp). move_group answers
// compute_cartesian_path with TIME samples (TOTG, 0.1 s); the pacing of the
// Cartesian jog / manual bend assumes one tip step per point.
#include <gtest/gtest.h>

#include <cmath>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/planner.hpp"

using namespace rmc;
using namespace rmc::motion;

namespace {
Pose at(double x, double y, double z, const Quat& q = Quat{1, 0, 0, 0}) { return Pose{{x, y, z}, q}; }
Joints6 jx(double a) { return Joints6{a, 2 * a, -a, 0.5 * a, 0, 0}; }
}  // namespace

TEST(IntegrationResample, TimeSampledLineBecomesEvenTenMillimetreSteps) {
  // a 100 mm line as move_group sends it: accel / decel ramps (tip steps of
  // 2, 6, 11, 16, 20, 18, 13, 9, 4, 1 mm); joints proportional to the tip
  const double steps_mm[] = {2.1, 6.4, 10.8, 15.5, 19.6, 17.8, 13.5, 8.9, 4.2, 1.2};
  std::vector<Joints6> pts{jx(0)};
  std::vector<Pose> tips{at(0, 0, 0)};
  double s = 0;
  for (double d : steps_mm) {
    s += d / 1000.0;
    pts.push_back(jx(s));
    tips.push_back(at(s, 0, 0));
  }
  const std::vector<Joints6> out = resampleByTipProgress(pts, tips, kCartStepM, kCartStepRad);
  ASSERT_EQ(out.size(), 11u) << "100 mm at 10 mm per step";
  for (size_t k = 0; k < out.size(); ++k)
    for (int a = 0; a < kNumJoints; ++a)
      EXPECT_NEAR(out[k][static_cast<size_t>(a)], jx(s * static_cast<double>(k) / 10.0)[static_cast<size_t>(a)], 1e-12)
          << "point " << k;
  EXPECT_EQ(out.front(), pts.front());
  EXPECT_EQ(out.back(), pts.back());
}

TEST(IntegrationResample, PureRotationUsesTheRotationStep) {
  // 10 deg about z at the same tip position: 5 steps of 2 deg
  std::vector<Joints6> pts;
  std::vector<Pose> tips;
  const double parts[] = {0.0, 0.5, 3.0, 8.0, 10.0};
  for (double d : parts) {
    pts.push_back(Joints6{0, 0, 0, 0, 0, d * kDegToRad});
    tips.push_back(at(0.5, 0, 1, axisAngleToQuat(Vec3{0, 0, 1}, d * kDegToRad)));
  }
  const std::vector<Joints6> out = resampleByTipProgress(pts, tips, kCartStepM, kCartStepRad);
  ASSERT_EQ(out.size(), 6u);
  for (size_t k = 0; k < out.size(); ++k) EXPECT_NEAR(out[k][5], 2.0 * static_cast<double>(k) * kDegToRad, 1e-9);
}

TEST(IntegrationResample, DegenerateInputIsReturnedUnchanged) {
  const std::vector<Joints6> one{jx(0)};
  EXPECT_EQ(resampleByTipProgress(one, {at(0, 0, 0)}, 0.01, 0.03), one);
  const std::vector<Joints6> two{jx(0), jx(0.1)};
  EXPECT_EQ(resampleByTipProgress(two, {at(0, 0, 0), at(0, 0, 0)}, 0.01, 0.03), two) << "no tip progress";
  EXPECT_EQ(resampleByTipProgress(two, {at(0, 0, 0)}, 0.01, 0.03), two) << "size mismatch";
  // a short step below one unit stays one segment
  const std::vector<Joints6> out = resampleByTipProgress(two, {at(0, 0, 0), at(0.004, 0, 0)}, 0.01, 0.03);
  EXPECT_EQ(out, two);
}
