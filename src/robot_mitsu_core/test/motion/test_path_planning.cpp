// Pure helpers of motion/planner.hpp against numbers computed with the Python
// reference formulas (gui/gui_main.py plan_cartesian_line,
// plan_cartesian_pivot, _on_cart_path_result; transforms3d 0.3.1). The script
// that produced them is described in the final report of the motion
// implementer (functions cut from the gui sources and executed unchanged).
#include <gtest/gtest.h>

#include <cmath>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/planner.hpp"

using namespace rmc;
using namespace rmc::motion;

namespace {

// tip of the reference run: pos (0.45, -0.10, 0.52), euler sxyz (170, 20, -35) deg
Pose refTip() {
  return makePose({0.45, -0.10, 0.52}, {degToRad(170.0), degToRad(20.0), degToRad(-35.0)});
}

void expectQuat(const Quat& q, double w, double x, double y, double z) {
  // a quaternion and its negative are the same rotation
  const double s = (q.w * w + q.x * x + q.y * y + q.z * z) < 0 ? -1.0 : 1.0;
  EXPECT_NEAR(q.w, s * w, 1e-12);
  EXPECT_NEAR(q.x, s * x, 1e-12);
  EXPECT_NEAR(q.y, s * y, 1e-12);
  EXPECT_NEAR(q.z, s * z, 1e-12);
}

std::vector<Joints6> ramp(int n, double step_rad) {
  std::vector<Joints6> pts;
  for (int i = 0; i < n; ++i) {
    const double v = i * step_rad;
    pts.push_back({v, -v, v / 2, 0, 0, 0});
  }
  return pts;
}

}  // namespace

TEST(FlipGuard, FullPathKeepsFractionAndReferenceText) {
  auto r = applyFlipGuard(ramp(40, 0.02), 1.0);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().points_rad.size(), 40u);
  EXPECT_DOUBLE_EQ(r.value().fraction, 1.0);
  EXPECT_EQ(r.value().message, "fraction 100%");
  EXPECT_EQ(applyFlipGuard(ramp(40, 0.02), 0.97).value().message, "fraction 97%");
  // Python f'{0.625:.0%}' == '62%' (round half to even), f'{0.62068966:.0%}' == '62%'
  EXPECT_EQ(applyFlipGuard(ramp(3, 0.02), 0.625).value().message, "fraction 62%");
  EXPECT_EQ(applyFlipGuard(ramp(3, 0.02), 0.62068966).value().message, "fraction 62%");
  EXPECT_EQ(applyFlipGuard(ramp(3, 0.02), 0.005).value().message, "fraction 0%");
}

TEST(FlipGuard, CutsAtTheFirstSingleJointJump) {
  std::vector<Joints6> pts = ramp(40, 0.02);
  pts[12][3] += kCartJumpAbsRad + 0.01;  // J4 flips between point 11 and 12
  for (size_t i = 13; i < pts.size(); ++i) pts[i][3] = pts[12][3];
  auto r = applyFlipGuard(pts, 1.0);
  ASSERT_TRUE(r.ok());
  // pts = pts[:12]; fraction *= (12 - 1) / (40 - 1)
  EXPECT_EQ(r.value().points_rad.size(), 12u);
  EXPECT_NEAR(r.value().fraction, 11.0 / 39.0, 1e-12);
  EXPECT_EQ(r.value().message, "fraction 28% (flip-guard cut 12/40)");
}

TEST(FlipGuard, JumpExactlyAtTheThresholdIsNotAFlip) {
  std::vector<Joints6> pts = {{0, 0, 0, 0, 0, 0}, {0, 0, 0, kCartJumpAbsRad, 0, 0}};
  auto r = applyFlipGuard(pts, 1.0);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().points_rad.size(), 2u);
}

TEST(FlipGuard, Failures) {
  auto short_path = applyFlipGuard({{0, 0, 0, 0, 0, 0}}, 1.0);
  EXPECT_EQ(short_path.code(), err::kPlanFailed);
  EXPECT_EQ(short_path.message(), "workspace edge/obstacle - path too short");
  EXPECT_EQ(applyFlipGuard({}, 1.0).message(), "workspace edge/obstacle - path too short");

  std::vector<Joints6> flip = {{0, 0, 0, 0, 0, 0}, {0, 0, 0, 3.0, 0, 0}, {0, 0, 0, 3.0, 0, 0}};
  auto at_start = applyFlipGuard(flip, 1.0);
  EXPECT_EQ(at_start.code(), err::kPlanFailed);
  EXPECT_EQ(at_start.message(), "joint jump (wrist flip) at path start");

  std::vector<Joints6> nan_path = ramp(5, 0.01);
  nan_path[3][2] = std::nan("");
  auto bad = applyFlipGuard(nan_path, 1.0);
  EXPECT_EQ(bad.code(), err::kPlanFailed);
  EXPECT_NE(bad.message().find("point 4"), std::string::npos);
  EXPECT_EQ(applyFlipGuard(ramp(5, 0.01), std::nan("")).code(), err::kPlanFailed);
}

TEST(LineWaypoints, TranslationWorldIsOneFarWaypoint) {
  const auto w = lineWaypoints(refTip(), CartAxis::X, +1, Frame::World, kCartMaxDistM, kCartStepRad, kCartMaxRotRad);
  ASSERT_EQ(w.size(), 1u);
  EXPECT_NEAR(w[0].pos_m[0], 1.05, 1e-12);
  EXPECT_NEAR(w[0].pos_m[1], -0.1, 1e-12);
  EXPECT_NEAR(w[0].pos_m[2], 0.52, 1e-12);
  expectQuat(w[0].q, 0.02984078804422053, 0.9402048144042491, -0.28057654244471897, -0.19079108514220003);
}

TEST(LineWaypoints, TranslationToolFollowsTheToolAxis) {
  const auto w = lineWaypoints(refTip(), CartAxis::Z, -1, Frame::Tool, kCartMaxDistM, kCartStepRad, kCartMaxRotRad);
  ASSERT_EQ(w.size(), 1u);
  EXPECT_NEAR(w[0].pos_m[0], 0.6753063863152566, 1e-12);
  EXPECT_NEAR(w[0].pos_m[1], -0.1305700604964179, 1e-12);
  EXPECT_NEAR(w[0].pos_m[2], 1.075249947038994, 1e-12);
}

TEST(LineWaypoints, RotationWorldPreMultiplies) {
  // a 5 deg tap: step = 5 / ceil(5 / 2) deg -> 3 waypoints, the last one EXACTLY on 5 deg
  const double rot = degToRad(5.0);
  const double step = rot / 3.0;
  const auto w = lineWaypoints(refTip(), CartAxis::Ry, +1, Frame::World, kCartMaxDistM, step, rot);
  ASSERT_EQ(w.size(), 3u);
  for (const Pose& p : w) {  // position pinned
    EXPECT_DOUBLE_EQ(p.pos_m[0], 0.45);
    EXPECT_DOUBLE_EQ(p.pos_m[1], -0.10);
    EXPECT_DOUBLE_EQ(p.pos_m[2], 0.52);
  }
  expectQuat(w.front().q, 0.033918308358326425, 0.9373305247377627, -0.28011286503736804, -0.20444514812902012);
  expectQuat(w.back().q, 0.04205096311670252, 0.9309877575045953, -0.27900785885399537, -0.23162065230724052);
}

TEST(LineWaypoints, RotationToolPostMultiplies) {
  const double rot = degToRad(5.0);
  const auto w = lineWaypoints(refTip(), CartAxis::Rz, -1, Frame::Tool, kCartMaxDistM, rot / 3.0, rot);
  ASSERT_EQ(w.size(), 3u);
  expectQuat(w.front().q, 0.02706278582643295, 0.9441860472696562, -0.2668726238123051, -0.19120490690395717);
  expectQuat(w.back().q, 0.02149019597750926, 0.9515485246437886, -0.23929833774473033, -0.19191113119797548);
}

TEST(LineWaypoints, HoldRotationIs45WaypointsOf2Deg) {
  const auto w = lineWaypoints(refTip(), CartAxis::Rx, +1, Frame::World, kCartMaxDistM, kCartStepRad, kCartMaxRotRad);
  ASSERT_EQ(w.size(), 45u);
  expectQuat(w.front().q, 0.013427406592390626, 0.9405824102183876, -0.2772040457157896, -0.19565876259132844);
  expectQuat(w.back().q, -0.643724576387465, 0.6859258235515028, -0.06348790571054641, -0.33330724589852556);
}

TEST(LineWaypoints, BadInputGivesNoWaypoints) {
  EXPECT_TRUE(lineWaypoints(refTip(), CartAxis::X, 0, Frame::World, 0.6, 0.03, 1.5).empty());
  EXPECT_TRUE(lineWaypoints(refTip(), CartAxis::X, 1, Frame::World, 0.0, 0.03, 1.5).empty());
  EXPECT_TRUE(lineWaypoints(refTip(), CartAxis::Rx, 1, Frame::World, 0.6, 0.0, 1.5).empty());
  EXPECT_TRUE(lineWaypoints(refTip(), CartAxis::Rx, 1, Frame::World, 0.6, 1e-9, 1.5).empty());  // absurdly fine
  Pose bad = refTip();
  bad.pos_m[1] = std::nan("");
  EXPECT_TRUE(lineWaypoints(bad, CartAxis::X, 1, Frame::World, 0.6, 0.03, 1.5).empty());
}

TEST(PivotWaypoints, OffsetPivotOrbitsAboutWorldY) {
  const Pose tip = refTip();
  const Vec3 pivot = pivotFromOffset(tip, {0.0, 0.03, 0.12});
  EXPECT_NEAR(pivot[0], 0.3894523591559706, 1e-12);
  EXPECT_NEAR(pivot[1], -0.11910916777263643, 1e-12);
  EXPECT_NEAR(pivot[2], 0.41384528792719727, 1e-12);
  const auto w = pivotWaypoints(tip, pivot, degToRad(35.0), kCartStepRad);
  ASSERT_EQ(w.size(), 18u);  // ceil(35 / 2)
  EXPECT_NEAR(w.front().pos_m[0], 0.4535670129572492, 1e-12);
  EXPECT_NEAR(w.front().pos_m[1], -0.1, 1e-12);
  EXPECT_NEAR(w.front().pos_m[2], 0.5178844674461622, 1e-12);
  EXPECT_NEAR(w.back().pos_m[0], 0.4999379243828225, 1e-12);
  EXPECT_NEAR(w.back().pos_m[1], -0.1, 1e-12);
  EXPECT_NEAR(w.back().pos_m[2], 0.4660734372677615, 1e-12);
  expectQuat(w.back().q, 0.112830658899442, 0.8393172828764499, -0.25861730648518294, -0.4646857323649608);
  // the flange keeps its distance from the bend line
  const double radius = bendRadius(tip, pivot);
  for (const Pose& p : w) EXPECT_NEAR(bendRadius(p, pivot), radius, 1e-12);
}

TEST(PivotWaypoints, AbsolutePivotNegativeAngle) {
  const auto w = pivotWaypoints(refTip(), {0.60, 0.0, 0.40}, degToRad(-90.0), kCartStepRad);
  ASSERT_EQ(w.size(), 45u);
  EXPECT_NEAR(w[22].pos_m[0], 0.4094804683905122, 1e-12);
  EXPECT_NEAR(w[22].pos_m[2], 0.37545803440428205, 1e-12);
  EXPECT_NEAR(w.back().pos_m[0], 0.48, 1e-12);
  EXPECT_NEAR(w.back().pos_m[1], -0.1, 1e-12);
  EXPECT_NEAR(w.back().pos_m[2], 0.25, 1e-12);
  expectQuat(w.back().q, -0.17729695222251715, 0.7997348700634735, -0.21949819938655477, 0.5299155298754943);
}

TEST(PivotWaypoints, ZeroAngleAndBadStepGiveNothing) {
  EXPECT_TRUE(pivotWaypoints(refTip(), {0.6, 0, 0.4}, 0.0, kCartStepRad).empty());
  EXPECT_TRUE(pivotWaypoints(refTip(), {0.6, 0, 0.4}, 1e-7, kCartStepRad).empty());
  EXPECT_TRUE(pivotWaypoints(refTip(), {0.6, 0, 0.4}, 0.5, 0.0).empty());
  EXPECT_TRUE(pivotWaypoints(refTip(), {std::nan(""), 0, 0.4}, 0.5, kCartStepRad).empty());
  // a small angle is ONE waypoint exactly on it
  const auto one = pivotWaypoints(refTip(), {0.6, 0, 0.4}, degToRad(1.5), kCartStepRad);
  ASSERT_EQ(one.size(), 1u);
}
