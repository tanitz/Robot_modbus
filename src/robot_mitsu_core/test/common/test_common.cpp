// Tests of the header-only common/ library (owned by the architect).
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/common/units.hpp"

using namespace rmc;

TEST(Result, StatusAndValue) {
  EXPECT_TRUE(Status::Ok().ok());
  const Status e = Status::Error(err::kBadArgs, "x");
  EXPECT_FALSE(e.ok());
  Result<int> r = 5;
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value(), 5);
  Result<int> bad = e;
  EXPECT_FALSE(bad.ok());
  EXPECT_EQ(bad.code(), "bad_args");
  EXPECT_EQ(bad.valueOr(7), 7);
}

TEST(Limits, DegreesMatchReference) {
  EXPECT_NEAR(jointLimitDeg(0).hi, 185.0, 0.01);
  EXPECT_NEAR(jointLimitDeg(1).lo, -76.0, 0.01);
  EXPECT_NEAR(jointLimitDeg(2).hi, 150.0, 0.01);
  EXPECT_NEAR(jointLimitDeg(4).hi, 125.0, 0.01);
}

TEST(Limits, CheckTarget) {
  auto ok = checkTargetDeg({0, 0, 0, 0, 0, 0});
  ASSERT_TRUE(ok.ok());
  auto neg0 = checkTargetDeg({-0.0, 0, 0, 0, 0, 0});
  ASSERT_TRUE(neg0.ok());
  EXPECT_FALSE(std::signbit(neg0.value()[0]));
  auto hi = checkTargetDeg({0, 0, 151.0, 0, 0, 0});
  ASSERT_FALSE(hi.ok());
  EXPECT_EQ(hi.code(), err::kTargetLimit);
  EXPECT_NE(hi.message().find("J3 target 151.00 deg is above its limit"), std::string::npos);
  EXPECT_TRUE(checkTargetDeg({0, 0, 151.0, 0, 0, 0}, false).ok());
  EXPECT_TRUE(checkTargetDeg({0, 0, jointLimitDeg(2).hi + 0.04, 0, 0, 0}).ok());
  EXPECT_FALSE(checkTargetDeg({std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}, false).ok());
  EXPECT_FALSE(checkTargetDeg({0, std::numeric_limits<double>::infinity(), 0, 0, 0, 0}, false).ok());
}

TEST(Limits, Zone) {
  EXPECT_EQ(limitZone(0, 0.0), 0);
  EXPECT_EQ(limitZone(0, jointLimitDeg(0).hi - 3.0), 1);
  EXPECT_EQ(limitZone(0, jointLimitDeg(0).hi - 0.5), 2);
  EXPECT_EQ(limitZone(0, jointLimitDeg(0).lo - 2.0), 2);
}

// Reference numbers computed with python transforms3d 0.3.1 ('sxyz').
TEST(Geometry, EulerQuatMatchTransforms3d) {
  const Vec3 e{0.3, -0.7, 1.9};
  const Quat q = eulerToQuat(e);
  EXPECT_NEAR(q.w, 0.4986005015857463, 1e-12);
  EXPECT_NEAR(q.x, 0.3574420094160363, 1e-12);
  EXPECT_NEAR(q.y, -0.08303243304197463, 1e-12);
  EXPECT_NEAR(q.z, 0.7853269158676521, 1e-12);
  const Vec3 back = quatToEuler(q);
  EXPECT_NEAR(back[0], 0.3, 1e-12);
  EXPECT_NEAR(back[1], -0.7, 1e-12);
  EXPECT_NEAR(back[2], 1.9, 1e-12);
}

TEST(Geometry, GimbalLockLikeTransforms3d) {
  const Vec3 e = quatToEuler(eulerToQuat({0.4, kPi / 2.0, 0.9}));
  EXPECT_NEAR(e[0], -0.5, 1e-6);
  EXPECT_NEAR(e[1], kPi / 2.0, 1e-6);
  EXPECT_NEAR(e[2], 0.0, 1e-12);
}

TEST(Geometry, RotateAndAxisAngle) {
  const Quat q = eulerToQuat({0.3, -0.7, 1.9});
  const Vec3 r = rotateVector({0.01, 0.02, 0.03}, q);
  EXPECT_NEAR(r[0], -0.004963872863789229, 1e-12);
  EXPECT_NEAR(r[1], -0.017148126090749075, 1e-12);
  EXPECT_NEAR(r[2], 0.032883152795434745, 1e-12);
  const Quat a = axisAngleToQuat({0, 1, 0}, 0.5);
  EXPECT_NEAR(a.w, 0.9689124217106447, 1e-12);
  EXPECT_NEAR(a.y, 0.24740395925452294, 1e-12);
}

TEST(Geometry, OffsetWorldAndTool) {
  const Pose base = makePose({1.0, 2.0, 3.0}, {0.3, -0.7, 1.9});
  const Pose same = applyOffset(base, {0, 0, 0}, {0, 0, 0}, Frame::Tool);
  EXPECT_EQ(same.pos_m, base.pos_m);
  const Pose tool = applyOffset(base, {0.01, 0.02, 0.03}, {0.1, 0.2, -0.3}, Frame::Tool);
  EXPECT_NEAR(tool.q.w, 0.5947212359496978, 1e-12);
  EXPECT_NEAR(tool.q.x, 0.3240546109780623, 1e-12);
  EXPECT_NEAR(tool.q.y, 0.06908789922381531, 1e-12);
  EXPECT_NEAR(tool.q.z, 0.7324767046092048, 1e-12);
  EXPECT_NEAR(tool.pos_m[0], 1.0 - 0.004963872863789229, 1e-12);
  const Vec3 et = quatToEuler(tool.q);
  EXPECT_NEAR(et[0], 0.5575717681097311, 1e-12);
  EXPECT_NEAR(et[1], -0.40340123152834173, 1e-12);
  EXPECT_NEAR(et[2], 1.6607159984706643, 1e-12);
  const Pose world = applyOffset(base, {0.01, 0.02, 0.03}, {0.1, 0.2, -0.3}, Frame::World);
  EXPECT_NEAR(world.q.x, 0.4417506880025635, 1e-12);
  EXPECT_NEAR(world.q.y, -0.14123731343303478, 1e-12);
  EXPECT_NEAR(world.q.z, 0.6566696296113778, 1e-12);
  EXPECT_NEAR(world.pos_m[2], 3.03, 1e-12);
}

TEST(Cancel, SharedFlag) {
  AbortFlag a;
  AbortFlag b = a;
  EXPECT_FALSE(b.isSet());
  a.set();
  EXPECT_TRUE(b.isSet());
  EXPECT_FALSE(sleepUnlessAborted(b, 50.0));
  b.clear();
  EXPECT_TRUE(sleepUnlessAborted(a, 2.0));
}

// StopEpoch: the two interleavings of "STOP races a start" (cancel.hpp).
TEST(Cancel, StopEpochStopAfterTheStartSampledIt) {
  StopEpoch epoch;
  StopEpoch shared = epoch;                 // copies share the counter
  const uint64_t e = shared.now();          // the start samples BEFORE its checks
  EXPECT_TRUE(epoch.current(e));
  const uint64_t after = epoch.bump();      // STOP arrives while the start is being checked
  EXPECT_GT(after, e);
  EXPECT_FALSE(shared.current(e));          // -> the start must not move anything
}

TEST(Cancel, StopEpochStartAfterTheStopIsANewRequest) {
  StopEpoch epoch;
  epoch.bump();                             // STOP first
  const uint64_t e = epoch.now();           // then a new start
  EXPECT_TRUE(epoch.current(e));            // allowed
  EXPECT_GT(e, 0u);
}

TEST(Cancel, SteadyClockIsMonotonic) {
  const double a = steadyNowS();
  const double b = steadyNowS();
  EXPECT_GE(b, a);
}

TEST(ErrorCodes, ServerSideCodesExist) {
  EXPECT_STREQ(err::kBadRequest, "bad_request");
  EXPECT_STREQ(err::kLastEngineer, "last_engineer");
}

// "Add a code here AND in docs/API.md, never invent one locally": the table of
// docs/API.md 6.1 and common/error_codes.hpp name exactly the same codes.
TEST(ErrorCodes, HeaderAndApiDocAgree) {
  const auto slurp = [](const std::string& path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
  };
  const std::string header = slurp(std::string(RMC_SOURCE_DIR) + "/include/robot_mitsu_core/common/error_codes.hpp");
  const std::string doc = slurp(std::string(RMC_SOURCE_DIR) + "/docs/API.md");
  ASSERT_FALSE(header.empty());
  ASSERT_FALSE(doc.empty());
  std::set<std::string> in_header, in_doc;
  const std::regex constant("inline constexpr const char\\* k[A-Za-z0-9]+ = \"([a-z_]+)\";");
  for (auto it = std::sregex_iterator(header.begin(), header.end(), constant); it != std::sregex_iterator(); ++it)
    in_header.insert((*it)[1]);
  const size_t from = doc.find("### 6.1 `error.code`");
  const size_t to = doc.find("### 6.2", from);
  ASSERT_NE(from, std::string::npos);
  const std::string table = doc.substr(from, to - from);
  const std::regex row("(^|\\n)\\| `([a-z_]+)` \\|");
  for (auto it = std::sregex_iterator(table.begin(), table.end(), row); it != std::sregex_iterator(); ++it)
    in_doc.insert((*it)[2]);
  EXPECT_GT(in_doc.size(), 30u);
  for (const auto& code : in_header) EXPECT_TRUE(in_doc.count(code)) << "in error_codes.hpp but not in API.md 6.1: " << code;
  for (const auto& code : in_doc) EXPECT_TRUE(in_header.count(code)) << "in API.md 6.1 but not in error_codes.hpp: " << code;
}

TEST(Units, Conversions) {
  EXPECT_NEAR(radToDeg(kPi), 180.0, 1e-12);
  EXPECT_NEAR(mToMm(0.25), 250.0, 1e-12);
  const Joints6 d = radToDeg(Joints6{kPi, 0, 0, 0, 0, -kPi / 2});
  EXPECT_NEAR(d[5], -90.0, 1e-12);
}
