// Integration round, I1: D212.D (any axis BUSY) takes part in START ONLY FROM
// REST when the ladder has the protocol marker; the position test stays the
// fallback without it.
#include <gtest/gtest.h>

#include "robot_mitsu_core/motion/motion_jobs.hpp"

using namespace rmc;
using namespace rmc::motion;

namespace {
plc::StatusSnapshot snap(const Joints6& p, bool proto34, bool busy) {
  plc::StatusSnapshot s;
  s.valid = true;
  s.actual_model_deg = p;
  s.flags.proto34 = proto34;
  s.flags.any_busy = busy;
  return s;
}
}  // namespace

TEST(IntegrationRestDetector, AnyBusyWithTheMarkerIsNeverRest) {
  RestDetector rest;
  const Joints6 p{10, -20, 30, 5, 10, 15};
  double t = 100.0;
  for (int i = 0; i < 50; ++i) {  // 2 s of perfectly still positions, BUSY set
    EXPECT_FALSE(rest.feed(snap(p, true, true), t)) << "reading " << i;
    t += 0.040;
  }
  // the bit drops: the positions were steady all along -> at rest at once
  EXPECT_TRUE(rest.feed(snap(p, true, false), t));
}

TEST(IntegrationRestDetector, WithoutTheMarkerTheBitIsIgnored) {
  RestDetector rest;
  const Joints6 p{10, -20, 30, 5, 10, 15};
  EXPECT_FALSE(rest.feed(snap(p, false, true), 100.000));
  EXPECT_TRUE(rest.feed(snap(p, false, true), 100.040)) << "positions decide without D212.E";
}

TEST(IntegrationRestDetector, MovingPositionsAreNotRestEvenWithoutBusy) {
  RestDetector rest;
  Joints6 p{10, -20, 30, 5, 10, 15};
  EXPECT_FALSE(rest.feed(snap(p, true, false), 100.000));
  p[0] += 0.5;
  EXPECT_FALSE(rest.feed(snap(p, true, false), 100.040)) << "the position test still applies";
  EXPECT_TRUE(rest.feed(snap(p, true, false), 100.080));
}
