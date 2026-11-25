// Skeleton test of the motion module. The motion implementer adds real tests
// next to this file (fakes of plc::Plc / Planner / PoseSource live in
// test/motion/) and may delete it.
#include <gtest/gtest.h>

#include "robot_mitsu_core/motion/job_runner.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/joint_state_publisher.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/moveit_client.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"
#include "robot_mitsu_core/motion/pivot_calibration.hpp"
#include "robot_mitsu_core/motion/tcp_pose_provider.hpp"

using namespace rmc::motion;

TEST(MotionSkeleton, AxisNames) {
  EXPECT_STREQ(cartAxisName(CartAxis::Rz), "rz");
  ASSERT_TRUE(cartAxisFromName("ry").has_value());
  EXPECT_TRUE(isRotation(*cartAxisFromName("ry")));
  EXPECT_FALSE(cartAxisFromName("w").has_value());
}

TEST(MotionSkeleton, ReferenceConstants) {
  EXPECT_DOUBLE_EQ(kCartStepM, 0.010);
  EXPECT_EQ(kMoveLPrefill, 12);
  EXPECT_EQ(kPlanRetries, 4);
  EXPECT_EQ(kJogKeepaliveTimeoutMs, 300);
  EXPECT_STREQ(pausePhaseName(PausePhase::Pausing), "pausing");
}
