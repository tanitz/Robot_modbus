// Tests of the header-only, COMPLETE parts of the motion contract and of the
// shared test helpers in test/support/ (architect-owned - the motion
// implementer adds further test files next to this one and leaves it alone).
#include <gtest/gtest.h>

#include "null_plc.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "toy_kinematics.hpp"

using namespace rmc;
using namespace rmc::motion;

namespace {
class GateWithFailure : public PauseGate {
 public:
  Status failure{Status::Ok()};
  StallOutcome next{StallOutcome::NotPaused};
  StallKind last_kind{StallKind::Local};
  void requestPause(const std::string& = "") override {}
  void requestResume() override {}
  void reset() override {}
  PauseView view() const override { return {}; }
  bool pauseRequested() const override { return false; }
  StallResult stall(StallKind kind, const AbortFlag&, const char*) override {
    last_kind = kind;
    StallResult r;
    r.outcome = next;
    r.stalled_s = 1.5;
    return r;
  }
  Status lastFailure() const override { return failure; }
};
}  // namespace

// motion::abortCause() - THE precedence of "why did it end".
TEST(AbortCause, PlainStop) {
  test::NullPlc plc;
  const MotionResult r = abortCause(plc, nullptr);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
  EXPECT_FALSE(plcFaulted(plc));
}

TEST(AbortCause, FaultBeatsStopWhicheverThreadSawItFirst) {
  test::NullPlc plc;
  plc.snap.flags.estop = true;
  plc.snap.alarm_code = 1234;
  MotionResult r = abortCause(plc, nullptr);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kEstop);
  EXPECT_EQ(r.message, "E-STOP active");
  plc.snap.flags.estop = false;
  r = abortCause(plc, nullptr);
  EXPECT_EQ(r.code, err::kAlarm);
  EXPECT_EQ(r.message, "PLC alarm 1234");
  plc.snap.alarm_code = 0;
  plc.snap.flags.hb_trip = true;
  r = abortCause(plc, nullptr);
  EXPECT_EQ(r.code, err::kWatchdog);
  EXPECT_EQ(r.message, "PLC watchdog tripped (heartbeat lost)");
  EXPECT_TRUE(plcFaulted(plc));
}

TEST(AbortCause, LinkLossBeatsEverything) {
  test::NullPlc plc;
  plc.snap.flags.estop = true;
  plc.snap.link = plc::LinkState::Lost;
  const MotionResult r = abortCause(plc, nullptr);
  EXPECT_EQ(r.code, err::kPlcLost);
  EXPECT_EQ(r.message, "PLC lost");
}

TEST(AbortCause, FailedPauseBeatsPlainStop) {
  test::NullPlc plc;
  GateWithFailure gate;
  gate.failure = Status::Error(err::kMotionFailed, "pause cancelled by the PLC (stop) - program stopped");
  MotionResult r = abortCause(plc, &gate);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "pause cancelled by the PLC (stop) - program stopped");
  plc.snap.flags.estop = true;  // ... but a PLC fault still comes first
  r = abortCause(plc, &gate);
  EXPECT_EQ(r.code, err::kEstop);
}

// PauseGate::ctStreamHook - Local before the arm, Hardware after it; a
// non-proceed stall sets the abort flag so that the stream quits.
TEST(PauseGate, CtStreamHook) {
  GateWithFailure gate;
  AbortFlag abort;
  auto hook = gate.ctStreamHook(abort);
  EXPECT_DOUBLE_EQ(hook(plc::CtPhase::Prefill, false), 1.5);
  EXPECT_EQ(gate.last_kind, StallKind::Local);
  hook(plc::CtPhase::Drip, true);
  EXPECT_EQ(gate.last_kind, StallKind::Hardware);
  EXPECT_FALSE(abort.isSet());
  gate.next = StallOutcome::Cancelled;
  hook(plc::CtPhase::Wait, true);
  EXPECT_TRUE(abort.isSet());
}

TEST(MotionContract, ConstantsAndOptions) {
  EXPECT_DOUBLE_EQ(kCartStepMaxM, 0.050);            // a tap never exceeds the largest step the UI offers
  EXPECT_NEAR(kCartStepMaxRad, 5.0 * kDegToRad, 1e-12);
  EXPECT_LT(kCartStepMaxM, kCartMaxDistM);
  JogOptions jog;
  EXPECT_EQ(jog.keepalive_timeout_ms, 300);
  EXPECT_EQ(jog.prefill, 6);
  LadderOptions ladder;
  EXPECT_STREQ(ladder.short_path_text, "straight line falls short of the target");
  EXPECT_EQ(ladder.prefill, 12);
  PlannerTimeouts t;
  EXPECT_EQ(t.cartesian_ms, 10000);
  JogStatus status;
  EXPECT_EQ(status.session, 0u);
}

// test/support/toy_kinematics.hpp
TEST(ToyKinematics, FkIkRoundTrip) {
  const Joints6 j{0.3, -0.2, 0.5, 0.1, -0.4, 1.0};
  const Joints6 back = test::toyIk(test::toyFk(j));
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(back[i], j[i], 1e-9) << i;
}

TEST(ToyKinematics, StraightLineIsAStraightJointLine) {
  test::ToyPlanner planner;
  const Joints6 start{0, 0, 0, 0, 0, 0};
  Pose target = test::toyFk(start);
  target.pos_m[0] += 0.05;  // 50 mm in x
  auto path = planner.computeCartesianPath(start, {target}, 0.010);
  ASSERT_TRUE(path.ok());
  ASSERT_EQ(path.value().points_rad.size(), 6u);  // start + 5 steps of 10 mm
  EXPECT_DOUBLE_EQ(path.value().fraction, 1.0);
  EXPECT_NEAR(path.value().points_rad.back()[0], 0.05 / test::kToyMPerRad, 1e-12);
  EXPECT_NEAR(path.value().points_rad[1][0], 0.01 / test::kToyMPerRad, 1e-12);
  planner.fail_next = 1;
  EXPECT_EQ(planner.computeCartesianPath(start, {target}, 0.010).code(), err::kPlanFailed);
  planner.fraction = 0.5;
  auto half = planner.computeCartesianPath(start, {target}, 0.010);
  ASSERT_TRUE(half.ok());
  EXPECT_LT(half.value().points_rad.size(), 6u);
  EXPECT_DOUBLE_EQ(half.value().fraction, 0.5);
}

TEST(ToyKinematics, PoseSourceFollowsThePlcActuals) {
  test::NullPlc plc;
  test::ToyPoseSource pose(plc);
  plc.snap.actual_model_deg = {10, 0, 0, 0, 0, 0};
  auto p = pose.tipPose();
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->pos_m[0], degToRad(10.0) * test::kToyMPerRad, 1e-12);
  plc.snap.link = plc::LinkState::Lost;
  EXPECT_FALSE(pose.tipPose().has_value());
}

TEST(NullPlc, DefaultsAreOnlineAndFaultFree) {
  test::NullPlc plc;
  EXPECT_TRUE(plc.online());
  EXPECT_TRUE(plc.startBlocked().ok());
  const auto ack = plc.waitCmdAck(plc.pointMove({0, 0, 0, 0, 0, 0}).value(), AbortFlag{});
  EXPECT_EQ(ack.outcome, plc::AckOutcome::Acked);
  EXPECT_FALSE(ack.dropped);
  EXPECT_FALSE(plc.isSimulator().value());
}
