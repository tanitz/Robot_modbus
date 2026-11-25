// moveJoints, runCtPath, verifiedTipPose, currentJointsRad against FakePlc /
// FakePlanner: every outcome, every failure / abort / pause path, and the
// guards of motion_jobs.hpp (limits on every waypoint, plan-start guard,
// start only from rest, withdraw of a request the ladder did not take, drop
// check after a pause).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <numeric>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlanner;
using rmc::test::FakePlc;
using rmc::test::FixedPose;
using rmc::test::Recorder;
using rmc::test::ScriptGate;
using rmc::test::ToyPoseSource;
using rmc::test::waitFor;

namespace {

const Joints6 kStartDeg{10, -20, 30, 5, 10, 15};

struct Rig {
  FakePlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  AbortFlag abort;
  Rig() { plc.setActual(kStartDeg); }
  MotionContext ctx(PauseGate* gate = nullptr) {
    return MotionContext{plc, planner, pose, abort, gate, rec.events(), rec.paths(), "3:L003", rec.phases()};
  }
};

/// A straight joint path of n points from a to b (radians), a first.
std::vector<Joints6> jointPath(const Joints6& a_deg, const Joints6& b_deg, int n) {
  std::vector<Joints6> pts;
  for (int i = 0; i < n; ++i) {
    Joints6 p{};
    for (size_t j = 0; j < 6; ++j) p[j] = degToRad(a_deg[j] + (b_deg[j] - a_deg[j]) * i / (n - 1));
    pts.push_back(p);
  }
  return pts;
}

plc::AckResult ack(plc::AckOutcome outcome, const char* code = "", const char* message = "") {
  plc::AckResult r;
  r.outcome = outcome;
  r.code = code;
  r.message = message;
  return r;
}

FakePlc::StreamFn streamReturning(plc::CtStreamOutcome outcome, const char* code, const char* message) {
  return [=](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
             const plc::CtStreamHooks&, const plc::CtStreamOptions&) {
    plc::CtStreamResult r;
    r.outcome = outcome;
    r.code = code;
    r.message = message;
    return r;
  };
}

double sum(const std::vector<double>& v) { return std::accumulate(v.begin(), v.end(), 0.0); }

}  // namespace

// ============================== currentJointsRad ==============================
TEST(CurrentJoints, FromTheSnapshotInRadians) {
  Rig rig;
  const auto j = currentJointsRad(rig.plc);
  ASSERT_TRUE(j.ok());
  for (size_t i = 0; i < 6; ++i) EXPECT_NEAR(j.value()[i], degToRad(kStartDeg[i]), 1e-12);
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.valid = false; });
  EXPECT_EQ(currentJointsRad(rig.plc).code(), err::kNoPose);
  rig.plc.setFlags([](plc::StatusSnapshot& s) {
    s.valid = true;
    s.link = plc::LinkState::Lost;
  });
  EXPECT_EQ(currentJointsRad(rig.plc).code(), err::kNoPose);
}

// ============================== verifiedTipPose ==============================
TEST(VerifiedTipPose, AcceptsTfThatAgreesWithFkOfThePlcJoints) {
  Rig rig;
  const auto p = verifiedTipPose(rig.plc, rig.planner, rig.pose);
  ASSERT_TRUE(p.ok()) << p.message();
  const Pose fk = test::toyFk(degToRad(kStartDeg));
  for (size_t i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(p.value().pos_m[i], fk.pos_m[i]);
  EXPECT_EQ(rig.planner.fk_calls, 1);
}

TEST(VerifiedTipPose, ReturnsTheTfPoseItselfWithinTheTolerance) {
  Rig rig;
  FixedPose tf;
  Pose near = test::toyFk(degToRad(kStartDeg));
  near.pos_m[0] += 0.0019;  // 1.9 mm < 2 mm
  near.q = quatMul(axisAngleToQuat({0, 0, 1}, degToRad(0.15)), near.q);  // 0.15 deg < 0.2 deg
  tf.set(near);
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf);
  ASSERT_TRUE(p.ok()) << p.message();
  EXPECT_DOUBLE_EQ(p.value().pos_m[0], near.pos_m[0]) << "the TF pose, bit-identical - not the FK pose";
  EXPECT_DOUBLE_EQ(p.value().q.z, near.q.z);
}

TEST(VerifiedTipPose, RefusesAForeignTfAfterTheRecheckWindow) {
  Rig rig;
  FixedPose tf;
  Pose off = test::toyFk(degToRad(kStartDeg));
  off.pos_m[1] += 0.005;  // somebody else publishes /joint_states or /tf
  tf.set(off);
  const double t0 = steadyNowS();
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf);
  const double took = steadyNowS() - t0;
  EXPECT_EQ(p.code(), err::kNoPose);
  EXPECT_EQ(p.message(), "tool pose (TF) disagrees with the PLC joints by 5.0 mm / 0.00 deg - is another node "
                         "publishing /joint_states or /tf?");
  EXPECT_GE(took, kPoseAgreeWaitMs / 1000.0 - 0.01);
  EXPECT_LT(took, kPoseAgreeWaitMs / 1000.0 + 0.3);
  EXPECT_GE(rig.planner.fk_calls, 5) << "re-read every 20 ms";
}

TEST(VerifiedTipPose, RefusesARotatedTf) {
  Rig rig;
  FixedPose tf;
  Pose off = test::toyFk(degToRad(kStartDeg));
  off.q = quatMul(axisAngleToQuat({1, 0, 0}, degToRad(0.5)), off.q);
  tf.set(off);
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf);
  EXPECT_EQ(p.code(), err::kNoPose);
  EXPECT_NE(p.message().find("0.0 mm / 0.50 deg"), std::string::npos) << p.message();
}

TEST(VerifiedTipPose, NoTfYet) {
  Rig rig;
  FixedPose tf;  // nullopt
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf);
  EXPECT_EQ(p.code(), err::kNoPose);
  EXPECT_EQ(p.message(), "no tool pose (TF) yet");
}

TEST(VerifiedTipPose, LaggingTfIsWaitedFor) {
  Rig rig;
  FixedPose tf;
  const Pose good = test::toyFk(degToRad(kStartDeg));
  Pose stale = good;
  stale.pos_m[2] -= 0.02;  // TF is still where the arm was 30 ms ago
  tf.setFn([=](int call) -> std::optional<Pose> { return call <= 4 ? stale : good; });
  const double t0 = steadyNowS();
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf);
  ASSERT_TRUE(p.ok()) << p.message();
  EXPECT_GE(steadyNowS() - t0, 0.07);
  EXPECT_EQ(rig.planner.fk_calls, 5);
}

TEST(VerifiedTipPose, ErrorsPassThrough) {
  Rig rig;
  rig.planner.is_ready = false;
  auto p = verifiedTipPose(rig.plc, rig.planner, rig.pose);
  EXPECT_EQ(p.code(), err::kPlannerUnavailable);  // teach needs move_group
  rig.planner.is_ready = true;
  rig.planner.fk_error = Status::Error(err::kTimeout, "compute_fk did not answer within 1000 ms");
  EXPECT_EQ(verifiedTipPose(rig.plc, rig.planner, rig.pose).code(), err::kTimeout);
  rig.planner.fk_error.reset();
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; });
  EXPECT_EQ(verifiedTipPose(rig.plc, rig.planner, rig.pose).code(), err::kNoPose);
}

TEST(VerifiedTipPose, AbortEndsTheWait) {
  Rig rig;
  FixedPose tf;  // never agrees
  AbortFlag abort;
  abort.set();
  const auto p = verifiedTipPose(rig.plc, rig.planner, tf, &abort);
  EXPECT_EQ(p.code(), err::kAborted);
  EXPECT_EQ(rig.planner.fk_calls, 0);
}

// ============================== moveJoints ==============================
TEST(MoveJoints, DoneAndTheOrderOfThePlcCalls) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const Joints6 target{20, -10, 40, 0, 20, 0};
  const MotionResult r = moveJoints(ctx, target, 40);
  EXPECT_EQ(r.outcome, MotionOutcome::Done) << r.message;
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(r.code, "");
  // stop latch -> gate -> point_move -> ack
  const int i_wait = rig.plc.indexOf("waitStopped");
  const int i_arm = rig.plc.indexOf("armPosition");
  const int i_move = rig.plc.indexOf("pointMove");
  const int i_ack = rig.plc.indexOf("waitCmdAck");
  ASSERT_GE(i_wait, 0);
  EXPECT_LT(i_wait, i_arm);
  EXPECT_LT(i_arm, i_move);
  EXPECT_LT(i_move, i_ack);
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 0);
  EXPECT_EQ(rig.plc.count("stop"), 0);
  EXPECT_EQ(rig.plc.count("safeStop"), 0);
  ASSERT_EQ(rig.plc.pointMoves().size(), 1u);
  EXPECT_EQ(rig.plc.pointMoves()[0], target);
  EXPECT_EQ(rig.plc.pointMoveSpeeds()[0], 40);
  EXPECT_LE(plc::maxJointDelta(rig.plc.actual(), target), kMoveJTolDeg);
  // the planned path: {current, target}, times {0, 0}, BEFORE anything was written
  const auto paths = rig.rec.pathList();
  ASSERT_EQ(paths.size(), 1u);
  EXPECT_EQ(paths[0].label, "3:L003");
  ASSERT_EQ(paths[0].points_deg.size(), 2u);
  EXPECT_EQ(paths[0].points_deg[0], kStartDeg);
  EXPECT_EQ(paths[0].points_deg[1], target);
  EXPECT_EQ(paths[0].times_s, (std::vector<double>{0.0, 0.0}));
  EXPECT_TRUE(rig.rec.eventList().empty()) << "moveJoints emits no pause / step events";
  ASSERT_FALSE(rig.rec.phaseList().empty());
  EXPECT_EQ(rig.rec.phaseList().front().phase, MotionPhase::Moving);
}

TEST(MoveJoints, ForceArmAndSpeedClamp) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  MoveJointsOptions opt;
  opt.force_arm = true;
  EXPECT_TRUE(moveJoints(ctx, {12, -20, 30, 5, 10, 15}, 250, opt).ok());
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 1);
  EXPECT_EQ(rig.plc.pointMoveSpeeds()[0], 100);
}

TEST(MoveJoints, TargetOutsideTheLimitsWritesNothing) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {10, -20, 151.0, 5, 10, 15}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kTargetLimit);
  EXPECT_EQ(r.message, "MOVEJ refused: J3 target 151.00 deg is above its limit 150.00 deg");
  EXPECT_TRUE(rig.plc.callLog().empty());
  EXPECT_TRUE(rig.rec.pathList().empty());

  const MotionResult nan = moveJoints(ctx, {10, std::nan(""), 30, 5, 10, 15}, 30);
  EXPECT_EQ(nan.code, err::kTargetLimit);
  EXPECT_TRUE(rig.plc.callLog().empty());
}

TEST(MoveJoints, StopLatchThatNeverClears) {
  Rig rig;
  rig.plc.wait_stopped_status = Status::Error(err::kStopping, "PLC is still stopping (stop latch active)");
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kStopping);
  EXPECT_EQ(r.message, "PLC still stopping (stop latch never cleared)");
  EXPECT_EQ(rig.plc.count("armPosition"), 0);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

TEST(MoveJoints, GateRefusedCarriesTheStartBlockedText) {
  Rig rig;
  rig.plc.arm_status =
      Status::Error(err::kPauseLatched, "PLC holds a paused move (D212.8) - press Resume, or STOP to cancel it");
  MotionContext ctx = rig.ctx();
  MoveJointsOptions opt;
  opt.what = "HOME";
  const MotionResult r = moveJoints(ctx, {0, 0, 0, 0, 0, 0}, 30, opt);
  EXPECT_EQ(r.code, err::kPauseLatched);
  EXPECT_EQ(r.message, "HOME refused: PLC holds a paused move (D212.8) - press Resume, or STOP to cancel it");
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

TEST(MoveJoints, PointMoveWriteFailed) {
  Rig rig;
  rig.plc.point_move_status = Status::Error(err::kPlcIo, "");
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.code, err::kPlcIo);
  EXPECT_EQ(r.message, "MOVEJ refused: point_move write failed");
  EXPECT_EQ(rig.plc.count("waitCmdAck"), 0);
}

TEST(MoveJoints, AckRejectedByTheLadderCode7And8) {
  for (const char* why : {"PLC refused the move: target outside the joint limits (Last_Reject 7)",
                          "PLC refused the move: gate closed (manual mode off, module not ready, forced stop or "
                          "servo OFF) (Last_Reject 8)"}) {
    Rig rig;
    rig.plc.acks.push_back(ack(plc::AckOutcome::Rejected, err::kPlcRejected, why));
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
    EXPECT_EQ(r.outcome, MotionOutcome::Failed);
    EXPECT_EQ(r.code, err::kPlcRejected);
    EXPECT_EQ(r.message, std::string("MOVEJ refused: ") + why);
    // the ladder cleared D124.1 itself: nothing is queued, no STOP needed
    EXPECT_EQ(rig.plc.count("stop"), 0);
  }
}

TEST(MoveJoints, AckTimeoutWithdrawsTheQueuedRequest) {
  Rig rig;
  rig.plc.acks.push_back(ack(plc::AckOutcome::Timeout, err::kPlcTimeout, "no Cmd_Ack"));
  MotionContext ctx = rig.ctx();
  MoveJointsOptions opt;
  opt.what = "Go to";
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30, opt);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlcTimeout);
  EXPECT_EQ(r.message, "Go to refused by PLC (check servo/mode)");
  // the ladder keeps an unacknowledged Cmd_Seq + D124.1 queued and would start
  // it at the next Servo ON (OPEN_ISSUES P2.5): STOP withdraws it
  EXPECT_EQ(rig.plc.count("stop"), 1);
  EXPECT_GT(rig.plc.indexOf("stop"), rig.plc.indexOf("waitCmdAck"));
}

TEST(MoveJoints, WithdrawFailureIsReported) {
  Rig rig;
  rig.plc.acks.push_back(ack(plc::AckOutcome::Timeout));
  rig.plc.stop_status = Status::Error(err::kPlcIo, "write failed");
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.code, err::kPlcTimeout);
  ASSERT_EQ(rig.rec.countCode("stop_failed"), 1);
  EXPECT_EQ(rig.rec.eventList()[0].level, Level::Error);
}

TEST(MoveJoints, AckedButDroppedIsARefusalWithTheLadderReason) {
  Rig rig;
  plc::AckResult a = ack(plc::AckOutcome::Acked, err::kStopping, "PLC is still stopping (stop latch active) - retry");
  a.dropped = true;
  a.flags_at_ack.stopping = true;
  rig.plc.acks.push_back(a);
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kStopping);
  EXPECT_EQ(r.message, "MOVEJ refused: PLC is still stopping (stop latch active) - retry");
}

TEST(MoveJoints, AckLostIsPlcLostNeverStopped) {
  Rig rig;
  rig.plc.acks.push_back(ack(plc::AckOutcome::Lost, err::kPlcLost, "link lost"));
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlcLost);
  EXPECT_EQ(r.message, "PLC lost");
}

TEST(MoveJoints, AbortBeforeAnythingStartsNothing) {
  Rig rig;
  rig.abort.set();
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
  EXPECT_TRUE(rig.plc.callLog().empty());
  EXPECT_TRUE(rig.rec.pathList().empty());
}

TEST(MoveJoints, AbortWhileTheGateIsWritten) {
  Rig rig;
  rig.plc.on_arm = [&] { rig.abort.set(); };  // STOP lands during armPosition
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.message, "stopped");
}

TEST(MoveJoints, AbortMidMoveReturnsQuickly) {
  Rig rig;
  rig.plc.move_duration_s = 2.0;
  MotionContext ctx = rig.ctx();
  std::thread stopper([&] {
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    rig.abort.set();
  });
  const double t0 = steadyNowS();
  const MotionResult r = moveJoints(ctx, {40, -10, 40, 0, 20, 0}, 30);
  stopper.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.message, "stopped");
  EXPECT_LT(steadyNowS() - t0, 0.6);
  // the caller (STOP path) sends safeStop itself; the job writes nothing more
  EXPECT_EQ(rig.plc.count("stop"), 0);
}

TEST(MoveJoints, FaultMidMoveIsReportedAsTheFaultEvenWhenStopCameToo) {
  struct Case {
    std::function<void(plc::StatusSnapshot&)> set;
    const char* code;
    const char* text;
  };
  const Case cases[] = {
      {[](plc::StatusSnapshot& s) { s.flags.estop = true; }, err::kEstop, "E-STOP active"},
      {[](plc::StatusSnapshot& s) { s.alarm_code = 6500; }, err::kAlarm, "PLC alarm 6500"},
      {[](plc::StatusSnapshot& s) { s.flags.hb_trip = true; }, err::kWatchdog,
       "PLC watchdog tripped (heartbeat lost)"},
      {[](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; }, err::kPlcLost, "PLC lost"},
  };
  for (const Case& c : cases) {
    Rig rig;
    rig.plc.move_duration_s = 2.0;
    MotionContext ctx = rig.ctx();
    std::thread fault([&] {
      waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      rig.plc.setFlags(c.set);
      rig.abort.set();  // the main loop sets the abort flag on FAULT entry
    });
    const MotionResult r = moveJoints(ctx, {40, -10, 40, 0, 20, 0}, 30);
    fault.join();
    EXPECT_EQ(r.outcome, MotionOutcome::Failed) << c.code;
    EXPECT_EQ(r.code, c.code);
    EXPECT_EQ(r.message, c.text);
  }
}

TEST(MoveJoints, MotionTimeoutWithdrawsAndFails) {
  Rig rig;
  rig.plc.moves_run = false;  // acknowledged, and nothing moves (P2.4)
  MotionContext ctx = rig.ctx();
  MoveJointsOptions opt;
  opt.timeout_s = 0.25;
  const double t0 = steadyNowS();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30, opt);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_EQ(r.message, "MOVEJ timeout");
  EXPECT_GE(steadyNowS() - t0, 0.25);
  EXPECT_EQ(rig.plc.count("stop"), 1);
}

TEST(MoveJoints, StartsOnlyFromRest) {
  Rig rig;
  rig.plc.setDrift(3.0);  // an axis is still finishing the previous motion
  std::thread settle([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    rig.plc.setDrift(0.0);
  });
  MotionContext ctx = rig.ctx();
  const double t0 = steadyNowS();
  // the fake's drift is frozen into actual_ when it stops
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  settle.join();
  EXPECT_TRUE(r.ok()) << r.message;
  EXPECT_GE(steadyNowS() - t0, 0.3) << "armPosition must not be sent while an axis still moves";
}

TEST(MoveJoints, StallPointsAreLocalBeforeTheStartAndHardwareInFlight) {
  Rig rig;
  ScriptGate gate;
  MotionContext ctx = rig.ctx(&gate);
  ASSERT_TRUE(moveJoints(ctx, {12, -20, 30, 5, 10, 15}, 30).ok());
  // Local stalls before anything moves, Hardware stalls while the move is in flight
  ASSERT_GE(gate.stalls.size(), 3u);
  EXPECT_EQ(gate.stalls.front().first, StallKind::Local);
  EXPECT_EQ(gate.stalls.back().first, StallKind::Hardware);
  EXPECT_EQ(gate.stalls.back().second, "MOVEJ");
  EXPECT_GE(gate.countKind(StallKind::Hardware), 1);
}

TEST(MoveJoints, PauseMidMoveHoldsTheAxesAndExtendsTheDeadline) {
  Rig rig;
  rig.plc.move_duration_s = 0.3;
  PauseCoordinator gate(rig.plc, rig.rec.events());
  MotionContext ctx = rig.ctx(&gate);
  MoveJointsOptions opt;
  opt.timeout_s = 0.6;  // shorter than move + pause: only the extension lets it finish
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().phase == PausePhase::Paused; });
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    gate.requestResume();
  });
  const double t0 = steadyNowS();
  const MotionResult r = moveJoints(ctx, {40, -10, 40, 0, 20, 0}, 30, opt);
  operator_.join();
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_GE(steadyNowS() - t0, 0.9);
  EXPECT_EQ(rig.plc.count("pauseRequest"), 1);
  EXPECT_EQ(rig.plc.count("resumeRequest"), 1);
  EXPECT_EQ(rig.plc.count("stop"), 0);
  EXPECT_EQ(rig.rec.codes(), (std::vector<std::string>{"pause", "resume"}));
}

TEST(MoveJoints, PauseCancelledByAStopEndsWithTheReferenceText) {
  Rig rig;
  rig.plc.move_duration_s = 1.0;
  PauseCoordinator gate(rig.plc);
  MotionContext ctx = rig.ctx(&gate);
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().hardware; });
    rig.plc.stop();  // e.g. the stop input of the cell: the ladder drops the pause
  });
  const MotionResult r = moveJoints(ctx, {40, -10, 40, 0, 20, 0}, 30);
  operator_.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "pause cancelled by the PLC (stop) - program stopped");
}

TEST(MoveJoints, NonProceedStallWithoutAFailureIsNotReportedAsStopped) {
  Rig rig;
  rig.plc.move_duration_s = 1.0;
  ScriptGate gate;
  gate.script.push_back({4, StallOutcome::Cancelled, 0.0, {}});
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveJoints(ctx, {40, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
}

// Drop check: Cmd_Ack came with the pause latch set and the ladder dropped the
// request. Nobody pauses on the PC side -> counted from the ack.
TEST(MoveJoints, DroppedBehindAPauseLatchIsDetected) {
  Rig rig;
  rig.plc.drop_when_latched = true;
  rig.plc.latchPauseNow();
  MotionContext ctx = rig.ctx();
  const double t0 = steadyNowS();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  const double took = steadyNowS() - t0;
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "MOVEJ: the PLC dropped the move while a pause was latched - not executed");
  EXPECT_GE(took, kMoveJDropCheckS);
  EXPECT_LT(took, kMoveJDropCheckS + 1.0);
  EXPECT_EQ(rig.plc.count("stop"), 1) << "the request is withdrawn";
}

// ... and with a pause in force: the drop is settled AFTER the pause is over,
// counted from the end of that stall.
TEST(MoveJoints, DropIsSettledAfterThePauseIsResumed) {
  Rig rig;
  rig.plc.drop_when_latched = true;
  rig.plc.latchPauseNow();  // the ladder latched a pause a scan before it saw the request
  PauseCoordinator gate(rig.plc);
  MotionContext ctx = rig.ctx(&gate);
  std::atomic<double> resumed_at{0.0};
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().phase == PausePhase::Paused && gate.view().hardware; });
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));  // paused for most of the drop window
    resumed_at = steadyNowS();
    gate.requestResume();
  });
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  const double ended = steadyNowS();
  operator_.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "MOVEJ: the PLC dropped the move while a pause was latched - not executed");
  EXPECT_EQ(rig.plc.count("resumeRequest"), 1);
  EXPECT_GE(ended - resumed_at.load(), kMoveJDropCheckS - 0.05) << "the window starts when the pause is over";
  EXPECT_EQ(rig.plc.count("stop"), 1);
}

TEST(MoveJoints, TriggeredThenPausedIsNotADrop) {
  Rig rig;
  rig.plc.move_duration_s = 0.4;
  // the ack read already shows the latch, but the move WAS triggered
  plc::AckResult a = ack(plc::AckOutcome::Acked);
  a.flags_at_ack.pause_latched = true;
  rig.plc.acks.push_back(a);
  PauseCoordinator gate(rig.plc);
  MotionContext ctx = rig.ctx(&gate);
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().phase == PausePhase::Paused; });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    gate.requestResume();
  });
  const MotionResult r = moveJoints(ctx, {30, -10, 40, 0, 20, 0}, 30);
  operator_.join();
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.plc.count("stop"), 0);
}

// ============================== runCtPath ==============================
TEST(RunCtPath, DoneJointPacedAndTheOrderOfThePlcCalls) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const Joints6 end{20, -15, 36, 5, 10, 15};
  const auto path = jointPath(kStartDeg, end, 6);
  CtPathOptions opt;
  opt.prefill = 12;
  const MotionResult r = runCtPath(ctx, path, Pacing::jointPct(30), opt);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;

  const int i_wait = rig.plc.indexOf("waitStopped");
  const int i_speed = rig.plc.indexOf("jogSpeed(30)");
  const int i_arm = rig.plc.indexOf("armPosition");
  const int i_stream = rig.plc.indexOf("ctStream");
  const int i_release = rig.plc.indexOf("ctOwner(0)");
  ASSERT_GE(i_wait, 0);
  ASSERT_GE(i_speed, 0) << "D112 = the block's pct";
  EXPECT_LT(i_wait, i_speed);
  EXPECT_LT(i_speed, i_arm);
  EXPECT_LT(i_arm, i_stream);
  EXPECT_LT(i_stream, i_release);
  EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1);
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 0);

  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  EXPECT_EQ(streams[0].options.prefill, 12);
  ASSERT_EQ(streams[0].waypoints.size(), 5u);  // the start is not a waypoint
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(streams[0].start[j], kStartDeg[j], 1e-9);
    EXPECT_NEAR(streams[0].waypoints.back()[j], end[j], 1e-9);
  }
  // pacing = plc::ctSegTimes: the bottleneck axis (J1, 2 deg per segment) at 30 % of the servo max
  const double expect_t = 2.0 / (0.30 * rig.plc.servoMaxDps());
  ASSERT_EQ(streams[0].times.size(), 5u);
  for (double t : streams[0].times) EXPECT_NEAR(t, expect_t, 1e-9);

  // the planned path went to the sink before anything was loaded
  const auto paths = rig.rec.pathList();
  ASSERT_EQ(paths.size(), 1u);
  EXPECT_EQ(paths[0].label, "3:L003");
  ASSERT_EQ(paths[0].points_deg.size(), 6u);
  ASSERT_EQ(paths[0].times_s.size(), 6u);
  EXPECT_DOUBLE_EQ(paths[0].times_s[0], 0.0);
  EXPECT_NEAR(paths[0].times_s[3], expect_t, 1e-9);
  EXPECT_NEAR(paths[0].points_deg[0][0], kStartDeg[0], 1e-9);
  EXPECT_TRUE(rig.rec.eventList().empty());
}

TEST(RunCtPath, CartesianPacingKeepsD112AtTheBlocksPeakSpeed) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const auto path = jointPath(kStartDeg, {14, -20, 30, 5, 10, 15}, 5);  // 1 deg per segment
  const MotionResult r = runCtPath(ctx, path, Pacing::cartesian(0.2));
  EXPECT_TRUE(r.ok()) << r.message;
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  for (double t : streams[0].times) EXPECT_NEAR(t, 0.2, 1e-12);
  EXPECT_EQ(streams[0].options.prefill, kCartJogPrefill);
  // peak = 1 deg / 0.2 s = 5 deg/s = 15 % of 33.33 deg/s
  EXPECT_EQ(rig.plc.count("jogSpeed(15)"), 1);

  // a segment that would over-speed a joint is stretched, D112 clamps at 100
  Rig fast;
  MotionContext fctx = fast.ctx();
  const auto quick = jointPath(kStartDeg, {50, -20, 30, 5, 10, 15}, 3);  // 20 deg per segment
  ASSERT_TRUE(runCtPath(fctx, quick, Pacing::cartesian(0.1)).ok());
  const auto fast_streams = fast.plc.streams();  // a copy: the range-for must not run over a temporary
  ASSERT_EQ(fast_streams.size(), 1u);
  for (double t : fast_streams[0].times) EXPECT_NEAR(t, 20.0 / fast.plc.servoMaxDps(), 1e-9);
  EXPECT_EQ(fast.plc.count("jogSpeed(100)"), 1);
}

TEST(RunCtPath, PlanStartGuardRefusesAPlanMadeForAnotherPose) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  Joints6 start = kStartDeg;
  start[1] += 0.6;  // J2 0.6 deg away from the servo
  const MotionResult r = runCtPath(ctx, jointPath(start, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "the plan starts at J2 = -19.40 deg but the servo is at -20.00 deg (more than 0.5 deg apart) "
                       "- plan again from the current position");
  // nothing is loaded, nothing is shown
  EXPECT_TRUE(rig.plc.callLog().empty());
  EXPECT_TRUE(rig.rec.pathList().empty());

  // 0.4 deg is inside the tolerance
  Rig ok;
  MotionContext octx = ok.ctx();
  Joints6 near = kStartDeg;
  near[1] += 0.4;
  EXPECT_TRUE(runCtPath(octx, jointPath(near, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30)).ok());
}

TEST(RunCtPath, PlanStartGuardIsCheckedAgainAfterTheRestWait) {
  Rig rig;
  rig.plc.setDrift(2.0);  // the arm keeps creeping: never at rest
  MotionContext ctx = rig.ctx();
  const double t0 = steadyNowS();
  const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
  const double took = steadyNowS() - t0;
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_NE(r.message.find("the plan starts at J1 = 10.00 deg but the servo is at"), std::string::npos) << r.message;
  // the rest wait is bounded by kSettleTimeoutS
  EXPECT_GE(took, kSettleTimeoutS - 0.1);
  EXPECT_LT(took, kSettleTimeoutS + 1.0);
  EXPECT_EQ(rig.plc.count("armPosition"), 0);
  EXPECT_EQ(rig.plc.count("ctStream"), 0);
}

TEST(RunCtPath, LimitsAreCheckedOnEveryWaypointBeforeAnythingIsLoaded) {
  Rig rig;
  rig.plc.setActual({10, 50, 30, 5, 10, 15});
  MotionContext ctx = rig.ctx();
  // J2 runs 50 -> 66 deg in 4 segments: waypoint 3 (62 deg) is the first past the 60 deg limit
  const MotionResult r =
      runCtPath(ctx, jointPath({10, 50, 30, 5, 10, 15}, {10, 66, 30, 5, 10, 15}, 5), Pacing::jointPct(30));
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kTargetLimit);
  EXPECT_EQ(r.message, "waypoint 3/4: J2 target 62.00 deg is above its limit 60.00 deg");
  EXPECT_TRUE(rig.plc.callLog().empty());
  EXPECT_TRUE(rig.rec.pathList().empty());

  auto nan_path = jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6);
  nan_path[2][4] = std::nan("");
  Rig rig2;
  MotionContext ctx2 = rig2.ctx();
  const MotionResult n = runCtPath(ctx2, nan_path, Pacing::jointPct(30));
  EXPECT_EQ(n.code, err::kTargetLimit);
  EXPECT_NE(n.message.find("waypoint 2/5: J5 target is not a finite number"), std::string::npos) << n.message;
  EXPECT_TRUE(rig2.plc.callLog().empty());

  Rig rig3;
  MotionContext ctx3 = rig3.ctx();
  EXPECT_EQ(runCtPath(ctx3, {degToRad(kStartDeg)}, Pacing::jointPct(30)).code, err::kPlanFailed);
}

TEST(RunCtPath, LongPathIsDownsampledWithEndpointAndTotalTimeKept) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const Joints6 end{40, -5, 50, 5, 10, 15};
  const auto path = jointPath(kStartDeg, end, 201);  // 200 waypoints > 98
  const MotionResult r = runCtPath(ctx, path, Pacing::jointPct(50));
  EXPECT_TRUE(r.ok()) << r.message;
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{"movel_downsample: 200 -> 98 waypoints"}));
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  EXPECT_EQ(streams[0].waypoints.size(), static_cast<size_t>(plc::reg::kCtMaxPoints));
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(streams[0].waypoints.back()[j], end[j], 1e-9);
  const double total = 30.0 / (0.5 * rig.plc.servoMaxDps());  // J1 travels 30 deg at 50 %
  EXPECT_NEAR(sum(streams[0].times), total, 1e-9);
  EXPECT_EQ(rig.rec.pathList()[0].points_deg.size(), 99u);
}

TEST(RunCtPath, StreamOutcomesAreMappedAndOwnershipIsAlwaysReleased) {
  struct Case {
    plc::CtStreamOutcome outcome;
    const char* stream_code;
    const char* stream_message;
    std::vector<std::string> gate_missing;
    MotionOutcome expect;
    const char* code;
    const char* message;
  };
  const Case cases[] = {
      {plc::CtStreamOutcome::Timeout, err::kMotionTimeout, "gap_deg=3.20", {}, MotionOutcome::Failed,
       err::kMotionTimeout, "servo never reached the target (CT timeout)"},
      {plc::CtStreamOutcome::Stopped, err::kPlcTimeout, "CT point 14/40: no Ct_Ack", {}, MotionOutcome::Failed,
       err::kMotionFailed, "CT block stopped (CT point 14/40: no Ct_Ack)"},
      {plc::CtStreamOutcome::Stopped, err::kMotionFailed, "", {}, MotionOutcome::Failed, err::kMotionFailed,
       "CT block stopped (point load failed)"},
      {plc::CtStreamOutcome::Refused, err::kPlcRejected, "Ct_Start_OK = 0 (Last_Reject 5)",
       {"Servo ON", "Manual Mode"}, MotionOutcome::Failed, err::kPlcRejected,
       "CT start refused (Ct_Start_OK = 0 (Last_Reject 5); Servo ON; Manual Mode)"},
      // a gate condition the reason already names is not repeated
      {plc::CtStreamOutcome::Refused, err::kStopping, "STOP latch active (still stopping) - no Ct_Ack",
       {"STOP latch active (still stopping)", "Servo ON"}, MotionOutcome::Failed, err::kStopping,
       "CT start refused (STOP latch active (still stopping) - no Ct_Ack; Servo ON)"},
      {plc::CtStreamOutcome::Refused, "", "", {}, MotionOutcome::Failed, err::kMotionFailed,
       "CT start refused (check servo/gate)"},
      {plc::CtStreamOutcome::Refused, err::kPlcLost, "link lost before the start", {}, MotionOutcome::Failed,
       err::kPlcLost, "PLC lost"},
      {plc::CtStreamOutcome::Stopped, err::kPlcLost, "link lost", {}, MotionOutcome::Failed, err::kPlcLost,
       "PLC lost"},
  };
  for (const Case& c : cases) {
    Rig rig;
    rig.plc.gate = plc::CtGate{c.gate_missing.empty(), c.gate_missing};
    rig.plc.stream_scripts.push_back(streamReturning(c.outcome, c.stream_code, c.stream_message));
    MotionContext ctx = rig.ctx();
    const MotionResult r =
        runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.outcome, c.expect) << c.message;
    EXPECT_EQ(r.code, c.code) << c.message;
    EXPECT_EQ(r.message, c.message);
    EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1) << "released whatever the outcome: " << c.message;
    EXPECT_GT(rig.plc.indexOf("ctOwner(0)"), rig.plc.indexOf("ctStream"));
  }
}

TEST(RunCtPath, StopAndFaultsWinOverTheStreamsOwnWord) {
  // STOP: the stream says Stopped / Refused / Timeout, the abort flag is set -> "stopped"
  for (plc::CtStreamOutcome o : {plc::CtStreamOutcome::Aborted, plc::CtStreamOutcome::Stopped,
                                 plc::CtStreamOutcome::Refused, plc::CtStreamOutcome::Timeout}) {
    Rig rig;
    rig.plc.stream_scripts.push_back([&, o](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&,
                                            const Joints6&, const plc::CtStreamHooks& hooks,
                                            const plc::CtStreamOptions&) {
      hooks.abort.set();
      plc::CtStreamResult r;
      r.outcome = o;
      r.message = "whatever";
      return r;
    });
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
    EXPECT_EQ(r.code, err::kAborted);
    EXPECT_EQ(r.message, "stopped");
    EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1);
  }
  // E-stop during the block: reported as the fault, also for a Timeout (never a retry)
  for (plc::CtStreamOutcome o : {plc::CtStreamOutcome::Refused, plc::CtStreamOutcome::Timeout,
                                 plc::CtStreamOutcome::Stopped, plc::CtStreamOutcome::Aborted}) {
    Rig rig;
    rig.plc.stream_scripts.push_back([&, o](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                            const Joints6&, const plc::CtStreamHooks&,
                                            const plc::CtStreamOptions&) {
      p.setFlags([](plc::StatusSnapshot& s) { s.flags.estop = true; });
      plc::CtStreamResult r;
      r.outcome = o;
      r.code = err::kEstop;
      r.message = "E-STOP active - release it, then request Servo ON again";
      return r;
    });
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.outcome, MotionOutcome::Failed);
    EXPECT_EQ(r.code, err::kEstop);
    EXPECT_EQ(r.message, "E-STOP active");
  }
}

TEST(RunCtPath, GateRefusalsStopBeforeTheStream) {
  {
    Rig rig;
    rig.plc.arm_status = Status::Error(err::kAlarm, "PLC alarm 6500 - Reset the alarm first");
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.code, err::kAlarm);
    EXPECT_EQ(r.message, "PLC alarm 6500 - Reset the alarm first");
    EXPECT_EQ(rig.plc.count("ctStream"), 0);
    EXPECT_EQ(rig.plc.count("ctOwner"), 0) << "CT was never used";
  }
  {
    Rig rig;
    rig.plc.jog_speed_status = Status::Error(err::kPlcIo, "D112 write failed");
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.code, err::kPlcIo);
    EXPECT_EQ(rig.plc.count("armPosition"), 0);
    EXPECT_EQ(rig.plc.count("ctStream"), 0);
  }
  {
    Rig rig;
    rig.plc.wait_stopped_status = Status::Error(err::kStopping, "PLC is still stopping (stop latch active)");
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.code, err::kStopping);
    EXPECT_EQ(r.message, "PLC still stopping (stop latch never cleared)");
    EXPECT_EQ(rig.plc.count("jogSpeed"), 0);
  }
  {
    Rig rig;
    rig.abort.set();
    MotionContext ctx = rig.ctx();
    const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
    EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
    EXPECT_TRUE(rig.plc.callLog().empty());
  }
}

TEST(RunCtPath, ForceArmResendsTheWholeGate) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  CtPathOptions opt;
  opt.force_arm = true;
  ASSERT_TRUE(runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30), opt).ok());
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 1);
}

TEST(RunCtPath, PauseHookIsLocalBeforeTheArmAndHardwareAfterIt) {
  Rig rig;
  ScriptGate gate;
  MotionContext ctx = rig.ctx(&gate);
  ASSERT_TRUE(runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30)).ok());
  bool prefill_local = false, prearm_local = false, wait_hardware = false, hardware_before_arm = false;
  for (const auto& s : gate.stalls) {
    if (s.second == "ct prefill" && s.first == StallKind::Local) prefill_local = true;
    if (s.second == "ct pre-arm" && s.first == StallKind::Local) prearm_local = true;
    if (s.second == "ct wait" && s.first == StallKind::Hardware) wait_hardware = true;
    if (s.first == StallKind::Hardware && s.second != "ct wait" && s.second != "ct drip") hardware_before_arm = true;
  }
  EXPECT_TRUE(prefill_local);
  EXPECT_TRUE(prearm_local);
  EXPECT_TRUE(wait_hardware);
  EXPECT_FALSE(hardware_before_arm) << "a pause bit before the arm would make the gate refuse the start";
}

TEST(RunCtPath, PauseAfterTheArmGoesThroughTheLadderAndTheBlockFinishes) {
  Rig rig;
  rig.plc.stream_duration_s = 0.3;
  PauseCoordinator gate(rig.plc, rig.rec.events());
  MotionContext ctx = rig.ctx(&gate);
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.snapshot().ct_active; });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().phase == PausePhase::Paused; });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    gate.requestResume();
  });
  const double t0 = steadyNowS();
  const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
  operator_.join();
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_GE(steadyNowS() - t0, 0.6);
  EXPECT_EQ(rig.plc.count("pauseRequest"), 1);
  EXPECT_EQ(rig.plc.count("resumeRequest"), 1);
  EXPECT_EQ(rig.rec.codes(), (std::vector<std::string>{"pause", "resume"}));
}

TEST(RunCtPath, PauseCancelledDuringTheBlockIsAFailureNotAStop) {
  Rig rig;
  rig.plc.stream_duration_s = 1.0;
  PauseCoordinator gate(rig.plc);
  MotionContext ctx = rig.ctx(&gate);
  std::thread operator_([&] {
    waitFor([&] { return rig.plc.snapshot().ct_active; });
    gate.requestPause("3:L003");
    waitFor([&] { return gate.view().hardware; });
    rig.plc.stop();
  });
  const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
  operator_.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "pause cancelled by the PLC (stop) - program stopped");
  EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1);
}

TEST(RunCtPath, PauseBeforeTheArmIsPurelyLocal) {
  Rig rig;
  PauseCoordinator gate(rig.plc);
  gate.requestPause("3:L003");  // paused before the job even starts
  MotionContext ctx = rig.ctx(&gate);
  std::thread operator_([&] {
    waitFor([&] { return gate.view().phase == PausePhase::Paused; });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    gate.requestResume();
  });
  const MotionResult r = runCtPath(ctx, jointPath(kStartDeg, {20, -15, 36, 5, 10, 15}, 6), Pacing::jointPct(30));
  operator_.join();
  EXPECT_TRUE(r.ok()) << r.message;
  EXPECT_EQ(rig.plc.count("pauseRequest"), 0);
  EXPECT_EQ(rig.plc.count("resumeRequest"), 0);
}
