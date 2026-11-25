// PlcDriver against the REAL simulator (robot_mitsu_plcsim, the independent
// reading of plc_v3_4.st). Every test starts its own simulator on --port 0.
// Skipped unless the environment variable ROBOT_MITSU_PLCSIM names the
// executable (docs/BUILD.md 2).
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <numeric>
#include <thread>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "test_rig.hpp"

using namespace rmc;
using namespace rmc::plc;
using namespace rmc::test;

namespace {

class SimDriver : public ::testing::Test {
 protected:
  void SetUp() override {
    if (simExecutable().empty()) GTEST_SKIP() << "ROBOT_MITSU_PLCSIM is not set - simulator tests skipped";
  }
  void TearDown() override {
    drv.setStatusListener({});  // a listener of the test body captures its locals (found by ASan)
    pump.reset();
    drv.disconnect();
    if (HasFailure() && sim) std::printf("---- simulator output ----\n%s\n", sim->output().c_str());
  }

  void start(std::vector<std::string> args = {}, std::vector<std::string> env = {}) {
    sim = std::make_unique<SimProcess>(std::move(args), std::move(env));
    ASSERT_TRUE(sim->ready()) << "simulator did not print its READY line";
    probe = std::make_unique<SimProbe>(sim->port());
    ASSERT_TRUE(probe->ok());
    drv.setEventSink(events.sink());
    pump = std::make_unique<AlivePump>(drv);
  }
  PlcConfig cfg() const {
    PlcConfig c;
    c.ip = "127.0.0.1";
    c.port = sim->port();
    c.reconnect_period_ms = 200;
    return c;
  }
  /// Connect and wait until the connect-time trip acknowledge is through.
  void connectReady() {
    const Status st = drv.connect(cfg());
    ASSERT_TRUE(st.ok()) << st.message;
    ASSERT_TRUE(waitFor([this] { return drv.startBlocked().ok(); }, 3000)) << drv.startBlocked().message;
  }
  void armed() {
    connectReady();
    const Status st = drv.armPosition();
    ASSERT_TRUE(st.ok()) << st.message;
  }
  Joints6 model() const { return drv.snapshot().actual_model_deg; }
  bool near(const Joints6& target, double tol) const { return maxJointDelta(model(), target) <= tol; }
  bool atRest(int ms = 60) {
    const Joints6 a = model();
    sleepMs(ms);
    return maxJointDelta(a, model()) < 1e-4;
  }
  /// A classic move to `target`, waited to its end.
  void moveTo(const Joints6& target, int pct = 100) {
    AbortFlag abort;
    ASSERT_TRUE(drv.waitStopped(abort).ok());
    const auto seq = drv.pointMove(target, pct);
    ASSERT_TRUE(seq.ok()) << seq.message();
    const AckResult ack = drv.waitCmdAck(seq.value(), abort);
    ASSERT_EQ(ack.outcome, AckOutcome::Acked) << ack.message;
    ASSERT_FALSE(ack.dropped) << ack.message;
    ASSERT_TRUE(waitFor([&] { return near(target, 0.02); }, 20000));
    ASSERT_TRUE(waitFor([&] { return atRest(30); }, 2000));
  }
  /// A straight joint-space line of n waypoints from `from` to `to`.
  static std::vector<Joints6> line(const Joints6& from, const Joints6& to, int n) {
    std::vector<Joints6> pts;
    for (int k = 1; k <= n; ++k) {
      Joints6 p{};
      for (size_t j = 0; j < 6; ++j) p[j] = from[j] + (to[j] - from[j]) * k / n;
      pts.push_back(p);
    }
    return pts;
  }

  std::unique_ptr<SimProcess> sim;
  std::unique_ptr<SimProbe> probe;
  EventLog events;
  PlcDriver drv;
  std::unique_ptr<AlivePump> pump;
};

}  // namespace

// ---------------------------------------------------------------------------
TEST_F(SimDriver, ConnectSeedsAndAcknowledgesThePowerUpTrip) {
  start();
  const Status st = drv.connect(cfg());
  ASSERT_TRUE(st.ok()) << st.message;
  EXPECT_EQ(drv.linkState(), LinkState::Online);
  StatusSnapshot s = drv.snapshot();
  EXPECT_TRUE(s.valid);
  EXPECT_TRUE(s.flags.proto34);
  EXPECT_FALSE(s.monitor_only);
  EXPECT_TRUE(s.flags.hb_trip) << "power-up: the ladder holds the watchdog trip until a PC acknowledges it";
  EXPECT_EQ(drv.startBlocked().code, err::kWatchdog);
  const auto is_sim = drv.isSimulator();
  ASSERT_TRUE(is_sim.ok());
  EXPECT_TRUE(is_sim.value());

  // the trip is acknowledged after six beats (OPEN_ISSUES A7): well within 2 s
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.hb_trip; }, 2000));
  EXPECT_GE(events.count("hb_trip_ack"), 1);
  EXPECT_TRUE(drv.snapshot().heartbeat_ok);
  AbortFlag abort;
  EXPECT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_TRUE(drv.startBlocked().ok()) << drv.startBlocked().message;
  EXPECT_TRUE(probe->internalBit(3)) << "M_HB_Alive";
  EXPECT_FALSE(probe->internalBit(4)) << "M_HB_Trip";
  // the heartbeat keeps changing
  const int32_t hb0 = probe->dint(122);
  sleepMs(200);
  EXPECT_NE(probe->dint(122), hb0);
  const IoStats io = drv.stats();
  EXPECT_GT(io.transactions, 10u);
  EXPECT_EQ(io.errors, 0u);
}

TEST_F(SimDriver, WithoutConnectAckTheTripStaysUntilReset) {
  start();
  PlcConfig c = cfg();
  c.ack_trip_on_connect = false;
  ASSERT_TRUE(drv.connect(c).ok());
  sleepMs(800);
  EXPECT_TRUE(drv.snapshot().flags.hb_trip);
  EXPECT_EQ(events.count("hb_trip_ack"), 0);
  EXPECT_EQ(drv.armPosition().code, err::kWatchdog);
  ASSERT_TRUE(drv.resetAlarm().ok());  // Reset is the operator's acknowledge
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.hb_trip; }, 1000));
}

TEST_F(SimDriver, ArmPositionOpensTheGate) {
  start();
  connectReady();
  EXPECT_FALSE(drv.snapshot().flags.servo_on);
  const Status st = drv.armPosition();
  ASSERT_TRUE(st.ok()) << st.message;
  const StatusSnapshot s = drv.snapshot();
  EXPECT_TRUE(s.flags.servo_on);
  EXPECT_TRUE(s.flags.manual_mode);
  EXPECT_EQ(s.d124_shadow & 0x0031, 0x0011);
  EXPECT_EQ(probe->reg(124) & 0x0031, 0x0011);
  EXPECT_TRUE(drv.ctArmReady().ok) << "every status bit of the CT arm gate is there";
  EXPECT_TRUE(drv.armPosition().ok());  // already armed: skipped
  // servo OFF forgets the armed mode, the next arm re-sends the gate
  ASSERT_TRUE(drv.servo(false).ok());
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.servo_on; }, 500));
  ASSERT_TRUE(drv.armPosition().ok());
  EXPECT_TRUE(drv.snapshot().flags.servo_on);
}

TEST_F(SimDriver, JointJogStartStopInTheModelDirection) {
  start();
  armed();
  ASSERT_TRUE(drv.jogSpeed(50).ok());
  EXPECT_EQ(probe->dint(112), 50);

  // J1 is not inverted: model '+' = wire '+'
  ASSERT_TRUE(drv.jogBit(0, +1, true).ok());
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().flags.jog_active; }, 500));
  EXPECT_TRUE(waitFor([&] { return model()[0] > 1.0; }, 3000));
  EXPECT_FALSE(drv.snapshot().goal_model_deg.has_value()) << "a joint jog has no goal";
  Status rel = drv.jogBit(0, +1, false);
  ASSERT_TRUE(rel.ok()) << rel.message;
  EXPECT_FALSE(drv.snapshot().flags.jog_active) << "the release is verified on D212.7 before it returns";
  EXPECT_TRUE(waitFor([&] { return atRest(); }, 2000));
  EXPECT_EQ(probe->reg(126), 0);

  // J2 IS inverted: model '+' must drive the wire '-' bit
  const double j2 = model()[1];
  ASSERT_TRUE(drv.jogBit(1, +1, true).ok());
  EXPECT_EQ(probe->reg(126), 1u << 3);
  EXPECT_TRUE(waitFor([&] { return model()[1] > j2 + 1.0; }, 3000));
  EXPECT_LT(drv.snapshot().actual_wire_deg[1], -1.0);
  ASSERT_TRUE(drv.jogStop().ok());
  EXPECT_TRUE(waitFor([&] { return atRest(); }, 2000));

  // a jog bit is refused while the stop latch holds, and a pause is refused on a jog
  ASSERT_TRUE(drv.jogBit(2, -1, true).ok());
  EXPECT_EQ(drv.pauseRequest().code, err::kBadState);
  ASSERT_TRUE(drv.safeStop().ok());
  EXPECT_EQ(drv.jogBit(2, -1, true).code, err::kStopping);
  EXPECT_EQ(drv.snapshot().d126_shadow, 0);
}

TEST_F(SimDriver, PointMoveReachesTheTarget) {
  start();
  armed();
  const Joints6 target{10.0, 5.0, -5.0, 3.0, -4.0, 6.0};
  AbortFlag abort;
  const auto seq = drv.pointMove(target, 100);
  ASSERT_TRUE(seq.ok()) << seq.message();
  const AckResult ack = drv.waitCmdAck(seq.value(), abort);
  ASSERT_EQ(ack.outcome, AckOutcome::Acked) << ack.message;
  EXPECT_FALSE(ack.dropped);
  EXPECT_TRUE(ack.code.empty());
  EXPECT_EQ(drv.snapshot().cmd_ack, seq.value());
  ASSERT_TRUE(drv.snapshot().goal_model_deg.has_value());
  EXPECT_NEAR((*drv.snapshot().goal_model_deg)[0], 10.0, 1e-9);
  ASSERT_TRUE(drv.lastTargetDeg().has_value());
  EXPECT_TRUE(waitFor([&] { return near(target, 0.01); }, 5000));
  EXPECT_FALSE(drv.snapshot().goal_model_deg.has_value()) << "the goal is cleared once it is reached";
  // inverted joints went the other way on the wire
  const Joints6 wire = drv.snapshot().actual_wire_deg;
  EXPECT_NEAR(wire[0], 10.0, 0.02);
  EXPECT_NEAR(wire[1], -5.0, 0.02);
  EXPECT_NEAR(wire[2], -5.0, 0.02);
  EXPECT_NEAR(wire[3], -3.0, 0.02);
  EXPECT_EQ(drv.pointMoveRejected().code, "");
  EXPECT_EQ(probe->reg(9007), 1) << "one classic start";

  // a second move gets a new sequence number
  const auto seq2 = drv.pointMove({0, 0, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq2.ok());
  EXPECT_EQ(seq2.value(), seq.value() + 1);
  EXPECT_EQ(drv.waitCmdAck(seq2.value(), abort).outcome, AckOutcome::Acked);
  EXPECT_TRUE(waitFor([&] { return near({0, 0, 0, 0, 0, 0}, 0.01); }, 5000));
}

TEST_F(SimDriver, CtStreamRunsABlockAndTheReleaseIsWaitedOut) {
  start();
  armed();
  const Joints6 start_pos = model();
  const Joints6 goal{12.0, 6.0, -8.0, 5.0, -6.0, 9.0};
  const auto pts = line(start_pos, goal, 30);
  const auto times = ctSegTimes(pts, start_pos, 60.0, drv.servoMaxDps());
  int started = 0;
  CtStreamHooks hooks;
  hooks.on_started = [&] { ++started; };
  CtStreamOptions opt;
  opt.prefill = 6;
  const CtStreamResult r = drv.ctStream(pts, times, start_pos, hooks, opt);
  ASSERT_EQ(r.outcome, CtStreamOutcome::Done) << r.code << " " << r.message;
  EXPECT_EQ(started, 1);
  EXPECT_TRUE(near(goal, 0.05)) << "done means AT the target";
  EXPECT_TRUE(atRest(40)) << "... and at rest";
  EXPECT_EQ(probe->reg(9008), 1) << "one accepted CT arm";
  EXPECT_TRUE(drv.snapshot().ct_owner);
  EXPECT_FALSE(drv.snapshot().goal_model_deg.has_value());
  EXPECT_GT(drv.snapshot().last_ack_ms, 0.0);

  // release: slot 2 is cleansed, then D124.6 falls and the ladder holds
  // [Cd.180] for 20 scans WITHOUT a status bit (P2.3 / A15)
  ASSERT_TRUE(drv.ctOwner(false).ok());
  EXPECT_FALSE(drv.snapshot().ct_owner);
  const Status blocked = drv.startBlocked();
  EXPECT_EQ(blocked.code, err::kStopping) << "release hold";
  EXPECT_EQ(drv.pointMove({0, 0, 0, 0, 0, 0}, 100).code(), err::kStopping);
  AbortFlag abort;
  const double t0 = steadyNowS();
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_LT(steadyNowS() - t0, 0.5);
  EXPECT_TRUE(drv.startBlocked().ok());

  // the classic move after a CT block runs (positioning data No.2 is clean)
  moveTo({1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
  EXPECT_EQ(probe->reg(9007), 1);
}

TEST_F(SimDriver, CtRunTrajectoryStartsAndCtDoneFollows) {
  start();
  armed();
  const Joints6 start_pos = model();
  const Joints6 goal{-6.0, 4.0, 5.0, 0.0, 3.0, -7.0};
  const auto pts = line(start_pos, goal, 12);
  const auto times = ctSegTimes(pts, start_pos, 80.0, drv.servoMaxDps());
  AbortFlag abort;
  EXPECT_TRUE(drv.ctDone()) << "no block pending";
  const auto final_wire = drv.ctRunTrajectory(pts, times, start_pos, abort);
  ASSERT_TRUE(final_wire.ok()) << final_wire.message();
  EXPECT_NEAR(final_wire.value()[1], -4.0, 1e-9) << "WIRE frame (J2 inverted)";
  EXPECT_FALSE(drv.ctDone());
  EXPECT_TRUE(drv.snapshot().ct_active);
  ASSERT_TRUE(drv.snapshot().goal_model_deg.has_value());
  EXPECT_TRUE(waitFor([&] { return drv.ctDone(); }, 5000));
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().ct_active; }, 500));
  EXPECT_TRUE(near(goal, 0.11));
  EXPECT_TRUE(drv.ctOwner(false).ok());
}

// A module that executes a zero-travel point in no time (simulator M16,
// OPEN_ISSUES PF5) lets an axis that rests run ahead of the drip feed into
// unloaded slots (axis error 1B24H). The block shaping of
// PlcConfig::ct_shape_zero_travel prevents it.
TEST_F(SimDriver, CtStreamWithRestingAxesRunsWithoutAxisError) {
  start();
  armed();
  const Joints6 s0 = model();
  std::vector<Joints6> pts;
  // J1 moves all the way; J2 moves, dwells in the middle, moves again; J3 moves
  // then rests to the end; J4-J6 never move
  for (int k = 1; k <= 40; ++k) {
    const double j2 = k <= 10 ? 0.25 * k : (k <= 25 ? 2.5 : 2.5 + 0.25 * (k - 25));
    pts.push_back({s0[0] + 0.3 * k, s0[1] + j2, s0[2] + 0.2 * std::min(k, 8), s0[3], s0[4], s0[5]});
  }
  const auto times = ctSegTimes(pts, s0, 40.0, drv.servoMaxDps());
  CtStreamHooks hooks;
  const CtStreamResult r = drv.ctStream(pts, times, s0, hooks, {});
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.code << " " << r.message;
  EXPECT_EQ(drv.snapshot().alarm_code, 0);
  EXPECT_EQ(sim->countLines("axis_error"), 0) << "no axis ran into an unloaded slot";
  EXPECT_TRUE(near(pts.back(), 0.05)) << "final target unchanged";
  EXPECT_TRUE(drv.ctOwner(false).ok());
}

TEST_F(SimDriver, CtStreamAbortStopsMidBlock) {
  start();
  armed();
  const Joints6 start_pos = model();
  const Joints6 goal{60.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  const auto pts = line(start_pos, goal, 60);
  const auto times = ctSegTimes(pts, start_pos, 30.0, drv.servoMaxDps());  // about 6 s
  CtStreamHooks hooks;
  std::atomic<bool> started{false};
  hooks.on_started = [&] { started.store(true); };
  std::thread stopper([&] {
    waitFor([&] { return started.load(); }, 5000);
    sleepMs(500);
    hooks.abort.set();               // the button was released ...
    (void)drv.stop();                // ... and the caller sends STOP itself
  });
  const CtStreamResult r = drv.ctStream(pts, times, start_pos, hooks, {});
  stopper.join();
  EXPECT_EQ(r.outcome, CtStreamOutcome::Aborted) << r.code << " " << r.message;
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_TRUE(waitFor([&] { return atRest(); }, 3000));
  EXPECT_GT(model()[0], 1.0);
  EXPECT_LT(model()[0], 40.0) << "stopped well before the end of the line";
  EXPECT_TRUE(drv.ctDone()) << "the pending CT target is forgotten";
  EXPECT_TRUE(drv.ctOwner(false).ok());
  AbortFlag abort;
  EXPECT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_TRUE(drv.startBlocked().ok()) << drv.startBlocked().message;

  // a stream whose abort flag is already set never writes a point
  const uint16_t arms = probe->reg(9008);
  const CtStreamResult r2 = drv.ctStream(pts, times, model(), hooks, {});
  EXPECT_EQ(r2.outcome, CtStreamOutcome::Aborted);
  EXPECT_EQ(probe->reg(9008), arms);
}

TEST_F(SimDriver, SafeStopLatchesAndWaitStoppedClears) {
  start();
  armed();
  const Joints6 target{80.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  AbortFlag abort;
  const auto seq = drv.pointMove(target, 30);
  ASSERT_TRUE(seq.ok());
  ASSERT_EQ(drv.waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  EXPECT_TRUE(waitFor([&] { return model()[0] > 2.0; }, 3000));
  const uint16_t trigs = probe->reg(9009);
  ASSERT_TRUE(drv.safeStop().ok());
  EXPECT_GE(events.count("safe_stop"), 1);
  EXPECT_EQ(drv.startBlocked().code, err::kStopping) << "at once, before the latch bit has even been read";
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().flags.stopping; }, 500));
  EXPECT_EQ(probe->reg(9009), trigs + 1);
  EXPECT_FALSE(drv.snapshot().goal_model_deg.has_value());
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_FALSE(drv.snapshot().flags.stopping);
  EXPECT_TRUE(drv.startBlocked().ok());
  EXPECT_TRUE(atRest());
  EXPECT_LT(model()[0], 40.0);
  // a start sent while the latch holds is dropped by the ladder: acked, dropped
  ASSERT_TRUE(drv.stop().ok());
  EXPECT_EQ(drv.pointMove(target, 30).code(), err::kStopping);
}

TEST_F(SimDriver, EStopBlocksAndNeedsANewServoOn) {
  start();
  armed();
  ASSERT_TRUE(probe->set(9100, 1));
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().flags.estop; }, 500));
  EXPECT_EQ(drv.startBlocked().code, err::kEstop);
  EXPECT_EQ(drv.armPosition().code, err::kEstop);
  EXPECT_EQ(drv.jogBit(0, 1, true).code, err::kEstop);
  EXPECT_EQ(drv.pointMove({1, 0, 0, 0, 0, 0}).code(), err::kEstop);
  EXPECT_EQ(drv.snapshot().d124_shadow & 0x0001, 0) << "the Servo ON shadow is dropped with the ladder's";
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.servo_on; }, 6000));
  EXPECT_FALSE(drv.ctArmReady().ok);
  // an output is still writable (the gripper must be releasable in FAULT, B15)
  EXPECT_TRUE(drv.writeOutput(3, true).ok());

  ASSERT_TRUE(probe->set(9100, 0));
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.estop; }, 500));
  AbortFlag abort;
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_FALSE(drv.snapshot().flags.servo_on) << "nothing restarts by itself";
  const Status st = drv.armPosition();
  ASSERT_TRUE(st.ok()) << st.message;
  EXPECT_TRUE(drv.snapshot().flags.servo_on);
}

TEST_F(SimDriver, AlarmBlocksAndResetClears) {
  start();
  armed();
  ASSERT_TRUE(probe->setDint(9101, 0x1234));
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().alarm_code == 0x1234; }, 500));
  const Status b = drv.startBlocked();
  EXPECT_EQ(b.code, err::kAlarm);
  EXPECT_NE(b.message.find("4660"), std::string::npos) << b.message;
  EXPECT_EQ(drv.servo(true).code, err::kAlarm);
  EXPECT_EQ(drv.ctArm().code, err::kAlarm);
  ASSERT_TRUE(drv.resetAlarm().ok());
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().alarm_code == 0; }, 1000));
  EXPECT_EQ(drv.snapshot().d124_shadow & 0x0008, 0) << "Reset is a pulse: the shadow never keeps it";
  AbortFlag abort;
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  ASSERT_TRUE(drv.armPosition().ok());
  moveTo({2.0, 0, 0, 0, 0, 0});

  // a sticky alarm survives the reset
  ASSERT_TRUE(probe->set(9103, 1));
  ASSERT_TRUE(probe->setDint(9101, 77));
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().alarm_code == 77; }, 500));
  ASSERT_TRUE(drv.resetAlarm().ok());
  sleepMs(150);
  EXPECT_EQ(drv.snapshot().alarm_code, 77);
  EXPECT_EQ(drv.startBlocked().code, err::kAlarm);
}

TEST_F(SimDriver, FrozenMainLoopTripsTheWatchdogAndNothingRestarts) {
  start();
  armed();
  ASSERT_TRUE(drv.jogSpeed(20).ok());
  ASSERT_TRUE(drv.jogBit(0, +1, true).ok());
  EXPECT_TRUE(waitFor([&] { return model()[0] > 0.5; }, 3000));

  pump->set(false);  // the core's main loop hangs while a jog button is held
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return drv.snapshot().flags.hb_trip; }, 3000));
  const double trip_s = steadyNowS() - t0;
  // 400 ms (alive_stale_jog_ms) until the beat is withheld + 500 ms ladder limit
  EXPECT_GT(trip_s, 0.6);
  EXPECT_LT(trip_s, 1.4);
  EXPECT_GE(events.count("hb_withheld"), 1);
  EXPECT_FALSE(drv.snapshot().heartbeat_ok);
  EXPECT_TRUE(waitFor([&] { return atRest(); }, 2000)) << "the ladder stopped the jog";
  EXPECT_EQ(drv.snapshot().d126_shadow, 0) << "the jog shadow follows the ladder's cancel block";
  EXPECT_EQ(probe->reg(126), 0);
  EXPECT_EQ(drv.linkState(), LinkState::Online) << "the link itself is fine";

  pump->set(true);  // the main loop is back: beats resume, the trip stays latched
  EXPECT_TRUE(waitFor([&] { return drv.snapshot().heartbeat_ok; }, 500));
  sleepMs(700);
  EXPECT_TRUE(drv.snapshot().flags.hb_trip) << "no acknowledge outside connect()";
  EXPECT_EQ(drv.startBlocked().code, err::kWatchdog);
  EXPECT_EQ(drv.jogBit(0, +1, true).code, err::kWatchdog);
  ASSERT_TRUE(drv.resetAlarm().ok());
  EXPECT_TRUE(waitFor([&] { return !drv.snapshot().flags.hb_trip; }, 1000));
  AbortFlag abort;
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_TRUE(drv.snapshot().flags.servo_on) << "a watchdog trip leaves the servo on";
  EXPECT_TRUE(drv.startBlocked().ok()) << drv.startBlocked().message;
}

TEST_F(SimDriver, PauseAndResumeOnAClassicMove) {
  start();
  armed();
  const Joints6 target{40.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  AbortFlag abort;
  const auto seq = drv.pointMove(target, 30);
  ASSERT_TRUE(seq.ok());
  ASSERT_EQ(drv.waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  EXPECT_TRUE(waitFor([&] { return model()[0] > 3.0; }, 3000));

  ASSERT_TRUE(drv.pauseRequest().ok());
  EXPECT_EQ(drv.snapshot().d124_shadow & 0x0080, 0) << "the ladder consumes the request: the shadow does not keep it";
  EXPECT_TRUE(waitFor([&] { return drv.pauseState().latched; }, 500));
  EXPECT_TRUE(waitFor([&] { return drv.pauseState().ready; }, 2000));
  EXPECT_TRUE(atRest());
  const double paused_at = model()[0];
  EXPECT_LT(paused_at, 39.0);
  EXPECT_TRUE(drv.snapshot().goal_model_deg.has_value()) << "a pause keeps the goal";
  EXPECT_EQ(drv.startBlocked().code, err::kPauseLatched);
  EXPECT_EQ(drv.jogBit(1, 1, true).code, err::kPauseLatched);

  ASSERT_TRUE(drv.resumeRequest().ok());
  EXPECT_TRUE(waitFor([&] { return !drv.pauseState().latched; }, 500));
  EXPECT_EQ(drv.snapshot().d124_shadow & 0x0180, 0);
  EXPECT_TRUE(waitFor([&] { return near(target, 0.02); }, 8000)) << "the SAME move continues to its target";
  EXPECT_EQ(probe->reg(9023), 1) << "one [Cd.6] restart";
  EXPECT_EQ(probe->reg(9007), 1) << "no second start";

  // a pause with nothing moving is dropped by the ladder; STOP cancels a pause
  ASSERT_TRUE(waitFor([&] { return atRest(); }, 1000));
  ASSERT_TRUE(drv.pauseRequest().ok());
  sleepMs(300);
  EXPECT_FALSE(drv.pauseState().latched);
}

TEST_F(SimDriver, PauseAndResumeInsideACtBlock) {
  start();
  armed();
  const Joints6 start_pos = model();
  const Joints6 goal{30.0, 10.0, 0.0, 0.0, 0.0, 0.0};
  const auto pts = line(start_pos, goal, 40);
  const auto times = ctSegTimes(pts, start_pos, 30.0, drv.servoMaxDps());  // about 3 s
  std::atomic<bool> want_pause{false};
  std::atomic<int> hardware_pauses{0};
  std::atomic<int> local_stalls{0};
  CtStreamHooks hooks;
  // a minimal PauseGate: local stall before the arm, the hardware protocol after it
  hooks.pause_stall = [&](CtPhase, bool armed) -> double {
    if (!want_pause.load()) return 0.0;
    const double t = steadyNowS();
    if (!armed) {
      ++local_stalls;
      while (want_pause.load()) sleepMs(5);
      return steadyNowS() - t;
    }
    EXPECT_TRUE(drv.pauseRequest().ok());  // re-entrant [S] call from the hook
    EXPECT_TRUE(waitFor([&] { return drv.pauseState().latched; }, 1500));
    ++hardware_pauses;
    while (want_pause.load()) sleepMs(5);
    EXPECT_TRUE(waitFor([&] { return drv.pauseState().ready; }, 3000));
    EXPECT_TRUE(drv.resumeRequest().ok());
    EXPECT_TRUE(waitFor([&] { return !drv.pauseState().latched; }, 1000));
    return steadyNowS() - t;
  };
  std::atomic<bool> started{false};
  hooks.on_started = [&] { started.store(true); };
  CtStreamResult result;
  std::thread worker([&] { result = drv.ctStream(pts, times, start_pos, hooks, {}); });
  ASSERT_TRUE(waitFor([&] { return started.load(); }, 5000));
  sleepMs(600);
  want_pause.store(true);
  ASSERT_TRUE(waitFor([&] { return hardware_pauses.load() == 1; }, 3000));
  ASSERT_TRUE(waitFor([&] { return drv.pauseState().ready; }, 3000));
  const double frozen = model()[0];
  sleepMs(1200);  // longer than nothing: the stream's timeout clock is frozen too
  EXPECT_NEAR(model()[0], frozen, 1e-3);
  EXPECT_GT(frozen, 1.0);
  EXPECT_LT(frozen, 29.0);
  want_pause.store(false);
  worker.join();
  EXPECT_EQ(result.outcome, CtStreamOutcome::Done) << result.code << " " << result.message;
  EXPECT_TRUE(near(goal, 0.05));
  EXPECT_EQ(probe->reg(9023), 1) << "one restart";
  EXPECT_EQ(probe->reg(9008), 1) << "one arm";
  EXPECT_GE(events.count("ct_stream_resume"), 1);
  EXPECT_TRUE(drv.ctOwner(false).ok());
}

// Every Last_Reject code of plc_v3_4.st, as the driver reports it.
TEST_F(SimDriver, LastRejectCodesThroughTheDriver) {
  start();
  // J1 offset +10: a model target of 180 deg is inside the PC limits but 190
  // on the wire - outside the ladder's own range (code 7).
  PlcConfig c = cfg();
  c.offset_deg[0] = 10.0;
  ASSERT_TRUE(drv.connect(c).ok());
  ASSERT_TRUE(waitFor([&] { return drv.startBlocked().ok(); }, 3000));
  AbortFlag abort;
  const std::array<int, 6> cont{3, 3, 3, 3, 3, 3};
  const Joints6 slow{1, 1, 1, 1, 1, 1};

  // ---- 8: point_move behind a closed gate (servo OFF) -----------------------
  {
    const auto seq = drv.pointMove({-5, 0, 0, 0, 0, 0}, 50);
    ASSERT_TRUE(seq.ok()) << seq.message();
    const AckResult ack = drv.waitCmdAck(seq.value(), abort, 1500);
    if (ack.outcome == AckOutcome::Timeout) {
      // a simulator built from the ladder before code 8 existed keeps the request queued
      std::printf("[ NOTE ] this simulator does not implement Last_Reject 8 (request stayed queued)\n");
      EXPECT_EQ(probe->reg(124) & 0x0002, 0) << "the driver withdrew the queued Start request";
    } else {
      EXPECT_EQ(ack.outcome, AckOutcome::Rejected) << ack.message;
      EXPECT_EQ(ack.code, err::kPlcRejected);
      EXPECT_NE(ack.message.find("Last_Reject 8"), std::string::npos) << ack.message;
      EXPECT_EQ(drv.snapshot().last_reject, 8);
      EXPECT_GE(events.count("move_rejected"), 1);
    }
    EXPECT_EQ(drv.snapshot().d124_shadow & 0x0002, 0) << "a dead request is never re-asserted";
    EXPECT_NE(drv.snapshot().cmd_ack, seq.value()) << "Cmd_Ack is not advanced for a refused move";
    ASSERT_TRUE(drv.stop().ok());
    ASSERT_TRUE(drv.waitStopped(abort).ok());
  }
  ASSERT_TRUE(drv.armPosition().ok());
  EXPECT_FALSE(waitFor([&] { return std::fabs(model()[0] + 10.0) > 0.01; }, 300)) << "Servo ON did not start the refused move";

  // ---- 7: point_move target outside the ladder's wire range ------------------
  {
    const auto seq = drv.pointMove({180.0, 0, 0, 0, 0, 0}, 50);
    ASSERT_TRUE(seq.ok()) << seq.message();
    const AckResult ack = drv.waitCmdAck(seq.value(), abort);
    EXPECT_EQ(ack.outcome, AckOutcome::Rejected) << ack.message;
    EXPECT_NE(ack.message.find("Last_Reject 7"), std::string::npos) << ack.message;
    EXPECT_EQ(drv.pointMoveRejected().code, err::kPlcRejected);
    EXPECT_EQ(drv.snapshot().last_reject, 7);
    EXPECT_EQ(probe->reg(9007), 0) << "nothing started";
    // an accepted move clears the code
    moveTo({-8.0, 0, 0, 0, 0, 0});
    EXPECT_TRUE(drv.pointMoveRejected().ok());
    EXPECT_EQ(drv.snapshot().last_reject, 0);
  }

  // ---- 4: CT point outside the range (limits = false lets the PC send it) ----
  {
    const Status st = drv.ctPoint(5, cont, {180.0, 0, 0, 0, 0, 0}, slow, false);
    EXPECT_EQ(st.code, err::kPlcRejected) << st.message;
    EXPECT_NE(st.message.find("Last_Reject 4"), std::string::npos) << st.message;
    EXPECT_EQ(drv.snapshot().last_reject, 4);
    EXPECT_TRUE(drv.ctPoint(5, cont, {0, 0, 0, 0, 0, 0}, slow).ok());
    EXPECT_EQ(drv.snapshot().last_reject, 0);
  }

  // ---- 5: CT arm refused by the gate (no CT owner bit) ----------------------
  {
    ASSERT_TRUE(drv.waitStopped(abort).ok());
    const Status st = drv.ctArm();
    EXPECT_EQ(st.code, err::kPlcRejected) << st.message;
    EXPECT_NE(st.message.find("Last_Reject 5"), std::string::npos) << st.message;
    EXPECT_NE(st.message.find("CT owner"), std::string::npos) << st.message;
    EXPECT_EQ(probe->reg(9008), 0);
  }

  // ---- 1, 2, 3, 6: the PC never sends such a command (it refuses first) -----
  EXPECT_EQ(drv.ctPoint(0, cont, {0, 0, 0, 0, 0, 0}, slow).code, err::kBadArgs);
  EXPECT_EQ(drv.ctPoint(100, cont, {0, 0, 0, 0, 0, 0}, slow).code, err::kBadArgs);
  // ... so they are produced by a foreign client; the driver must show them
  // and must not take them for a refusal of its own point_move.
  struct Foreign {
    int32_t cmd, slot, pattern, speed, expect;
  };
  int32_t ct_seq = probe->dint(152);
  for (const Foreign f : {Foreign{1, 0, 3, 600, 1}, Foreign{1, 7, 1, 600, 2}, Foreign{1, 7, 3, 0, 3},
                          Foreign{9, 7, 3, 600, 6}}) {
    std::vector<uint16_t> w(30, 0);
    auto put = [&w](int address, int32_t v) {
      const auto e = encDint(v);
      w[static_cast<size_t>(address - 150)] = e[0];
      w[static_cast<size_t>(address - 150 + 1)] = e[1];
    };
    put(150, f.cmd);
    put(152, ++ct_seq);
    put(154, f.slot);
    for (int j = 0; j < 6; ++j) {
      put(156 + 2 * j, f.pattern);
      put(168 + 2 * j, f.speed);
    }
    ASSERT_TRUE(probe->setMany(150, w));
    ASSERT_TRUE(waitFor([&] { return probe->dint(180) == ct_seq; }, 500));
    EXPECT_EQ(probe->dint(184), f.expect);
    EXPECT_TRUE(drv.pointMoveRejected().ok()) << "code " << f.expect << " is not a point_move refusal";
    EXPECT_EQ(drv.snapshot().last_reject, f.expect);
    EXPECT_STRNE(reg::rejectText(f.expect), "unknown reason");
  }
}

TEST_F(SimDriver, MonitorOnlyWithAnOldLadder) {
  start({"--old-ladder"});
  const Status st = drv.connect(cfg());
  ASSERT_TRUE(st.ok()) << st.message;
  const StatusSnapshot s = drv.snapshot();
  EXPECT_TRUE(s.valid);
  EXPECT_FALSE(s.flags.proto34);
  EXPECT_TRUE(s.monitor_only);
  EXPECT_GE(events.count("monitor_only"), 1);
  EXPECT_EQ(drv.startBlocked().code, err::kMonitorOnly);
  // every write is refused ...
  EXPECT_EQ(drv.servo(true).code, err::kMonitorOnly);
  EXPECT_EQ(drv.servo(false).code, err::kMonitorOnly);
  EXPECT_EQ(drv.manualMode(true).code, err::kMonitorOnly);
  EXPECT_EQ(drv.armPosition().code, err::kMonitorOnly);
  EXPECT_EQ(drv.resetAlarm().code, err::kMonitorOnly);
  EXPECT_EQ(drv.jogSpeed(10).code, err::kMonitorOnly);
  EXPECT_EQ(drv.jogBit(0, 1, true).code, err::kMonitorOnly);
  EXPECT_EQ(drv.jogStop().code, err::kMonitorOnly);
  EXPECT_EQ(drv.pointMove({1, 0, 0, 0, 0, 0}).code(), err::kMonitorOnly);
  EXPECT_EQ(drv.ctOwner(true).code, err::kMonitorOnly);
  EXPECT_EQ(drv.ctPoint(1, {3, 3, 3, 3, 3, 3}, {0, 0, 0, 0, 0, 0}, {1, 1, 1, 1, 1, 1}).code, err::kMonitorOnly);
  EXPECT_EQ(drv.ctArm().code, err::kMonitorOnly);
  EXPECT_EQ(drv.cleanseSlot2().code, err::kMonitorOnly);
  EXPECT_EQ(drv.pauseRequest().code, err::kMonitorOnly);
  EXPECT_EQ(drv.resumeRequest().code, err::kMonitorOnly);
  EXPECT_EQ(drv.writeOutput(1, true).code, err::kMonitorOnly);
  EXPECT_EQ(drv.mirrorVariable(0, 5).code, err::kMonitorOnly);
  EXPECT_EQ(drv.mirrorVariables({}).code, err::kMonitorOnly);
  CtStreamHooks hooks;
  EXPECT_EQ(drv.ctStream({{1, 0, 0, 0, 0, 0}}, {1.0}, {0, 0, 0, 0, 0, 0}, hooks).code, err::kMonitorOnly);
  // ... no heartbeat is written, nothing else either
  const auto d100 = probe->regs(100, 27);
  sleepMs(400);
  EXPECT_EQ(probe->regs(100, 27), d100) << "MONITOR-ONLY writes nothing (D100-D126 untouched)";
  EXPECT_FALSE(drv.snapshot().heartbeat_ok);
  EXPECT_EQ(events.count("hb_trip_ack"), 0);
  // ... reads work
  EXPECT_TRUE(drv.readStatus().ok());
  EXPECT_TRUE(drv.readIo().ok());
  EXPECT_TRUE(drv.readRegisters(200, 22).ok());
  const auto is_sim = drv.isSimulator();
  ASSERT_TRUE(is_sim.ok());
  EXPECT_TRUE(is_sim.value()) << "D9000 answers also with --old-ladder";
  // ... and a STOP is never refused
  const uint16_t trigs = probe->reg(9009);
  EXPECT_TRUE(drv.safeStop().ok());
  EXPECT_TRUE(waitFor([&] { return probe->reg(9009) == trigs + 1; }, 500));
}

TEST_F(SimDriver, PowerCycleReseedsAndDoesNotAcknowledgeByItself) {
  start();
  armed();
  moveTo({5.0, 0, 0, 0, 0, 0});
  moveTo({6.0, 0, 0, 0, 0, 0});
  EXPECT_EQ(drv.snapshot().cmd_ack, 2);
  EXPECT_NE(drv.snapshot().d124_shadow & 0x0011, 0);
  std::atomic<int> lost_seen{0};
  drv.setStatusListener([&](const StatusSnapshot& s) {
    if (s.link == LinkState::Lost) ++lost_seen;
  });

  ASSERT_TRUE(probe->set(9113, 1));  // PLC power cycle: connections closed, memory cleared
  ASSERT_TRUE(waitFor([&] { return lost_seen.load() > 0; }, 2000));
  EXPECT_GE(events.count("link_lost"), 1);
  ASSERT_TRUE(waitFor([&] { return drv.linkState() == LinkState::Online; }, 3000));
  EXPECT_EQ(events.count("link_reconnect"), 1);
  EXPECT_EQ(drv.stats().reconnects, 1u);
  probe->reconnect();

  StatusSnapshot s = drv.snapshot();
  EXPECT_TRUE(s.valid);
  EXPECT_EQ(s.d124_shadow, 0) << "re-seeded from the PLC's power-on D124, not carried over";
  EXPECT_NEAR(s.actual_model_deg[0], 6.0, 0.02) << "absolute encoders";
  sleepMs(1500);
  EXPECT_TRUE(drv.snapshot().flags.hb_trip) << "a background re-connect NEVER acknowledges the trip";
  EXPECT_EQ(drv.startBlocked().code, err::kWatchdog);
  EXPECT_FALSE(drv.snapshot().flags.servo_on) << "and never re-arms";

  // the operator's Reset, a new arm: the sequence counters start from the PLC's again
  ASSERT_TRUE(drv.resetAlarm().ok());
  ASSERT_TRUE(waitFor([&] { return drv.startBlocked().ok(); }, 2000)) << drv.startBlocked().message;
  ASSERT_TRUE(drv.armPosition().ok());
  AbortFlag abort;
  const auto seq = drv.pointMove({7.0, 0, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq.ok()) << seq.message();
  EXPECT_EQ(seq.value(), 1) << "Cmd_Seq re-seeded from the power-on value";
  EXPECT_EQ(drv.waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  EXPECT_TRUE(waitFor([&] { return near({7.0, 0, 0, 0, 0, 0}, 0.02); }, 3000));
  // and so does the CT sequence (a stale counter would read an old ack as the answer)
  EXPECT_TRUE(drv.ctPoint(3, {3, 3, 3, 3, 3, 3}, {7, 0, 0, 0, 0, 0}, {1, 1, 1, 1, 1, 1}).ok());
  EXPECT_EQ(probe->dint(152), 1);
}

TEST_F(SimDriver, ClosedConnectionIsLostAtOnceAndPendingCallsReturn) {
  start();
  armed();
  ASSERT_TRUE(probe->set(9112, 1));  // the simulator closes every client connection
  ASSERT_TRUE(waitFor([&] { return drv.linkState() != LinkState::Online; }, 1000));
  EXPECT_EQ(drv.startBlocked().code, err::kPlcLost);
  EXPECT_FALSE(drv.snapshot().valid);
  ASSERT_TRUE(waitFor([&] { return drv.linkState() == LinkState::Online; }, 3000));
  EXPECT_EQ(drv.snapshot().d124_shadow & 0x0011, 0x0011) << "the level bits the PLC still holds are seeded again";
  // A re-connect begins with a STOP (review 2026-11-19): whatever the PLC was
  // still executing for the old connection is stopped, also when the gap was
  // too short for the ladder watchdog.
  EXPECT_GE(events.count("link_stop"), 1);
  probe->reconnect();
  EXPECT_TRUE(waitFor([&] { return sim->countLines("trig=pc_stop") >= 2; }, 1000))
      << "the connect-time trip acknowledge and the STOP of the re-connect";
  // the heartbeat gap was short (< 500 ms): no trip, the cell is usable after an explicit arm
  if (!drv.snapshot().flags.hb_trip) {
    AbortFlag abort;
    ASSERT_TRUE(drv.waitStopped(abort).ok());
    ASSERT_TRUE(drv.armPosition().ok());
    moveTo({3.0, 0, 0, 0, 0, 0});
  }
}

// Review 2026-11-19: the link drops while a JOG bit is held and is back after
// 200 ms - before the ladder watchdog (500 ms) reacts. The driver forgot its
// D126 shadow with the link and the jog session ended, but the ladder still
// holds the bit and the heartbeat is alive again: without the STOP of the
// re-connect the axis would jog on with nobody holding a button.
TEST_F(SimDriver, ReconnectStopsAHeldJog) {
  start();
  armed();
  ASSERT_TRUE(drv.jogSpeed(20).ok());
  ASSERT_TRUE(drv.jogBit(0, +1, true).ok());
  ASSERT_TRUE(waitFor([&] { return model()[0] > 0.3; }, 3000));
  ASSERT_TRUE(probe->set(9112, 1));  // the simulator closes every client connection
  ASSERT_TRUE(waitFor([&] { return events.count("link_lost") >= 1; }, 1000));
  ASSERT_TRUE(waitFor([&] { return drv.linkState() == LinkState::Online; }, 3000));
  probe->reconnect();
  ASSERT_TRUE(probe->ok());
  EXPECT_GE(events.count("link_stop"), 1);
  EXPECT_EQ(probe->reg(126), 0) << "the JOG bit the old connection held is cleared";
  EXPECT_EQ(drv.snapshot().d126_shadow, 0);
  ASSERT_TRUE(waitFor([&] { return atRest(80); }, 3000)) << "the axis stops";
  const double j1 = model()[0];
  sleepMs(300);
  EXPECT_NEAR(model()[0], j1, 1e-3) << "and stays stopped";
  EXPECT_EQ(sim->countLines("alarm"), 0) << sim->output();
}

TEST_F(SimDriver, LostCtAckAndLostStartAreNotSuccess) {
  start();
  armed();
  const std::array<int, 6> cont{3, 3, 3, 3, 3, 3};
  // no Ct_Ack for a slot write: plc_timeout after the 1 s handshake time-out
  ASSERT_TRUE(probe->set(9105, 1));
  const double t0 = steadyNowS();
  const Status st = drv.ctPoint(4, cont, {1, 0, 0, 0, 0, 0}, {1, 1, 1, 1, 1, 1});
  EXPECT_EQ(st.code, err::kPlcTimeout) << st.message;
  EXPECT_NEAR(steadyNowS() - t0, 1.0, 0.15);
  EXPECT_TRUE(drv.ctPoint(4, cont, {1, 0, 0, 0, 0, 0}, {1, 1, 1, 1, 1, 1}).ok()) << "the next handshake is clean";

  // no Ct_Ack for the arm: the driver sends STOP (the block may be flowing unwatched)
  ASSERT_TRUE(drv.ctOwner(true).ok());
  ASSERT_TRUE(drv.ctPoint(1, {0, 0, 0, 0, 0, 0}, {2, 0, 0, 0, 0, 0}, {5, 1, 1, 1, 1, 1}).ok());
  const uint16_t trigs = probe->reg(9009);
  ASSERT_TRUE(probe->set(9105, 1));
  const Status arm = drv.ctArm();
  EXPECT_EQ(arm.code, err::kPlcTimeout) << arm.message;
  EXPECT_NE(arm.message.find("STOP sent"), std::string::npos);
  // the STOP write is confirmed; the ladder's scan takes it up to one scan later
  EXPECT_TRUE(waitFor([&] { return probe->reg(9009) == trigs + 1; }, 200)) << probe->reg(9009);
  ASSERT_TRUE(drv.ctOwner(false).ok());
  AbortFlag abort;
  ASSERT_TRUE(drv.waitStopped(abort).ok());

  // "Ct_Start_OK = 1 but nothing moves" (missed start pulse, P2.1 / P3): Timeout, never Done
  ASSERT_TRUE(probe->set(9109, 1));
  const Joints6 start_pos = model();
  Joints6 goal = start_pos;
  goal[0] += 4.0;
  const auto pts = line(start_pos, goal, 8);
  const auto times = ctSegTimes(pts, start_pos, 100.0, drv.servoMaxDps());
  CtStreamHooks hooks;
  CtStreamOptions opt;
  opt.timeout_extra_s = 0.6;
  const CtStreamResult r = drv.ctStream(pts, times, start_pos, hooks, opt);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Timeout) << r.message;
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_NEAR(r.gap_deg, 4.0, 0.05);
  EXPECT_NE(r.message.find("no axis moved"), std::string::npos) << r.message;
  EXPECT_TRUE(drv.ctOwner(false).ok());
}

TEST_F(SimDriver, ArmOnlyFromRest) {
  start();
  armed();
  AbortFlag abort;
  const auto seq = drv.pointMove({60.0, 0, 0, 0, 0, 0}, 20);  // slow, long: the axes are busy
  ASSERT_TRUE(seq.ok());
  ASSERT_EQ(drv.waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  ASSERT_TRUE(waitFor([&] { return model()[0] > 1.0; }, 3000));
  ASSERT_TRUE(drv.ctOwner(true).ok());
  const uint16_t arms = probe->reg(9008);
  const double t0 = steadyNowS();
  const Status st = drv.ctArm();
  EXPECT_EQ(st.code, err::kBusy) << st.message;
  EXPECT_GT(steadyNowS() - t0, 0.3) << "it waited (bounded) for rest first";
  EXPECT_EQ(probe->reg(9008), arms) << "no arm reached the ladder while an axis was BUSY (P2.1)";
  // ... and the classic move is refused while CT owns the axes / a jog bit is set (P2.5)
  EXPECT_EQ(drv.pointMove({0, 0, 0, 0, 0, 0}).code(), err::kBusy);
  ASSERT_TRUE(drv.ctStop().ok());
  ASSERT_TRUE(drv.waitStopped(abort).ok());
  EXPECT_TRUE(atRest());
}

TEST_F(SimDriver, DigitalIoVariablesAndMonitor) {
  start();
  connectReady();
  // inputs: X0 = E-stop (NC, ON = normal), X5 from the hook
  ASSERT_TRUE(probe->set(9107, 1u << 5));
  auto io = drv.readIo();
  ASSERT_TRUE(io.ok()) << io.message();
  EXPECT_TRUE(io.value().input(0));
  EXPECT_TRUE(io.value().input(5));
  EXPECT_FALSE(io.value().input(6));
  // outputs
  ASSERT_TRUE(drv.writeOutput(2, true).ok());
  ASSERT_TRUE(drv.writeOutput(15, true).ok());
  EXPECT_TRUE(drv.io().output(2)) << "the cached picture follows a write at once";
  io = drv.readIo();
  ASSERT_TRUE(io.ok());
  EXPECT_EQ(io.value().outputs, (1u << 2) | (1u << 15));
  ASSERT_TRUE(drv.writeOutput(2, false).ok());
  EXPECT_TRUE(waitFor([&] { return drv.io().valid && drv.io().outputs == (1u << 15); }, 500)) << "cyclic poll";
  EXPECT_EQ(drv.writeOutput(16, true).code, err::kBadArgs);
  EXPECT_EQ(drv.writeOutput(-1, true).code, err::kBadArgs);

  // variable mirror D1000+
  ASSERT_TRUE(drv.mirrorVariable(3, -2).ok());
  EXPECT_EQ(probe->reg(1003), 0xFFFE);
  EXPECT_EQ(drv.mirrorVariable(16, 1).code, err::kBadArgs);
  EXPECT_EQ(drv.mirrorVariable(0, 40000).code, err::kBadArgs);
  std::array<int, 16> vars{};
  for (int i = 0; i < 16; ++i) vars[static_cast<size_t>(i)] = 100 * i - 500;
  vars[15] = 99999;  // clamped
  ASSERT_TRUE(drv.mirrorVariables(vars).ok());
  const auto back = drv.readRegisters(1000, 16);
  ASSERT_TRUE(back.ok());
  EXPECT_EQ(static_cast<int16_t>(back.value()[0]), -500);
  EXPECT_EQ(static_cast<int16_t>(back.value()[7]), 200);
  EXPECT_EQ(static_cast<int16_t>(back.value()[15]), 32767);
  EXPECT_EQ(drv.readRegisters(100, 0).code(), err::kBadArgs);
  EXPECT_EQ(drv.readRegisters(100, 126).code(), err::kBadArgs);
  EXPECT_EQ(drv.readRegisters(9500, 1).code(), err::kPlcIo) << "a Modbus exception is an I/O error, the link stays up";
  EXPECT_TRUE(drv.online());

  // register monitor: nothing is polled until somebody asks
  EXPECT_FALSE(drv.monitor().valid);
  ASSERT_TRUE(waitFor([&] { return drv.monitor().valid; }, 1000));
  ASSERT_TRUE(drv.armPosition().ok());
  ASSERT_TRUE(waitFor([&] { return (drv.monitor().d100[24] & 0x0011) == 0x0011; }, 1000)) << "D124 in the monitor";
  const MonitorRegisters m = drv.monitor();
  EXPECT_LT(m.age_ms, 600.0);
  EXPECT_EQ(decDint(m.d200[12], m.d200[13]) & 0x4000, 0x4000) << "D212.E from the status read";
}

// ---------------------------------------------------------------------------
// Measurements (reported by the implementer; the asserts are loose sanity
// bounds, the numbers are printed).
namespace {
struct Summary {
  double mean{0}, sd{0}, p50{0}, p95{0}, p99{0}, max{0};
  size_t n{0};
};
Summary summarize(std::vector<double> v) {
  Summary s;
  s.n = v.size();
  if (v.empty()) return s;
  std::sort(v.begin(), v.end());
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  double q = 0.0;
  for (double x : v) q += (x - s.mean) * (x - s.mean);
  s.sd = std::sqrt(q / static_cast<double>(v.size()));
  auto pct = [&v](double p) { return v[std::min(v.size() - 1, static_cast<size_t>(p * static_cast<double>(v.size())))]; };
  s.p50 = pct(0.50);
  s.p95 = pct(0.95);
  s.p99 = pct(0.99);
  s.max = v.back();
  return s;
}
void print(const char* name, const Summary& s) {
  std::printf("[ MEASURE ] %-34s n=%zu mean=%.3f sd=%.3f p50=%.3f p95=%.3f p99=%.3f max=%.3f ms\n", name, s.n, s.mean,
              s.sd, s.p50, s.p95, s.p99, s.max);
}
}  // namespace

TEST_F(SimDriver, MeasureCtPointRoundTripAndStatusJitter) {
  start();
  std::mutex mu;
  std::vector<double> stamps;
  drv.setStatusListener([&](const StatusSnapshot& s) {
    if (s.link != LinkState::Online) return;
    std::lock_guard<std::mutex> lk(mu);
    stamps.push_back(s.stamp_s);
  });
  auto periods = [&] {
    std::lock_guard<std::mutex> lk(mu);
    std::vector<double> p;
    for (size_t i = 1; i < stamps.size(); ++i) p.push_back((stamps[i] - stamps[i - 1]) * 1000.0);
    stamps.clear();
    return p;
  };
  armed();

  // (1) idle status cycle, nominal 10 ms
  (void)periods();
  sleepMs(3000);
  const Summary idle = summarize(periods());
  print("status period idle (10 ms)", idle);
  EXPECT_NEAR(idle.mean, 10.0, 1.0);

  // (2) CT point round trip: 2 writes + poll(s) of D180-D185, per point
  const std::array<int, 6> cont{3, 3, 3, 3, 3, 3};
  std::vector<double> ack_ms, call_ms;
  for (int i = 0; i < 300; ++i) {
    const double t0 = steadyNowS();
    const Status st = drv.ctPoint(3 + i % 90, cont, {0.01 * i, 0, 0, 0, 0, 0}, {5, 5, 5, 5, 5, 5});
    ASSERT_TRUE(st.ok()) << st.message;
    call_ms.push_back((steadyNowS() - t0) * 1000.0);
    ack_ms.push_back(drv.snapshot().last_ack_ms);
  }
  print("CT point Ct_Seq->Ct_Ack", summarize(ack_ms));
  const Summary call = summarize(call_ms);
  print("CT point whole call (ctPoint)", call);
  const Summary busy = summarize(periods());
  print("status period during CT loads", busy);
  EXPECT_LT(call.mean, 12.0) << "one point = about one 4 ms scan of the simulator, not the reference's 40 ms";
  const IoStats io = drv.stats();
  std::printf("[ MEASURE ] IoStats: status_period_ms=%.2f status_rtt_ms=%.3f max_cycle_ms=%.2f transactions=%llu "
              "errors=%llu\n",
              io.status_period_ms, io.status_rtt_ms, io.max_cycle_ms, static_cast<unsigned long long>(io.transactions),
              static_cast<unsigned long long>(io.errors));
  EXPECT_EQ(io.errors, 0u);

  // (3) a whole streamed block: start latency = prefill + guard + arm
  const Joints6 start_pos = model();
  Joints6 goal = start_pos;
  goal[0] += 10.0;
  goal[2] += 5.0;
  const auto pts = line(start_pos, goal, 60);
  const auto times = ctSegTimes(pts, start_pos, 50.0, drv.servoMaxDps());
  double t_started = 0.0;
  CtStreamHooks hooks;
  hooks.on_started = [&] { t_started = steadyNowS(); };
  const double t0 = steadyNowS();
  const CtStreamResult r = drv.ctStream(pts, times, start_pos, hooks, {});
  ASSERT_EQ(r.outcome, CtStreamOutcome::Done) << r.message;
  double plan = 0.0;
  for (double t : times) plan += t;
  std::printf("[ MEASURE ] CT stream 60 points: start latency (6 prefill + guard + arm) = %.1f ms, block %.2f s "
              "(plan %.2f s)\n",
              (t_started - t0) * 1000.0, r.elapsed_s, plan);
  EXPECT_TRUE(drv.ctOwner(false).ok());
}

// ---------------------------------------------------------------------------
// Final round, SAF-3: the simulator's freeze hook (D9106) stops the ladder
// scan while Modbus still answers - scan counter and heartbeat echo stall.
// The driver must not show that as a healthy link.
TEST_F(SimDriver, FrozenPlcScanIsLostStopsAndComesBack) {
  start();
  armed();
  ASSERT_TRUE(drv.jogSpeed(20).ok());
  ASSERT_TRUE(drv.jogBit(0, +1, true).ok());
  ASSERT_TRUE(waitFor([&] { return model()[0] > 0.5; }, 3000));
  const uint16_t stops_before = probe->reg(9009);

  ASSERT_TRUE(probe->set(9106, 1));  // freeze the scan
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return drv.linkState() == LinkState::Lost; }, 1500));
  const double took_s = steadyNowS() - t0;
  EXPECT_GT(took_s, 0.25);
  EXPECT_LT(took_s, 0.9);
  EXPECT_TRUE(drv.snapshot().scan_frozen);
  EXPECT_EQ(events.count("plc_frozen"), 1) << events.lastText("plc_frozen");
  EXPECT_EQ(drv.startBlocked().code, err::kPlcLost);
  EXPECT_EQ(probe->reg(126), 0) << "D126 := 0 left behind";
  EXPECT_NE(probe->reg(124) & 0x0004, 0) << "STOP request left behind for the first scan";

  sleepMs(600);  // reconnect_period_ms = 200: several attempts, all refused
  EXPECT_EQ(drv.linkState(), LinkState::Lost) << "a PLC that still does not scan is not online";
  EXPECT_EQ(events.count("link_reconnect"), 0);

  ASSERT_TRUE(probe->set(9106, 0));  // the scan runs again
  ASSERT_TRUE(waitFor([&] { return drv.linkState() == LinkState::Online && drv.snapshot().valid; }, 3000));
  EXPECT_FALSE(drv.snapshot().scan_frozen);
  EXPECT_GT(probe->reg(9009), stops_before) << "the ladder took the STOP in its first scans";
  EXPECT_TRUE(waitFor([&] { return atRest(); }, 3000)) << "the held jog does not go on";
  EXPECT_EQ(probe->reg(126), 0);
  EXPECT_EQ(drv.snapshot().d126_shadow, 0);
}
