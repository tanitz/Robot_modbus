// Final round, LAD-2: the BUSY recovery against robot_mitsu_plcsim in its
// "BUSY stays ON until abort" reading of the module (README "Model
// assumptions" M5, PLCSIM_CT_STOP_BUSY=until_abort): after a STOP inside a
// continuous-path block D212.D stays set although the stop latch released
// and the arm is at rest, and the driver's rest gate refuses every CT arm.
// The real PlcDriver is used (RMC_LOWER_REAL=ON; with the stubs the test is
// skipped), the motion side is the real BusyStuckWatch + clearStuckBusy().
// Skipped unless ROBOT_MITSU_PLCSIM names the simulator executable.
#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <thread>

#include "../plc/test_rig.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/busy_recovery.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "toy_kinematics.hpp"

using namespace rmc;
using namespace rmc::motion;
using namespace rmc::test;

namespace {

std::vector<Joints6> line(const Joints6& from, const Joints6& to, int n) {
  std::vector<Joints6> pts;
  for (int k = 1; k <= n; ++k) {
    Joints6 p{};
    for (size_t j = 0; j < 6; ++j) p[j] = from[j] + (to[j] - from[j]) * k / n;
    pts.push_back(p);
  }
  return pts;
}

class BusyRecoverySim : public ::testing::Test {
 protected:
  void SetUp() override {
    if (simExecutable().empty()) GTEST_SKIP() << "ROBOT_MITSU_PLCSIM is not set - simulator tests skipped";
  }
  void TearDown() override {
    pump.reset();
    drv.disconnect();
    if (HasFailure() && sim) std::printf("---- simulator output ----\n%s\n", sim->output().c_str());
  }
  /// false = the frozen plc stubs are linked (RMC_LOWER_REAL=OFF): skip.
  bool start(const std::string& ct_stop_busy) {
    sim = std::make_unique<SimProcess>(std::vector<std::string>{},
                                       std::vector<std::string>{"PLCSIM_CT_STOP_BUSY=" + ct_stop_busy});
    if (!sim->ready()) {
      ADD_FAILURE() << "simulator did not print its READY line";
      return false;
    }
    drv.setEventSink(events.sink());
    pump = std::make_unique<AlivePump>(drv);
    plc::PlcConfig c;
    c.ip = "127.0.0.1";
    c.port = sim->port();
    const Status st = drv.connect(c);
    if (!st.ok() && st.message.find("not implemented") != std::string::npos) return false;
    EXPECT_TRUE(st.ok()) << st.message;
    EXPECT_TRUE(waitFor([this] { return drv.startBlocked().ok(); }, 3000)) << drv.startBlocked().message;
    EXPECT_TRUE(drv.armPosition().ok());
    return st.ok();
  }
  /// A CT block on all six axes, stopped in the middle; returns at rest with
  /// the stop latch released and CT ownership given back.
  void stopInsideABlock() {
    const Joints6 from = drv.snapshot().actual_model_deg;
    const Joints6 goal{40, 20, 20, 20, 20, 20};
    const auto pts = line(from, goal, 40);
    const auto times = plc::ctSegTimes(pts, from, 30.0, drv.servoMaxDps());
    plc::CtStreamHooks hooks;
    std::atomic<bool> started{false};
    hooks.on_started = [&] { started.store(true); };
    std::thread stopper([&] {
      waitFor([&] { return started.load(); }, 5000);
      sleepMs(500);
      hooks.abort.set();
      (void)drv.safeStop();
    });
    const plc::CtStreamResult r = drv.ctStream(pts, times, from, hooks, {});
    stopper.join();
    ASSERT_EQ(r.outcome, plc::CtStreamOutcome::Aborted) << r.code << " " << r.message;
    ASSERT_TRUE(drv.ctOwner(false).ok());
    AbortFlag abort;
    ASSERT_TRUE(drv.waitStopped(abort).ok());
    ASSERT_TRUE(waitFor([&] {
      const Joints6 a = drv.snapshot().actual_model_deg;
      sleepMs(60);
      return plc::maxJointDelta(a, drv.snapshot().actual_model_deg) < 1e-4;
    }, 3000));
    ASSERT_TRUE(drv.startBlocked().ok()) << drv.startBlocked().message;
  }
  /// One short CT block from where the arm stands.
  plc::CtStreamResult shortBlock() {
    const Joints6 from = drv.snapshot().actual_model_deg;
    Joints6 goal = from;
    for (double& v : goal) v += 3.0;
    const auto pts = line(from, goal, 6);
    const auto times = plc::ctSegTimes(pts, from, 60.0, drv.servoMaxDps());
    plc::CtStreamHooks hooks;
    const plc::CtStreamResult r = drv.ctStream(pts, times, from, hooks, {});
    (void)drv.ctOwner(false);
    AbortFlag abort;
    (void)drv.waitStopped(abort);
    return r;
  }

  std::unique_ptr<SimProcess> sim;
  plc::PlcDriver drv;
  EventLog events;
  std::unique_ptr<AlivePump> pump;
  ToyPlanner planner;
};

}  // namespace

TEST_F(BusyRecoverySim, StuckBusyAfterAStopIsClearedByOneZeroTravelMove) {
  if (!start("until_abort")) GTEST_SKIP() << "the plc stubs are linked (RMC_LOWER_REAL=OFF)";
  stopInsideABlock();
  if (HasFatalFailure()) return;

  // ---- the defect: BUSY stays, and with it every CT start is refused ----
  sleepMs(300);
  plc::StatusSnapshot s = drv.snapshot();
  ASSERT_TRUE(s.flags.any_busy) << "this simulator reading keeps BUSY ON after a stop inside a table";
  ASSERT_FALSE(s.flags.stopping);
  EXPECT_GE(s.stop_count, 1u);
  const plc::CtStreamResult refused = shortBlock();
  EXPECT_EQ(refused.outcome, plc::CtStreamOutcome::Refused) << "no start while the ladder says BUSY";
  EXPECT_TRUE(drv.snapshot().flags.any_busy);

  // ---- the decision: only after 1.5 s of quiet behind the stop ----
  BusyStuckWatch watch;
  const double t0 = steadyNowS();
  bool start_seen = false;
  double start_after_stop_s = 0.0;
  while (steadyNowS() - t0 < 4.0) {
    s = drv.snapshot();
    const double now = steadyNowS();
    if (watch.update(s, now, true) == BusyStuckWatch::Action::Start) {
      start_seen = true;
      start_after_stop_s = now - s.last_stop_s;
      break;
    }
    sleepMs(10);
  }
  ASSERT_TRUE(start_seen) << "stop_count=" << s.stop_count << " busy=" << s.flags.any_busy;
  EXPECT_GE(start_after_stop_s, kBusyStuckAfterStopS);
  watch.attemptStarted();

  // ---- the recovery: ONE classic point_move, zero travel ----
  const Joints6 before = drv.snapshot().actual_model_deg;
  ToyPoseSource pose{drv};
  AbortFlag abort;
  std::vector<Event> motion_events;
  MotionContext ctx{drv, planner, pose, abort, nullptr, [&](const Event& e) { motion_events.push_back(e); },
                    nullptr, "busy_recovery", nullptr};
  SimProbe probe(sim->port());
  const uint16_t moves_before = probe.reg(9007);
  const MotionResult r = clearStuckBusy(ctx);
  ASSERT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(r.message, kBusyClearedText);
  EXPECT_EQ(probe.reg(9007), static_cast<uint16_t>(moves_before + 1)) << "exactly one point_move start";
  EXPECT_FALSE(drv.snapshot().flags.any_busy);
  EXPECT_EQ(probe.reg(9004), 0) << "no axis BUSY in the module";
  EXPECT_LT(plc::maxJointDelta(before, drv.snapshot().actual_model_deg), 0.002) << "zero travel";
  watch.attemptEnded(drv.snapshot(), steadyNowS(), true);
  EXPECT_EQ(watch.update(drv.snapshot(), steadyNowS(), true), BusyStuckWatch::Action::Cleared);
  EXPECT_FALSE(watch.stuck());

  // ---- and the cell works again ----
  AbortFlag a2;
  ASSERT_TRUE(drv.waitStopped(a2).ok());
  const plc::CtStreamResult again = shortBlock();
  EXPECT_EQ(again.outcome, plc::CtStreamOutcome::Done) << again.code << " " << again.message;
}

// The default reading of the simulator (BUSY drops when the stop signal
// goes): nothing to recover, and the watch never asks for it.
TEST_F(BusyRecoverySim, NoRecoveryWhenBusyDropsByItself) {
  if (!start("stop_signal")) GTEST_SKIP() << "the plc stubs are linked (RMC_LOWER_REAL=OFF)";
  stopInsideABlock();
  if (HasFatalFailure()) return;
  ASSERT_TRUE(waitFor([&] { return !drv.snapshot().flags.any_busy; }, 1000));
  BusyStuckWatch watch;
  const double t0 = steadyNowS();
  while (steadyNowS() - t0 < 2.2) {
    ASSERT_EQ(watch.update(drv.snapshot(), steadyNowS(), true), BusyStuckWatch::Action::None);
    sleepMs(20);
  }
  const plc::CtStreamResult ok = shortBlock();
  EXPECT_EQ(ok.outcome, plc::CtStreamOutcome::Done) << ok.code << " " << ok.message;
}
