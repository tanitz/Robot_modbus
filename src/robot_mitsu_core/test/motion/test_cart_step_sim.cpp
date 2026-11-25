// Final round (FW2): Cartesian TAP steps of every size the UI offers
// (0.1 / 1 / 10 / 50 mm, 0.1 / 1 / 5 deg), through the real JogController,
// the real PlcDriver and robot_mitsu_plcsim (toy kinematics instead of
// move_group: 1 rad of J1..J3 = 0.5 m, J4..J6 = roll / pitch / yaw). Each tap
// must report done - no "path too short", no CT timeout - and leave the tool
// on the commanded offset. What move_group itself does with such short lines
// is covered by ExactEnd.* (test_final_round.cpp) and, against the real
// move_group, by MoveItSmoke.ShortLinesAndRotationsEndOnTheirTarget.
// Skipped unless ROBOT_MITSU_PLCSIM names the simulator executable, and when
// the frozen plc stubs are linked (RMC_LOWER_REAL=OFF).
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>

#include "../plc/test_rig.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "toy_kinematics.hpp"

using namespace rmc;
using namespace rmc::motion;
using namespace rmc::test;

namespace {

void runEveryTapSize(double speed_mms) {
  if (simExecutable().empty()) GTEST_SKIP() << "ROBOT_MITSU_PLCSIM is not set - simulator tests skipped";
  SimProcess sim;
  ASSERT_TRUE(sim.ready());
  plc::PlcDriver drv;
  AlivePump pump(drv);
  EventLog plc_events;
  drv.setEventSink(plc_events.sink());
  plc::PlcConfig c;
  c.ip = "127.0.0.1";
  c.port = sim.port();
  const Status connected = drv.connect(c);
  if (!connected.ok() && connected.message.find("not implemented") != std::string::npos)
    GTEST_SKIP() << "the plc stubs are linked (RMC_LOWER_REAL=OFF)";
  ASSERT_TRUE(connected.ok()) << connected.message;
  ASSERT_TRUE(waitFor([&] { return drv.startBlocked().ok(); }, 3000)) << drv.startBlocked().message;
  ASSERT_TRUE(drv.armPosition().ok());

  ToyPlanner planner;
  ToyPoseSource pose{drv};
  StopEpoch epoch;
  JobRunner runner;
  std::mutex mu;
  std::vector<std::pair<bool, std::string>> dones;
  std::vector<Event> events;
  {
    JogController jog(JogDeps{drv, planner, pose, runner,
                              [&](const Event& e) {
                                std::lock_guard<std::mutex> lock(mu);
                                events.push_back(e);
                              },
                              {}, epoch, JogOptions{}, {}});
    jog.setDoneCallback([&](uint64_t, bool ok, const std::string& message) {
      std::lock_guard<std::mutex> lock(mu);
      dones.emplace_back(ok, message);
    });
    const auto tipNow = [&] { return toyFk(degToRad(drv.snapshot().actual_model_deg)); };
    const auto atRest = [&] {
      const Joints6 a = drv.snapshot().actual_model_deg;
      sleepMs(60);
      return plc::maxJointDelta(a, drv.snapshot().actual_model_deg) < 1e-5 && !drv.snapshot().flags.any_busy;
    };
    const auto tap = [&](CartAxis axis, int sign, double step, const char* what) {
      ASSERT_TRUE(waitFor(atRest, 3000)) << what;
      const Pose before = tipNow();
      size_t n0 = 0;
      {
        std::lock_guard<std::mutex> lock(mu);
        n0 = dones.size();
      }
      const Result<uint64_t> id = jog.startCartStep(axis, sign, Frame::World, step, speed_mms, epoch.now());
      ASSERT_TRUE(id.ok()) << what << ": " << id.message();
      ASSERT_TRUE(waitFor([&] {
        jog.tick(drv.snapshot());
        std::lock_guard<std::mutex> lock(mu);
        return dones.size() > n0;
      }, 20000)) << what << ": no jog_done";
      std::pair<bool, std::string> done;
      {
        std::lock_guard<std::mutex> lock(mu);
        done = dones.back();
      }
      EXPECT_TRUE(done.first) << what << " must report done, not: " << done.second;
      EXPECT_EQ(done.second.find("timeout"), std::string::npos) << what << ": " << done.second;
      EXPECT_EQ(done.second.find("too short"), std::string::npos) << what << ": " << done.second;
      ASSERT_TRUE(waitFor(atRest, 3000)) << what;
      const Pose after = tipNow();
      Vec3 moved{after.pos_m[0] - before.pos_m[0], after.pos_m[1] - before.pos_m[1], after.pos_m[2] - before.pos_m[2]};
      const double turned = rotationAngleBetween(quatToMat(before.q), quatToMat(after.q));
      if (isRotation(axis)) {
        EXPECT_NEAR(turned, step, degToRad(0.003)) << what << ": the commanded angle";
        EXPECT_LT(std::sqrt(moved[0] * moved[0] + moved[1] * moved[1] + moved[2] * moved[2]), 2e-5) << what;
      } else {
        const auto k = static_cast<size_t>(axis);
        EXPECT_NEAR(moved[k], sign * step, 1.5e-5) << what << ": the commanded offset (m)";
        for (size_t o = 0; o < 3; ++o) {
          if (o != k) {
            EXPECT_NEAR(moved[o], 0.0, 1.5e-5) << what << ": no drift on the other axes";
          }
        }
        EXPECT_LT(turned, degToRad(0.003)) << what << ": the orientation is kept";
      }
      std::printf("[tap] %-12s done: %s\n", what, done.second.c_str());
    };

    for (double mm : {0.1, 1.0, 10.0, 50.0}) {
      char what[48];
      std::snprintf(what, sizeof(what), "x+%g mm", mm);
      tap(CartAxis::X, +1, mm / 1000.0, what);
      if (::testing::Test::HasFatalFailure()) break;
      std::snprintf(what, sizeof(what), "z-%g mm", mm);
      tap(CartAxis::Z, -1, mm / 1000.0, what);
      if (::testing::Test::HasFatalFailure()) break;
      std::snprintf(what, sizeof(what), "y+%g mm", mm);
      tap(CartAxis::Y, +1, mm / 1000.0, what);
      if (::testing::Test::HasFatalFailure()) break;
    }
    if (!::testing::Test::HasFatalFailure()) {
      for (double deg : {0.1, 1.0, 5.0}) {
        char what[48];
        std::snprintf(what, sizeof(what), "rz+%g deg", deg);
        tap(CartAxis::Rz, +1, degToRad(deg), what);
        if (::testing::Test::HasFatalFailure()) break;
        std::snprintf(what, sizeof(what), "rx-%g deg", deg);
        tap(CartAxis::Rx, -1, degToRad(deg), what);
        if (::testing::Test::HasFatalFailure()) break;
      }
    }
    jog.abortAll();
  }
  if (::testing::Test::HasFailure()) {
    std::lock_guard<std::mutex> lock(mu);
    for (const Event& e : events)
      if (e.level != Level::Debug) std::printf("  event %s: %s\n", e.code.c_str(), e.text.c_str());
    for (const Event& e : plc_events.all())
      if (e.level != Level::Debug) std::printf("  plc %s: %s\n", e.code.c_str(), e.text.c_str());
    std::printf("---- simulator output ----\n%s\n", sim.output().c_str());
  }
  drv.disconnect();
}

}  // namespace

TEST(CartStepSim, EveryTapSizeEndsOnItsOffsetAndReportsDone) { runEveryTapSize(30.0); }

// The same at the UI's default 50 mm/s. It was disabled until the simulator
// defect FC-SIM was fixed (robot_mitsu_plcsim module.cpp: an axis whose
// travel is an exact multiple of speed x scan time - here the 0.001 deg
// dither of the resting axes, 0.05 deg/s x 4 ms x 5 - stayed ~1e-19 deg short
// of its point and BUSY for ever -> "CT timeout"). Needs a simulator built
// with that fix (plcsim test CtProfile.DitherThatDividesEvenly...).
TEST(CartStepSim, EveryTapSizeAtFiftyMmPerSecond) { runEveryTapSize(50.0); }
