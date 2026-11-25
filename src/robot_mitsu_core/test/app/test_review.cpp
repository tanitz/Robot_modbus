// test/app/test_review.cpp - regression tests of the independent app review
// (2026-11-20, OPEN_ISSUES "app review"). One test per defect found.
#include <gtest/gtest.h>

#include <future>
#include <string>
#include <thread>

#include "fakes.hpp"
#include "robot_mitsu_core/app/core_state.hpp"

using namespace rmc;
using namespace rmc::apptest;
using app::CoreState;
using nlohmann::json;

namespace {

json dataOf(const CommandReply& r) { return r.data ? *r.data : json(); }

bool isMotionWrite(const std::string& w) {
  return w == "armPosition" || w.rfind("jogSpeed", 0) == 0 ||
         (w.rfind("jogBit", 0) == 0 && w.find(" on") != std::string::npos) || w == "pointMove" || w == "servo on";
}

const json kJointJog{{"joint", 0}, {"dir", 1}, {"speed_pct", 10}};
const json kCartHold{{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 20}};

}  // namespace

// ---------------------------------------------------------------------------
// R1: a `stop` that runs on the urgent lane BEFORE a start that was received
// earlier (it waited in its connection's queue) must win: API.md 3.2 "STOP
// against a start". Before, the stop epoch was sampled only when the start's
// handler began - after the STOP - and the start moved the robot.
TEST(AppReview, StopReceivedAfterAQueuedStartWins) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.data.putProgram("A3", 2);
  ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}).ok);

  const double sent = steadyNowS();  // the starts were READ from the socket here ...
  sleepMs(2);
  ASSERT_TRUE(rig.cmd(rig.viewer, "stop", json::object(), steadyNowS()).ok);  // ... the STOP later
  rig.tick();
  ASSERT_EQ(rig.state(), CoreState::Idle);
  rig.plc.clearWrites();

  const std::vector<std::pair<std::string, json>> starts{
      {"jog.joint.start", kJointJog},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 1.0}, {"speed_mms", 20}}},
      {"move.joints", {{"joints_deg", {1, 2, 3, 4, 5, 6}}, {"speed_pct", 10}}},
      {"move.pose", {{"pos_mm", {900, 0, 1300}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 10}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 1}, {"offset_mm", {0, 0, 100}}}},
      {"program.run", json::object()},
      {"program.run_to", {{"index", 0}}},
      {"servo.set", {{"on", true}}},
  };
  for (const auto& [cmd, args] : starts) {
    const CommandReply r = rig.cmd(rig.eng, cmd, args, sent);
    EXPECT_EQ(r.error_code, "aborted") << cmd << ": " << r.error_text;
  }
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_EQ(rig.motion.count("startJob"), 0u);
  EXPECT_EQ(rig.motion.count("jogStart"), 0u);
  for (const auto& w : rig.plc.writes()) EXPECT_FALSE(isMotionWrite(w)) << w;

  // a start received AFTER the stop runs normally
  const CommandReply r = rig.cmd(rig.eng, "jog.joint.start", kJointJog);
  EXPECT_TRUE(r.ok) << r.error_code << " " << r.error_text;
  rig.cmd(rig.eng, "jog.stop");
}

// ---------------------------------------------------------------------------
// R2 (OPEN_ISSUES MR2): a session-less `jog.stop` overtakes, on the urgent
// lane, the jog start it was meant for. Before, the start ran afterwards (a
// hold until the deadman, a tap its whole step).
TEST(AppReview, SessionlessJogStopOvertakingItsStartWins) {
  Rig rig;
  ASSERT_TRUE(rig.connect());

  // (a) the stop was handled completely before the start's handler began
  double sent = steadyNowS();
  sleepMs(2);
  ASSERT_TRUE(rig.cmd(rig.eng, "jog.stop", json::object(), steadyNowS()).ok);
  EXPECT_EQ(rig.cmd(rig.eng, "jog.joint.start", kJointJog, sent).error_code, "aborted");
  EXPECT_EQ(rig.cmd(rig.eng, "jog.cart.start", kCartHold, sent).error_code, "aborted");
  EXPECT_EQ(rig.motion.count("jogStart"), 0u);
  EXPECT_FALSE(rig.motion.jogActive());
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);

  // (b) a stop that NAMES a session means that session, not a later start
  sent = steadyNowS();
  sleepMs(2);
  ASSERT_TRUE(rig.cmd(rig.eng, "jog.stop", {{"session", 999}}, steadyNowS()).ok);
  CommandReply r = rig.cmd(rig.eng, "jog.joint.start", kJointJog, sent);
  EXPECT_TRUE(r.ok) << r.error_code << " " << r.error_text;
  ASSERT_TRUE(rig.cmd(rig.eng, "jog.stop").ok);
  rig.tick();
  ASSERT_EQ(rig.state(), CoreState::Idle);

  // (c) the stop arrives while the start is writing the jog bits
  std::atomic<bool> fired{false};
  rig.plc.setBeforeWrite([&](const std::string& op) {
    if (op.rfind("jogBit", 0) == 0 && op.find(" on") != std::string::npos && !fired.exchange(true))
      rig.cmd(rig.eng, "jog.stop", json::object(), steadyNowS());
  });
  r = rig.cmd(rig.eng, "jog.joint.start", kJointJog, steadyNowS());
  rig.plc.setBeforeWrite({});
  EXPECT_TRUE(fired.load());
  EXPECT_EQ(r.error_code, "aborted") << r.error_text;
  EXPECT_FALSE(rig.motion.jogActive());
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);

  // a later start of the same connection is not affected
  r = rig.cmd(rig.eng, "jog.joint.start", kJointJog);
  EXPECT_TRUE(r.ok) << r.error_code << " " << r.error_text;
  rig.cmd(rig.eng, "jog.stop");
}

// ---------------------------------------------------------------------------
// R3: while the core shuts down (safe stop sent, main loop - deadman, FAULT
// watch, heartbeat - gone) nothing may start any more; STOP still works.
TEST(AppReview, NothingStartsWhileShuttingDownButStopWorks) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.app->requestShutdown();
  EXPECT_EQ(rig.cmd(rig.eng, "jog.joint.start", kJointJog).error_code, "bad_state");
  EXPECT_EQ(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).error_code,
            "bad_state");
  EXPECT_EQ(rig.cmd(rig.eng, "io.set_output", {{"index", 1}, {"on", true}}).error_code, "bad_state");
  EXPECT_EQ(rig.motion.count("jogStart"), 0u);
  EXPECT_EQ(rig.plc.count("writeOutput"), 0u);
  const CommandReply r = rig.cmd(rig.viewer, "stop");
  EXPECT_TRUE(r.ok);
  EXPECT_TRUE(dataOf(r)["stop_sent"].get<bool>());
}

// ---------------------------------------------------------------------------
// R4: io.set_output is allowed in FAULT (gripper after an E-stop) - but not
// when the link came back to a ladder WITHOUT the protocol marker while the
// FAULT stayed latched: the core writes nothing to a ladder it does not know.
TEST(AppReview, NoOutputWriteToAMonitorOnlyLadderBehindALatchedFault) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Fault, rig.eng));
  EXPECT_TRUE(rig.cmd(rig.eng, "io.set_output", {{"index", 1}, {"on", true}}).ok);
  rig.plc.edit([](plc::StatusSnapshot& s) {
    s.flags.estop = false;
    s.monitor_only = true;
  });
  rig.tick();
  ASSERT_EQ(rig.state(), CoreState::Fault) << "the fault stays latched";
  rig.plc.clearWrites();
  EXPECT_EQ(rig.cmd(rig.eng, "io.set_output", {{"index", 1}, {"on", false}}).error_code, "monitor_only");
  EXPECT_EQ(rig.plc.count("writeOutput"), 0u);
}

// ---------------------------------------------------------------------------
// R5 (OPEN_ISSUES WB2R-3): stale_rev is answered before anything else of an
// edit - before, the row numbers / the step of a STALE client were checked
// against the CURRENT document first (bad_args instead of stale_rev).
TEST(AppReview, StaleRevComesBeforeEveryOtherCheckOfAnEdit) {
  Rig rig;
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  rig.data.putProgram("A3", 3);
  const uint64_t old = dataOf(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}))["rev"];
  const CommandReply added = rig.cmd(rig.eng, "program.step.add", {{"rev", old}, {"step", {{"type", "DELAY"}}}});
  ASSERT_TRUE(added.ok) << added.error_text;
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.delete", {{"rev", old}, {"indices", {7}}}).error_code, "stale_rev");
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.move", {{"rev", old}, {"indices", {9}}, {"delta", 1}}).error_code,
            "stale_rev");
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.duplicate", {{"rev", old}, {"indices", {9}}}).error_code, "stale_rev");
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.add", {{"rev", old}, {"step", {{"type", "MOVEJ"}}}}).error_code,
            "stale_rev");
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.add", {{"rev", old}, {"step", {{"type", "NOPE"}}}}).error_code,
            "stale_rev");
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.update", {{"rev", old}, {"index", 0}, {"step", {{"type", "MOVEJ"}}}})
                .error_code,
            "stale_rev");
  // the argument shape is still checked first (a frame that cannot be read)
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.delete", {{"rev", "x"}, {"indices", {0}}}).error_code, "bad_args");
}

// ---------------------------------------------------------------------------
// R6 (OPEN_ISSUES store review SR2): a MOVEJ / HOME without joints_deg or a
// MOVEL without pos_mm / rpy_deg is refused unless bound to a point - it
// would be a move to the all-zero default pose.
TEST(AppReview, AMotionStepNeedsItsPoseUnlessBoundToAPoint) {
  Rig rig;
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  uint64_t rev = dataOf(rig.cmd(rig.eng, "program.new", {{"discard", true}}))["rev"];
  const auto add = [&](const json& step) {
    CommandReply r = rig.cmd(rig.eng, "program.step.add", {{"rev", rev}, {"step", step}});
    if (r.ok) rev = dataOf(r)["rev"];
    return r;
  };
  const auto update = [&](int index, const json& step, bool merge) {
    CommandReply r =
        rig.cmd(rig.eng, "program.step.update", {{"rev", rev}, {"index", index}, {"step", step}, {"merge", merge}});
    if (r.ok) rev = dataOf(r)["rev"];
    return r;
  };
  const json j6 = {0, 10, 20, 0, -30, 0};
  const json p3 = {900, 0, 1300}, r3 = {0, 0, 0};

  CommandReply r = add({{"type", "MOVEJ"}});
  EXPECT_EQ(r.error_code, "bad_args");
  EXPECT_NE(r.error_text.find("joints_deg"), std::string::npos) << r.error_text;
  EXPECT_EQ(add({{"type", "HOME"}}).error_code, "bad_args");
  EXPECT_EQ(add({{"type", "MOVEJ"}, {"point_ref", ""}}).error_code, "bad_args");
  r = add({{"type", "MOVEL"}, {"pos_mm", p3}});
  EXPECT_EQ(r.error_code, "bad_args");
  EXPECT_NE(r.error_text.find("rpy_deg"), std::string::npos) << r.error_text;
  r = add({{"type", "MOVEL"}, {"rpy_deg", r3}, {"joints_deg", j6}});
  EXPECT_NE(r.error_text.find("pos_mm"), std::string::npos) << r.error_text;

  ASSERT_TRUE(add({{"type", "MOVEJ"}, {"point_ref", "P1"}}).ok);            // row 0: bound to a point (kept valid)
  ASSERT_TRUE(add({{"type", "MOVEL"}, {"point_ref", "<last point>"}}).ok);  // row 1
  ASSERT_TRUE(add({{"type", "MOVEJ"}, {"joints_deg", j6}}).ok);             // row 2: own joints
  ASSERT_TRUE(add({{"type", "MOVEL"}, {"pos_mm", p3}, {"rpy_deg", r3}}).ok);  // row 3: own pose
  ASSERT_TRUE(add({{"type", "DELAY"}}).ok);                                 // row 4
  ASSERT_TRUE(add({{"type", "HOME"}, {"joints_deg", j6}}).ok);              // row 5

  // replace (no merge): the step must be complete
  EXPECT_EQ(update(2, {{"type", "MOVEJ"}}, false).error_code, "bad_args");
  EXPECT_TRUE(update(2, {{"type", "MOVEJ"}, {"joints_deg", j6}, {"name", "J"}}, false).ok);
  // merge: a pose the row already holds counts ...
  EXPECT_TRUE(update(2, {{"name", "J2"}}, true).ok);
  EXPECT_TRUE(update(5, {{"type", "MOVEJ"}}, true).ok) << "HOME -> MOVEJ keeps its joints";
  EXPECT_TRUE(update(3, {{"type", "MOVEJ"}}, true).ok) << "MOVEL -> MOVEJ: the joints at teach time";
  // ... but not a pose it does not hold
  EXPECT_EQ(update(4, {{"type", "MOVEJ"}}, true).error_code, "bad_args") << "DELAY -> MOVEJ";
  EXPECT_EQ(update(2, {{"type", "MOVEL"}}, true).error_code, "bad_args") << "MOVEJ -> MOVEL has no target pose";
  EXPECT_EQ(update(0, {{"point_ref", ""}}, true).error_code, "bad_args") << "unbinding a point-bound MOVEJ";
  EXPECT_TRUE(update(0, {{"point_ref", ""}, {"joints_deg", j6}}, true).ok);
  EXPECT_TRUE(update(4, {{"type", "MOVEJ"}, {"point_ref", "P1"}}, true).ok);
}

// ---------------------------------------------------------------------------
// R7: the main loop (state frame -> doc_mu) must not wait for program file
// I/O. program.open / program.save held doc_mu across the file read / write:
// a big file or a slow disk stalled the loop that feeds the PLC heartbeat.
TEST(AppReview, ProgramFileIoDoesNotStallTheMainLoop) {
  Rig rig;
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  rig.data.putProgram("A3", 3);
  for (const std::string cmd : {"program.open", "program.save"}) {
    rig.data.hold_io = true;
    CommandReply reply;
    std::thread t([&] {
      reply = rig.cmd(rig.eng, cmd, cmd == "program.open" ? json{{"name", "A3"}, {"discard", true}} : json::object());
    });
    ASSERT_TRUE(waitFor([&] { return rig.data.in_io.load(); })) << cmd;
    sleepMs(60);  // the next tick builds a state frame
    const int alive = rig.plc.alive_calls.load();
    auto tick = std::async(std::launch::async, [&] { rig.tick(); });
    const bool done = tick.wait_for(std::chrono::milliseconds(500)) == std::future_status::ready;
    rig.data.hold_io = false;
    t.join();
    tick.wait();
    EXPECT_TRUE(done) << cmd << ": the main loop waited for the file I/O";
    EXPECT_GT(rig.plc.alive_calls.load(), alive);
    EXPECT_TRUE(reply.ok) << cmd << ": " << reply.error_code << " " << reply.error_text;
  }
  const json doc = dataOf(rig.cmd(rig.viewer, "program.get"));
  EXPECT_EQ(doc["name"], "A3");
  EXPECT_FALSE(doc["dirty"].get<bool>());
}

// ---------------------------------------------------------------------------
// R8: the late on_done of an old job (it was still planning when a FAULT +
// reset brought the core back to IDLE and a new job began) must not end the
// NEW activity - the state would read IDLE while the new job moves, and a
// jog could start next to it.
TEST(AppReview, AnOldJobsEndDoesNotEndANewerActivity) {
  app::CoreStateMachine sm;
  app::PlcView v;
  v.link = plc::LinkState::Online;
  v.valid = true;
  sm.update(v, 0.0);
  ASSERT_EQ(sm.state(), CoreState::Idle);
  uint64_t g1 = 0, g2 = 0;
  ASSERT_TRUE(sm.begin(app::Activity::Moving, g1).ok());
  v.estop = true;
  EXPECT_TRUE(sm.update(v, 0.1).entered_fault);
  v.estop = false;
  ASSERT_TRUE(sm.reset(v).ok());
  ASSERT_EQ(sm.state(), CoreState::Idle);
  ASSERT_TRUE(sm.begin(app::Activity::Moving, g2).ok());
  EXPECT_NE(g1, g2);
  sm.end(app::Activity::Moving, g1);  // the old job's on_done
  EXPECT_EQ(sm.state(), CoreState::Moving);
  sm.end(app::Activity::Jog, g2);  // wrong activity
  EXPECT_EQ(sm.state(), CoreState::Moving);
  sm.end(app::Activity::Moving, g2);
  EXPECT_EQ(sm.state(), CoreState::Idle);
  // the generation-less end() keeps working
  ASSERT_TRUE(sm.begin(app::Activity::Running).ok());
  sm.end(app::Activity::Running);
  EXPECT_EQ(sm.state(), CoreState::Idle);
}
