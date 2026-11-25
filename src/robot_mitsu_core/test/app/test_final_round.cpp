// Final round (2026-11-20), app side:
//   SAF-2  move.pose linear carries the manual tool-speed cap; reply + job view
//   SAF-3  FAULT reason plc_frozen
//   SAF-6  app.on_control_lost = continue | pause | stop
//   LAD-2  the BUSY recovery wired into the main loop (one zero-travel job,
//          STUCK notice + refusal, Reset)
//   DEP-5  events-YYYYMMDD.jsonl      DEP-7  settings.json versus the file
//   DEP-9  motion-log size / duration limits
//   PAR-2  Rec J / Rec L default names      PAR-4  servo_max_dps 1..100
#include <gtest/gtest.h>

#include <sys/stat.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include "fakes.hpp"
#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/app/event_log.hpp"
#include "robot_mitsu_core/app/motion_log.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"
#include "robot_mitsu_core/motion/busy_recovery.hpp"

using namespace rmc;
using namespace rmc::apptest;
using app::CoreState;
using nlohmann::json;
namespace fs = std::filesystem;

namespace {

json data(const CommandReply& r) { return r.data ? *r.data : json(); }

void settle(Rig& rig) {
  ASSERT_TRUE(rig.motion.waitJobIdle(5000));
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    const CoreState s = rig.state();
    return s != CoreState::Moving && s != CoreState::Running && s != CoreState::Paused;
  }));
  sleepMs(5);
  rig.tick();
}

std::vector<json> readJsonLines(const std::string& file) {
  std::vector<json> out;
  std::ifstream in(file);
  std::string line;
  while (std::getline(in, line))
    if (!line.empty()) out.push_back(json::parse(line));
  return out;
}

std::vector<std::string> eventFiles(const std::string& dir) {
  std::vector<std::string> out;
  std::error_code ec;
  for (const auto& e : fs::directory_iterator(dir, ec)) {
    const std::string name = e.path().filename().string();
    if (name.rfind("events-", 0) == 0) out.push_back(name);
  }
  std::sort(out.begin(), out.end());
  return out;
}

/// The PLC picture of "BUSY stuck after a stop, at rest, gate open": the stop
/// latch was seen NOW and BUSY is set from now on. (Final integration: the
/// watch has seen BUSY clear until this moment - while the rig connected - and
/// only BUSY that never dropped since the stop is "stuck". A stop dated into
/// the past here would be the picture of a BUSY blip long after a stop, which
/// must NOT be recovered: FinalRoundApp.ABusyBlipLongAfterAStopStartsNoRecovery.)
/// The verdict therefore comes kBusyStuckAfterStopS of REAL time later.
void makeBusyStuck(Rig& rig) {
  const double now = steadyNowS();
  rig.plc.edit([now](plc::StatusSnapshot& s) {
    s.flags.proto34 = true;
    s.flags.module_ready = true;
    s.flags.servo_on = true;
    s.flags.manual_mode = true;
    s.flags.any_busy = true;
    s.stop_count = 1;
    s.last_stop_s = now;
    s.last_motion_s = now;
  });
}

/// Main-loop ticks for `ms` of real time (the BUSY watch decides on the clock).
void tickFor(Rig& rig, int ms) {
  const double end = steadyNowS() + ms / 1000.0;
  while (steadyNowS() < end) {
    rig.tick();
    sleepMs(5);
  }
}

/// Longer than kBusyStuckAfterStopS: a recovery that is allowed has started by then.
constexpr int kPastTheQuietTimeMs = 1900;

}  // namespace

// ===========================================================================
// SAF-2
// ===========================================================================
TEST(FinalRoundApp, ManualLinearGoToCarriesTheToolSpeedCap) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.motion.hold_moves = true;
  const CommandReply r = rig.cmd(rig.eng, "move.pose",
                                 {{"pos_mm", {100.0, 50.0, 200.0}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 100}, {"linear", true}});
  ASSERT_TRUE(r.ok) << r.error_code << " " << r.error_text;
  EXPECT_EQ(data(r)["linear"], true);
  EXPECT_DOUBLE_EQ(data(r)["tip_speed_max_mms"].get<double>(), 250.0) << "motion.cart_speed_mms_max";
  ASSERT_TRUE(waitFor([&] { return rig.motion.last_tip_cap_mms.load() > 0.0; }));
  EXPECT_DOUBLE_EQ(rig.motion.last_tip_cap_mms.load(), 250.0);
  // the speed the line runs at is in the job view / the state frame
  ASSERT_TRUE(waitFor([&] { return rig.app->stateInput().job.tip_speed_mms > 0.0; }));
  app::StateFrameInput in = rig.app->stateInput();
  EXPECT_DOUBLE_EQ(in.job.tip_speed_mms, 250.0);
  const json frame = app::buildStateFrame(in);
  EXPECT_DOUBLE_EQ(frame["job"]["tip_speed_mms"].get<double>(), 250.0);
  EXPECT_NE(frame["job"]["text"].get<std::string>().find("tool speed"), std::string::npos)
      << "the progress line of the state frame says at which tool speed the line runs";
  rig.motion.hold_moves = false;
  settle(rig);
  // the next job starts without a stale speed
  rig.motion.hold_moves = true;
  ASSERT_TRUE(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).ok);
  EXPECT_DOUBLE_EQ(rig.app->stateInput().job.tip_speed_mms, 0.0);
  rig.motion.hold_moves = false;
  settle(rig);

  // a lower configured cap is the one that is used
  Rig low([](app::CoreConfig& c) {
    c.motion.cart_speed_mms_max = 100.0;
    c.motion.cart_speed_mms_default = 50.0;
  });
  ASSERT_TRUE(low.connect());
  ASSERT_TRUE(low.cmd(low.eng, "move.pose",
                      {{"pos_mm", {100.0, 50.0, 200.0}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 50}, {"linear", true}})
                  .ok);
  ASSERT_TRUE(waitFor([&] { return low.motion.last_tip_cap_mms.load() > 0.0; }));
  EXPECT_DOUBLE_EQ(low.motion.last_tip_cap_mms.load(), 100.0);
  settle(low);
}

// ===========================================================================
// SAF-3
// ===========================================================================
TEST(FinalRoundApp, FrozenPlcScanIsItsOwnFaultReason) {
  using namespace rmc::app;
  CoreStateMachine m;
  PlcView online;
  online.link = plc::LinkState::Online;
  online.valid = true;
  m.update(online, 1.0);
  ASSERT_EQ(m.state(), CoreState::Idle);

  PlcView frozen;
  frozen.link = plc::LinkState::Lost;
  frozen.scan_frozen = true;
  const Transition tr = m.update(frozen, 2.0);
  EXPECT_TRUE(tr.entered_fault) << "R8: STOP SEQUENCE once";
  EXPECT_EQ(m.state(), CoreState::Fault);
  EXPECT_EQ(m.faultReasons(), fault::kPlcLost | fault::kPlcFrozen);
  EXPECT_EQ(faultReasonNames(m.faultReasons()), (std::vector<std::string>{"plc_lost", "plc_frozen"}));
  EXPECT_NE(m.faultText().find("PLC scan frozen"), std::string::npos) << m.faultText();
  EXPECT_NE(m.begin(Activity::Moving).code, "") << "every start is refused";

  // Reset while it is still frozen: stays FAULT and says why
  const Status still = m.reset(frozen);
  EXPECT_EQ(still.code, err::kPlcLost);
  EXPECT_NE(still.message.find("frozen"), std::string::npos) << still.message;
  EXPECT_EQ(m.state(), CoreState::Fault);
  // the scan runs again and the driver is back online: nothing leaves FAULT by itself
  m.update(online, 3.0);
  EXPECT_EQ(m.state(), CoreState::Fault);
  EXPECT_TRUE(m.reset(online).ok());
  EXPECT_EQ(m.state(), CoreState::Idle);
  EXPECT_EQ(m.faultReasons(), 0u);

  // an ordinary lost link is NOT called frozen
  PlcView lost;
  lost.link = plc::LinkState::Lost;
  m.update(lost, 4.0);
  EXPECT_EQ(m.faultReasons(), fault::kPlcLost);
  EXPECT_EQ(m.faultText(), "PLC link lost");
}

TEST(FinalRoundApp, FrozenScanThroughTheWholeCore) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Moving, rig.eng));
  rig.plc.clearWrites();
  rig.plc.edit([](plc::StatusSnapshot& s) {
    s.link = plc::LinkState::Lost;
    s.valid = false;
    s.scan_frozen = true;
  });
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault);
  const app::StateFrameInput in = rig.app->stateInput();
  EXPECT_EQ(in.fault_reasons & app::fault::kPlcFrozen, app::fault::kPlcFrozen);
  const json frame = app::buildStateFrame(in);
  EXPECT_NE(frame.dump().find("plc_frozen"), std::string::npos);
  EXPECT_GE(rig.motion.count("abortJob"), 1u) << "the job is aborted (STOP SEQUENCE)";
  EXPECT_EQ(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).error_code, "fault");
  rig.motion.hold_moves = false;
  ASSERT_TRUE(rig.motion.waitJobIdle(3000));
}

// ===========================================================================
// SAF-6
// ===========================================================================
TEST(FinalRoundApp, OnControlLostContinueIsTheDefault) {
  EXPECT_EQ(app::defaultConfig().app.on_control_lost, "continue");
  for (CoreState s : {CoreState::Running, CoreState::Moving}) {
    Rig rig;
    ASSERT_TRUE(rig.enter(s, rig.eng));
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.state(), s);
    EXPECT_EQ(rig.plc.count("safeStop"), 0u);
    EXPECT_TRUE(rig.out.eventsOf("control_lost").empty());
    rig.cmd(rig.viewer, "stop");
    rig.motion.hold_moves = false;
    rig.seq.hold = false;
    settle(rig);
  }
}

TEST(FinalRoundApp, OnControlLostPause) {
  const auto pause = [](app::CoreConfig& c) { c.app.on_control_lost = "pause"; };
  {
    // a running program is paused and waits for the next holder
    Rig rig(pause);
    ASSERT_TRUE(rig.enter(CoreState::Running, rig.eng));
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.state(), CoreState::Paused);
    EXPECT_EQ(rig.plc.count("safeStop"), 0u) << "paused, not stopped";
    EXPECT_FALSE(rig.app->stateInput().control.has_value());
    const auto ev = rig.out.eventsOf("control_lost");
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0]["data"]["action"], "pause");
    EXPECT_EQ(ev[0]["level"], "warn");
    // the next holder resumes
    ASSERT_TRUE(rig.cmd(rig.op, "control.take").ok);
    EXPECT_TRUE(rig.cmd(rig.op, "program.resume").ok);
    rig.seq.hold = false;
    rig.cmd(rig.viewer, "stop");
    settle(rig);
  }
  {
    // already paused: nothing more happens
    Rig rig(pause);
    ASSERT_TRUE(rig.enter(CoreState::Paused, rig.eng));
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.state(), CoreState::Paused);
    EXPECT_EQ(rig.plc.count("safeStop"), 0u);
    rig.seq.hold = false;
    rig.cmd(rig.viewer, "stop");
    settle(rig);
  }
  {
    // a go-to cannot be paused: it is stopped
    Rig rig(pause);
    ASSERT_TRUE(rig.enter(CoreState::Moving, rig.eng));
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    ASSERT_TRUE(waitFor([&] { return rig.plc.count("safeStop") == 1; }));
    settle(rig);
    EXPECT_EQ(rig.state(), CoreState::Idle);
    const auto ev = rig.out.eventsOf("control_lost");
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0]["data"]["action"], "stop");
  }
}

TEST(FinalRoundApp, OnControlLostStop) {
  const auto stop = [](app::CoreConfig& c) { c.app.on_control_lost = "stop"; };
  for (CoreState s : {CoreState::Running, CoreState::Paused, CoreState::Moving}) {
    Rig rig(stop);
    ASSERT_TRUE(rig.enter(s, rig.eng)) << app::coreStateName(s);
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    ASSERT_TRUE(waitFor([&] { return rig.plc.count("safeStop") == 1; })) << app::coreStateName(s);
    settle(rig);
    EXPECT_EQ(rig.state(), CoreState::Idle) << app::coreStateName(s);
    const auto ev = rig.out.eventsOf("control_lost");
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0]["data"]["action"], "stop");
    EXPECT_NE(ev[0]["text"].get<std::string>().find("STOP sent"), std::string::npos);
  }
  {
    // nothing runs: nothing is stopped
    Rig rig(stop);
    ASSERT_TRUE(rig.connect());
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.plc.count("safeStop"), 0u);
    EXPECT_TRUE(rig.out.eventsOf("control_lost").empty());
  }
  {
    // a client WITHOUT the token that disconnects changes nothing
    Rig rig(stop);
    ASSERT_TRUE(rig.enter(CoreState::Running, rig.eng));
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.viewer);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.state(), CoreState::Running);
    EXPECT_EQ(rig.plc.count("safeStop"), 0u);
    rig.seq.hold = false;
    rig.cmd(rig.viewer, "stop");
    settle(rig);
  }
  {
    // kicking the holder is losing the holder
    Rig rig(stop);
    ASSERT_TRUE(rig.enter(CoreState::Running, rig.op));
    rig.plc.clearWrites();
    ASSERT_TRUE(rig.cmd(rig.eng, "clients.kick", {{"conn", rig.op.conn_id}}).ok);
    ASSERT_TRUE(waitFor([&] { return rig.plc.count("safeStop") == 1; }));
    settle(rig);
    EXPECT_EQ(rig.state(), CoreState::Idle);
  }
}

TEST(FinalRoundApp, OnControlLostConfigKey) {
  auto parsed = app::parseConfig(R"({"app": {"on_control_lost": "stop"}})");
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  EXPECT_EQ(parsed.value().app.on_control_lost, "stop");
  EXPECT_EQ(app::configToJson(parsed.value())["app"]["on_control_lost"], "stop");
  app::CoreConfig c = parsed.value();
  c.paths.data_dir = "/tmp/x";
  EXPECT_TRUE(app::resolveConfig(c).ok());
  c.app.on_control_lost = "halt";
  const Status st = app::resolveConfig(c);
  EXPECT_FALSE(st.ok());
  EXPECT_NE(st.message.find("app.on_control_lost: must be one of continue, pause, stop"), std::string::npos) << st.message;
  EXPECT_FALSE(app::parseConfig(R"({"app": {"on_control_lost": 1}})").ok());
  EXPECT_FALSE(app::parseConfig(R"({"app": {"nope": 1}})").ok());
}

// ===========================================================================
// LAD-2
// ===========================================================================
TEST(FinalRoundApp, StuckBusyIsClearedByOneZeroTravelJob) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.plc.clearWrites();
  // an acknowledged point_move replaces the stopped operation: BUSY drops
  rig.plc.setBeforeWrite([&](const std::string& op) {
    if (op == "pointMove") rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.any_busy = false; });
  });
  makeBusyStuck(rig);
  tickFor(rig, 1000);
  EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u) << "not before 1.5 s of quiet behind the stop";
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return rig.motion.count("startJob busy_recovery") == 1;
  }));
  settle(rig);
  for (int i = 0; i < 20; ++i) rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 1u) << "ONE attempt";
  EXPECT_EQ(rig.motion.count("clearStuckBusy"), 1u);
  EXPECT_EQ(rig.plc.count("pointMove"), 1u) << "ONE zero-travel move";
  EXPECT_EQ(rig.plc.count("armPosition"), 1u) << "through the normal gate";
  EXPECT_EQ(rig.plc.count("safeStop"), 0u);
  const auto ev = rig.out.eventsOf("busy_recovery");
  ASSERT_EQ(ev.size(), 2u);
  EXPECT_EQ(ev[0]["level"], "warn");
  EXPECT_EQ(ev[1]["text"], motion::kBusyClearedText);
  EXPECT_EQ(ev[1]["level"], "warn");
  EXPECT_TRUE(rig.app->stateInput().notice.empty());
  // starts are accepted
  rig.plc.setBeforeWrite({});
  EXPECT_TRUE(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).ok);
  settle(rig);
}

TEST(FinalRoundApp, BusyRecoveryNeverWhileSomethingRunsOrAFaultIsPresent) {
  {
    // FAULT (E-stop): nothing is sent, also not after many ticks
    Rig rig;
    ASSERT_TRUE(rig.connect());
    makeBusyStuck(rig);
    rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
    rig.plc.clearWrites();
    tickFor(rig, kPastTheQuietTimeMs);
    EXPECT_EQ(rig.state(), CoreState::Fault);
    EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
    EXPECT_EQ(rig.plc.count("pointMove"), 0u);
  }
  {
    // MONITOR-ONLY
    Rig rig;
    ASSERT_TRUE(rig.connect());
    makeBusyStuck(rig);
    rig.plc.edit([](plc::StatusSnapshot& s) { s.monitor_only = true; });
    rig.plc.clearWrites();
    tickFor(rig, kPastTheQuietTimeMs);
    EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
    EXPECT_EQ(rig.plc.count("pointMove"), 0u);
  }
  {
    // a job is running (BUSY belongs to it)
    Rig rig;
    ASSERT_TRUE(rig.enter(CoreState::Moving, rig.eng));
    makeBusyStuck(rig);
    tickFor(rig, kPastTheQuietTimeMs);
    EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
    rig.motion.hold_moves = false;
    rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.any_busy = false; });
    settle(rig);
  }
  {
    // the servo is off: the recovery never switches it on
    Rig rig;
    ASSERT_TRUE(rig.connect());
    makeBusyStuck(rig);
    rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.servo_on = false; });
    rig.plc.clearWrites();
    tickFor(rig, kPastTheQuietTimeMs);
    EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
    EXPECT_EQ(rig.plc.count("armPosition"), 0u);
  }
  {
    // without a stop on this connection BUSY is not ours to clear
    Rig rig;
    ASSERT_TRUE(rig.connect());
    makeBusyStuck(rig);
    rig.plc.edit([](plc::StatusSnapshot& s) { s.stop_count = 0; s.last_stop_s = 0.0; });
    tickFor(rig, kPastTheQuietTimeMs);
    EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
  }
}

// Final integration: BUSY that shows up long after a stop - BUSY having been
// clear in between - is not that stop's leftover (a zero-travel go-to shows
// BUSY for one module cycle, and the snapshot can outlive its job). Seen end
// to end: 15 of 30 such go-tos were answered with a recovery move.
TEST(FinalRoundApp, ABusyBlipLongAfterAStopStartsNoRecovery) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const double now = steadyNowS();
  // a stop 5 s ago; the watch has seen BUSY clear since (while the rig connected, and now)
  rig.plc.edit([now](plc::StatusSnapshot& s) {
    s.flags.proto34 = true;
    s.flags.module_ready = true;
    s.flags.servo_on = true;
    s.flags.manual_mode = true;
    s.flags.any_busy = false;
    s.stop_count = 1;
    s.last_stop_s = now - 5.0;
    s.last_motion_s = now - 5.0;
  });
  for (int i = 0; i < 5; ++i) rig.tick();
  rig.plc.clearWrites();
  // the blip - and even BUSY that stays: nothing is started for the old stop
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.any_busy = true; });
  tickFor(rig, kPastTheQuietTimeMs);
  EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 0u);
  EXPECT_EQ(rig.plc.count("pointMove"), 0u);
  EXPECT_TRUE(rig.out.eventsOf("busy_recovery").empty());
  EXPECT_EQ(rig.state(), CoreState::Idle);
  // a NEW stop with BUSY set ever since: that one is recovered (the control of this test)
  const double later = steadyNowS();
  rig.plc.setBeforeWrite([&](const std::string& op) {
    if (op == "pointMove") rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.any_busy = false; });
  });
  rig.plc.edit([later](plc::StatusSnapshot& s) {
    s.stop_count = 2;
    s.last_stop_s = later;
    s.last_motion_s = later;
  });
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return rig.motion.count("startJob busy_recovery") == 1;
  }));
  settle(rig);
  rig.plc.setBeforeWrite({});
}

TEST(FinalRoundApp, BusyThatStaysIsANoticeAndARefusalNotAHang) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  makeBusyStuck(rig);  // and the zero-travel move does NOT clear it
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return rig.motion.count("startJob busy_recovery") == 1;
  }));
  settle(rig);  // the attempt gives up after its bounded wait
  EXPECT_EQ(rig.plc.count("pointMove"), 1u);
  // 1.5 s later the verdict
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return !rig.out.eventsOf("busy_recovery").empty() &&
           rig.out.eventsOf("busy_recovery").back()["text"] == motion::kBusyStuckText;
  }, 4000));
  EXPECT_EQ(rig.out.eventsOf("busy_recovery").back()["level"], "error");
  EXPECT_NE(rig.app->stateInput().notice.find(motion::kBusyStuckText), std::string::npos);
  EXPECT_EQ(rig.state(), CoreState::Idle);

  // every motion start says why - at once
  for (const auto& start : std::vector<std::pair<std::string, json>>{
           {"move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}},
           {"jog.joint.start", {{"joint", 0}, {"dir", 1}, {"speed_pct", 10}}},
           {"program.run", json::object()}}) {
    const CommandReply r = rig.cmd(rig.eng, start.first, start.second);
    EXPECT_FALSE(r.ok) << start.first;
    EXPECT_EQ(r.error_code, "bad_state") << start.first;
    EXPECT_EQ(r.error_text, motion::kBusyStuckText) << start.first;
  }
  EXPECT_TRUE(rig.cmd(rig.viewer, "stop").ok) << "STOP is never refused";
  EXPECT_TRUE(rig.cmd(rig.eng, "servo.set", {{"on", false}}).ok);
  // once per stop: time alone starts nothing (the STOP above was a command, the fake counts no stop)
  for (int i = 0; i < 30; ++i) rig.tick();
  EXPECT_EQ(rig.motion.count("startJob busy_recovery"), 1u);

  // Reset: acknowledged, ONE more attempt - this time the module lets go
  rig.plc.setBeforeWrite([&](const std::string& op) {
    if (op == "pointMove") rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.any_busy = false; });
  });
  ASSERT_TRUE(rig.cmd(rig.eng, "reset").ok);
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return rig.motion.count("startJob busy_recovery") == 2;
  }));
  settle(rig);
  rig.tick();
  EXPECT_EQ(rig.out.eventsOf("busy_recovery").back()["text"], motion::kBusyClearedText);
  rig.plc.setBeforeWrite({});
  EXPECT_TRUE(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).ok);
  settle(rig);
}

TEST(FinalRoundApp, AStopKillsTheRecoveryJobLikeAnyOtherStart) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  makeBusyStuck(rig);
  // the STOP arrives while the job is at its gate write
  std::atomic<bool> stopped{false};
  rig.plc.setBeforeWrite([&](const std::string& op) {
    if (op == "armPosition" && !stopped.exchange(true)) rig.cmd(rig.viewer, "stop");
  });
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return rig.motion.count("startJob busy_recovery") == 1;
  }));
  settle(rig);
  EXPECT_TRUE(stopped.load());
  EXPECT_EQ(rig.plc.count("pointMove"), 0u) << "after an abort NOTHING new is started";
  EXPECT_EQ(rig.plc.count("safeStop"), 1u);
  rig.plc.setBeforeWrite({});
}

// ===========================================================================
// DEP-5
// ===========================================================================
TEST(FinalRoundEventLog, WantedEvents) {
  const auto ev = [](Level l, const char* code) {
    Event e;
    e.level = l;
    e.source = "core";
    e.code = code;
    return e;
  };
  EXPECT_TRUE(app::EventLog::wanted(ev(Level::Error, "anything")));
  EXPECT_TRUE(app::EventLog::wanted(ev(Level::Warn, "jog_deadman")));
  EXPECT_TRUE(app::EventLog::wanted(ev(Level::Info, "core_state")));
  EXPECT_TRUE(app::EventLog::wanted(ev(Level::Info, "plc_connect")));
  EXPECT_TRUE(app::EventLog::wanted(ev(Level::Info, "plc_disconnect")));
  EXPECT_FALSE(app::EventLog::wanted(ev(Level::Info, "step_dispatch")));
  EXPECT_FALSE(app::EventLog::wanted(ev(Level::Info, "ct_point")));
  EXPECT_FALSE(app::EventLog::wanted(ev(Level::Debug, "core_state")));
}

TEST(FinalRoundEventLog, WritesJsonLinesPerDayWithRetention) {
  TempDir dir;
  const std::string logs = dir.path() + "/logs";
  const double day = 86400.0;
  const double t0 = 1763600000.0;  // some day in November 2026
  {
    app::EventLog log(logs, 3);
    Event e;
    e.level = Level::Error;
    e.source = "core";
    e.code = "core_state";
    e.text = "RUNNING -> FAULT: E-STOP active";
    const json extra{{"from", "RUNNING"}, {"to", "FAULT"}, {"reasons", {"estop"}}};
    log.add(7, t0, e, &extra);
    Event bad = e;
    bad.text = std::string("broken utf8 \xff\xfe and a \"quote\"\nnewline");
    log.add(8, t0 + 1.5, bad, nullptr);
    ASSERT_TRUE(log.flush());
    EXPECT_TRUE(log.lastError().empty()) << log.lastError();
    const std::string file = log.currentFile();
    ASSERT_FALSE(file.empty());
    EXPECT_EQ(fs::path(file).parent_path().string(), logs);
    const auto lines = readJsonLines(file);
    ASSERT_EQ(lines.size(), 2u) << "one object per line, also with a line break in the text";
    EXPECT_EQ(lines[0]["seq"], 7);
    EXPECT_EQ(lines[0]["level"], "error");
    EXPECT_EQ(lines[0]["source"], "core");
    EXPECT_EQ(lines[0]["code"], "core_state");
    EXPECT_EQ(lines[0]["text"], "RUNNING -> FAULT: E-STOP active");
    EXPECT_EQ(lines[0]["data"]["reasons"], json({"estop"}));
    EXPECT_EQ(lines[0]["t"].get<std::string>().substr(0, 2), "20");
    EXPECT_FALSE(lines[1].contains("data"));
    struct stat st {};
    ASSERT_EQ(::stat(file.c_str(), &st), 0);
    EXPECT_EQ(st.st_mode & 0777, 0640u) << "as the audit log";

    // five more days: only the newest 3 files stay
    for (int d = 1; d <= 5; ++d) log.add(static_cast<uint64_t>(10 + d), t0 + d * day, e, nullptr);
    ASSERT_TRUE(log.flush());
    EXPECT_EQ(eventFiles(logs).size(), 3u);
    // other files in the directory are never touched
  }
  std::ofstream(logs + "/audit-20261101.jsonl") << "{}\n";
  {
    app::EventLog log(logs, 1);
    Event e;
    e.level = Level::Warn;
    e.code = "x";
    log.add(1, t0 + 20 * day, e, nullptr);
    ASSERT_TRUE(log.flush());
    EXPECT_EQ(eventFiles(logs).size(), 1u);
    EXPECT_TRUE(fs::exists(logs + "/audit-20261101.jsonl"));
  }
  // a disabled log does nothing
  app::EventLog off("");
  Event e;
  e.level = Level::Error;
  off.add(1, t0, e, nullptr);
  EXPECT_TRUE(off.flush());
  EXPECT_TRUE(off.currentFile().empty());
}

TEST(FinalRoundEventLog, AWriteErrorIsReportedAndNothingBlocks) {
  TempDir dir;
  const std::string not_a_dir = dir.path() + "/file";
  std::ofstream(not_a_dir) << "x";
  app::EventLog log(not_a_dir + "/logs");
  Event e;
  e.level = Level::Error;
  e.code = "fault";
  for (int i = 0; i < 50; ++i) log.add(static_cast<uint64_t>(i), 1763600000.0, e, nullptr);
  ASSERT_TRUE(log.flush());
  EXPECT_FALSE(log.lastError().empty());
}

TEST(FinalRoundApp, FaultsAndStateChangesAreWrittenToTheEventFile) {
  {
    std::string logs;
    Rig rig([&](app::CoreConfig& c) { logs = c.paths.data_dir + "/logs"; },
            [](app::CoreAppOptions& o) { o.event_log = true; });
    ASSERT_TRUE(rig.connect());
    rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
    rig.tick();
    ASSERT_EQ(rig.state(), CoreState::Fault);
    rig.cmd(rig.viewer, "stop");
    rig.tick();
    rig.app.reset();  // shutdown flushes; the temp directory lives as long as the rig

    const auto files = eventFiles(logs);
    ASSERT_EQ(files.size(), 1u);
    const auto lines = readJsonLines(logs + "/" + files[0]);
    bool connected = false, fault = false, stop = false;
    for (const json& l : lines) {
      if (l["code"] == "plc_connect") connected = true;
      if (l["code"] == "core_state" && l["level"] == "error" &&
          l["text"].get<std::string>().find("FAULT: E-STOP active") != std::string::npos) {
        fault = true;
        EXPECT_EQ(l["data"]["reasons"], json({"estop"}));
      }
      if (l["code"] == "stop") stop = true;
      EXPECT_NE(l["code"], "step_dispatch");
    }
    EXPECT_TRUE(connected);
    EXPECT_TRUE(fault) << "the FAULT and its reason must be on disk";
    EXPECT_TRUE(stop);
  }
  {
    // without the option (and without the server) a unit test writes nothing
    std::string logs;
    Rig rig([&](app::CoreConfig& c) { logs = c.paths.data_dir + "/logs"; });
    ASSERT_TRUE(rig.connect());
    rig.cmd(rig.viewer, "stop");
    rig.tick();
    rig.app.reset();
    EXPECT_TRUE(eventFiles(logs).empty());
  }
}

TEST(FinalRoundApp, AnEventLogThatCannotBeWrittenIsAnEvent) {
  Rig rig([](app::CoreConfig& c) {
            std::ofstream(c.paths.data_dir + "/blocker") << "x";
            c.paths.logs_dir = c.paths.data_dir + "/blocker/logs";
          },
          [](app::CoreAppOptions& o) { o.event_log = true; });
  ASSERT_TRUE(rig.connect());
  rig.cmd(rig.viewer, "stop");  // a warn event -> a write attempt
  ASSERT_TRUE(waitFor([&] {
    rig.app->tick(steadyNowS() + 5.0);  // past the 1 s check period
    return !rig.out.eventsOf("event_log").empty();
  }, 3000));
  EXPECT_EQ(rig.out.eventsOf("event_log")[0]["level"], "error");
}

// ===========================================================================
// DEP-7
// ===========================================================================
TEST(FinalRoundConfig, SettingsOverrideIsDescribed) {
  app::RuntimeSettings file;
  file.plc_ip = "192.168.3.250";
  app::RuntimeSettings eff = file;
  EXPECT_EQ(app::describeSettingsOverride(file, eff), "");
  eff.plc_ip = "10.9.9.9";
  eff.plc_port = 5020;
  eff.plc_unit_id = 3;
  eff.plc_auto_connect = true;
  const std::string text = app::describeSettingsOverride(file, eff);
  EXPECT_NE(text.find("plc.ip 10.9.9.9 (configuration file: 192.168.3.250)"), std::string::npos) << text;
  EXPECT_NE(text.find("plc.port 5020 (configuration file: 502)"), std::string::npos) << text;
  EXPECT_NE(text.find("plc.unit_id 3 (configuration file: 1)"), std::string::npos) << text;
  EXPECT_NE(text.find("plc.auto_connect true (configuration file: false)"), std::string::npos) << text;
  EXPECT_EQ(text.find("servo_max_dps"), std::string::npos) << "only what differs";

  app::CoreConfig c = app::defaultConfig();
  c.plc.ip = "10.9.9.9";
  c.plc.port = 5020;
  c.plc.unit_id = 3;
  EXPECT_EQ(app::plcEndpointText(c, "/data/settings.json"), "PLC 10.9.9.9:5020 unit 3 (from /data/settings.json)");
  c.plc.auto_connect = true;
  EXPECT_EQ(app::plcEndpointText(c, "the command line"), "PLC 10.9.9.9:5020 unit 3, auto-connect (from the command line)");
  c.sim.enabled = true;
  EXPECT_EQ(app::plcEndpointText(c, "x"), "PLC simulator 127.0.0.1:1502 unit 1 (SIM mode)");
}

// ===========================================================================
// PAR-4 + the new keys
// ===========================================================================
TEST(FinalRoundConfig, ServoMaxIsLimitedAsInTheOldGui) {
  EXPECT_TRUE(app::parseConfig(R"({"plc": {"servo_max_dps": 100}})").ok());
  EXPECT_TRUE(app::parseConfig(R"({"plc": {"servo_max_dps": 1}})").ok());
  const auto too_fast = app::parseConfig(R"({"plc": {"servo_max_dps": 333}})");
  ASSERT_FALSE(too_fast.ok()) << "the typo 333 for 33.3 must not be accepted";
  EXPECT_NE(too_fast.message().find("plc.servo_max_dps: must be a number 1..100"), std::string::npos);
  app::RuntimeSettings s;
  EXPECT_FALSE(app::patchRuntimeSettings(s, json{{"servo_max_dps", 100.01}}).ok());
  EXPECT_FALSE(app::patchRuntimeSettings(s, json{{"servo_max_dps", 360}}).ok());
  EXPECT_TRUE(app::patchRuntimeSettings(s, json{{"servo_max_dps", 100}}).ok());
  EXPECT_TRUE(app::patchRuntimeSettings(s, json{{"servo_max_dps", 33.333333}}).ok());
  EXPECT_DOUBLE_EQ(s.servo_max_dps, 33.333333) << "no rounding on the way in";
  app::CoreConfig c = app::defaultConfig();
  c.paths.data_dir = "/tmp/x";
  c.plc.servo_max_dps = 100.5;
  EXPECT_FALSE(app::resolveConfig(c).ok());

  Rig rig;
  ASSERT_TRUE(rig.connect());
  const CommandReply r = rig.cmd(rig.eng, "settings.set", {{"servo_max_dps", 333}});
  EXPECT_EQ(r.error_code, "bad_args");
  EXPECT_NE(r.error_text.find("1..100"), std::string::npos) << r.error_text;
}

TEST(FinalRoundConfig, NewKeysParseValidateAndMap) {
  auto parsed = app::parseConfig(
      R"({"plc": {"scan_frozen_ms": 0}, "motion": {"motion_log_max_mb": 50, "motion_log_max_minutes": 15}})");
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  app::CoreConfig c = parsed.value();
  c.paths.data_dir = "/tmp/x";
  ASSERT_TRUE(app::resolveConfig(c).ok());
  EXPECT_EQ(app::plcConfigOf(c).scan_frozen_ms, 0);
  EXPECT_EQ(c.motion.motion_log_max_mb, 50);
  EXPECT_EQ(c.motion.motion_log_max_minutes, 15);
  const json j = app::configToJson(c);
  EXPECT_EQ(j["plc"]["scan_frozen_ms"], 0);
  EXPECT_EQ(j["motion"]["motion_log_max_mb"], 50);
  EXPECT_EQ(j["motion"]["motion_log_max_minutes"], 15);
  // defaults
  const app::CoreConfig d = app::defaultConfig();
  EXPECT_EQ(app::plcConfigOf(d).scan_frozen_ms, 300);
  EXPECT_EQ(d.motion.motion_log_max_mb, 500);
  EXPECT_EQ(d.motion.motion_log_max_minutes, 120);
  // 1..99 ms would trip on an ordinary slow answer
  c.plc.scan_frozen_ms = 50;
  EXPECT_FALSE(app::resolveConfig(c).ok());
  EXPECT_FALSE(app::parseConfig(R"({"plc": {"scan_frozen_ms": -1}})").ok());
  EXPECT_FALSE(app::parseConfig(R"({"motion": {"motion_log_max_mb": "big"}})").ok());

  // the example file documents every key and still parses to the defaults
  auto example = app::loadConfigFile(std::string(RMC_SOURCE_DIR) + "/config/core.example.json");
  ASSERT_TRUE(example.ok()) << example.message();
  json ej = app::configToJson(example.value());
  json dj = app::configToJson(app::defaultConfig());
  EXPECT_EQ(ej, dj);
}

// ===========================================================================
// DEP-9
// ===========================================================================
TEST(FinalRoundMotionLog, SizeCapDeletesTheOldestSessionsButNeverTheNewOne) {
  TempDir dir;
  // three old sessions of ~0.4 MB each
  const std::string blob(400 * 1024, 'x');
  for (const char* base : {"motion_20261101_100000", "motion_20261102_100000", "motion_20261103_100000"})
    std::ofstream(dir.path() + "/" + base + "_track.csv") << blob;
  std::ofstream(dir.path() + "/notes.txt") << "keep me";
  app::MotionLog log(dir.path(), 100);
  log.setLimits(1, 0.0);  // 1 MB in total
  ASSERT_TRUE(log.start().ok());
  log.addEvent("1:P001", "test", "detail");
  const auto saved = log.stop();
  ASSERT_TRUE(saved.ok()) << saved.message();
  EXPECT_TRUE(fs::exists(dir.path() + "/" + saved.value().files[2])) << "the session just saved stays";
  EXPECT_FALSE(fs::exists(dir.path() + "/motion_20261101_100000_track.csv")) << "the oldest goes first";
  EXPECT_TRUE(fs::exists(dir.path() + "/motion_20261102_100000_track.csv"));
  EXPECT_TRUE(fs::exists(dir.path() + "/motion_20261103_100000_track.csv"));
  EXPECT_TRUE(fs::exists(dir.path() + "/notes.txt"));

  // no cap: nothing is deleted for its size
  TempDir dir2;
  for (const char* base : {"motion_20261101_100000", "motion_20261102_100000"})
    std::ofstream(dir2.path() + "/" + base + "_track.csv") << blob;
  app::MotionLog free(dir2.path(), 100);
  ASSERT_TRUE(free.start().ok());
  free.addEvent("", "test", "");
  ASSERT_TRUE(free.stop().ok());
  EXPECT_TRUE(fs::exists(dir2.path() + "/motion_20261101_100000_track.csv"));
}

TEST(FinalRoundMotionLog, DurationLimit) {
  TempDir dir;
  app::MotionLog log(dir.path(), 100);
  EXPECT_FALSE(log.timedOut()) << "not recording";
  log.setLimits(0, 0.15);
  ASSERT_TRUE(log.start().ok());
  EXPECT_FALSE(log.timedOut());
  sleepMs(200);
  EXPECT_TRUE(log.timedOut());
  ASSERT_TRUE(log.stop().ok());
  EXPECT_FALSE(log.timedOut());
  log.setLimits(0, 0.0);  // 0 = never
  ASSERT_TRUE(log.start().ok());
  sleepMs(50);
  EXPECT_FALSE(log.timedOut());
  ASSERT_TRUE(log.stop().ok());
}

// ===========================================================================
// PAR-2
// ===========================================================================
TEST(FinalRoundApp, RecordNamesCountFromTheNumberOfStepsAndAreNeverTaken) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.data.putProgram("A3", 3);
  json doc = data(rig.cmd(rig.eng, "program.open", {{"name", "A3"}, {"discard", true}}));
  uint64_t rev = doc["rev"];
  ASSERT_EQ(doc["steps"].size(), 3u);
  std::set<std::string> names;
  for (const auto& s : doc["steps"]) names.insert(s["name"].get<std::string>());

  // recording into the MIDDLE: the old GUI names it P<steps + 1>, not P<row>
  CommandReply r = rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEJ"}, {"index", 1}});
  ASSERT_TRUE(r.ok) << r.error_text;
  EXPECT_EQ(data(r)["index"], 1);
  EXPECT_EQ(data(r)["step"]["name"], "P004");
  rev = data(r)["rev"];
  r = rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEL"}, {"index", 0}});
  ASSERT_TRUE(r.ok) << r.error_text;
  EXPECT_EQ(data(r)["step"]["name"], "L005");
  rev = data(r)["rev"];

  // a name that is taken already is counted past (never a second "P006")
  r = rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEJ"}, {"name", "P007"}});
  ASSERT_TRUE(r.ok);  // 6 steps now, one of them called P007
  rev = data(r)["rev"];
  r = rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEJ"}});
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(data(r)["step"]["name"], "P008") << "6 steps -> P007 is taken -> P008";
  rev = data(r)["rev"];

  doc = data(rig.cmd(rig.viewer, "program.get"));
  std::set<std::string> all;
  for (const auto& s : doc["steps"]) EXPECT_TRUE(all.insert(s["name"].get<std::string>()).second) << s["name"];
  // an explicit name is still taken as given
  r = rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEL"}, {"name", "Pick"}});
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(data(r)["step"]["name"], "Pick");
}

// ===========================================================================
// requests of the server group (FS2 / SEC-4, FS7 / DEP-14)
// ===========================================================================
TEST(FinalRoundApp, SetPasswordIsDelayedLikeALogin) {
  Rig rig;
  rig.accounts.add("eng1", "old-password-1", Role::Engineer);
  rig.accounts.delay_ms = 200;
  const double t0 = steadyNowS();
  const CommandReply wrong = rig.cmd(rig.eng, "account.set_password",
                                     {{"old_password", "not-the-password"}, {"new_password", "new-password-2"}});
  const double took = steadyNowS() - t0;
  EXPECT_EQ(wrong.error_code, "forbidden");
  EXPECT_GE(took, 0.19) << "the check waits LoginRateLimiter::delayMs() first";
  EXPECT_LT(took, 2.0);
  EXPECT_EQ(rig.accounts.delay_queries, 1);
  // no delay asked for: no wait
  rig.accounts.delay_ms = 0;
  const double t1 = steadyNowS();
  rig.cmd(rig.eng, "account.set_password", {{"old_password", "x"}, {"new_password", "new-password-2"}});
  EXPECT_LT(steadyNowS() - t1, 0.15);
}

TEST(FinalRoundConfig, DefaultUsersFileHonoursTheEnvironmentVariable) {
  const char* old = std::getenv("ROBOT_MITSU_USERS");
  const std::string saved = old != nullptr ? old : "";
  ::setenv("ROBOT_MITSU_USERS", "/etc/robot_mitsu/users.json", 1);
  app::CoreConfig c = app::defaultConfig();
  c.paths.data_dir = "/tmp/x";
  ASSERT_TRUE(app::resolveConfig(c).ok());
  EXPECT_EQ(c.server.users_file, "/etc/robot_mitsu/users.json") << "the file robot_mitsu_passwd edits";
  // an explicit server.users_file keeps priority
  app::CoreConfig e = app::defaultConfig();
  e.paths.data_dir = "/tmp/x";
  e.server.users_file = "/data/u.json";
  ASSERT_TRUE(app::resolveConfig(e).ok());
  EXPECT_EQ(e.server.users_file, "/data/u.json");
  if (old != nullptr) ::setenv("ROBOT_MITSU_USERS", saved.c_str(), 1);
  else ::unsetenv("ROBOT_MITSU_USERS");
  app::CoreConfig d = app::defaultConfig();
  d.paths.data_dir = "/tmp/x";
  ASSERT_TRUE(app::resolveConfig(d).ok());
  if (old == nullptr) {
    EXPECT_NE(d.server.users_file.find("/.config/robot_mitsu_core/users.json"), std::string::npos);
  }
}
