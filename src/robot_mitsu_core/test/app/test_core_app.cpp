// CoreApp through its command interface, wired to the in-memory fakes of
// fakes.hpp (no PLC, no ROS, no network, no lower module):
//   * the central checks of command_table.hpp (role, control token, state,
//     freshness) for EVERY command of the catalogue;
//   * one success path per command (a final test checks that every command of
//     the table succeeded at least once in this file);
//   * argument validation: ranges and a fuzz over every command - never a
//     crash, always a documented error code;
//   * the control-token rules (OPEN_ISSUES B3);
//   * STOP from every role in every state, and the REQUIRED TEST of
//     core_app.hpp (STOP between the state check and the start);
//   * FAULT entry / reset, PLC-lost staleness, the liveness hook, shutdown.
#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <set>
#include <sstream>
#include <thread>

#include "fakes.hpp"
#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"

using namespace rmc;
using namespace rmc::apptest;
using app::CoreState;
using nlohmann::json;

namespace {

/// docs/API.md 6.1, every code a command may answer with.
const std::set<std::string> kApiErrorCodes{
    "bad_request", "unknown_command", "unauthenticated", "forbidden", "rate_limited", "no_control",
    "control_held", "bad_state", "not_connected", "monitor_only", "fault", "bad_args", "busy", "timeout",
    "aborted", "plc_lost", "plc_io", "plc_timeout", "plc_rejected", "estop", "alarm", "watchdog", "stopping",
    "pause_latched", "target_limit", "no_pose", "planner_unavailable", "plan_failed", "motion_timeout",
    "motion_failed", "jog_deadman", "not_found", "exists", "bad_name", "invalid_file", "io_error", "stale_rev",
    "unsaved_changes", "program_error", "calibration", "last_engineer", "sim_only", "internal"};
const std::set<std::string> kStateRefusals{"bad_state", "fault", "monitor_only", "not_connected"};

/// Commands that succeeded somewhere in this file (checked by the last test).
std::set<std::string>& succeeded() {
  static std::set<std::string> s;
  return s;
}

/// rig.cmd + "must succeed" + bookkeeping.
CommandReply okCmd(Rig& rig, const ClientInfo& who, const std::string& name, const json& args = json::object()) {
  CommandReply r = rig.cmd(who, name, args);
  EXPECT_TRUE(r.ok) << name << " " << args.dump() << ": " << r.error_code << " " << r.error_text;
  if (r.ok) {
    succeeded().insert(name);
    EXPECT_TRUE(r.data && r.data->is_object()) << name << ": data must be an object";
  }
  return r;
}

json data(const CommandReply& r) { return r.data ? *r.data : json(); }

const std::vector<CoreState> kAllStates{CoreState::Disconnected, CoreState::Connecting, CoreState::MonitorOnly,
                                        CoreState::Idle,         CoreState::Jog,        CoreState::Moving,
                                        CoreState::Running,      CoreState::Paused,     CoreState::Fault};

/// The job ended AND its on_done bookkeeping (state, job_done /
/// program_finish) has run and the events left with a main-loop tick.
void settle(Rig& rig) {
  ASSERT_TRUE(rig.motion.waitJobIdle(3000));
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    const CoreState s = rig.state();
    return s != CoreState::Moving && s != CoreState::Running && s != CoreState::Paused;
  }));
  sleepMs(5);
  rig.tick();
}

bool writesMotion(const std::string& w) {
  return w == "armPosition" || w.rfind("jogSpeed", 0) == 0 || (w.rfind("jogBit", 0) == 0 && w.find(" on") != std::string::npos) ||
         w == "pointMove" || w == "servo on";
}

}  // namespace

// ===========================================================================
// start-up, connect
// ===========================================================================
TEST(CoreApp, StartsDisconnectedAndConnects) {
  Rig rig;
  ASSERT_TRUE(rig.init_status.ok()) << rig.init_status.message;
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Disconnected);
  ASSERT_TRUE(rig.connect());
  EXPECT_EQ(rig.data.mirrorAllCalls(), 1) << "CONNECT SEQUENCE step 3: one mirror of all variables";
  EXPECT_GE(rig.plc.count("mirrorVariables"), 1u);
  EXPECT_GE(rig.plc.sim_queries.load(), 1);
  const auto ev = rig.out.eventsOf("plc_connect");
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_TRUE(ev[0]["data"]["ok"].get<bool>());
  EXPECT_FALSE(ev[0]["data"]["sim"].get<bool>());
  succeeded().insert("plc.connect");
  succeeded().insert("control.take");
}

TEST(CoreApp, SimModeRefusesAPeerThatIsNotTheSimulator) {
  Rig rig([](app::CoreConfig& c) { c.sim.enabled = true; });
  rig.plc.is_sim = false;
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));  // the start-up auto-connect
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Disconnected);
  const auto ev = rig.out.eventsOf("plc_connect");
  ASSERT_FALSE(ev.empty());
  EXPECT_EQ(ev.back()["data"]["code"], "sim_only");
  EXPECT_TRUE(rig.app->stateInput().sim) << "not connected: the configured mode";
}

TEST(CoreApp, RealModeFindingTheSimulatorShowsSimAndANotice) {
  Rig rig;
  rig.plc.is_sim = true;
  ASSERT_TRUE(rig.connect());
  const app::StateFrameInput in = rig.app->stateInput();
  EXPECT_TRUE(in.sim) << "the verified value, not the configured one";
  EXPECT_NE(in.notice.find("simulator"), std::string::npos);
  EXPECT_NE(in.notice_id, 0u);
}

TEST(CoreApp, MonitorOnlyWritesNothingButStop) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::MonitorOnly, rig.eng));
  rig.plc.clearWrites();
  EXPECT_EQ(rig.cmd(rig.eng, "io.set_output", {{"index", 1}, {"on", true}}).error_code, "monitor_only");
  EXPECT_EQ(rig.cmd(rig.eng, "jog.joint.start", {{"joint", 0}, {"dir", 1}, {"speed_pct", 10}}).error_code,
            "monitor_only");
  EXPECT_EQ(rig.cmd(rig.eng, "servo.set", {{"on", true}}).error_code, "monitor_only");
  EXPECT_TRUE(rig.cmd(rig.viewer, "stop").ok);
  EXPECT_EQ(rig.plc.writes(), std::vector<std::string>{"safeStop"});
}

// ===========================================================================
// the central checks for EVERY command of the catalogue
// ===========================================================================
TEST(CoreAppChecks, UnknownCommandAndRoleNone) {
  Rig rig;
  EXPECT_EQ(rig.cmd(rig.eng, "no.such").error_code, "unknown_command");
  ClientInfo nobody = Rig::client(9, "x", Role::None);
  for (const auto& spec : app::kCommandTable)
    EXPECT_EQ(rig.cmd(nobody, std::string(spec.name)).error_code, "unauthenticated") << spec.name;
}

TEST(CoreAppChecks, RoleIsCheckedBeforeEverythingElse) {
  Rig rig;
  for (const auto& spec : app::kCommandTable) {
    if (spec.min_role == Role::Operator) {
      EXPECT_EQ(rig.cmd(rig.viewer, std::string(spec.name)).error_code, "forbidden") << spec.name;
    }
    if (spec.min_role == Role::Engineer) {
      EXPECT_EQ(rig.cmd(rig.viewer, std::string(spec.name)).error_code, "forbidden") << spec.name;
      EXPECT_EQ(rig.cmd(rig.op, std::string(spec.name)).error_code, "forbidden") << spec.name;
    }
  }
}

TEST(CoreAppChecks, ControlTokenIsRequiredWhereTheTableSaysSo) {
  Rig rig;
  ASSERT_TRUE(rig.connect(rig.op));  // the operator holds the token, IDLE
  rig.plc.clearWrites();
  for (const auto& spec : app::kCommandTable) {
    if (!spec.needs_control) continue;
    const CommandReply r = rig.cmd(rig.eng, std::string(spec.name));
    EXPECT_EQ(r.error_code, "no_control") << spec.name;
  }
  EXPECT_TRUE(rig.plc.writes().empty()) << "a refused command wrote to the PLC";
}

TEST(CoreAppChecks, StateIsCheckedForEveryCommandInEveryState) {
  for (CoreState s : kAllStates) {
    Rig rig;
    ASSERT_TRUE(rig.enter(s, rig.eng)) << app::coreStateName(s) << " reached " << app::coreStateName(rig.state());
    rig.plc.clearWrites();
    const auto calls_before = rig.motion.calls().size();
    for (const auto& spec : app::kCommandTable) {
      if (spec.states & app::stateBit(s)) continue;
      const CommandReply r = rig.cmd(rig.eng, std::string(spec.name));
      EXPECT_FALSE(r.ok) << spec.name << " in " << app::coreStateName(s);
      EXPECT_EQ(kStateRefusals.count(r.error_code), 1u)
          << spec.name << " in " << app::coreStateName(s) << ": " << r.error_code;
      EXPECT_FALSE(r.error_text.empty());
      if (s == CoreState::Fault && (spec.states & app::st::I)) {
        EXPECT_EQ(r.error_code, "fault") << spec.name;
      }
      if (s == CoreState::MonitorOnly && (spec.states & app::st::I)) {
        EXPECT_EQ(r.error_code, "monitor_only") << spec.name;
      }
      if (s == CoreState::Disconnected && (spec.states & app::st::kLinked)) {
        EXPECT_EQ(r.error_code, "not_connected") << spec.name;
      }
    }
    EXPECT_TRUE(rig.plc.writes().empty()) << app::coreStateName(s);
    EXPECT_EQ(rig.motion.calls().size(), calls_before) << app::coreStateName(s);
    EXPECT_EQ(rig.state(), s);
  }
}

TEST(CoreAppChecks, AMotionCommandThatWaitedTooLongIsRefused) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const double old = steadyNowS() - 0.8;
  for (const auto& name : app::kFreshOnlyCommands) {
    const CommandReply r = rig.cmd(rig.eng, std::string(name), json::object(), old);
    if (name == "plc.connect" || name == "program.resume") continue;  // refused earlier by the state check
    EXPECT_EQ(r.error_code, "timeout") << name;
  }
  EXPECT_EQ(rig.plc.count("pointMove") + rig.plc.count("armPosition"), 0u);
  // stop is never late
  EXPECT_TRUE(rig.cmd(rig.eng, "stop", json::object(), old).ok);
}

// ===========================================================================
// one success path per command
// ===========================================================================
TEST(CoreAppCommands, Session) {
  Rig rig;
  const json hello = data(okCmd(rig, rig.viewer, "hello"));
  for (const char* k : {"api", "core", "ui", "sim", "insecure", "time", "state_rate_hz", "you", "robot", "limits",
                        "defaults", "step_types"})
    EXPECT_TRUE(hello.contains(k)) << k;
  EXPECT_EQ(hello["api"], "1.0");
  EXPECT_EQ(hello["you"]["conn"], 1);
  EXPECT_EQ(hello["robot"]["limits_deg"].size(), 6u);
  EXPECT_EQ(hello["limits"]["stale_ms"], app::kStaleCommandMs);
  EXPECT_EQ(hello["step_types"].size(), 13u);
  EXPECT_FALSE(hello["insecure"].get<bool>());
  EXPECT_EQ(data(okCmd(rig, rig.viewer, "ping", {{"t", 42.5}}))["t"], 42.5);
  EXPECT_TRUE(data(okCmd(rig, rig.viewer, "ping"))["t"].is_null());

  // account.set_password: only with a session; wrong old password = forbidden + rate-limit count
  EXPECT_EQ(rig.cmd(rig.op, "account.set_password", {{"old_password", "x"}, {"new_password", "longenough"}}).error_code,
            "forbidden");
  EXPECT_EQ(rig.cmd(rig.eng, "account.set_password", {{"old_password", "wrong"}, {"new_password", "longenough"}})
                .error_code,
            "forbidden");
  EXPECT_EQ(rig.accounts.failures, 1);
  EXPECT_EQ(rig.cmd(rig.eng, "account.set_password", {{"old_password", "engineer-pw"}, {"new_password", "short"}})
                .error_code,
            "bad_args");
  okCmd(rig, rig.eng, "account.set_password", {{"old_password", "engineer-pw"}, {"new_password", "a-new-password"}});
  EXPECT_EQ(rig.accounts.users["eng1"].password, "a-new-password");
  const auto closed = rig.out.closed();
  ASSERT_FALSE(closed.empty());
  EXPECT_EQ(closed.back(), "session other-eng1:account_changed") << "other sessions closed, not the caller's";
}

TEST(CoreAppCommands, SafetyAndConnection) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const json stop = data(okCmd(rig, rig.viewer, "stop"));
  EXPECT_TRUE(stop["stop_sent"].get<bool>());
  EXPECT_FALSE(stop["text"].get<std::string>().empty());
  rig.plc.stop_fails = true;
  const json failed = data(okCmd(rig, rig.viewer, "stop"));
  EXPECT_FALSE(failed["stop_sent"].get<bool>()) << "ok: true, but the write is not confirmed";
  rig.plc.stop_fails = false;

  EXPECT_EQ(data(okCmd(rig, rig.eng, "reset"))["state"], "IDLE");
  EXPECT_EQ(rig.plc.count("resetAlarm"), 1u);
  okCmd(rig, rig.eng, "servo.set", {{"on", true}});
  EXPECT_EQ(rig.plc.count("armPosition"), 1u);
  okCmd(rig, rig.eng, "servo.set", {{"on", false}});
  EXPECT_EQ(rig.plc.count("servo off"), 1u);

  rig.plc.clearWrites();
  okCmd(rig, rig.eng, "plc.disconnect");
  EXPECT_EQ(rig.plc.writes().front(), "safeStop") << "safe stop first";
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Disconnected);
  // an operator connects only with the stored settings
  ASSERT_TRUE(rig.cmd(rig.eng, "control.release").ok);
  ASSERT_TRUE(rig.cmd(rig.op, "control.take").ok);
  EXPECT_EQ(rig.cmd(rig.op, "plc.connect", {{"ip", "10.0.0.1"}}).error_code, "forbidden");
  EXPECT_EQ(data(okCmd(rig, rig.op, "plc.connect"))["connecting"], true);
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

TEST(CoreAppCommands, EngineerConnectStoresTheAddress) {
  Rig rig;
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  EXPECT_EQ(rig.cmd(rig.eng, "plc.connect", {{"ip", "not an ip!"}}).error_code, "bad_args");
  EXPECT_EQ(rig.cmd(rig.eng, "plc.connect", {{"port", 0}}).error_code, "bad_args");
  okCmd(rig, rig.eng, "plc.connect", {{"ip", "192.168.3.99"}, {"port", 5020}, {"unit_id", 2}});
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  const json s = data(okCmd(rig, rig.viewer, "settings.get"))["settings"];
  EXPECT_EQ(s["plc_ip"], "192.168.3.99");
  EXPECT_EQ(s["plc_port"], 5020);
  EXPECT_EQ(s["plc_unit_id"], 2);
  EXPECT_TRUE(std::filesystem::exists(rig.dir.path() + "/settings.json"));
}

TEST(CoreAppCommands, JointJog) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const json started = data(okCmd(rig, rig.eng, "jog.joint.start", {{"joint", 2}, {"dir", -1}, {"speed_pct", 20}}));
  const uint64_t session = started["session"].get<uint64_t>();
  EXPECT_GT(session, 0u);
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Jog);
  EXPECT_EQ(rig.motion.count("jogStartJoint 2 -1 20"), 1u);
  EXPECT_TRUE(data(okCmd(rig, rig.eng, "jog.keepalive", {{"session", session}}))["active"].get<bool>());
  EXPECT_FALSE(data(okCmd(rig, rig.eng, "jog.keepalive", {{"session", session + 7}}))["active"].get<bool>());
  okCmd(rig, rig.eng, "jog.stop", {{"session", session + 7}});  // a late stop of another button: no-op
  EXPECT_TRUE(rig.motion.jogActive());
  okCmd(rig, rig.eng, "jog.stop", {{"session", session}});
  EXPECT_FALSE(rig.motion.jogActive());
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_EQ(rig.out.eventsOf("jog_done").size(), 1u);
}

TEST(CoreAppCommands, JogDeadmanEndsTheJogState) {
  Rig rig([](app::CoreConfig& c) { c.motion.jog_keepalive_timeout_ms = 150; });
  ASSERT_TRUE(rig.connect());
  okCmd(rig, rig.eng, "jog.joint.start", {{"joint", 0}, {"dir", 1}, {"speed_pct", 5}});
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Jog);
  sleepMs(250);
  rig.tick();
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_FALSE(rig.out.eventsOf("jog_deadman").empty());
}

TEST(CoreAppCommands, CartesianJog) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  okCmd(rig, rig.eng, "jog.cart.start",
        {{"axis", "rz"}, {"dir", 1}, {"frame", "tool"}, {"mode", "step"}, {"step", 5}, {"speed_mms", 300.0 - 50}});
  EXPECT_EQ(rig.motion.count("jogStartCartStep rz 0.0872"), 1u) << "5 deg -> rad";
  okCmd(rig, rig.eng, "jog.stop");
  const json hold = data(okCmd(rig, rig.eng, "jog.cart.start",
                               {{"axis", "x"}, {"dir", -1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 40}}));
  EXPECT_GT(hold["session"].get<uint64_t>(), 0u);
  okCmd(rig, rig.eng, "jog.stop");
  // the tool pose must be trustworthy: no planner -> refused before anything starts
  rig.planner.is_ready = false;
  EXPECT_EQ(rig.cmd(rig.eng, "jog.cart.start",
                    {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 1}, {"speed_mms", 40}})
                .error_code,
            "planner_unavailable");
}

TEST(CoreAppCommands, ManualMotion) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  okCmd(rig, rig.eng, "move.joints", {{"joints_deg", {1, 2, 3, 4, 5, 6}}, {"speed_pct", 30}});
  ASSERT_TRUE(rig.motion.waitJobIdle(3000));
  ASSERT_TRUE(waitFor([&] {
    rig.tick();
    return !rig.out.eventsOf("job_done").empty();
  }));
  EXPECT_EQ(rig.state(), CoreState::Idle);
  auto done = rig.out.eventsOf("job_done");
  ASSERT_EQ(done.size(), 1u);
  EXPECT_EQ(done[0]["data"]["kind"], "move.joints");
  EXPECT_TRUE(done[0]["data"]["ok"].get<bool>());
  // the planned path of the move is kept for path.get
  const json path = data(okCmd(rig, rig.viewer, "path.get"));
  EXPECT_GT(path["rev"].get<uint64_t>(), 0u);
  ASSERT_EQ(path["joints_deg"].size(), 2u);
  EXPECT_EQ(path["joints_deg"][1][5], 6.0);
  EXPECT_EQ(path["times_s"].size(), 2u);

  EXPECT_EQ(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 500, 0, 0, 0, 0}}, {"speed_pct", 30}}).error_code,
            "target_limit");
  okCmd(rig, rig.eng, "move.pose", {{"pos_mm", {100, 50, 200}}, {"rpy_deg", {0, 10, 0}}, {"speed_pct", 20}});
  settle(rig);
  okCmd(rig, rig.eng, "move.pose",
        {{"pos_mm", {100, 50, 200}}, {"rpy_deg", {0, 10, 0}}, {"speed_pct", 20}, {"linear", true}});
  settle(rig);
  EXPECT_EQ(rig.motion.count("moveLinear 20 retries 0/0"), 1u) << "linear go-to: no retries";

  store::Point p;
  p.name = "A";
  rig.data.putPoint(p);
  okCmd(rig, rig.eng, "move.point", {{"name", "A"}, {"speed_pct", 40}});
  settle(rig);
  EXPECT_EQ(rig.cmd(rig.eng, "move.point", {{"name", "B"}, {"speed_pct", 40}}).error_code, "not_found");

  okCmd(rig, rig.eng, "move.bend", {{"angle_deg", -30}, {"speed_dps", 5}, {"offset_mm", {0, 0, 150}}});
  settle(rig);
  EXPECT_EQ(rig.cmd(rig.eng, "move.bend", {{"angle_deg", 30}, {"speed_dps", 5}, {"point", "A"}}).error_code,
            "bad_args")
      << "point A is not a die point";
  p.name = "DIE";
  p.kind = store::kDieKind;
  rig.data.putPoint(p);
  okCmd(rig, rig.eng, "move.bend", {{"angle_deg", 30}, {"speed_dps", 15}, {"point", "DIE"}});
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Idle);
  // a second motion while one runs is refused by the state
  rig.motion.hold_moves = true;
  okCmd(rig, rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 30}});
  EXPECT_EQ(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 30}}).error_code,
            "bad_state");
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Moving);
  EXPECT_TRUE(rig.app->stateInput().job.active);
  okCmd(rig, rig.viewer, "stop");
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Idle);
  done = rig.out.eventsOf("job_done");
  EXPECT_EQ(done.back()["data"]["code"], "aborted");
}

TEST(CoreAppCommands, StartRefusalsOfThePlc) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.plc.start_blocked_estop = true;
  EXPECT_EQ(rig.cmd(rig.eng, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 30}}).error_code,
            "estop");
  EXPECT_EQ(rig.state(), CoreState::Idle) << "nothing begun";
  rig.data.putProgram("P", 2);
  ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "P"}}).ok);
  EXPECT_EQ(rig.cmd(rig.eng, "program.run").error_code, "estop");
  EXPECT_EQ(rig.seq.prepared.load(), 0);
}

TEST(CoreAppCommands, Points) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.plc.edit([](plc::StatusSnapshot& s) { s.actual_model_deg = {10, 20, 30, 0, 15, 5}; });
  const json taught = data(okCmd(rig, rig.eng, "points.teach", {{"name", "  P1 "}}));
  EXPECT_EQ(taught["point"]["name"], "P1");
  EXPECT_NEAR(taught["point"]["joints_deg"][1].get<double>(), 20.0, 1e-9);
  EXPECT_EQ(rig.cmd(rig.eng, "points.teach", {{"name", "P1"}}).error_code, "exists");
  okCmd(rig, rig.eng, "points.teach", {{"name", "P1"}, {"overwrite", true}});
  const json list = data(okCmd(rig, rig.viewer, "points.list"));
  EXPECT_EQ(list["points"].size(), 1u);
  EXPECT_GT(list["rev"].get<uint64_t>(), 0u);
  rig.tick();  // events leave with the main loop
  EXPECT_FALSE(rig.out.eventsOf("points_changed").empty());

  // references in the open program follow a rename
  ASSERT_TRUE(rig.cmd(rig.eng, "program.new").ok);
  const uint64_t rev = rig.app->stateInput().program.rev;
  ASSERT_TRUE(
      rig.cmd(rig.eng, "program.step.add", {{"rev", rev}, {"step", {{"type", "MOVEJ"}, {"point_ref", "P1"}}}}).ok);
  EXPECT_EQ(data(okCmd(rig, rig.eng, "points.rename", {{"name", "P1"}, {"new_name", "P2"}}))["renamed_refs"], 1);
  EXPECT_EQ(rig.cmd(rig.eng, "points.rename", {{"name", "nope"}, {"new_name", "P3"}}).error_code, "not_found");
  EXPECT_EQ(data(okCmd(rig, rig.eng, "points.delete", {{"name", "P2"}}))["used_by"], 1);
  EXPECT_EQ(rig.cmd(rig.eng, "points.delete", {{"name", "P2"}}).error_code, "not_found");

  // no pose: the verified tool pose is required
  rig.motion.pose_fails = true;
  EXPECT_EQ(rig.cmd(rig.eng, "points.teach", {{"name", "P9"}}).error_code, "no_pose");
  // the store's io_error passes through, the point is in memory only
  rig.motion.pose_fails = false;
  rig.data.fail_point_save = true;
  EXPECT_EQ(rig.cmd(rig.eng, "points.teach", {{"name", "P9"}}).error_code, "io_error");
}

TEST(CoreAppCommands, Calibration) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  EXPECT_TRUE(data(okCmd(rig, rig.viewer, "calib.get"))["solution"].is_null());
  for (int i = 0; i < 3; ++i) {
    rig.plc.edit([i](plc::StatusSnapshot& s) { s.actual_model_deg = {10.0 * i, 5, 5, 20.0 * i, 10, 0}; });
    okCmd(rig, rig.eng, "calib.add_sample");
  }
  json session = data(okCmd(rig, rig.viewer, "calib.get"));
  EXPECT_EQ(session["samples"].size(), 3u);
  EXPECT_FALSE(session["solution"].is_null());
  EXPECT_EQ(rig.app->stateInput().calib_rev, 3u);
  EXPECT_EQ(data(okCmd(rig, rig.eng, "calib.remove_last"))["samples"].size(), 2u);
  EXPECT_EQ(rig.cmd(rig.eng, "calib.save", {{"name", "DIE"}}).error_code, "calibration");
  okCmd(rig, rig.eng, "calib.add_sample");
  rig.motion.calib_low_quality = true;
  EXPECT_EQ(rig.cmd(rig.eng, "calib.save", {{"name", "DIE"}}).error_code, "calibration");
  const json saved = data(okCmd(rig, rig.eng, "calib.save", {{"name", "DIE"}, {"accept_low_quality", true}}));
  EXPECT_EQ(saved["point"]["kind"], "die");
  EXPECT_TRUE(saved.contains("rms_mm"));
  EXPECT_TRUE(data(okCmd(rig, rig.viewer, "calib.get"))["samples"].empty()) << "the session is done";
  okCmd(rig, rig.eng, "calib.add_sample");
  EXPECT_TRUE(data(okCmd(rig, rig.eng, "calib.clear"))["samples"].empty());
  rig.motion.calib_spread_deg = 5.0;
  for (int i = 0; i < 3; ++i) okCmd(rig, rig.eng, "calib.add_sample");
  const CommandReply degenerate = rig.cmd(rig.eng, "calib.save", {{"name", "D2"}});
  EXPECT_EQ(degenerate.error_code, "calibration");
  EXPECT_NE(degenerate.error_text.find("spread"), std::string::npos) << degenerate.error_text;
}

TEST(CoreAppCommands, VariablesAndOutputs) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const json set = data(okCmd(rig, rig.eng, "vars.set", {{"index", 3}, {"value", -32768}}));
  EXPECT_EQ(set["value"], -32768);
  EXPECT_EQ(rig.plc.count("mirrorVariable 3 -32768"), 1u);
  EXPECT_EQ(rig.app->stateInput().vars[3], -32768);
  EXPECT_EQ(rig.cmd(rig.eng, "vars.set", {{"index", 16}, {"value", 1}}).error_code, "bad_args");
  EXPECT_EQ(rig.cmd(rig.eng, "vars.set", {{"index", 1}, {"value", 32768}}).error_code, "bad_args");
  okCmd(rig, rig.eng, "vars.reset");
  EXPECT_EQ(rig.app->stateInput().vars[3], 0);

  const json out = data(okCmd(rig, rig.eng, "io.set_output", {{"index", 15}, {"on", true}}));
  EXPECT_EQ(out, json({{"index", 15}, {"on", true}}));
  EXPECT_EQ(rig.plc.count("writeOutput 15 on"), 1u);
  // allowed in FAULT (release a gripper after an E-stop)
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
  rig.tick();
  ASSERT_EQ(rig.state(), CoreState::Fault);
  okCmd(rig, rig.eng, "io.set_output", {{"index", 15}, {"on", false}});
  // vars.set allowed while PAUSED, refused while RUNNING
}

TEST(CoreAppCommands, VariableMetadata) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  // list: every role, 16 default entries, the revision of the state frame
  const json list = data(okCmd(rig, rig.viewer, "vars.meta.list"));
  EXPECT_EQ(list["rev"], 1);
  ASSERT_EQ(list["meta"].size(), 16u);
  for (const json& m : list["meta"])
    EXPECT_EQ(m, (json{{"name", ""}, {"kind", "value"}, {"target", 0}, {"show_on_run", false}}));
  EXPECT_EQ(rig.app->stateInput().vars_meta_rev, 1u);
  EXPECT_EQ(rig.cmd(rig.viewer, "vars.meta.list", {{"x", 1}}).error_code, "bad_args");

  // set: engineer + control token
  EXPECT_EQ(rig.cmd(rig.op, "vars.meta.set", {{"index", 0}, {"name", "x"}}).error_code, "forbidden");
  const json set = data(okCmd(rig, rig.eng, "vars.meta.set",
                              {{"index", 0}, {"name", " Parts made "}, {"kind", "counter"}, {"target", 10000},
                               {"show_on_run", true}}));
  EXPECT_EQ(set, (json{{"index", 0},
                       {"meta", {{"name", "Parts made"}, {"kind", "counter"}, {"target", 10000}, {"show_on_run", true}}},
                       {"rev", 2}}));
  EXPECT_EQ(rig.app->stateInput().vars_meta_rev, 2u);
  EXPECT_EQ(app::buildStateFrame(rig.app->stateInput())["vars_meta_rev"], 2);
  rig.tick();
  const auto ev = rig.out.eventsOf("vars_meta_changed");
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0]["data"], (json{{"rev", 2}, {"index", 0}}));

  // omitted keys keep their value; show_on_run is exclusive
  const json d3 = data(okCmd(rig, rig.eng, "vars.meta.set", {{"index", 3}, {"show_on_run", true}}));
  EXPECT_EQ(d3["meta"]["name"], "");
  EXPECT_EQ(d3["rev"], 3);
  const json again = data(okCmd(rig, rig.viewer, "vars.meta.list"));
  EXPECT_EQ(again["rev"], 3);
  EXPECT_FALSE(again["meta"][0]["show_on_run"].get<bool>());
  EXPECT_EQ(again["meta"][0]["name"], "Parts made");
  EXPECT_TRUE(again["meta"][3]["show_on_run"].get<bool>());
  // the same value again changes nothing
  EXPECT_EQ(data(okCmd(rig, rig.eng, "vars.meta.set", {{"index", 3}, {"show_on_run", true}}))["rev"], 3);

  // bad arguments: nothing changes
  for (const json& args : std::vector<json>{
           {{"index", 16}, {"name", "x"}},
           {{"index", -1}},
           {{"name", "x"}},
           {{"index", 1}, {"name", std::string(33, 'n')}},
           {{"index", 1}, {"name", "a\nb"}},
           {{"index", 1}, {"name", 5}},
           {{"index", 1}, {"kind", "timer"}},
           {{"index", 1}, {"target", -1}},
           {{"index", 1}, {"target", 32768}},
           {{"index", 1}, {"target", 1.5}},
           {{"index", 1}, {"show_on_run", 1}},
           {{"index", 1}, {"value", 3}},
       }) {
    const CommandReply r = rig.cmd(rig.eng, "vars.meta.set", args);
    EXPECT_EQ(r.error_code, "bad_args") << args.dump();
  }
  EXPECT_EQ(rig.app->stateInput().vars_meta_rev, 3u);

  // a failed save: io_error, but the change is in memory and counted
  rig.data.fail_meta_save = true;
  const CommandReply failed = rig.cmd(rig.eng, "vars.meta.set", {{"index", 5}, {"name", "kept"}});
  EXPECT_EQ(failed.error_code, "io_error");
  EXPECT_EQ(rig.app->stateInput().vars_meta_rev, 4u);
  EXPECT_EQ(data(okCmd(rig, rig.viewer, "vars.meta.list"))["meta"][5]["name"], "kept");
  rig.data.fail_meta_save = false;
}

TEST(CoreAppCommands, VariableMetadataWhileRunningButNotTheValues) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Running, rig.eng));
  EXPECT_EQ(rig.cmd(rig.eng, "vars.set", {{"index", 0}, {"value", 1}}).error_code, "bad_state");
  okCmd(rig, rig.eng, "vars.meta.set", {{"index", 0}, {"name", "Parts made"}});
  okCmd(rig, rig.viewer, "vars.meta.list");
  EXPECT_EQ(rig.state(), CoreState::Running);
  // refused while something moves on our behalf
  rig.seq.hold = false;
  settle(rig);
  Rig moving;
  ASSERT_TRUE(moving.enter(CoreState::Moving, moving.eng));
  EXPECT_EQ(moving.cmd(moving.eng, "vars.meta.set", {{"index", 0}, {"name", "x"}}).error_code, "bad_state");
  okCmd(moving, moving.viewer, "vars.meta.list");
}

TEST(CoreAppCommands, ProgramFilesAndTheOpenProgram) {
  Rig rig;
  rig.data.putProgram("A3", 3);
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  const json list = data(okCmd(rig, rig.viewer, "programs.list"));
  ASSERT_EQ(list["programs"].size(), 1u);
  EXPECT_EQ(list["programs"][0]["name"], "A3");
  const json read = data(okCmd(rig, rig.viewer, "programs.read", {{"name", "A3"}}));
  EXPECT_EQ(read["steps"].size(), 3u);
  EXPECT_EQ(rig.cmd(rig.viewer, "programs.read", {{"name", "../etc/passwd"}}).error_code, "bad_name");
  EXPECT_EQ(rig.cmd(rig.viewer, "programs.read", {{"name", std::string(1000, 'a')}}).error_code, "bad_name");
  EXPECT_EQ(rig.cmd(rig.viewer, "programs.read", {{"name", "nope"}}).error_code, "not_found");

  json doc = data(okCmd(rig, rig.eng, "program.open", {{"name", "A3"}}));
  EXPECT_EQ(doc["name"], "A3");
  EXPECT_FALSE(doc["dirty"].get<bool>());
  uint64_t rev = doc["rev"];
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.add", {{"rev", rev + 1}, {"step", {{"type", "DELAY"}}}}).error_code,
            "stale_rev");
  json r = data(okCmd(rig, rig.eng, "program.step.add", {{"rev", rev}, {"step", {{"type", "DELAY"}, {"name", "D"}}}, {"index", 0}}));
  EXPECT_EQ(r["index"], 0);
  rev = r["rev"];
  EXPECT_TRUE(data(okCmd(rig, rig.viewer, "program.get"))["dirty"].get<bool>());
  EXPECT_EQ(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}).error_code, "unsaved_changes");
  EXPECT_EQ(rig.cmd(rig.eng, "program.new").error_code, "unsaved_changes");

  rev = data(okCmd(rig, rig.eng, "program.step.update",
                   {{"rev", rev}, {"index", 0}, {"step", {{"name", "D0"}}}, {"merge", true}}))["rev"];
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.update", {{"rev", rev}, {"index", 9}, {"step", {{"type", "DELAY"}}}})
                .error_code,
            "bad_args");
  r = data(okCmd(rig, rig.eng, "program.step.move", {{"rev", rev}, {"indices", {0, 1}}, {"delta", 1}}));
  EXPECT_EQ(r["indices"], json({1, 2}));
  rev = r["rev"];
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.move", {{"rev", rev}, {"indices", {0}}, {"delta", -1}}).error_code,
            "bad_args");
  r = data(okCmd(rig, rig.eng, "program.step.duplicate", {{"rev", rev}, {"indices", {1}}}));
  EXPECT_EQ(r["indices"], json({2}));
  rev = r["rev"];
  doc = data(okCmd(rig, rig.viewer, "program.get"));
  ASSERT_EQ(doc["steps"].size(), 5u);
  EXPECT_EQ(doc["steps"][2]["name"], "D0_1");
  rev = data(okCmd(rig, rig.eng, "program.step.delete", {{"rev", rev}, {"indices", {2, 4}}}))["rev"];
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.delete", {{"rev", rev}, {"indices", {0, 0}}}).error_code, "bad_args");

  // record needs the pose -> a PLC link
  EXPECT_EQ(rig.cmd(rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEJ"}}).error_code, "not_connected");
  ASSERT_TRUE(rig.cmd(rig.eng, "plc.connect").ok);
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  rig.tick();
  r = data(okCmd(rig, rig.eng, "program.step.record", {{"rev", rev}, {"kind", "MOVEL"}, {"speed_pct", 20}}));
  EXPECT_EQ(r["step"]["type"], "MOVEL");
  EXPECT_EQ(r["step"]["name"], "L004");
  rev = r["rev"];

  EXPECT_EQ(rig.cmd(rig.eng, "program.save", {{"name", "A3"}, {"overwrite", false}}).ok, true) << "same name";
  succeeded().insert("program.save");
  EXPECT_EQ(rig.cmd(rig.eng, "program.save", {{"name", "B"}}).ok, true);
  rig.data.putProgram("C", 1);
  EXPECT_EQ(rig.cmd(rig.eng, "program.save", {{"name", "C"}}).error_code, "exists");
  EXPECT_EQ(rig.cmd(rig.eng, "program.save", {{"name", ".hidden"}}).error_code, "bad_name");
  rig.tick();
  EXPECT_FALSE(rig.out.eventsOf("programs_changed").empty());

  okCmd(rig, rig.eng, "programs.delete", {{"name", "B"}});
  doc = data(okCmd(rig, rig.viewer, "program.get"));
  EXPECT_EQ(doc["name"], "") << "the open program was deleted: it stays open as unsaved";
  EXPECT_TRUE(doc["dirty"].get<bool>());
  doc = data(okCmd(rig, rig.eng, "program.new", {{"discard", true}}));
  EXPECT_TRUE(doc["steps"].empty());
  EXPECT_EQ(rig.cmd(rig.eng, "program.save").error_code, "bad_name") << "unsaved and no name given";
}

TEST(CoreAppCommands, RunPauseResumeLoop) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  EXPECT_EQ(rig.cmd(rig.eng, "program.run").error_code, "program_error") << "empty program";
  rig.data.putProgram("A3", 3);
  ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}).ok);
  okCmd(rig, rig.eng, "program.set_loop", {{"loop", true}, {"loop_count", 3}});
  EXPECT_EQ(rig.seq.loopSetting(), std::make_pair(true, 3));
  okCmd(rig, rig.eng, "program.run", {{"loop", false}});
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Idle);
  auto fin = rig.out.eventsOf("program_finish");
  ASSERT_EQ(fin.size(), 1u);
  EXPECT_TRUE(fin[0]["data"]["ok"].get<bool>());
  EXPECT_EQ(rig.plc.count("pointMove"), 3u);

  EXPECT_EQ(rig.cmd(rig.eng, "program.run_to", {{"index", 3}}).error_code, "bad_args");
  okCmd(rig, rig.eng, "program.run_to", {{"index", 1}});
  settle(rig);
  EXPECT_TRUE(rig.seq.lastRequest().single);
  EXPECT_EQ(rig.seq.lastRequest().start_index, 1);

  rig.seq.prepare_error_code = "program_error";
  rig.seq.prepare_error_text = "CALL 'x': recursive call";
  EXPECT_EQ(rig.cmd(rig.eng, "program.run").error_code, "program_error");
  EXPECT_EQ(rig.state(), CoreState::Idle);
  rig.seq.prepare_error_code.clear();

  // pause / resume
  rig.seq.hold = true;
  okCmd(rig, rig.eng, "program.run");
  ASSERT_TRUE(waitFor([&] { return rig.seq.running(); }));
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Running);
  EXPECT_EQ(rig.cmd(rig.eng, "vars.set", {{"index", 0}, {"value", 1}}).error_code, "bad_state");
  okCmd(rig, rig.eng, "program.pause");
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Paused);
  okCmd(rig, rig.eng, "vars.set", {{"index", 0}, {"value", 1}});
  okCmd(rig, rig.eng, "program.resume");
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Running);
  rig.seq.hold = false;
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

/// OPEN_ISSUES seq review SR1: two run commands close together - exactly one
/// starts, the other is refused by the state, and the loser neither replaces
/// the staged run nor changes its loop setting.
TEST(CoreAppCommands, TwoRacingRunsStartExactlyOne) {
  for (int round = 0; round < 40; ++round) {
    Rig rig;
    ASSERT_TRUE(rig.connect());
    rig.data.putProgram("A3", 3);
    ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}).ok);
    rig.seq.hold = true;
    CommandReply ra, rb;
    std::thread ta([&] { ra = rig.cmd(rig.eng, "program.run", {{"loop", true}, {"loop_count", 7}}); });
    std::thread tb([&] { rb = rig.cmd(rig.eng, "program.run_to", {{"index", 2}}); });
    ta.join();
    tb.join();
    ASSERT_NE(ra.ok, rb.ok) << ra.error_code << " / " << rb.error_code;
    EXPECT_EQ((ra.ok ? rb : ra).error_code, "bad_state");
    EXPECT_EQ(rig.seq.prepared.load(), 1) << "the loser never reached prepare()";
    ASSERT_TRUE(waitFor([&] { return rig.seq.running(); }));
    const seq::RunRequest req = rig.seq.lastRequest();
    if (ra.ok) {
      EXPECT_FALSE(req.single);
      EXPECT_TRUE(req.loop);
      EXPECT_EQ(req.loop_count, 7);
    } else {
      EXPECT_TRUE(req.single);
      EXPECT_EQ(req.start_index, 2);
      EXPECT_EQ(rig.seq.loopSetting(), std::make_pair(false, 0)) << "the refused run changed the loop";
    }
    rig.seq.hold = false;
    settle(rig);
  }
}

/// OPEN_ISSUES seq review SR4: a program that floods info events (a tight
/// LABEL / JUMP loop dispatches ~100 steps/s) cannot push the reason of a
/// stop out of the history.
TEST(CoreAppCommands, InfoFloodKeepsTheErrorsInTheHistory) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
  rig.tick();
  ASSERT_EQ(rig.state(), CoreState::Fault);
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = false; });
  ASSERT_TRUE(rig.cmd(rig.eng, "reset").ok);
  rig.data.putProgram("LOOP", 1500);
  ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "LOOP"}}).ok);
  ASSERT_TRUE(rig.cmd(rig.eng, "program.run").ok);
  settle(rig);
  const json all = data(okCmd(rig, rig.viewer, "log.history", {{"limit", 1000}}))["events"];
  EXPECT_GE(all.size(), 500u) << "the info ring is full";
  const json warn = data(okCmd(rig, rig.viewer, "log.history", {{"limit", 1000}, {"min_level", "warn"}}))["events"];
  const bool kept = std::any_of(warn.begin(), warn.end(), [](const json& e) {
    return e["code"] == "core_state" && e["level"] == "error";
  });
  EXPECT_TRUE(kept) << "the FAULT entry was pushed out by 1500 step_dispatch events";
}

TEST(CoreAppCommands, MonitorLogsNotice) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const json regs = data(okCmd(rig, rig.viewer, "monitor.registers"));
  EXPECT_TRUE(regs["rows"].is_array());
  EXPECT_FALSE(regs["rows"].empty());
  EXPECT_TRUE(regs.contains("age_ms"));
  EXPECT_TRUE(regs.contains("t"));
  EXPECT_EQ(regs["last_reject"]["code"], 0);

  EXPECT_EQ(data(okCmd(rig, rig.viewer, "path.get")),
            json({{"rev", 0}, {"label", ""}, {"joints_deg", json::array()}, {"times_s", json::array()}}));

  rig.tick();
  const json hist = data(okCmd(rig, rig.viewer, "log.history", {{"limit", 1000}, {"min_level", "info"}}));
  EXPECT_FALSE(hist["events"].empty());
  for (const auto& e : hist["events"]) EXPECT_EQ(e["type"], "event");
  EXPECT_EQ(rig.cmd(rig.viewer, "log.history", {{"limit", 0}}).error_code, "bad_args");
  EXPECT_EQ(rig.cmd(rig.viewer, "log.history", {{"min_level", "debug"}}).error_code, "bad_args");
  // auth events: engineers only, live and in the history
  rig.app->onAuthEvent({server::AuthEvent::Kind::LoginFailed, "", Role::None, "10.1.1.1:5555"});
  rig.tick();
  ASSERT_FALSE(rig.out.restricted().empty());
  EXPECT_EQ(rig.out.restricted().back()["_min_role"], "engineer");
  EXPECT_EQ(rig.out.restricted().back()["data"]["remote"], "10.1.1.1");
  auto has_auth = [](const json& events) {
    return std::any_of(events.begin(), events.end(), [](const json& e) { return e["source"] == "auth"; });
  };
  EXPECT_FALSE(has_auth(data(okCmd(rig, rig.op, "log.history"))["events"]));
  EXPECT_TRUE(has_auth(data(okCmd(rig, rig.eng, "log.history"))["events"]));

  // notice: a stale id changes nothing, the right one clears it for everyone
  Rig n;
  n.app->tick(steadyNowS());
  ASSERT_TRUE(n.connect());
  n.plc.is_sim = true;
  okCmd(n, n.eng, "plc.disconnect");
  n.tick();
  okCmd(n, n.eng, "plc.connect");
  ASSERT_TRUE(n.app->waitConnectorIdle(3000));
  const uint64_t id = n.app->stateInput().notice_id;
  ASSERT_NE(id, 0u);
  okCmd(n, n.op, "notice.dismiss", {{"id", id + 1}});
  EXPECT_EQ(n.app->stateInput().notice_id, id);
  okCmd(n, n.op, "notice.dismiss", {{"id", id}});
  EXPECT_EQ(n.app->stateInput().notice_id, 0u);
  EXPECT_EQ(n.app->stateInput().notice, "");
}

TEST(CoreAppCommands, MotionLog) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  EXPECT_EQ(rig.cmd(rig.eng, "motionlog.stop").error_code, "bad_state");
  okCmd(rig, rig.eng, "motionlog.start");
  EXPECT_EQ(rig.cmd(rig.eng, "motionlog.start").error_code, "busy");
  okCmd(rig, rig.eng, "move.joints", {{"joints_deg", {1, 0, 0, 0, 0, 0}}, {"speed_pct", 30}});
  settle(rig);
  for (int i = 0; i < 5; ++i) {
    rig.tick();
    sleepMs(45);
  }
  EXPECT_TRUE(rig.app->stateInput().motion_log_active);
  EXPECT_GT(rig.app->stateInput().motion_log_rows, 0u);
  const json stopped = data(okCmd(rig, rig.eng, "motionlog.stop"));
  EXPECT_TRUE(stopped["saving"].get<bool>());
  ASSERT_TRUE(rig.app->waitConnectorIdle(5000));
  rig.tick();
  const auto ev = rig.out.eventsOf("motion_log");
  ASSERT_GE(ev.size(), 2u);
  EXPECT_TRUE(ev.back()["data"]["ok"].get<bool>());
  EXPECT_EQ(ev.back()["data"]["files"].size(), 3u) << ev.back().dump();
  const json files = data(okCmd(rig, rig.viewer, "motionlog.list"))["files"];
  EXPECT_EQ(files.size(), 3u);
  EXPECT_EQ(files[0]["url"].get<std::string>().rfind("/api/motion_logs/", 0), 0u);
}

TEST(CoreAppCommands, Settings) {
  Rig rig;
  EXPECT_TRUE(data(okCmd(rig, rig.op, "settings.get"))["config"].empty()) << "config only for an engineer";
  EXPECT_TRUE(data(okCmd(rig, rig.viewer, "settings.get"))["config"].empty());
  EXPECT_TRUE(data(okCmd(rig, rig.eng, "settings.get"))["config"].contains("server"));
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take").ok);
  EXPECT_EQ(rig.cmd(rig.eng, "settings.set", {{"plc_port", 0}}).error_code, "bad_args");
  EXPECT_EQ(rig.cmd(rig.eng, "settings.set", {{"default_speed_pct", 50}, {"bogus", 1}}).error_code, "bad_args");
  EXPECT_EQ(data(okCmd(rig, rig.viewer, "settings.get"))["settings"]["default_speed_pct"], 30) << "all-or-nothing";
  const json set = data(okCmd(rig, rig.eng, "settings.set", {{"default_speed_pct", 55}, {"servo_max_dps", 40.0}}));
  EXPECT_EQ(set["settings"]["default_speed_pct"], 55);
  EXPECT_EQ(data(okCmd(rig, rig.viewer, "hello"))["defaults"]["speed_pct"], 55);
  EXPECT_EQ(rig.out.eventsOf("settings_changed").size() + 0, 0u) << "events leave at the next tick";
  rig.tick();
  EXPECT_EQ(rig.out.eventsOf("settings_changed").size(), 1u);
  // persisted and loaded by a new core
  Rig again([&](app::CoreConfig& c) { c.paths.data_dir = rig.dir.path(); });
  EXPECT_EQ(data(okCmd(again, again.viewer, "settings.get"))["settings"]["default_speed_pct"], 55);
}

TEST(CoreAppCommands, UsersAndClients) {
  Rig rig;
  EXPECT_EQ(data(okCmd(rig, rig.eng, "users.list"))["users"].size(), 2u);
  EXPECT_EQ(rig.cmd(rig.eng, "users.add", {{"name", "local"}, {"password", "12345678"}, {"role", "viewer"}}).error_code,
            "bad_args");
  EXPECT_EQ(rig.cmd(rig.eng, "users.add", {{"name", "v1"}, {"password", "short"}, {"role", "viewer"}}).error_code,
            "bad_args");
  EXPECT_EQ(rig.cmd(rig.eng, "users.add", {{"name", "v1"}, {"password", "12345678"}, {"role", "boss"}}).error_code,
            "bad_args");
  okCmd(rig, rig.eng, "users.add", {{"name", "v1"}, {"password", "12345678"}, {"role", "viewer"}});
  EXPECT_EQ(rig.cmd(rig.eng, "users.add", {{"name", "v1"}, {"password", "12345678"}, {"role", "viewer"}}).error_code,
            "exists");
  okCmd(rig, rig.eng, "users.set_password", {{"name", "v1"}, {"password", "87654321"}});
  okCmd(rig, rig.eng, "users.set_role", {{"name", "v1"}, {"role", "operator"}});
  okCmd(rig, rig.eng, "users.set_disabled", {{"name", "v1"}, {"disabled", true}});
  okCmd(rig, rig.eng, "users.remove", {{"name", "v1"}});
  EXPECT_EQ(rig.cmd(rig.eng, "users.remove", {{"name", "eng1"}}).error_code, "last_engineer");
  EXPECT_EQ(rig.cmd(rig.eng, "users.set_role", {{"name", "eng1"}, {"role", "viewer"}}).error_code, "last_engineer");
  EXPECT_EQ(rig.cmd(rig.eng, "users.remove", {{"name", "ghost"}}).error_code, "not_found");
  const auto closed = rig.out.closed();
  EXPECT_NE(std::find(closed.begin(), closed.end(), "user v1:account_changed"), closed.end());

  // clients
  ASSERT_TRUE(rig.cmd(rig.op, "control.take").ok);
  const json clients = data(okCmd(rig, rig.eng, "clients.list"))["clients"];
  ASSERT_EQ(clients.size(), 3u);
  for (const auto& c : clients) EXPECT_EQ(c["holds_control"].get<bool>(), c["conn"] == 2) << c.dump();
  EXPECT_EQ(rig.cmd(rig.eng, "clients.kick", {{"conn", 3}}).error_code, "bad_args") << "own connection";
  EXPECT_EQ(rig.cmd(rig.eng, "clients.kick", {{"conn", 99}}).error_code, "not_found");
  okCmd(rig, rig.eng, "clients.kick", {{"conn", 2}});
  EXPECT_FALSE(rig.app->stateInput().control.has_value()) << "the kicked holder lost the token";
  EXPECT_EQ(rig.out.closed().back(), "2:kicked");
}

// ===========================================================================
// argument validation
// ===========================================================================
TEST(CoreAppArgs, RangesAndUnits) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const std::vector<std::pair<std::string, json>> bad{
      {"jog.joint.start", {{"joint", 6}, {"dir", 1}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", -1}, {"dir", 1}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", 2.5}, {"dir", 1}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", "2"}, {"dir", 1}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 0}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 2}, {"speed_pct", 10}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 1}, {"speed_pct", 0}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 1}, {"speed_pct", 101}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 1}}},
      {"jog.joint.start", {{"joint", 2}, {"dir", 1}, {"speed_pct", 10}, {"extra", 1}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 50.01}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "rx"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 5.01}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 0}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"step", 1}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 251}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 0.5}}},
      {"jog.cart.start", {{"axis", "w"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 10}}},
      {"jog.cart.start", {{"axis", "x"}, {"dir", 1}, {"frame", "base"}, {"mode", "hold"}, {"speed_mms", 10}}},
      {"move.joints", {{"joints_deg", {0, 0, 0, 0, 0}}, {"speed_pct", 10}}},
      {"move.joints", {{"joints_deg", {0, 0, 0, 0, 0, "0"}}, {"speed_pct", 10}}},
      {"move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10.5}}},
      {"move.pose", {{"pos_mm", {0, 0}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 10}}},
      {"move.pose", {{"pos_mm", {0, 0, 0}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 10}, {"linear", 1}}},
      {"move.bend", {{"angle_deg", 0}, {"speed_dps", 5}, {"offset_mm", {0, 0, 0}}}},
      {"move.bend", {{"angle_deg", 181}, {"speed_dps", 5}, {"offset_mm", {0, 0, 0}}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 0.05}, {"offset_mm", {0, 0, 0}}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 16}, {"offset_mm", {0, 0, 0}}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 5}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 5}, {"offset_mm", {0, 0, 0}}, {"point", "A"}}},
      {"io.set_output", {{"index", 16}, {"on", true}}},
      {"io.set_output", {{"index", 1}, {"on", 1}}},
      {"vars.set", {{"index", -1}, {"value", 0}}},
      {"jog.keepalive", {{"session", 0}}},
      {"jog.keepalive", {{"session", -3}}},
      {"program.set_loop", {{"loop", true}, {"loop_count", 10000}}},
      {"program.set_loop", {{"loop_count", 1}}},
      {"control.take", {{"force", "yes"}}},
      {"notice.dismiss", {{"id", -1}}},
  };
  for (const auto& [cmd, args] : bad) {
    const CommandReply r = rig.cmd(rig.eng, cmd, args);
    EXPECT_EQ(r.error_code, "bad_args") << cmd << " " << args.dump() << " -> " << r.error_code << " " << r.error_text;
    rig.tick();
    EXPECT_EQ(rig.state(), CoreState::Idle) << cmd << " " << args.dump();
  }
  EXPECT_EQ(rig.plc.count("pointMove") + rig.plc.count("armPosition") + rig.plc.count("writeOutput"), 0u);
  // the text names the key
  EXPECT_NE(rig.cmd(rig.eng, "jog.joint.start", {{"joint", 2}, {"dir", 1}, {"speed_pct", 0}}).error_text.find("speed_pct"),
            std::string::npos);
  EXPECT_NE(rig.cmd(rig.eng, "hello", {{"typo", 1}}).error_text.find("typo"), std::string::npos);
}

/// Every command with garbage: wrong types, out of range, missing, extra,
/// huge, deeply nested, non-object args. Never a crash, never an exception,
/// always a documented error code; the core is put back to IDLE after a
/// garbage combination that happened to be valid.
TEST(CoreAppArgs, FuzzEveryCommand) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const std::vector<std::string> keys{
      "joint", "dir", "speed_pct", "axis", "frame", "mode", "step", "speed_mms", "session", "joints_deg", "pos_mm",
      "rpy_deg", "linear", "name", "new_name", "angle_deg", "speed_dps", "point", "offset_mm", "overwrite",
      "accept_low_quality", "index", "value", "on", "discard", "rev", "kind", "merge", "indices", "delta", "loop",
      "loop_count", "limit", "min_level", "id", "force", "ip", "port", "unit_id", "old_password", "new_password",
      "password", "role", "disabled", "conn", "t", "zz_unknown"};
  json deep = json::array();
  for (int i = 0; i < 50; ++i) deep = json::array({deep});
  const std::vector<json> values{nullptr,
                                 true,
                                 false,
                                 0,
                                 -1,
                                 1,
                                 3,
                                 2147483648LL,
                                 -9223372036854775807LL,
                                 18446744073709551615ULL,
                                 1e308,
                                 -1e308,
                                 0.5,
                                 "",
                                 "x",
                                 "A3",
                                 "../../etc/passwd",
                                 std::string(70000, 'z'),
                                 std::string("\x01\x7f\xff", 3),
                                 json::array(),
                                 json::array({1, 2, 3}),
                                 json::array({1, 2, 3, 4, 5, 6}),
                                 json::array({1e308, -1e308, 0, 0, 0, 0}),
                                 json::object(),
                                 json{{"type", "MOVEJ"}},
                                 deep};
  rig.data.putProgram("A3", 2);
  const auto restore = [&] {
    if (rig.state() != CoreState::Idle || rig.motion.jobBusy() || rig.motion.jogActive()) {
      rig.cmd(rig.viewer, "stop");
      rig.motion.waitJobIdle(3000);
    }
    rig.tick();
    if (!rig.app->stateInput().control || rig.app->stateInput().control->conn_id != rig.eng.conn_id)
      rig.cmd(rig.eng, "control.take", {{"force", true}});
    if (rig.state() == CoreState::Disconnected) {
      rig.cmd(rig.eng, "plc.connect");
      rig.app->waitConnectorIdle(3000);
      rig.tick();
    }
    rig.accounts.users["eng1"] = {Role::Engineer, false, "engineer-pw"};
  };
  size_t calls = 0;
  const auto check = [&](const std::string& cmd, const json& args) {
    CommandReply r;
    ASSERT_NO_THROW(r = rig.cmd(rig.eng, cmd, args)) << cmd;
    ++calls;
    if (r.ok) {
      EXPECT_TRUE(r.data && r.data->is_object()) << cmd << " " << args.dump().substr(0, 200);
    } else {
      EXPECT_EQ(kApiErrorCodes.count(r.error_code), 1u)
          << cmd << " " << args.dump().substr(0, 200) << " -> '" << r.error_code << "' " << r.error_text;
      EXPECT_FALSE(r.error_text.empty());
      EXPECT_LE(r.error_text.size(), 600u) << "an echoed huge argument: " << cmd;
    }
    restore();
  };
  for (const auto& spec : app::kCommandTable) {
    const std::string cmd(spec.name);
    if (cmd == "users.remove" || cmd == "users.set_disabled" || cmd == "users.set_role") continue;  // below
    check(cmd, json::object());
    check(cmd, json::array({1, 2}));
    check(cmd, json("text"));
    for (const auto& k : keys)
      for (const auto& v : values) check(cmd, json{{k, v}});
  }
  // the account commands, with names that exist
  for (const char* cmd : {"users.remove", "users.set_disabled", "users.set_role"})
    for (const auto& v : values) {
      check(cmd, json{{"name", "op1"}, {"role", v}, {"disabled", v}});
      rig.accounts.users["op1"] = {Role::Operator, false, "operator-pw"};
    }
  EXPECT_GT(calls, 50000u);
  // still alive and consistent
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_TRUE(rig.cmd(rig.viewer, "hello").ok);
}

// ===========================================================================
// control token (ARCHITECTURE 6, OPEN_ISSUES B3)
// ===========================================================================
TEST(CoreAppToken, TakeReleaseTakeover) {
  Rig rig;
  ClientInfo op2 = Rig::client(4, "op2", Role::Operator);
  EXPECT_EQ(data(okCmd(rig, rig.op, "control.take")), json({{"held", true}, {"conn", 2}}));
  rig.tick();
  ASSERT_EQ(rig.out.eventsOf("control").size(), 1u);
  okCmd(rig, rig.op, "control.take");
  rig.tick();
  EXPECT_EQ(rig.out.eventsOf("control").size(), 1u) << "already held: nothing changes, no event";
  const CommandReply held = rig.cmd(op2, "control.take", {{"force", true}});
  EXPECT_EQ(held.error_code, "control_held") << "force only for an engineer";
  EXPECT_NE(held.error_text.find("op1"), std::string::npos);
  EXPECT_EQ(rig.cmd(op2, "control.release").error_code, "no_control");
  EXPECT_EQ(rig.cmd(rig.eng, "control.take").error_code, "control_held");
  okCmd(rig, rig.eng, "control.take", {{"force", true}});
  rig.tick();
  const auto ev = rig.out.eventsOf("control");
  EXPECT_EQ(ev.back()["data"]["reason"], "takeover");
  EXPECT_EQ(ev.back()["data"]["previous"]["user"], "op1");
  EXPECT_EQ(ev.back()["data"]["holder"]["conn"], 3);
  okCmd(rig, rig.eng, "control.release");
  rig.tick();
  EXPECT_EQ(rig.out.eventsOf("control").back()["data"]["reason"], "release");
  EXPECT_FALSE(rig.app->stateInput().control.has_value());
}

TEST(CoreAppToken, TwoTakesRacingGiveOneHolder) {
  for (int round = 0; round < 50; ++round) {
    Rig rig;
    ClientInfo a = Rig::client(10, "a", Role::Operator), b = Rig::client(11, "b", Role::Operator);
    CommandReply ra, rb;
    std::thread ta([&] { ra = rig.cmd(a, "control.take"); });
    std::thread tb([&] { rb = rig.cmd(b, "control.take"); });
    ta.join();
    tb.join();
    EXPECT_NE(ra.ok, rb.ok) << "exactly one";
    EXPECT_EQ((ra.ok ? rb : ra).error_code, "control_held");
  }
}

TEST(CoreAppToken, HolderDisconnectsMidJogTheJogStops) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Jog, rig.eng));
  rig.app->onDisconnect(rig.eng);
  EXPECT_FALSE(rig.app->stateInput().control.has_value()) << "dropped at once";
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  EXPECT_FALSE(rig.motion.jogActive());
  EXPECT_EQ(rig.motion.count("jogStop control lost"), 1u);
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_EQ(rig.out.eventsOf("control").back()["data"]["reason"], "disconnect");
}

TEST(CoreAppToken, HolderDisconnectsMidProgramTheRunContinues) {
  for (CoreState s : {CoreState::Running, CoreState::Paused, CoreState::Moving}) {
    Rig rig;
    ASSERT_TRUE(rig.enter(s, rig.eng)) << app::coreStateName(s);
    rig.plc.clearWrites();
    rig.app->onDisconnect(rig.eng);
    ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
    rig.tick();
    EXPECT_EQ(rig.state(), s) << "B3: a program / go-to keeps running without a controller";
    EXPECT_EQ(rig.plc.count("safeStop"), 0u);
    // an operator takes the free token and pauses / resumes; anyone can stop
    ASSERT_TRUE(rig.cmd(rig.op, "control.take").ok);
    if (s == CoreState::Running) {
      EXPECT_TRUE(rig.cmd(rig.op, "program.pause").ok);
    }
    if (s == CoreState::Paused) {
      EXPECT_TRUE(rig.cmd(rig.op, "program.resume").ok);
    }
    EXPECT_TRUE(rig.cmd(rig.viewer, "stop").ok);
    settle(rig);
    EXPECT_EQ(rig.state(), CoreState::Idle);
  }
}

TEST(CoreAppToken, TakeoverMidJogStopsThePreviousHoldersJogOnly) {
  Rig rig;
  ASSERT_TRUE(rig.connect(rig.op));
  const uint64_t s1 =
      data(okCmd(rig, rig.op, "jog.joint.start", {{"joint", 1}, {"dir", 1}, {"speed_pct", 10}}))["session"];
  ASSERT_TRUE(rig.cmd(rig.eng, "control.take", {{"force", true}}).ok);
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  EXPECT_FALSE(rig.motion.jogActive());
  rig.tick();
  EXPECT_EQ(rig.cmd(rig.op, "jog.keepalive", {{"session", s1}}).error_code, "no_control");
  // the new holder's jog is not touched by the old one's stop
  const uint64_t s2 =
      data(okCmd(rig, rig.eng, "jog.joint.start", {{"joint", 1}, {"dir", 1}, {"speed_pct", 10}}))["session"];
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  EXPECT_TRUE(rig.motion.jogActive());
  EXPECT_EQ(rig.motion.jogStatus().session, s2);
  okCmd(rig, rig.eng, "jog.stop");
}

TEST(CoreAppToken, ReleaseStopsTheJog) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Jog, rig.eng));
  okCmd(rig, rig.eng, "control.release");
  EXPECT_FALSE(rig.motion.jogActive());
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

// ===========================================================================
// STOP
// ===========================================================================
TEST(CoreAppStop, AcceptedFromEveryRoleInEveryState) {
  for (CoreState s : kAllStates) {
    for (int who = 0; who < 3; ++who) {
      Rig rig;
      ASSERT_TRUE(rig.enter(s, rig.eng)) << app::coreStateName(s);
      const ClientInfo& c = who == 0 ? rig.viewer : who == 1 ? rig.op : rig.eng;
      rig.plc.clearWrites();
      const CommandReply r = rig.cmd(c, "stop", {{"stray", "key"}});
      ASSERT_TRUE(r.ok) << app::coreStateName(s) << " " << c.user << ": " << r.error_code;
      EXPECT_TRUE(r.data->contains("stop_sent"));
      EXPECT_EQ(rig.plc.count("safeStop"), 1u) << app::coreStateName(s);
      EXPECT_GE(rig.motion.count("abortJob"), 1u);
      EXPECT_GE(rig.motion.count("jogAbortAll"), 1u);
      settle(rig);
      const CoreState after = rig.state();
      EXPECT_TRUE(after != CoreState::Jog && after != CoreState::Moving && after != CoreState::Running &&
                  after != CoreState::Paused)
          << app::coreStateName(s) << " -> " << app::coreStateName(after);
    }
  }
}

TEST(CoreAppStop, HttpStopWithoutAConnection) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Moving, rig.eng));
  server::CommandMeta meta;
  meta.http = true;
  meta.received_s = steadyNowS();
  ClientInfo http = Rig::client(0, "local", Role::Viewer);
  const CommandReply r = rig.app->handleCommand(http, "stop", json::object(), meta);
  ASSERT_TRUE(r.ok);
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

/// REQUIRED TEST of core_app.hpp: `stop` executed between the state check and
/// the start of jog.joint.start, move.joints and program.run - nothing is
/// written to D100-D126 after the STOP except the stop itself.
TEST(CoreAppStop, RequiredTestStopBetweenTheChecksAndTheStart) {
  struct Case {
    std::string cmd;
    json args;
  };
  const std::vector<Case> cases{
      {"jog.joint.start", {{"joint", 1}, {"dir", 1}, {"speed_pct", 10}}},
      {"jog.cart.start", {{"axis", "z"}, {"dir", 1}, {"frame", "world"}, {"mode", "hold"}, {"speed_mms", 10}}},
      {"move.joints", {{"joints_deg", {1, 2, 3, 4, 5, 6}}, {"speed_pct", 30}}},
      {"move.point", {{"name", "A"}, {"speed_pct", 30}}},
      {"move.pose", {{"pos_mm", {100, 0, 100}}, {"rpy_deg", {0, 0, 0}}, {"speed_pct", 30}}},
      {"move.bend", {{"angle_deg", 10}, {"speed_dps", 5}, {"offset_mm", {0, 0, 100}}}},
      {"program.run", json::object()},
      {"program.run_to", {{"index", 1}}},
      {"servo.set", {{"on", true}}},
  };
  for (const Case& c : cases) {
    Rig rig;
    ASSERT_TRUE(rig.connect());
    store::Point p;
    p.name = "A";
    rig.data.putPoint(p);
    rig.data.putProgram("A3", 3);
    ASSERT_TRUE(rig.cmd(rig.eng, "program.open", {{"name", "A3"}}).ok);
    rig.plc.clearWrites();
    rig.after_checks = [&](const std::string& cmd) {
      if (cmd == c.cmd) {
        const CommandReply stop = rig.cmd(rig.viewer, "stop");
        ASSERT_TRUE(stop.ok);
      }
    };
    const CommandReply r = rig.cmd(rig.eng, c.cmd, c.args);
    rig.after_checks = nullptr;
    if (!r.ok) {
      EXPECT_EQ(r.error_code, "aborted") << c.cmd;
    }
    rig.app->waitConnectorIdle(3000);
    settle(rig);
    const auto writes = rig.plc.writes();
    ASSERT_FALSE(writes.empty());
    EXPECT_EQ(writes.front(), "safeStop") << c.cmd;
    for (const auto& w : writes) EXPECT_FALSE(writesMotion(w)) << c.cmd << " wrote '" << w << "' after the STOP";
    EXPECT_EQ(rig.state(), CoreState::Idle) << c.cmd;
    EXPECT_FALSE(rig.motion.jogActive()) << c.cmd;
    if (r.ok && c.cmd.rfind("move.", 0) == 0) {
      const auto done = rig.out.eventsOf("job_done");
      ASSERT_FALSE(done.empty()) << c.cmd;
      EXPECT_EQ(done.back()["data"]["code"], "aborted") << c.cmd;
    }
    if (r.ok && c.cmd.rfind("program.", 0) == 0) {
      const auto fin = rig.out.eventsOf("program_finish");
      ASSERT_FALSE(fin.empty()) << c.cmd;
      EXPECT_EQ(fin.back()["data"]["text"], "stopped") << c.cmd;
    }
  }
}

/// STOP on another connection's thread while starts are hammered: after the
/// last STOP the machine is at rest, whatever interleaving happened.
TEST(CoreAppStop, ConcurrentStopsAndStartsEndAtRest) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.motion.hold_moves = true;
  std::atomic<bool> run{true};
  std::thread starter([&] {
    while (run.load()) {
      rig.cmd(rig.eng, "move.joints", {{"joints_deg", {1, 0, 0, 0, 0, 0}}, {"speed_pct", 30}});
      rig.cmd(rig.eng, "jog.joint.start", {{"joint", 0}, {"dir", 1}, {"speed_pct", 10}});
    }
  });
  std::thread ticker([&] {
    while (run.load()) {
      rig.tick();
      sleepMs(2);
    }
  });
  for (int i = 0; i < 200; ++i) {
    rig.cmd(rig.viewer, "stop");
    sleepMs(1);
  }
  run = false;
  starter.join();
  ticker.join();
  rig.cmd(rig.viewer, "stop");
  settle(rig);
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Idle);
  EXPECT_FALSE(rig.motion.jogActive());
  EXPECT_FALSE(rig.motion.jobBusy());
}

// ===========================================================================
// FAULT, staleness, liveness, frames, shutdown
// ===========================================================================
TEST(CoreAppFault, FaultEntryStopsOnceAndResetNeedsTheCauseGone) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Moving, rig.eng));
  rig.plc.clearWrites();
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
  rig.tick();
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault);
  EXPECT_EQ(rig.plc.count("safeStop"), 1u) << "R8: once";
  settle(rig);
  EXPECT_EQ(rig.state(), CoreState::Fault) << "the job end does not leave FAULT";
  const auto states = rig.out.eventsOf("core_state");
  ASSERT_FALSE(states.empty());
  EXPECT_EQ(states.back()["level"], "error");
  EXPECT_EQ(states.back()["data"]["reasons"], json({"estop"}));
  EXPECT_EQ(rig.app->stateInput().fault_text, "E-STOP active");

  const CommandReply r = rig.cmd(rig.eng, "reset");
  EXPECT_EQ(r.error_code, "estop");
  EXPECT_EQ(rig.state(), CoreState::Fault);
  rig.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = false; });
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault) << "nothing restarts by itself";
  EXPECT_EQ(data(okCmd(rig, rig.eng, "reset"))["state"], "IDLE");
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

TEST(CoreAppFault, AStaleSnapshotIsAPlcLoss) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Running, rig.eng));
  rig.plc.edit([](plc::StatusSnapshot& s) { s.age_ms = 450.0; });
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault);
  EXPECT_EQ(rig.app->stateInput().fault_reasons & app::fault::kPlcLost, app::fault::kPlcLost);
  EXPECT_EQ(rig.cmd(rig.eng, "reset").error_code, "plc_lost");
  settle(rig);
  rig.plc.edit([](plc::StatusSnapshot& s) { s.age_ms = 5.0; });
  rig.tick();
  EXPECT_TRUE(rig.cmd(rig.eng, "reset").ok);
  EXPECT_EQ(rig.state(), CoreState::Idle);
}

TEST(CoreAppFault, LinkLostAndInternalFault) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  rig.plc.edit([](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; });
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault);
  rig.plc.edit([](plc::StatusSnapshot& s) { s.link = plc::LinkState::Online; });
  rig.tick();
  EXPECT_EQ(rig.state(), CoreState::Fault) << "background re-connect never leaves FAULT";
  ASSERT_TRUE(rig.app->waitConnectorIdle(3000));
  EXPECT_GE(rig.data.mirrorAllCalls(), 2) << "CONNECT SEQUENCE after the re-connect";
  EXPECT_TRUE(rig.cmd(rig.eng, "reset").ok);
}

TEST(CoreAppLiveness, TheHeartbeatHookIsFedOnlyByTheMainLoop) {
  Rig rig;
  ASSERT_TRUE(rig.connect());
  const int before = rig.plc.alive_calls.load();
  for (int i = 0; i < 5; ++i) rig.cmd(rig.viewer, "hello");
  EXPECT_EQ(rig.plc.alive_calls.load(), before) << "commands do not keep the PLC heartbeat alive";
  rig.tick();
  EXPECT_EQ(rig.plc.alive_calls.load(), before + 1);
  // run(): the loop feeds it every 10 ms until shutdown
  std::thread loop([&] { EXPECT_EQ(rig.app->run(), 0); });
  sleepMs(200);
  const int during = rig.plc.alive_calls.load();
  EXPECT_GE(during - before, 10);
  rig.app->requestShutdown();
  loop.join();
  const int after = rig.plc.alive_calls.load();
  sleepMs(50);
  EXPECT_EQ(rig.plc.alive_calls.load(), after) << "no beat after the loop ended";
}

TEST(CoreAppFrames, StateFrameHasTheShapeOfApiMd) {
  Rig rig;
  ASSERT_TRUE(rig.enter(CoreState::Running, rig.eng));
  rig.tick();
  sleepMs(60);
  rig.tick();
  ASSERT_GT(rig.out.stateFrames(), 0);
  const json frame = json::parse(rig.out.lastState());
  std::ifstream in(std::string(RMC_SOURCE_DIR) + "/docs/API.md");
  std::stringstream ss;
  ss << in.rdbuf();
  const std::string doc = ss.str();
  const size_t at = doc.find("Full example:");
  const size_t b = doc.find("```json", at), e = doc.find("```", b + 7);
  const json example = json::parse(doc.substr(b + 7, e - b - 7));
  std::function<void(const json&, const json&, const std::string&)> same = [&](const json& w, const json& g,
                                                                               const std::string& path) {
    if (w.is_object()) {
      ASSERT_TRUE(g.is_object()) << path;
      for (auto it = w.begin(); it != w.end(); ++it) {
        ASSERT_TRUE(g.contains(it.key())) << path << "." << it.key();
        same(it.value(), g[it.key()], path + "." + it.key());
      }
      for (auto it = g.begin(); it != g.end(); ++it) EXPECT_TRUE(w.contains(it.key())) << path << "." << it.key();
    }
  };
  same(example, frame, "state");
  EXPECT_EQ(frame["core"]["state"], "RUNNING");
  EXPECT_TRUE(frame["program"]["running"].get<bool>());
  EXPECT_EQ(frame["control"]["conn"], 3);
  EXPECT_EQ(frame["clients"], 3);
  // no secrets in the frame
  const std::string text = rig.out.lastState();
  EXPECT_EQ(text.find("password"), std::string::npos);
  EXPECT_EQ(text.find("users_file"), std::string::npos);
}

TEST(CoreAppShutdown, SafeStopFirst) {
  auto rig = std::make_unique<Rig>();
  ASSERT_TRUE(rig->enter(CoreState::Moving, rig->eng));
  rig->plc.clearWrites();
  rig->app->shutdown();
  EXPECT_EQ(rig->plc.writes().front(), "safeStop");
  EXPECT_FALSE(rig->motion.jobBusy()) << "the worker job ended before shutdown returned";
  EXPECT_EQ(rig->cmd(rig->viewer, "hello").error_code, "bad_state") << "no command after shutdown";
  rig->app->shutdown();  // idempotent
}

// ===========================================================================
TEST(CoreAppZ, EveryCommandOfTheTableSucceededSomewhereInThisFile) {
  // (gtest runs the tests of this file in order; with a filter this test is
  // only meaningful when everything ran)
  if (::testing::GTEST_FLAG(filter) != "*") GTEST_SKIP() << "only with the full suite";
  for (const auto& spec : app::kCommandTable)
    EXPECT_EQ(succeeded().count(std::string(spec.name)), 1u) << spec.name << " never succeeded";
}
