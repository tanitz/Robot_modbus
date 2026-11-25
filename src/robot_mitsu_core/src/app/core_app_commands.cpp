// CoreApp command layer, part 1: the central checks of command_table.hpp and
// the handlers of docs/API.md 5.1-5.6, 5.9 (outputs), 5.12, 5.13.
#include <algorithm>
#include <cmath>
#include <unordered_map>

#include "core_app_impl.hpp"
#include "robot_mitsu_core/app/register_table.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/seq/call_resolver.hpp"

namespace rmc::app {

using detail::Args;
using detail::errReply;
using detail::fromAuth;
using detail::fromStatus;
using detail::ipOf;
using detail::okReply;
using detail::wallNowS;
using nlohmann::json;
using server::Role;

namespace {

std::string printable(const std::string& text, size_t max_bytes = 64) {
  std::string out = text.substr(0, max_bytes);
  for (char& ch : out)
    if (static_cast<unsigned char>(ch) < 0x20 || ch == 0x7F) ch = '?';
  return out;
}

const char* phaseName(motion::MotionPhase phase) {
  switch (phase) {
    case motion::MotionPhase::Idle: return "";
    case motion::MotionPhase::Planning: return "planning";
    case motion::MotionPhase::Moving: return "moving";
    case motion::MotionPhase::Backoff: return "backoff";
    case motion::MotionPhase::Settle: return "settle";
    case motion::MotionPhase::Rehome: return "rehome";
  }
  return "";
}

/// Commands that can START a motion (core_app.hpp STOP VERSUS START).
bool startsMotion(std::string_view cmd) {
  return cmd == "jog.joint.start" || cmd == "jog.cart.start" || cmd == "move.joints" || cmd == "move.pose" ||
         cmd == "move.point" || cmd == "move.bend" || cmd == "program.run" || cmd == "program.run_to" ||
         cmd == "program.resume" || cmd == "servo.set";
}

bool roleFromArg(const std::string& name, Role& out) {
  out = server::roleFromName(name);
  return out != Role::None;
}

}  // namespace

// ============================================================================
// dispatch
// ============================================================================
CoreApp::Impl::Handler CoreApp::Impl::findHandler(std::string_view name) {
  static const std::unordered_map<std::string_view, Handler> table{
      {"hello", &Impl::cmdHello},
      {"ping", &Impl::cmdPing},
      {"account.set_password", &Impl::cmdAccountSetPassword},
      {"control.take", &Impl::cmdControlTake},
      {"control.release", &Impl::cmdControlRelease},
      {"stop", &Impl::cmdStop},
      {"reset", &Impl::cmdReset},
      {"servo.set", &Impl::cmdServoSet},
      {"plc.connect", &Impl::cmdPlcConnect},
      {"plc.disconnect", &Impl::cmdPlcDisconnect},
      {"jog.joint.start", &Impl::cmdJogJointStart},
      {"jog.cart.start", &Impl::cmdJogCartStart},
      {"jog.keepalive", &Impl::cmdJogKeepalive},
      {"jog.stop", &Impl::cmdJogStop},
      {"move.joints", &Impl::cmdMoveJoints},
      {"move.pose", &Impl::cmdMovePose},
      {"move.point", &Impl::cmdMovePoint},
      {"move.bend", &Impl::cmdMoveBend},
      {"points.list", &Impl::cmdPointsList},
      {"points.teach", &Impl::cmdPointsTeach},
      {"points.rename", &Impl::cmdPointsRename},
      {"points.delete", &Impl::cmdPointsDelete},
      {"calib.get", &Impl::cmdCalibGet},
      {"calib.add_sample", &Impl::cmdCalibAddSample},
      {"calib.remove_last", &Impl::cmdCalibRemoveLast},
      {"calib.clear", &Impl::cmdCalibClear},
      {"calib.save", &Impl::cmdCalibSave},
      {"vars.set", &Impl::cmdVarsSet},
      {"vars.reset", &Impl::cmdVarsReset},
      {"vars.meta.list", &Impl::cmdVarsMetaList},
      {"vars.meta.set", &Impl::cmdVarsMetaSet},
      {"io.set_output", &Impl::cmdIoSetOutput},
      {"programs.list", &Impl::cmdProgramsList},
      {"programs.read", &Impl::cmdProgramsRead},
      {"programs.delete", &Impl::cmdProgramsDelete},
      {"program.get", &Impl::cmdProgramGet},
      {"program.open", &Impl::cmdProgramOpen},
      {"program.new", &Impl::cmdProgramNew},
      {"program.save", &Impl::cmdProgramSave},
      {"program.step.add", &Impl::cmdStepAdd},
      {"program.step.record", &Impl::cmdStepRecord},
      {"program.step.update", &Impl::cmdStepUpdate},
      {"program.step.delete", &Impl::cmdStepDelete},
      {"program.step.move", &Impl::cmdStepMove},
      {"program.step.duplicate", &Impl::cmdStepDuplicate},
      {"program.run", &Impl::cmdProgramRun},
      {"program.run_to", &Impl::cmdProgramRunTo},
      {"program.pause", &Impl::cmdProgramPause},
      {"program.resume", &Impl::cmdProgramResume},
      {"program.set_loop", &Impl::cmdProgramSetLoop},
      {"monitor.registers", &Impl::cmdMonitorRegisters},
      {"path.get", &Impl::cmdPathGet},
      {"log.history", &Impl::cmdLogHistory},
      {"notice.dismiss", &Impl::cmdNoticeDismiss},
      {"motionlog.start", &Impl::cmdMotionlogStart},
      {"motionlog.stop", &Impl::cmdMotionlogStop},
      {"motionlog.list", &Impl::cmdMotionlogList},
      {"settings.get", &Impl::cmdSettingsGet},
      {"settings.set", &Impl::cmdSettingsSet},
      {"users.list", &Impl::cmdUsersList},
      {"users.add", &Impl::cmdUsersAdd},
      {"users.remove", &Impl::cmdUsersRemove},
      {"users.set_password", &Impl::cmdUsersSetPassword},
      {"users.set_role", &Impl::cmdUsersSetRole},
      {"users.set_disabled", &Impl::cmdUsersSetDisabled},
      {"clients.list", &Impl::cmdClientsList},
      {"clients.kick", &Impl::cmdClientsKick},
  };
  const auto it = table.find(name);
  return it == table.end() ? nullptr : it->second;
}

server::CommandReply CoreApp::Impl::handle(const server::ClientInfo& client, const std::string& cmd,
                                           const json& args, const server::CommandMeta& meta) {
  // STOP VERSUS START: the stop epoch is sampled BEFORE check 1. A `stop`
  // that arrives at any point after this line wins against this command.
  const uint64_t e = epoch.now();

  // 1. the command exists
  const CommandSpec* spec = findCommand(cmd);
  if (spec == nullptr) return errReply(err::kUnknownCommand, "unknown command '" + printable(cmd) + "'");
  // 2. role
  if (client.role == Role::None) return errReply(err::kUnauthenticated, "login required");
  if (static_cast<int>(client.role) < static_cast<int>(spec->min_role))
    return errReply(err::kForbidden, "'" + cmd + "' needs the role " + server::roleName(spec->min_role) +
                                         " (you are " + server::roleName(client.role) + ")");
  // 3. control token
  if (spec->needs_control && !token.heldBy(client.conn_id))
    return errReply(err::kNoControl, "control token required");
  // 4. core state
  const CoreState state = sm.state();
  if ((spec->states & stateBit(state)) == 0) {
    const std::string in_state = std::string("'") + cmd + "' is not possible in state " + coreStateName(state);
    switch (state) {
      case CoreState::Fault:
        if (spec->states & st::I)
          return errReply(err::kFault, "the core is in FAULT (" + sm.faultText() + ") - reset first");
        break;
      case CoreState::MonitorOnly:
        if (spec->states & st::I)
          return errReply(err::kMonitorOnly, "monitor only: the PLC program lacks the protocol marker D212.E - "
                                             "motion and outputs are refused");
        break;
      case CoreState::Disconnected:
        if (spec->states & st::kLinked) return errReply(err::kNotConnected, "not connected to the PLC");
        break;
      case CoreState::Connecting:
        if (spec->states & st::kLinked)
          return errReply(err::kNotConnected, "the PLC connection is still being set up");
        break;
      default: break;
    }
    return errReply(err::kBadState, in_state);
  }
  // 5. freshness (a motion must never start long after the press)
  if (isFreshOnly(cmd) && meta.received_s > 0.0) {
    const double waited_ms = (steadyNowS() - meta.received_s) * 1000.0;
    if (waited_ms > kStaleCommandMs)
      return errReply(err::kTimeout, "command waited " + std::to_string(static_cast<long long>(waited_ms)) +
                                         " ms before it could run - not executed");
  }
  // STOP against a start that waited in its connection's queue: a `stop`
  // RECEIVED after this command's frame wins although it ran first (urgent
  // lane). Order matters: `stop` stores its receive time BEFORE it bumps the
  // epoch, and `e` was sampled above - so a STOP is seen either here or by
  // the epoch.
  if (startsMotion(cmd) && meta.received_s > 0.0 && last_stop_rx.load() >= meta.received_s)
    return errReply(err::kAborted, "a STOP arrived after this command was sent - not executed");
  // LAD-2: the PLC keeps an axis BUSY after a stop and the one zero-travel
  // move did not clear it - say so instead of letting every start time out
  // at its rest gate. servo.set stays possible.
  if (busy_stuck.load() && startsMotion(cmd) && cmd != "servo.set")
    return errReply(err::kBadState, motion::kBusyStuckText);
  if (options.after_checks) options.after_checks(cmd);

  // 6. the handler
  const Handler handler = findHandler(cmd);
  if (handler == nullptr) return errReply(err::kNotImplemented, "command '" + cmd + "' has no handler");
  const CommandContext c{client, cmd, args, meta, *spec, e};
  Reply reply = (this->*handler)(c);
  reply.audit = reply.ok ? spec->audit : true;  // refusals are always audited
  return reply;
}

// ============================================================================
// 5.1 session
// ============================================================================
server::CommandReply CoreApp::Impl::cmdHello(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);

  json limits_deg = json::array();
  for (int i = 0; i < kNumJoints; ++i) {
    const JointLimit l = jointLimitDeg(i);
    limits_deg.push_back({l.lo, l.hi});
  }
  int default_speed = 0;
  double default_cart = 0.0;
  bool sim = false;
  {
    std::lock_guard<std::mutex> lock(cfg_mu);
    default_speed = config.motion.default_speed_pct;
    default_cart = config.motion.cart_speed_mms_default;
    sim = config.sim.enabled;
  }
  json data;
  data["api"] = kApiVersionText;
  data["core"] = RMC_VERSION;
  data["ui"] = ui_build;
  data["sim"] = sim;
  data["insecure"] = !listenIsLoopback(config) && !config.server.tls;
  data["time"] = wallNowS();
  data["state_rate_hz"] = config.state_rate_hz;
  data["you"] = {{"conn", c.client.conn_id},
                 {"user", c.client.user},
                 {"role", server::roleName(c.client.role)},
                 {"loopback", c.client.loopback},
                 {"session", !c.client.session_id.empty()}};
  data["robot"] = {
      {"joint_names", kJointNames},
      {"labels", kJointLabels},
      {"limits_deg", limits_deg},
      {"limit_warn_deg", kLimitWarnDeg},
      {"limit_hit_deg", kLimitHitDeg},
      {"base_frame", kBaseFrame},
      {"tip_link", kTipLink},
      {"urdf_url", "/robot/urdf"},
      {"packages", {{"robot_mitsu_description", "/robot"}}},
      {"servo_max_dps", plc->servoMaxDps()},
  };
  data["limits"] = {
      {"speed_pct", {1, config.motion.max_speed_pct}},
      {"cart_speed_mms", {1, config.motion.cart_speed_mms_max}},
      {"bend_speed_dps", {0.1, config.motion.bend_speed_dps_max}},
      {"cart_steps_mm", motion::kCartStepsMm},
      {"cart_steps_deg", motion::kCartStepsDeg},
      {"cart_step_max_mm", mToMm(motion::kCartStepMaxM)},
      {"cart_step_max_deg", radToDeg(motion::kCartStepMaxRad)},
      {"cart_rot_dps", {motion::kCartMinRotDps, motion::kCartMaxRotDps}},
      {"cart_hold_ms", motion::kCartHoldMs},
      {"jog_keepalive_ms", motion::kJogKeepalivePeriodMs},
      {"jog_timeout_ms", config.motion.jog_keepalive_timeout_ms},
      {"stale_ms", kStaleCommandMs},
      {"io_count", plc::reg::kIoCount},
      {"var_count", store::kVarCount},
      {"var_range", {store::kVarMin, store::kVarMax}},
      {"var_plc_base", plc::reg::kVarBase},
      {"call_max_depth", seq::kCallMaxDepth},
  };
  data["defaults"] = {{"speed_pct", default_speed},
                      {"cart_speed_mms", default_cart},
                      {"bend_speed_dps", config.motion.bend_speed_dps_default}};
  data["step_types"] = store::kStepTypeNames;
  return okReply(std::move(data));
}

server::CommandReply CoreApp::Impl::cmdPing(const CommandContext& c) {
  Args a(c.args);
  json echo = nullptr;
  if (a.has("t")) {
    double t = 0.0;
    if (a.number("t", -1e300, 1e300, t)) echo = c.args["t"];
  }
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  return okReply(json{{"t", echo}, {"time", wallNowS()}});
}

server::CommandReply CoreApp::Impl::cmdAccountSetPassword(const CommandContext& c) {
  Args a(c.args);
  std::string old_password, new_password;
  a.text("old_password", old_password, 1024);
  a.text("new_password", new_password, 1024);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (c.client.user == server::kLocalUser || c.client.session_id.empty())
    return errReply(err::kForbidden, "the local user has no password - log in with an account first");
  if (static_cast<int>(new_password.size()) < server::kPasswordMinLen ||
      static_cast<int>(new_password.size()) > server::kPasswordMaxLen)
    return errReply(err::kBadArgs, "new_password: must be " + std::to_string(server::kPasswordMinLen) + ".." +
                                       std::to_string(server::kPasswordMaxLen) + " bytes long");
  const std::string ip = ipOf(c.client.remote_addr);
  if (const int wait_s = accounts->retryAfter(ip, c.client.user, c.client.loopback); wait_s > 0)
    return errReply(err::kRateLimited, "too many wrong passwords - try again in " + std::to_string(wait_s) + " s");
  // SEC-4: after wrong guesses from this network / on loopback the check is
  // DELAYED like a login (never refused). On this pool thread, bounded, and
  // given up at shutdown.
  {
    const int delay_ms = std::min(10000, accounts->delayMs(ip, c.client.user, c.client.loopback));
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, delay_ms));
    while (std::chrono::steady_clock::now() < until && !shutdown_requested.load())
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (accounts->verify(c.client.user, old_password) == Role::None) {
    accounts->onFailure(ip, c.client.user, c.client.loopback);
    return errReply(err::kForbidden, "the old password is wrong");
  }
  accounts->onSuccess(ip, c.client.user, c.client.loopback);
  if (const server::AuthStatus st = accounts->setPassword(c.client.user, new_password); !st.ok) return fromAuth(st);
  // every OTHER session of the account ends; the caller's stays
  const std::vector<std::string> revoked = accounts->revokeUserExcept(c.client.user, c.client.session_id);
  if (!revoked.empty()) out->disconnectSessions(revoked, "account_changed");
  emit(Level::Info, "auth", "password_changed", c.client.user + " changed the own password");
  return okReply();
}

// ============================================================================
// 5.2 control token
// ============================================================================
server::CommandReply CoreApp::Impl::cmdControlTake(const CommandContext& c) {
  Args a(c.args);
  bool force = false;
  a.optBoolean("force", force);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const json data{{"held", true}, {"conn", c.client.conn_id}};
  if (token.heldBy(c.client.conn_id)) return okReply(data);  // nothing changes, no event

  TakeResult taken = token.take(c.client, force);
  if (!taken.status.ok()) return fromStatus(taken.status);
  const std::optional<ControlHolder> holder = token.holder();
  const json holder_json = holder ? holderJson(*holder) : json(nullptr);
  if (taken.previous) {
    // a jog of the previous holder is stopped; a running program / go-to keeps running
    postJogStop("control taken over by " + c.client.user);
    emit(Level::Warn, "core", "control", c.client.user + " took control over from " + taken.previous->user,
         json{{"holder", holder_json}, {"previous", holderJson(*taken.previous)}, {"reason", "takeover"}});
  } else {
    emit(Level::Info, "core", "control", c.client.user + " took control",
         json{{"holder", holder_json}, {"previous", nullptr}, {"reason", "take"}});
  }
  return okReply(data);
}

server::CommandReply CoreApp::Impl::cmdControlRelease(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const std::optional<ControlHolder> holder = token.holder();
  if (Status st = token.release(c.client); !st.ok()) return fromStatus(st);
  // deadman layer 2: a jog ends with the control; a program / go-to continues
  const Status stopped = motion->jogStop("control released", 0);
  emit(Level::Info, "core", "control", c.client.user + " released control",
       json{{"holder", nullptr}, {"previous", holder ? holderJson(*holder) : json(nullptr)}, {"reason", "release"}});
  if (!stopped.ok())
    emit(Level::Error, "core", "jog_stop_failed", "Jog stop (control released) was not confirmed: " + stopped.message);
  return okReply();
}

// ============================================================================
// 5.3 safety
// ============================================================================
server::CommandReply CoreApp::Impl::cmdStop(const CommandContext& c) {
  // ALWAYS executed: the arguments are not even looked at (a stray key must
  // never turn a STOP into bad_args).
  // Its receive time first (before the epoch bump): starts received earlier
  // that still wait in a queue are refused when they come (handle()).
  {
    const double rx = c.meta.received_s > 0.0 ? c.meta.received_s : steadyNowS();
    double seen = last_stop_rx.load();
    while (rx > seen && !last_stop_rx.compare_exchange_weak(seen, rx)) {
    }
  }
  const Status st = stopSequence();
  std::string text;
  if (st.ok()) text = "STOP sent";
  else if (st.code == err::kNotConnected) text = "STOP: not connected to the PLC - nothing to stop";
  else text = "STOP WRITE FAILED - check the PLC link / use the E-stop";
  const std::string who = c.client.user + (c.meta.http ? " (HTTP)" : "");
  emit(st.ok() || st.code == err::kNotConnected ? Level::Warn : Level::Error, "core", "stop",
       text + " (by " + who + ")" + (st.ok() || st.code == err::kNotConnected ? "" : ": " + st.message));
  return okReply(json{{"stop_sent", st.ok()}, {"text", text}});
}

server::CommandReply CoreApp::Impl::cmdReset(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  {
    // LAD-2: Reset acknowledges "axes still BUSY" and allows one more recovery attempt
    std::lock_guard<std::mutex> lock(busy_mu);
    busy_watch.rearm();
    busy_stuck.store(false);
  }
  const CoreState before = sm.state();
  plc::StatusSnapshot snap = snapshotNow();
  if (snap.link == plc::LinkState::Online && !snap.monitor_only) {
    // Reset Alarm pulse (D124.3) - the ladder also takes it as the watchdog-trip acknowledge
    const Status pulsed = plc->resetAlarm();
    if (!pulsed.ok() && before != CoreState::Fault) return fromStatus(pulsed);
    if (before == CoreState::Fault) {
      // up to 1 s for the status to clear, on this pool thread (`stop` overtakes it)
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
      for (;;) {
        snap = snapshotNow();
        const PlcView v = viewOf(snap);
        const bool clear = v.link == plc::LinkState::Online && v.valid && !v.estop && v.alarm_code == 0 && !v.hb_trip;
        if (clear || std::chrono::steady_clock::now() >= deadline || shutdown_requested.load()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }
  if (before != CoreState::Fault) return okReply(json{{"state", coreStateName(sm.state())}});

  const Status st = sm.reset(viewOf(snapshotNow()));
  if (!st.ok()) return fromStatus(st);
  const CoreState after = sm.state();
  emit(Level::Info, "core", "core_state",
       std::string("FAULT -> ") + coreStateName(after) + " (reset by " + c.client.user + ")",
       json{{"from", "FAULT"}, {"to", coreStateName(after)}, {"reasons", json::array()}});
  return okReply(json{{"state", coreStateName(after)}});
}

server::CommandReply CoreApp::Impl::cmdServoSet(const CommandContext& c) {
  Args a(c.args);
  bool on = false;
  a.boolean("on", on);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (!on) return fromStatus(plc->servo(false));
  if (!epoch.current(c.epoch)) return errReply(err::kAborted, "stopped");
  // the positioning gate: jog bits cleared, Manual Mode on, Servo ON
  if (Status st = plc->armPosition(true); !st.ok()) return fromStatus(st);
  if (!epoch.current(c.epoch)) {
    // A STOP raced the gate: withdraw the Servo ON request (a point_move the
    // ladder still holds queued would start on it - OPEN_ISSUES P2.5).
    plc->servo(false);
    return errReply(err::kAborted, "stopped");
  }
  return okReply();
}

// ============================================================================
// 5.4 connection
// ============================================================================
server::CommandReply CoreApp::Impl::cmdPlcConnect(const CommandContext& c) {
  Args a(c.args);
  std::string ip;
  int port = 0, unit_id = 0;
  const bool has_ip = a.has("ip"), has_port = a.has("port"), has_unit = a.has("unit_id");
  a.optText("ip", ip, 253);
  a.optInteger("port", 1, 65535, port);
  a.optInteger("unit_id", 0, 255, unit_id);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const bool any = has_ip || has_port || has_unit;
  if (any && c.client.role != Role::Engineer)
    return errReply(err::kForbidden, "only an engineer may change the PLC address - connect with the stored "
                                     "settings (no arguments)");
  if (connect_pending.load()) return errReply(err::kBusy, "a PLC connect is already in progress");

  if (any) {
    std::lock_guard<std::mutex> lock(cfg_mu);
    if (!config.sim.enabled) {  // in SIM mode the simulator address is used; the values are ignored
      RuntimeSettings s = runtimeSettingsOf(config);
      json patch = json::object();
      if (has_ip) patch["plc_ip"] = ip;
      if (has_port) patch["plc_port"] = port;
      if (has_unit) patch["plc_unit_id"] = unit_id;
      if (Status st = patchRuntimeSettings(s, patch); !st.ok())
        return errReply(err::kBadArgs, has_ip ? "ip: must be an IP address or a host name" : st.message);
      CoreConfig next = config;
      applyRuntimeSettings(next, s);
      if (Status st = saveRuntimeSettings(next); !st.ok()) return fromStatus(st);
      // only the run-time fields are written: the rest of `config` is read
      // without the lock by other threads and never changes after init()
      applyRuntimeSettings(config, s);
      emit(Level::Info, "core", "settings_changed", "PLC address set to " + s.plc_ip + ":" +
                                                         std::to_string(s.plc_port) + " by " + c.client.user,
           json{{"settings", runtimeSettingsToJson(s)}});
    }
  }
  user_disconnected.store(false);
  auto_blocked.store(false);
  requestConnect(steadyNowS());
  return okReply(json{{"connecting", true}});
}

server::CommandReply CoreApp::Impl::cmdPlcDisconnect(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  user_disconnected.store(true);
  const Status stopped = stopSequence();  // safe stop first ...
  link_wanted.store(false);               // ... then the link is closed (a connect in flight undoes itself)
  if (driver) driver->disconnect();
  sim_known.store(false);
  evalState(steadyNowS());                // DISCONNECTED now; a latched FAULT is cleared (R1)
  emit(Level::Info, "plc", "plc_disconnect",
       "PLC disconnected by " + c.client.user +
           (stopped.ok() || stopped.code == err::kNotConnected || stopped.code == err::kPlcLost
                ? std::string()
                : " (the STOP before it was NOT confirmed: " + stopped.message + ")"));
  return okReply();
}

// ============================================================================
// 5.5 jog
// ============================================================================
Status CoreApp::Impl::poseUsable(bool need_planner) const {
  if (jsp && jsp->conflict())
    return Status::Error(err::kNoPose, "another ROS node publishes /joint_states (is the old GUI running?) - the "
                                       "tool pose cannot be trusted");
  if (need_planner && !planner->ready())
    return Status::Error(err::kPlannerUnavailable, "the MoveIt planning services are not available");
  return Status::Ok();
}

int CoreApp::Impl::clampSpeedPct(int speed_pct) const {
  return std::max(1, std::min(speed_pct, config.motion.max_speed_pct));
}

server::CommandReply CoreApp::Impl::cmdJogJointStart(const CommandContext& c) {
  Args a(c.args);
  int joint = 0, speed_pct = 0;
  long long dir = 0;
  a.integer("joint", 0, kNumJoints - 1, joint);
  if (a.integer("dir", -1, 1, dir) && dir == 0) a.fail("dir: must be 1 or -1");
  a.integer("speed_pct", 1, 100, speed_pct);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (c.meta.received_s > 0.0 && jogStopAfter(c.client.conn_id, c.meta.received_s))
    return errReply(err::kAborted, "a jog stop arrived after this start was sent - not started");

  struct Starting {
    std::atomic<int>& n;
    explicit Starting(std::atomic<int>& counter) : n(counter) { ++n; }
    ~Starting() { --n; }
  } starting(jog_starting);
  uint64_t gen = 0;
  if (Status st = sm.begin(Activity::Jog, gen); !st.ok()) return fromStatus(st);
  const Result<uint64_t> session = motion->jogStartJoint(joint, static_cast<int>(dir), clampSpeedPct(speed_pct), c.epoch);
  if (!session.ok()) {
    sm.end(Activity::Jog, gen);
    return fromStatus(session.status());
  }
  return jogStarted(c, session.value(), gen);
}

server::CommandReply CoreApp::Impl::jogStarted(const CommandContext& c, uint64_t session, uint64_t gen) {
  {
    std::lock_guard<std::mutex> lock(jog_owner_mu);
    jog_owner_session = session;
    jog_owner_gen = gen;
  }
  // the session may have ended before it was recorded (its done callback then
  // found no owner): end its activity here
  const motion::JogStatus js = motion->jogStatus();
  if (!js.active || js.session != session) sm.end(Activity::Jog, gen);
  // a takeover / disconnect that raced the start must not leave the axis running
  if (!token.heldBy(c.client.conn_id)) {
    motion->jogStop("control lost", session);
    return errReply(err::kNoControl, "control was lost while the jog started - stopped");
  }
  // a session-less jog.stop of this connection that overtook the start (MR2)
  if (c.meta.received_s > 0.0 && jogStopAfter(c.client.conn_id, c.meta.received_s)) {
    motion->jogStop("released", session);
    return errReply(err::kAborted, "a jog stop arrived after this start was sent - stopped");
  }
  return okReply(json{{"session", session}});
}

server::CommandReply CoreApp::Impl::cmdJogCartStart(const CommandContext& c) {
  Args a(c.args);
  int axis_i = 0, frame_i = 0, mode_i = 0;
  long long dir = 0;
  double speed_mms = 0.0, step = 0.0;
  a.choice("axis", {"x", "y", "z", "rx", "ry", "rz"}, axis_i);
  if (a.integer("dir", -1, 1, dir) && dir == 0) a.fail("dir: must be 1 or -1");
  a.choice("frame", {"world", "tool"}, frame_i);
  a.choice("mode", {"step", "hold"}, mode_i);
  a.number("speed_mms", 1.0, motion::kCartMaxLinMms, speed_mms);
  const auto axis = static_cast<motion::CartAxis>(axis_i);
  const bool step_mode = mode_i == 0;
  if (a.ok()) {
    if (step_mode) {
      if (motion::isRotation(axis)) a.number("step", 0.0, radToDeg(motion::kCartStepMaxRad), step, true);
      else a.number("step", 0.0, mToMm(motion::kCartStepMaxM), step, true);
    } else if (a.has("step")) {
      a.fail("step: not allowed in hold mode (a hold runs until it is released)");
    }
  }
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
  speed_mms = std::min(speed_mms, config.motion.cart_speed_mms_max);
  const Frame frame = frame_i == 0 ? Frame::World : Frame::Tool;
  if (c.meta.received_s > 0.0 && jogStopAfter(c.client.conn_id, c.meta.received_s))
    return errReply(err::kAborted, "a jog stop arrived after this start was sent - not started");

  struct Starting {
    std::atomic<int>& n;
    explicit Starting(std::atomic<int>& counter) : n(counter) { ++n; }
    ~Starting() { --n; }
  } starting(jog_starting);
  uint64_t gen = 0;
  if (Status st = sm.begin(Activity::Jog, gen); !st.ok()) return fromStatus(st);
  Result<uint64_t> session =
      step_mode ? motion->jogStartCartStep(axis, static_cast<int>(dir), frame,
                                           motion::isRotation(axis) ? degToRad(step) : mmToM(step), speed_mms, c.epoch)
                : motion->jogStartCartHold(axis, static_cast<int>(dir), frame, speed_mms, c.epoch);
  if (!session.ok()) {
    sm.end(Activity::Jog, gen);
    return fromStatus(session.status());
  }
  return jogStarted(c, session.value(), gen);
}

server::CommandReply CoreApp::Impl::cmdJogKeepalive(const CommandContext& c) {
  Args a(c.args);
  uint64_t session = 0;
  a.id("session", 1, session);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  // counted with the time the frame was RECEIVED, not the time it is handled
  const double received_s = c.meta.received_s > 0.0 ? c.meta.received_s : steadyNowS();
  return okReply(json{{"active", motion->jogKeepalive(session, received_s)}});
}

server::CommandReply CoreApp::Impl::cmdJogStop(const CommandContext& c) {
  Args a(c.args);
  uint64_t session = 0;
  if (a.has("session")) a.id("session", 1, session);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  // "whatever is active" also means a start of this connection that is still
  // queued behind it: remember it BEFORE stopping (jogStarted() checks after)
  if (session == 0) noteJogStop(c.client.conn_id, c.meta.received_s > 0.0 ? c.meta.received_s : steadyNowS());
  return fromStatus(motion->jogStop("released", session));
}

// ============================================================================
// 5.6 manual motion
// ============================================================================
server::CommandReply CoreApp::Impl::startManualJob(const CommandContext& c, const std::string& kind,
                                                   const std::string& text,
                                                   std::function<motion::MotionResult(motion::MotionContext&)> fn) {
  // start refusals (E-stop, alarm, watchdog, pause latch); the stop latch is waited out by the motion itself
  if (Status blocked = plc->startBlocked(false); !blocked.ok()) return fromStatus(blocked);
  uint64_t gen = 0;
  if (Status st = sm.begin(Activity::Moving, gen); !st.ok()) return fromStatus(st);
  {
    std::lock_guard<std::mutex> lock(job_mu);
    job.active = true;
    job.kind = kind;
    job.text = text;
    job.phase = "";
    job.tip_speed_mms = 0.0;
  }
  auto result = std::make_shared<motion::MotionResult>();
  const StopEpoch ep = epoch;
  const uint64_t e = c.epoch;
  jobBegins();
  const Status started = motion->startJob(
      kind,
      [this, kind, fn = std::move(fn), result](const AbortFlag& abort) {
        motion::MotionContext ctx{*plc,   *planner, *pose, abort, nullptr, sink("motion"), pathSink(), kind,
                                  [this](const motion::PhaseInfo& info) {
                                    std::lock_guard<std::mutex> lock(job_mu);
                                    job.phase = phaseName(info.phase);
                                    if (!info.text.empty()) job.text = info.text;
                                    if (info.tip_speed_mms > 0.0) job.tip_speed_mms = info.tip_speed_mms;
                                  }};
        try {
          *result = fn(ctx);
        } catch (const std::exception& ex) {
          *result = motion::MotionResult{motion::MotionOutcome::Failed, err::kInternal,
                                         std::string("unexpected error: ") + ex.what()};
        }
      },
      [this, kind, result, gen] {
        sm.end(Activity::Moving, gen);  // only the activity THIS job began
        const bool ok = result->ok();
        std::string message = result->message;
        if (message.empty()) message = ok ? "done" : (result->code.empty() ? "failed" : result->code);
        {
          std::lock_guard<std::mutex> lock(job_mu);
          job.active = false;
          job.phase = "";
          job.last_ok = ok;
          job.last_result = message;
        }
        const Level level = ok || result->outcome == motion::MotionOutcome::Aborted ? Level::Info : Level::Error;
        emit(level, "motion", "job_done", kind + ": " + message,
             json{{"kind", kind}, {"ok", ok}, {"code", result->code}, {"text", message}});
        jobEnded();
      },
      [ep, e] { return ep.current(e); });
  if (!started.ok()) {
    jobEnded();
    sm.end(Activity::Moving, gen);
    std::lock_guard<std::mutex> lock(job_mu);
    job.active = false;
    return fromStatus(started);
  }
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdMoveJoints(const CommandContext& c) {
  Args a(c.args);
  Joints6 joints_deg{};
  int speed_pct = 0;
  a.numbers("joints_deg", joints_deg);
  a.integer("speed_pct", 1, 100, speed_pct);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const Result<Joints6> target = checkTargetDeg(joints_deg);
  if (!target.ok()) return fromStatus(target.status());
  const int speed = clampSpeedPct(speed_pct);
  return startManualJob(c, "move.joints", "Go to joints...", [this, t = target.value(), speed](motion::MotionContext& ctx) {
    motion::MoveJointsOptions o;
    o.what = "Go to";
    return motion->moveJoints(ctx, t, speed, o);
  });
}

server::CommandReply CoreApp::Impl::cmdMovePose(const CommandContext& c) {
  Args a(c.args);
  Vec3 pos_mm{}, rpy_deg{};
  int speed_pct = 0;
  bool linear = false;
  a.numbers("pos_mm", pos_mm);
  a.numbers("rpy_deg", rpy_deg);
  a.integer("speed_pct", 1, 100, speed_pct);
  a.optBoolean("linear", linear);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  // the line starts at the tool pose, the IK is seeded / checked against the
  // ROS robot state: neither can be trusted while another node publishes
  // /joint_states (moveit.conflict -> no_pose, API.md 4.1)
  if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
  const Pose target = makePose(mmToM(pos_mm), degToRad(rpy_deg));
  const int speed = clampSpeedPct(speed_pct);
  if (linear) {
    motion::LadderOptions ladder = ladderOptionsOf(config);  // a straight line as a MOVEL step, without retries
    ladder.ct_retries = 0;
    ladder.plan_retries = 0;
    // SAF-2: a MANUAL straight line never moves the tool faster than the
    // manual Cartesian cap (the jog and the bend respect it already). The
    // speed % still applies below the cap; program MOVEL is not capped.
    ladder.max_tip_speed_mms = config.motion.cart_speed_mms_max;
    Reply reply = startManualJob(c, "move.pose", "Go to pose (linear)...",
                                 [this, target, speed, ladder](motion::MotionContext& ctx) {
                                   return motion->moveLinear(ctx, target, speed, ladder);
                                 });
    // the cap for the confirmation / progress text; the speed the line really
    // runs at follows in the state frame (job.tip_speed_mms, job.text)
    if (reply.ok) reply.data = std::make_shared<json>(json{{"linear", true}, {"tip_speed_max_mms", ladder.max_tip_speed_mms}});
    return reply;
  }
  return startManualJob(c, "move.pose", "Go to pose...", [this, target, speed](motion::MotionContext& ctx) {
    return motion->goToPose(ctx, target, speed);
  });
}

server::CommandReply CoreApp::Impl::cmdMovePoint(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  int speed_pct = 0;
  a.text("name", name);
  a.integer("speed_pct", 1, 100, speed_pct);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const std::optional<store::Point> point = data->point(name);
  if (!point) return errReply(err::kNotFound, "global point '" + printable(name) + "' does not exist");
  const Result<Joints6> target = checkTargetDeg(radToDeg(point->joints_rad));
  if (!target.ok())
    return errReply(err::kTargetLimit, "point '" + printable(name) + "': " + target.message());
  const int speed = clampSpeedPct(speed_pct);
  return startManualJob(c, "move.point", "Go to '" + name + "'...",
                        [this, t = target.value(), speed](motion::MotionContext& ctx) {
                          motion::MoveJointsOptions o;
                          o.what = "Go to";
                          return motion->moveJoints(ctx, t, speed, o);
                        });
}

server::CommandReply CoreApp::Impl::cmdMoveBend(const CommandContext& c) {
  Args a(c.args);
  double angle_deg = 0.0, speed_dps = 0.0;
  std::string point_name;
  Vec3 offset_mm{};
  a.number("angle_deg", -180.0, 180.0, angle_deg);
  a.number("speed_dps", 0.1, motion::kCartMaxRotDps, speed_dps);
  const bool has_point = a.has("point"), has_offset = a.has("offset_mm");
  if (a.ok() && has_point == has_offset) a.fail("exactly one of point / offset_mm must be given");
  if (has_point) a.text("point", point_name);
  if (has_offset) a.numbers("offset_mm", offset_mm);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (std::fabs(angle_deg) < 1e-9) return errReply(err::kBadArgs, "angle_deg: must not be 0");

  motion::BendRequest request;
  request.angle_rad = degToRad(angle_deg);
  if (has_point) {
    const std::optional<store::Point> point = data->point(point_name);
    if (!point) return errReply(err::kNotFound, "global point '" + printable(point_name) + "' does not exist");
    if (point->kind != store::kDieKind)
      return errReply(err::kBadArgs, "point: '" + printable(point_name) +
                                         "' is not a die-centre point (calibrate one on the Points page)");
    request.pivot_world_m = point->pos_m;
  } else {
    request.offset_tool_m = mmToM(offset_mm);
  }
  // the orbit starts at the current tool pose: it must be trustworthy and plannable
  if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
  speed_dps = std::min(speed_dps, config.motion.bend_speed_dps_max);
  char text[96];
  std::snprintf(text, sizeof(text), "Bend %+.1f deg...", angle_deg);
  return startManualJob(c, "move.bend", text, [this, request, speed_dps](motion::MotionContext& ctx) {
    return motion->bendManual(ctx, request, speed_dps);
  });
}

// ============================================================================
// 5.9 outputs
// ============================================================================
server::CommandReply CoreApp::Impl::cmdIoSetOutput(const CommandContext& c) {
  Args a(c.args);
  int index = 0;
  bool on = false;
  a.integer("index", 0, plc::reg::kIoCount - 1, index);
  a.boolean("on", on);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (!link_wanted.load()) return errReply(err::kNotConnected, "not connected to the PLC");
  // FAULT is allowed (gripper / clamp after an E-stop), but a FAULT latched
  // before a re-connect to a ladder WITHOUT the protocol marker must not open
  // a way to write to a ladder the core does not know (API.md 5.9)
  if (snapshotNow().monitor_only)
    return errReply(err::kMonitorOnly, "monitor only: the PLC program lacks the protocol marker D212.E - "
                                       "outputs are refused");
  if (Status st = plc->writeOutput(index, on); !st.ok()) return fromStatus(st);
  return okReply(json{{"index", index}, {"on", on}});
}

// ============================================================================
// 5.12 monitor and logs
// ============================================================================
server::CommandReply CoreApp::Impl::cmdMonitorRegisters(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const plc::MonitorRegisters regs = plc->monitor();  // cached: no I/O here
  const plc::StatusSnapshot snap = snapshotNow();
  Joints6 offset{0, 0, 0, 0, 0, 0};
  if (driver) offset = driver->config().offset_deg;
  json data = buildRegisterTable(regs, snap.valid, config.plc.invert, offset, snap.last_reject);
  data["t"] = wallNowS();
  data["age_ms"] = std::isfinite(regs.age_ms) ? regs.age_ms : 0.0;
  return okReply(std::move(data));
}

server::CommandReply CoreApp::Impl::cmdPathGet(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(path_mu);
  json data{{"rev", path_rev}, {"label", last_path.label}, {"joints_deg", json::array()}, {"times_s", json::array()}};
  if (path_rev != 0) {
    for (size_t i = 0; i < last_path.points_deg.size(); ++i) {
      json p = json::array();
      for (double v : last_path.points_deg[i]) p.push_back(std::isfinite(v) ? v : 0.0);
      data["joints_deg"].push_back(std::move(p));
      const double t = i < last_path.times_s.size() ? last_path.times_s[i] : 0.0;
      data["times_s"].push_back(std::isfinite(t) ? t : 0.0);
    }
  }
  return okReply(std::move(data));
}

server::CommandReply CoreApp::Impl::cmdLogHistory(const CommandContext& c) {
  Args a(c.args);
  int limit = 200, level_i = 0;
  a.optInteger("limit", 1, 1000, limit);
  if (a.has("min_level")) a.choice("min_level", {"info", "warn"}, level_i);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json events = json::array();
  for (const HistoryEvent& e :
       history.query(static_cast<size_t>(limit), level_i == 1, c.client.role == Role::Engineer))
    events.push_back(buildEventFrame(e.seq, e.time_s, e.event, e.data.get()));
  return okReply(json{{"events", std::move(events)}});
}

server::CommandReply CoreApp::Impl::cmdNoticeDismiss(const CommandContext& c) {
  Args a(c.args);
  uint64_t id = 0;
  a.id("id", 0, id);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  bool dismissed = false;
  {
    std::lock_guard<std::mutex> lock(notice_mu);
    if (id != 0 && id == notice_id) {  // a stale id changes nothing
      notice_id = 0;
      notice_text.clear();
      dismissed = true;
    }
  }
  if (dismissed)
    emit(Level::Info, "core", "notice", "notice dismissed by " + c.client.user, json{{"id", id}, {"dismissed", true}});
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdMotionlogStart(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (mlog_saving.load()) return errReply(err::kBusy, "the previous motion log is still being written");
  if (Status st = mlog->start(); !st.ok()) return fromStatus(st);
  emit(Level::Info, "core", "motion_log", "Logging motion...",
       json{{"active", true}, {"saving", false}, {"ok", true}, {"base", mlog->currentBase()}, {"files", json::array()}});
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdMotionlogStop(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (mlog_saving.exchange(true)) return errReply(err::kBusy, "the previous motion log is still being written");
  // from here on nothing is recorded any more (mlog_saving gates every add*)
  const std::string base = mlog->currentBase();
  if (!mlog->active()) {
    mlog_saving.store(false);
    return errReply(err::kBadState, "no motion log is recording");
  }
  if (!connector->post([this] { saveMotionLogJob(false); })) {
    mlog_saving.store(false);
    return errReply(err::kAborted, "the core is shutting down - the motion log was not saved");
  }
  return okReply(json{{"saving", true}, {"base", base}});
}

server::CommandReply CoreApp::Impl::cmdMotionlogList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json files = json::array();
  for (const MotionLogFile& f : mlog->list())
    files.push_back({{"name", f.name}, {"size", f.size_bytes}, {"mtime", f.mtime_s}, {"url", "/api/motion_logs/" + f.name}});
  return okReply(json{{"files", std::move(files)}});
}

// ============================================================================
// 5.13 settings and users
// ============================================================================
server::CommandReply CoreApp::Impl::cmdSettingsGet(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(cfg_mu);
  return okReply(json{{"settings", runtimeSettingsToJson(runtimeSettingsOf(config))},
                      {"config", c.client.role == Role::Engineer ? configToJson(config) : json::object()}});
}

server::CommandReply CoreApp::Impl::cmdSettingsSet(const CommandContext& c) {
  if (!c.args.is_object() && !c.args.is_null()) return errReply(err::kBadArgs, "args must be an object");
  RuntimeSettings applied;
  {
    std::lock_guard<std::mutex> lock(cfg_mu);
    RuntimeSettings s = runtimeSettingsOf(config);
    if (Status st = patchRuntimeSettings(s, c.args.is_null() ? json::object() : c.args); !st.ok())
      return fromStatus(st);
    if (s.default_speed_pct > config.motion.max_speed_pct)
      return errReply(err::kBadArgs, "default_speed_pct: must not be above motion.max_speed_pct (" +
                                         std::to_string(config.motion.max_speed_pct) + ")");
    if (s.cart_speed_mms_default > config.motion.cart_speed_mms_max)
      return errReply(err::kBadArgs, "cart_speed_mms_default: must not be above motion.cart_speed_mms_max");
    CoreConfig next = config;
    applyRuntimeSettings(next, s);
    if (Status st = saveRuntimeSettings(next); !st.ok()) return fromStatus(st);  // all-or-nothing
    applyRuntimeSettings(config, s);  // only the run-time fields (see plc.connect)
    applied = s;
  }
  if (driver) driver->setServoMaxDps(applied.servo_max_dps);  // "the others at once"
  const json settings = runtimeSettingsToJson(applied);
  emit(Level::Info, "core", "settings_changed", "settings changed by " + c.client.user, json{{"settings", settings}});
  return okReply(json{{"settings", settings}});
}

void CoreApp::Impl::accountChanged(const std::string& user) {
  accounts->revokeUser(user);
  out->disconnectUser(user, "account_changed");
}

server::CommandReply CoreApp::Impl::cmdUsersList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json list = json::array();
  for (const server::UserInfo& u : accounts->list())
    list.push_back({{"name", u.name}, {"role", server::roleName(u.role)}, {"disabled", u.disabled}});
  return okReply(json{{"users", std::move(list)}});
}

server::CommandReply CoreApp::Impl::cmdUsersAdd(const CommandContext& c) {
  Args a(c.args);
  std::string name, password, role_name;
  a.text("name", name, 64);
  a.text("password", password, 1024);
  a.text("role", role_name, 16);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  Role role = Role::None;
  if (!roleFromArg(role_name, role)) return errReply(err::kBadArgs, "role: must be viewer, operator or engineer");
  if (name == server::kLocalUser) return errReply(err::kBadArgs, "name: 'local' is reserved");
  if (static_cast<int>(password.size()) < server::kPasswordMinLen ||
      static_cast<int>(password.size()) > server::kPasswordMaxLen)
    return errReply(err::kBadArgs, "password: must be " + std::to_string(server::kPasswordMinLen) + ".." +
                                       std::to_string(server::kPasswordMaxLen) + " bytes long");
  if (const server::AuthStatus st = accounts->add(name, password, role); !st.ok) return fromAuth(st);
  emit(Level::Info, "auth", "users_changed", c.client.user + " added the account '" + name + "' (" + role_name + ")");
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdUsersRemove(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  a.text("name", name, 64);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (const server::AuthStatus st = accounts->remove(name); !st.ok) return fromAuth(st);
  accountChanged(name);
  emit(Level::Info, "auth", "users_changed", c.client.user + " removed the account '" + name + "'");
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdUsersSetPassword(const CommandContext& c) {
  Args a(c.args);
  std::string name, password;
  a.text("name", name, 64);
  a.text("password", password, 1024);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (static_cast<int>(password.size()) < server::kPasswordMinLen ||
      static_cast<int>(password.size()) > server::kPasswordMaxLen)
    return errReply(err::kBadArgs, "password: must be " + std::to_string(server::kPasswordMinLen) + ".." +
                                       std::to_string(server::kPasswordMaxLen) + " bytes long");
  if (const server::AuthStatus st = accounts->setPassword(name, password); !st.ok) return fromAuth(st);
  accountChanged(name);
  emit(Level::Info, "auth", "users_changed", c.client.user + " set the password of '" + name + "'");
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdUsersSetRole(const CommandContext& c) {
  Args a(c.args);
  std::string name, role_name;
  a.text("name", name, 64);
  a.text("role", role_name, 16);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  Role role = Role::None;
  if (!roleFromArg(role_name, role)) return errReply(err::kBadArgs, "role: must be viewer, operator or engineer");
  if (const server::AuthStatus st = accounts->setRole(name, role); !st.ok) return fromAuth(st);
  accountChanged(name);
  emit(Level::Info, "auth", "users_changed",
       c.client.user + " set the role of '" + name + "' to " + role_name);
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdUsersSetDisabled(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  bool disabled = false;
  a.text("name", name, 64);
  a.boolean("disabled", disabled);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (const server::AuthStatus st = accounts->setDisabled(name, disabled); !st.ok) return fromAuth(st);
  if (disabled) accountChanged(name);
  emit(Level::Info, "auth", "users_changed",
       c.client.user + (disabled ? " disabled" : " enabled") + " the account '" + name + "'");
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdClientsList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json list = json::array();
  for (const server::ClientInfo& cl : out->clients())
    list.push_back({{"conn", cl.conn_id},
                    {"user", cl.user},
                    {"role", server::roleName(cl.role)},
                    {"remote", cl.remote_addr},
                    {"loopback", cl.loopback},
                    {"since", cl.since_s},
                    {"holds_control", token.heldBy(cl.conn_id)}});
  return okReply(json{{"clients", std::move(list)}});
}

server::CommandReply CoreApp::Impl::cmdClientsKick(const CommandContext& c) {
  Args a(c.args);
  uint64_t conn = 0;
  a.id("conn", 1, conn);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (conn == c.client.conn_id) return errReply(err::kBadArgs, "conn: this is your own connection");
  const std::vector<server::ClientInfo> clients = out->clients();
  const auto it = std::find_if(clients.begin(), clients.end(),
                               [conn](const server::ClientInfo& cl) { return cl.conn_id == conn; });
  if (it == clients.end()) return errReply(err::kNotFound, "connection " + std::to_string(conn) + " is not open");
  // exactly as when it disconnects by itself: token freed, its jog stopped
  dropControl(*it, it->user + " was disconnected by " + c.client.user + " - control released");
  out->disconnect(conn, "kicked");
  emit(Level::Info, "auth", "client_kicked",
       c.client.user + " closed connection " + std::to_string(conn) + " (" + it->user + ")");
  return okReply();
}

}  // namespace rmc::app
