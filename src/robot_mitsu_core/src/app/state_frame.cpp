// app/state_frame.hpp - the `state` and `event` frames (docs/API.md 4).
// Pure functions; the shape is fixed: every key is always present.
#include <cmath>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/state_frame.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"

namespace rmc::app {

namespace {

using nlohmann::json;

/// A finite number rounded to `decimals`; NaN / Infinity never reach a frame.
double num(double v, int decimals) {
  if (!std::isfinite(v)) return 0.0;
  const double scale = std::pow(10.0, decimals);
  const double r = std::round(v * scale) / scale;
  return r == 0.0 ? 0.0 : r;  // no "-0.0"
}

json joints6(const Joints6& deg) {
  json a = json::array();
  for (double v : deg) a.push_back(num(v, 4));
  return a;
}

json vec3(const Vec3& v, int decimals) {
  return json::array({num(v[0], decimals), num(v[1], decimals), num(v[2], decimals)});
}

bool motionState(CoreState s) {
  return s == CoreState::Jog || s == CoreState::Moving || s == CoreState::Running || s == CoreState::Paused;
}

}  // namespace

std::vector<std::string> faultReasonNames(uint32_t reasons) {
  std::vector<std::string> out;
  if (reasons & fault::kAlarm) out.emplace_back("alarm");
  if (reasons & fault::kEstop) out.emplace_back("estop");
  if (reasons & fault::kWatchdog) out.emplace_back("watchdog");
  if (reasons & fault::kPlcLost) out.emplace_back("plc_lost");
  if (reasons & fault::kPlcFrozen) out.emplace_back("plc_frozen");
  if (reasons & fault::kInternal) out.emplace_back("internal");
  return out;
}

nlohmann::json buildStateFrame(const StateFrameInput& in) {
  json f = json::object();
  f["type"] = "state";
  f["v"] = kApiVersion;
  f["seq"] = in.seq;
  f["t"] = num(in.time_s, 3);

  // ---- core ----
  {
    json core = json::object();
    core["state"] = coreStateName(in.state);
    core["sim"] = in.sim;
    const bool faulted = in.state == CoreState::Fault;
    json fault = json::object();
    fault["active"] = faulted;
    fault["reasons"] = faulted ? json(faultReasonNames(in.fault_reasons)) : json::array();
    fault["text"] = faulted ? in.fault_text : std::string();
    fault["alarm"] = faulted ? in.fault_alarm : 0;
    core["fault"] = std::move(fault);
    core["notice"] = {{"id", in.notice_id}, {"text", in.notice_id != 0 ? in.notice : std::string()}};
    f["core"] = std::move(core);
  }

  // ---- plc ----
  const plc::StatusSnapshot& s = in.plc;
  {
    json p = json::object();
    p["link"] = plc::linkStateName(s.link);
    p["ip"] = in.plc_ip;
    p["port"] = in.plc_port;
    p["unit"] = in.plc_unit_id;
    p["auto_connect"] = in.plc_auto_connect;
    p["valid"] = s.valid;
    p["age_ms"] = num(s.age_ms, 1);
    p["monitor_only"] = s.monitor_only;
    p["status_word"] = s.status_word;
    p["alarm"] = s.alarm_code;
    p["cmd_ack"] = s.cmd_ack;
    p["scan"] = s.scan_counter;
    p["last_reject"] = s.last_reject;
    p["last_ack_ms"] = num(s.last_ack_ms, 1);
    p["flags"] = {
        {"module_ready", s.flags.module_ready},
        {"servo_on", s.flags.servo_on},
        {"forced_stop_released", s.flags.forced_stop_released},
        {"manual_mode", s.flags.manual_mode},
        {"start_request", s.flags.start_request},
        {"stop_request", s.flags.stop_request},
        {"reset_request", s.flags.reset_request},
        {"jog_active", s.flags.jog_active},
        {"pause_latched", s.flags.pause_latched},
        {"pause_ready", s.flags.pause_ready},
        {"estop", s.flags.estop},
        {"stopping", s.flags.stopping},
        {"hb_trip", s.flags.hb_trip},
        {"proto34", s.flags.proto34},
        {"any_busy", s.flags.any_busy},
    };
    p["d124"] = s.d124_shadow;
    p["d126"] = s.d126_shadow;
    p["ct_owner"] = s.ct_owner;
    p["ct_active"] = s.ct_active;
    p["heartbeat_ok"] = s.heartbeat_ok;
    p["x"] = in.io.inputs;
    p["y"] = in.io.outputs;
    p["io_valid"] = in.io.valid;
    p["io_age_ms"] = num(in.io.age_ms, 1);
    p["io"] = {
        {"status_period_ms", num(in.io_stats.status_period_ms, 1)},
        {"status_rtt_ms", num(in.io_stats.status_rtt_ms, 1)},
        {"max_cycle_ms", num(in.io_stats.max_cycle_ms, 1)},
        {"errors", in.io_stats.errors},
        {"queue_depth", in.io_stats.queue_depth},
        {"reconnects", in.io_stats.reconnects},
    };
    f["plc"] = std::move(p);
  }

  // ---- joints ----
  {
    json j = json::object();
    j["valid"] = s.link == plc::LinkState::Online && s.valid;
    j["deg"] = joints6(s.actual_model_deg);
    json zone = json::array();
    for (int i = 0; i < kNumJoints; ++i) zone.push_back(limitZone(i, s.actual_model_deg[i]));
    j["zone"] = std::move(zone);
    j["target_deg"] = (motionState(in.state) && s.last_target_model_deg) ? joints6(*s.last_target_model_deg)
                                                                         : json(nullptr);
    j["goal_deg"] = s.goal_model_deg ? joints6(*s.goal_model_deg) : json(nullptr);
    f["joints"] = std::move(j);
  }

  // ---- tcp ----
  {
    json t = json::object();
    t["valid"] = in.tcp.has_value();
    if (in.tcp) {
      t["pos_mm"] = vec3(mToMm(in.tcp->pos_m), 3);
      t["rpy_deg"] = vec3(radToDeg(quatToEuler(in.tcp->q)), 4);
    } else {
      t["pos_mm"] = json::array({0.0, 0.0, 0.0});
      t["rpy_deg"] = json::array({0.0, 0.0, 0.0});
    }
    f["tcp"] = std::move(t);
  }

  // ---- control / clients ----
  {
    json c = json::object();
    c["held"] = in.control.has_value();
    c["conn"] = in.control ? in.control->conn_id : uint64_t{0};
    c["user"] = in.control ? in.control->user : std::string();
    c["role"] = in.control ? std::string(server::roleName(in.control->role)) : std::string();
    c["since"] = in.control ? num(in.control->since_s, 3) : 0.0;
    f["control"] = std::move(c);
  }
  f["clients"] = in.clients;

  // ---- jog ----
  {
    const motion::JogStatus& g = in.jog;
    json j = json::object();
    j["active"] = g.active;
    j["session"] = g.active ? g.session : uint64_t{0};
    j["kind"] = g.active ? motion::jogKindName(g.kind) : "";
    j["joint"] = (g.active && g.kind == motion::JogKind::Joint) ? g.joint : -1;
    const bool cart = g.active && (g.kind == motion::JogKind::CartStep || g.kind == motion::JogKind::CartHold);
    j["axis"] = cart ? g.axis : std::string();
    j["dir"] = g.active ? g.sign : 0;
    j["frame"] = cart ? g.frame : std::string();
    j["phase"] = g.active ? g.phase : std::string();
    j["limit_joint"] = g.active ? g.limit_joint : -1;
    j["last_ok"] = g.last_ok;
    j["last_message"] = g.last_message;
    f["jog"] = std::move(j);
  }

  // ---- job ----
  f["job"] = {
      {"active", in.job.active},
      {"kind", in.job.active ? in.job.kind : std::string()},
      {"phase", in.job.active ? in.job.phase : std::string()},
      {"text", in.job.active ? in.job.text : std::string()},
      // final round (SAF-2): peak tool speed of a speed-capped line, mm/s; 0 = no cap applies
      {"tip_speed_mms", in.job.active && std::isfinite(in.job.tip_speed_mms) ? in.job.tip_speed_mms : 0.0},
      {"last_ok", in.job.last_ok},
      {"last_result", in.job.last_result},
  };

  // ---- program ----
  {
    const seq::Progress& g = in.progress;
    json p = json::object();
    p["name"] = in.program.name;
    p["rev"] = in.program.rev;
    p["dirty"] = in.program.dirty;
    p["steps"] = in.program.steps;
    p["running"] = g.running;
    p["single"] = g.running && g.single;
    p["state"] = seq::seqStateName(g.running ? g.state : seq::SeqState::Idle);
    p["index"] = g.running ? g.index : -1;
    p["label"] = g.running ? g.label : std::string();
    p["step_type"] = g.running ? g.step_type : std::string();
    p["step_name"] = g.running ? g.step_name : std::string();
    p["depth"] = g.running ? g.depth : 0;
    p["frame"] = g.running ? g.frame_name : std::string();
    p["call_pass"] = g.running ? g.call_pass : 0;
    p["call_repeat"] = g.running ? g.call_repeat : 0;
    json stack = json::array();
    if (g.running)
      for (const auto& fr : g.stack)
        stack.push_back({{"program", fr.program}, {"index", fr.index}, {"pass", fr.pass}, {"repeat", fr.repeat}});
    p["stack"] = std::move(stack);
    p["loop"] = {{"enabled", g.loop}, {"count", g.loop_count}, {"iter", g.loop_iter}};
    p["retry"] = {{"ct", g.running ? g.ct_retry : 0}, {"plan", g.running ? g.plan_retry : 0}};
    p["text"] = g.text;
    p["pause"] = {{"requested", g.pause.requested},
                  {"phase", motion::pausePhaseName(g.pause.phase)},
                  {"hardware", g.pause.hardware},
                  {"note", g.pause.note}};
    p["last_ok"] = g.last_ok;
    p["last_result"] = g.last_result;
    p["elapsed_s"] = num(g.elapsed_s, 1);
    f["program"] = std::move(p);
  }

  {
    json vars = json::array();
    for (int v : in.vars) vars.push_back(v);
    f["vars"] = std::move(vars);
  }
  f["vars_meta_rev"] = in.vars_meta_rev;
  f["points_rev"] = in.points_rev;
  f["path_rev"] = in.path_rev;
  f["calib_rev"] = in.calib_rev;
  f["motion_log"] = {{"active", in.motion_log_active},
                     {"saving", in.motion_log_saving},
                     {"rows", in.motion_log_rows}};
  f["moveit"] = {{"ready", in.moveit_ready}, {"conflict", in.moveit_conflict}};
  return f;
}

nlohmann::json buildEventFrame(uint64_t seq, double time_s, const Event& event, const nlohmann::json* data) {
  json f = json::object();
  f["type"] = "event";
  f["v"] = kApiVersion;
  f["seq"] = seq;
  f["t"] = num(time_s, 3);
  f["level"] = levelName(event.level);
  f["source"] = event.source;
  f["code"] = event.code;
  f["text"] = event.text;
  f["data"] = (data != nullptr && data->is_object()) ? *data : json(nullptr);
  return f;
}

}  // namespace rmc::app
