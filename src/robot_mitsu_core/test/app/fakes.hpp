// test/app/fakes.hpp - in-memory fakes behind the interfaces CoreApp talks to
// (app/core_ports.hpp, plc::Plc, server::Broadcaster) and the test rig that
// wires a CoreApp to them. No PLC, no ROS, no network, no lower module.
//
// The fakes follow the CONTRACTS of the headers they stand in for (the STOP
// VERSUS START rules of job_runner.hpp / jog_controller.hpp in particular),
// so that the tests check the app's side of those contracts.
#pragma once

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "null_plc.hpp"
#include "robot_mitsu_core/app/core_app.hpp"
#include "robot_mitsu_core/app/core_ports.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "toy_kinematics.hpp"

namespace rmc::apptest {

using nlohmann::json;
using server::ClientInfo;
using server::CommandReply;
using server::Role;

inline void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

/// Poll `pred` for up to timeout_ms.
inline bool waitFor(const std::function<bool()>& pred, int timeout_ms = 3000) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    sleepMs(2);
  }
  return pred();
}

/// A fresh directory under the system temp dir, removed at the end.
class TempDir {
 public:
  TempDir() {
    static std::atomic<int> counter{0};
    path_ = (std::filesystem::temp_directory_path() /
             ("rmc_app_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++)))
                .string();
    std::filesystem::create_directories(path_);
  }
  ~TempDir() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }
  const std::string& path() const { return path_; }

 private:
  std::string path_;
};

// ===========================================================================
/// plc::Plc: NullPlc + a thread-safe snapshot, a log of every WRITE and hooks.
class FakePlc : public test::NullPlc {
 public:
  // ---- test controls (thread-safe) ----
  void edit(const std::function<void(plc::StatusSnapshot&)>& fn) {
    std::lock_guard<std::mutex> lock(mu_);
    fn(snap);
    ++snap.seq;
  }
  std::vector<std::string> writes() const {
    std::lock_guard<std::mutex> lock(mu_);
    return writes_;
  }
  void clearWrites() {
    std::lock_guard<std::mutex> lock(mu_);
    writes_.clear();
  }
  size_t count(const std::string& prefix) const {
    std::lock_guard<std::mutex> lock(mu_);
    size_t n = 0;
    for (const auto& w : writes_) n += w.rfind(prefix, 0) == 0 ? 1 : 0;
    return n;
  }
  /// Called (outside the lock) before a write is recorded - a test delays a write with it.
  void setBeforeWrite(std::function<void(const std::string& op)> hook) {
    std::lock_guard<std::mutex> lock(mu_);
    before_write_ = std::move(hook);
  }
  std::atomic<bool> is_sim{false};
  std::atomic<bool> sim_answers{true};
  std::atomic<bool> stop_fails{false};
  std::atomic<bool> start_blocked_estop{false};
  std::atomic<int> alive_calls{0};
  std::atomic<int> sim_queries{0};

  // ---- plc::Plc ----
  plc::StatusSnapshot snapshot() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return snap;
  }
  plc::IoSnapshot io() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return io_snap;
  }
  Status startBlocked(bool = true) const override {
    if (start_blocked_estop.load()) return Status::Error(err::kEstop, "E-STOP active");
    return Status::Ok();
  }
  plc::MonitorRegisters monitor() const override {
    plc::MonitorRegisters m;
    m.valid = true;
    m.age_ms = 12.0;
    return m;
  }
  Result<bool> isSimulator() override {
    ++sim_queries;
    if (!sim_answers.load()) return Status::Error(err::kPlcIo, "no answer");
    return is_sim.load();
  }
  Status safeStop() override {
    record("safeStop");
    if (stop_fails.load()) return Status::Error(err::kPlcIo, "write failed");
    std::lock_guard<std::mutex> lock(mu_);
    snap.d126_shadow = 0;
    snap.goal_model_deg.reset();
    return Status::Ok();
  }
  Status stop() override { return record("stop"); }
  Status resetAlarm() override { return record("resetAlarm"); }
  Status servo(bool on) override { return record(on ? "servo on" : "servo off"); }
  Status armPosition(bool = false) override { return record("armPosition"); }
  Status jogSpeed(int pct) override { return record("jogSpeed " + std::to_string(pct)); }
  Status jogBit(int joint, int sign, bool on) override {
    record("jogBit " + std::to_string(joint) + (sign > 0 ? " + " : " - ") + (on ? "on" : "off"));
    std::lock_guard<std::mutex> lock(mu_);
    snap.d126_shadow = on ? 1 : 0;
    return Status::Ok();
  }
  Status jogStop() override { return record("jogStop"); }
  Result<int32_t> pointMove(const Joints6& target, int = 30, int = 80, int = 80, int = 0) override {
    record("pointMove");
    std::lock_guard<std::mutex> lock(mu_);
    snap.last_target_model_deg = target;
    snap.goal_model_deg = target;
    return ++seq_;
  }
  Status writeOutput(int index, bool on) override {
    record("writeOutput " + std::to_string(index) + (on ? " on" : " off"));
    std::lock_guard<std::mutex> lock(mu_);
    if (on) io_snap.outputs = static_cast<uint16_t>(io_snap.outputs | (1u << index));
    else io_snap.outputs = static_cast<uint16_t>(io_snap.outputs & ~(1u << index));
    return Status::Ok();
  }
  Status mirrorVariable(int index, int value) override {
    return record("mirrorVariable " + std::to_string(index) + " " + std::to_string(value));
  }
  Status mirrorVariables(const std::array<int, 16>&) override { return record("mirrorVariables"); }
  void notifyAlive() override { ++alive_calls; }

 private:
  Status record(const std::string& op) {
    std::function<void(const std::string&)> hook;
    {
      std::lock_guard<std::mutex> lock(mu_);
      hook = before_write_;
    }
    if (hook) hook(op);
    std::lock_guard<std::mutex> lock(mu_);
    writes_.push_back(op);
    return Status::Ok();
  }
  mutable std::mutex mu_;
  std::vector<std::string> writes_;
  std::function<void(const std::string&)> before_write_;
  int32_t seq_{0};
};

// ===========================================================================
class FakeBroadcaster : public server::Broadcaster {
 public:
  void broadcastState(std::shared_ptr<const std::string> frame) override {
    std::lock_guard<std::mutex> lock(mu_);
    last_state_ = *frame;
    ++state_frames_;
  }
  void broadcast(std::shared_ptr<const std::string> frame) override {
    std::lock_guard<std::mutex> lock(mu_);
    events_.push_back(json::parse(*frame));
  }
  void broadcastMinRole(Role min_role, std::shared_ptr<const std::string> frame) override {
    std::lock_guard<std::mutex> lock(mu_);
    json e = json::parse(*frame);
    e["_min_role"] = server::roleName(min_role);
    restricted_.push_back(std::move(e));
  }
  void sendTo(uint64_t, std::shared_ptr<const std::string>) override {}
  void disconnect(uint64_t conn_id, const std::string& reason) override {
    std::lock_guard<std::mutex> lock(mu_);
    closed_.push_back(std::to_string(conn_id) + ":" + reason);
  }
  void disconnectUser(const std::string& user, const std::string& reason) override {
    std::lock_guard<std::mutex> lock(mu_);
    closed_.push_back("user " + user + ":" + reason);
  }
  void disconnectSessions(const std::vector<std::string>& ids, const std::string& reason) override {
    std::lock_guard<std::mutex> lock(mu_);
    for (const auto& id : ids) closed_.push_back("session " + id + ":" + reason);
  }
  size_t clientCount() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return clients_.size();
  }
  std::vector<ClientInfo> clients() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return clients_;
  }

  // ---- test side ----
  void setClients(std::vector<ClientInfo> clients) {
    std::lock_guard<std::mutex> lock(mu_);
    clients_ = std::move(clients);
  }
  std::vector<json> events() const {
    std::lock_guard<std::mutex> lock(mu_);
    return events_;
  }
  std::vector<json> restricted() const {
    std::lock_guard<std::mutex> lock(mu_);
    return restricted_;
  }
  std::vector<json> eventsOf(const std::string& code) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<json> out;
    for (const auto& e : events_)
      if (e.value("code", "") == code) out.push_back(e);
    return out;
  }
  void clearEvents() {
    std::lock_guard<std::mutex> lock(mu_);
    events_.clear();
    restricted_.clear();
  }
  std::vector<std::string> closed() const {
    std::lock_guard<std::mutex> lock(mu_);
    return closed_;
  }
  int stateFrames() const {
    std::lock_guard<std::mutex> lock(mu_);
    return state_frames_;
  }
  std::string lastState() const {
    std::lock_guard<std::mutex> lock(mu_);
    return last_state_;
  }

 private:
  mutable std::mutex mu_;
  std::vector<ClientInfo> clients_;
  std::vector<json> events_;
  std::vector<json> restricted_;
  std::vector<std::string> closed_;
  std::string last_state_;
  int state_frames_{0};
};

// ===========================================================================
/// store/ in memory, with a small step codec (deg / mm on the API side).
class FakeData : public app::DataPort {
 public:
  std::string points_warning;
  std::string vars_warning;
  std::atomic<bool> fail_point_save{false};
  std::atomic<bool> fail_program_save{false};
  /// programLoad / programSave block while this is set (a slow disk / a big
  /// file); in_io is true while one is blocked.
  std::atomic<bool> hold_io{false};
  mutable std::atomic<bool> in_io{false};
  void holdIo() const {
    if (!hold_io.load()) return;
    in_io = true;
    while (hold_io.load()) sleepMs(1);
    in_io = false;
  }

  Status loadPoints() override { return Status::Ok(); }
  std::string pointsWarning() const override { return points_warning; }
  Status loadVariables() override { return Status::Ok(); }
  std::string variablesWarning() const override { return vars_warning; }

  Status checkProgramName(const std::string& name) const override {
    if (name.empty() || name.size() > 200 || name[0] == '.' || name.find('/') != std::string::npos ||
        name.find('\\') != std::string::npos)
      return Status::Error(err::kBadName, "program name '" + name.substr(0, 40) + "' is not allowed");
    for (unsigned char ch : name)
      if (ch < 0x20 || ch == 0x7F) return Status::Error(err::kBadName, "program name has a control character");
    return Status::Ok();
  }
  std::vector<store::ProgramInfo> programList() const override {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<store::ProgramInfo> out;
    for (const auto& [name, program] : programs_) out.push_back({name, 1761600000, static_cast<int64_t>(program.steps.size())});
    return out;
  }
  bool programExists(const std::string& name) const override {
    std::lock_guard<std::mutex> lock(mu_);
    return programs_.count(name) != 0;
  }
  Result<store::Program> programLoad(const std::string& name) const override {
    if (Status st = checkProgramName(name); !st.ok()) return st;
    holdIo();
    std::lock_guard<std::mutex> lock(mu_);
    const auto it = programs_.find(name);
    if (it == programs_.end()) return Status::Error(err::kNotFound, name + ".json: no such program");
    return it->second;
  }
  Status programSave(const std::string& name, const store::Program& program, bool overwrite) override {
    if (Status st = checkProgramName(name); !st.ok()) return st;
    if (fail_program_save.load()) return Status::Error(err::kIo, "Not saved: disk full");
    holdIo();
    std::lock_guard<std::mutex> lock(mu_);
    if (!overwrite && programs_.count(name)) return Status::Error(err::kExists, "'" + name + "' already exists");
    programs_[name] = program;
    programs_[name].name = name;
    return Status::Ok();
  }
  Status programRemove(const std::string& name) override {
    if (Status st = checkProgramName(name); !st.ok()) return st;
    std::lock_guard<std::mutex> lock(mu_);
    if (programs_.erase(name) == 0) return Status::Error(err::kNotFound, name + ".json: no such program");
    return Status::Ok();
  }

  Status checkPointName(const std::string& name) const override {
    if (name.empty() || name.size() > 200 || name == store::kLastRef)
      return Status::Error(err::kBadName, "point name is not allowed");
    return Status::Ok();
  }
  std::vector<store::Point> points() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return points_;
  }
  std::optional<store::Point> point(const std::string& name) const override {
    std::lock_guard<std::mutex> lock(mu_);
    for (const auto& p : points_)
      if (p.name == name) return p;
    return std::nullopt;
  }
  uint64_t pointsRevision() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return points_rev_;
  }
  Status pointSet(const store::Point& point, bool overwrite) override {
    if (Status st = checkPointName(point.name); !st.ok()) return st;
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& p : points_) {
      if (p.name != point.name) continue;
      if (!overwrite) return Status::Error(err::kExists, "'" + point.name + "' already exists");
      p = point;
      ++points_rev_;
      return saveStatus();
    }
    points_.push_back(point);
    ++points_rev_;
    return saveStatus();
  }
  Status pointRename(const std::string& old_name, const std::string& new_name) override {
    std::lock_guard<std::mutex> lock(mu_);
    for (const auto& p : points_)
      if (p.name == new_name) return Status::Error(err::kExists, "'" + new_name + "' already exists");
    for (auto& p : points_) {
      if (p.name != old_name) continue;
      p.name = new_name;
      ++points_rev_;
      return saveStatus();
    }
    return Status::Error(err::kNotFound, "'" + old_name + "' does not exist");
  }
  Status pointRemove(const std::string& name) override {
    std::lock_guard<std::mutex> lock(mu_);
    for (auto it = points_.begin(); it != points_.end(); ++it) {
      if (it->name != name) continue;
      points_.erase(it);
      ++points_rev_;
      return saveStatus();
    }
    return Status::Error(err::kNotFound, "'" + name + "' does not exist");
  }

  store::VarValues vars() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return vars_;
  }
  int var(int index) const override {
    std::lock_guard<std::mutex> lock(mu_);
    return (index >= 0 && index < store::kVarCount) ? vars_[static_cast<size_t>(index)] : 0;
  }
  Result<int> varSet(int index, long long value) override {
    if (index < 0 || index >= store::kVarCount) return Status::Error(err::kBadArgs, "index");
    const int v = static_cast<int>(std::max<long long>(store::kVarMin, std::min<long long>(store::kVarMax, value)));
    std::function<bool(int, int)> mirror;
    {
      std::lock_guard<std::mutex> lock(mu_);
      vars_[static_cast<size_t>(index)] = v;
      mirror = mirror_;
    }
    if (mirror) mirror(index, v);
    return v;
  }
  Result<int> varApply(int index, const std::string& op, long long operand) override {
    return varSet(index, store::applyVarOp(op, var(index), operand));
  }
  Status varResetAll() override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      vars_.fill(0);
    }
    varMirrorAll();
    return Status::Ok();
  }
  void varMirrorAll() override {
    std::function<bool(const store::VarValues&)> mirror_all;
    store::VarValues values{};
    {
      std::lock_guard<std::mutex> lock(mu_);
      mirror_all = mirror_all_;
      values = vars_;
      ++mirror_all_calls_;
    }
    if (mirror_all) mirror_all(values);
  }
  void setVarMirror(std::function<bool(int, int)> mirror,
                    std::function<bool(const store::VarValues&)> mirror_all) override {
    std::lock_guard<std::mutex> lock(mu_);
    mirror_ = std::move(mirror);
    mirror_all_ = std::move(mirror_all);
  }
  void setEventSink(EventSink) override {}

  // ---- variable metadata (the rules are the store's header-only helpers) ----
  std::atomic<bool> fail_meta_save{false};
  Status loadVarMeta() override { return Status::Ok(); }
  std::string varMetaWarning() const override { return meta_warning; }
  store::VarMetaList varMeta() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return meta_;
  }
  uint64_t varMetaRevision() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return meta_rev_;
  }
  Result<store::VarMeta> varMetaUpdate(int index, const store::VarMetaPatch& patch) override {
    std::lock_guard<std::mutex> lock(mu_);
    store::VarMetaList next = meta_;
    if (Status st = store::applyVarMetaPatch(next, index, patch); !st.ok()) return st;
    if (next != meta_) {
      meta_ = next;
      ++meta_rev_;
    }
    if (fail_meta_save.load()) return Status::Error(err::kIo, "Variable names were NOT saved (disk full)");
    return meta_[static_cast<size_t>(index)];
  }
  std::string meta_warning;

  // ---- the codec ----
  nlohmann::json stepToApi(const store::Step& s) const override {
    return json{{"type", store::stepTypeName(s.type)},
                {"name", s.name},
                {"joints_deg", radToDeg(s.joints_rad)},
                {"pos_mm", mToMm(s.pos_m)},
                {"rpy_deg", radToDeg(s.euler_rad)},
                {"speed_pct", s.speed_pct},
                {"delay_ms", s.delay_ms},
                {"target", s.target},
                {"point_ref", s.point_ref},
                {"repeat", s.repeat},
                {"extra", s.extra_json.empty() ? json::object() : json::parse(s.extra_json)},
                {"summary", std::string(store::stepTypeName(s.type)) + " " + s.name}};
  }
  Result<store::Step> stepFromApi(const nlohmann::json& j) const override {
    if (!j.is_object() || !j.contains("type")) return Status::Error(err::kBadArgs, "type: missing");
    return apply(store::Step{}, j);
  }
  Result<store::Step> stepUpdateFromApi(const store::Step& base, const nlohmann::json& j, bool merge) const override {
    if (!j.is_object()) return Status::Error(err::kBadArgs, "step: must be an object");
    if (!merge && !j.contains("type")) return Status::Error(err::kBadArgs, "type: missing");
    store::Step start = merge ? base : store::Step{};
    start.extra_json = base.extra_json;
    return apply(start, j);
  }
  nlohmann::json programToApi(const store::Program& program) const override {
    json steps = json::array();
    for (const auto& s : program.steps) steps.push_back(stepToApi(s));
    return json{{"name", program.name}, {"steps", steps}, {"warnings", program.warnings}};
  }
  nlohmann::json pointToApi(const store::Point& p) const override {
    return json{{"name", p.name},
                {"joints_deg", radToDeg(p.joints_rad)},
                {"pos_mm", mToMm(p.pos_m)},
                {"rpy_deg", radToDeg(p.euler_rad)},
                {"kind", p.kind}};
  }

  // ---- test side ----
  void putProgram(const std::string& name, int n_steps) {
    store::Program p;
    p.name = name;
    for (int i = 0; i < n_steps; ++i) {
      store::Step s;
      s.type = store::StepType::MoveJ;
      char buf[16];
      std::snprintf(buf, sizeof(buf), "P%03d", i + 1);
      s.name = buf;
      p.steps.push_back(s);
    }
    std::lock_guard<std::mutex> lock(mu_);
    programs_[name] = p;
  }
  void putPoint(const store::Point& p) {
    std::lock_guard<std::mutex> lock(mu_);
    points_.push_back(p);
    ++points_rev_;
  }
  int mirrorAllCalls() const {
    std::lock_guard<std::mutex> lock(mu_);
    return mirror_all_calls_;
  }

 private:
  Status saveStatus() const {
    return fail_point_save.load() ? Status::Error(err::kIo, "Global points were NOT saved (disk full) - held in memory")
                                  : Status::Ok();
  }
  static Result<store::Step> apply(store::Step s, const json& j) {
    for (auto it = j.begin(); it != j.end(); ++it) {
      const std::string& k = it.key();
      const json& v = it.value();
      if (k == "summary" || k == "extra") continue;  // read-only keys are ignored
      if (k == "type") {
        if (!v.is_string()) return Status::Error(err::kBadArgs, "type: must be a text");
        const auto t = store::stepTypeFromName(v.get<std::string>());
        if (!t) return Status::Error(err::kBadArgs, "type: unknown step type");
        s.type = *t;
      } else if (k == "name" || k == "target" || k == "point_ref") {
        if (!v.is_string()) return Status::Error(err::kBadArgs, k + ": must be a text");
        (k == "name" ? s.name : k == "target" ? s.target : s.point_ref) = v.get<std::string>();
      } else if (k == "speed_pct") {
        if (!v.is_number_integer() || v.get<long long>() < 1 || v.get<long long>() > 100)
          return Status::Error(err::kBadArgs, "speed_pct: must be a whole number 1..100");
        s.speed_pct = v.get<int>();
      } else if (k == "delay_ms" || k == "repeat") {
        if (!v.is_number_integer() || v.get<long long>() < 0 || v.get<long long>() > 86400000)
          return Status::Error(err::kBadArgs, k + ": out of range");
        (k == "delay_ms" ? s.delay_ms : s.repeat) = v.get<int>();
      } else if (k == "joints_deg") {
        if (!v.is_array() || v.size() != 6) return Status::Error(err::kBadArgs, "joints_deg: must be 6 numbers");
        for (size_t i = 0; i < 6; ++i) {
          if (!v[i].is_number()) return Status::Error(err::kBadArgs, "joints_deg: must be 6 numbers");
          s.joints_rad[i] = degToRad(v[i].get<double>());
        }
      } else if (k == "pos_mm" || k == "rpy_deg") {
        if (!v.is_array() || v.size() != 3) return Status::Error(err::kBadArgs, k + ": must be 3 numbers");
        for (size_t i = 0; i < 3; ++i) {
          if (!v[i].is_number()) return Status::Error(err::kBadArgs, k + ": must be 3 numbers");
          if (k == "pos_mm") s.pos_m[i] = mmToM(v[i].get<double>());
          else s.euler_rad[i] = degToRad(v[i].get<double>());
        }
      } else {
        return Status::Error(err::kBadArgs, "unknown field '" + k.substr(0, 40) + "'");
      }
    }
    return s;
  }

  mutable std::mutex mu_;
  std::map<std::string, store::Program> programs_;
  std::vector<store::Point> points_;
  uint64_t points_rev_{0};
  store::VarValues vars_{};
  std::function<bool(int, int)> mirror_;
  std::function<bool(const store::VarValues&)> mirror_all_;
  int mirror_all_calls_{0};
  store::VarMetaList meta_{};
  uint64_t meta_rev_{1};
};

// ===========================================================================
/// A PauseGate that only keeps the request (enough for the app's bookkeeping).
class FakePauseGate : public motion::PauseGate {
 public:
  void requestPause(const std::string& = "") override { requested_ = true; }
  void requestResume() override { requested_ = false; }
  void reset() override {
    requested_ = false;
    ++resets;
  }
  motion::PauseView view() const override {
    motion::PauseView v;
    v.requested = requested_.load();
    v.phase = v.requested ? motion::PausePhase::Paused : motion::PausePhase::None;
    return v;
  }
  bool pauseRequested() const override { return requested_.load(); }
  motion::StallResult stall(motion::StallKind, const AbortFlag& abort, const char*) override {
    motion::StallResult r;
    while (requested_.load()) {
      if (abort.isSet()) {
        r.outcome = motion::StallOutcome::Aborted;
        return r;
      }
      sleepMs(1);
      r.outcome = motion::StallOutcome::Resumed;
    }
    return r;
  }
  Status lastFailure() const override { return Status::Ok(); }
  std::atomic<int> resets{0};

 private:
  std::atomic<bool> requested_{false};
};

/// motion/: a real worker thread with the JobRunner contract, a jog
/// controller with the STOP VERSUS START contract, recording primitives.
class FakeMotion : public app::MotionPort {
 public:
  FakeMotion() : worker_([this] { loop(); }) {}
  ~FakeMotion() override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      quit_ = true;
      abort_.set();
    }
    hold_moves = false;
    cv_.notify_all();
    worker_.join();
  }

  // ---- test controls ----
  std::atomic<bool> hold_moves{false};       ///< a manual move blocks until this is cleared (or aborted)
  std::atomic<bool> abort_all_reports{true}; ///< jogAbortAll() calls the done callback
  std::atomic<bool> pose_fails{false};
  std::atomic<bool> calib_degenerate{false};
  std::atomic<bool> calib_low_quality{false};
  std::atomic<double> calib_spread_deg{40.0};
  std::atomic<int> start_job_fails{0};       ///< the next N startJob() calls return busy
  std::atomic<double> last_tip_cap_mms{-1.0};///< LadderOptions::max_tip_speed_mms of the last moveLinear()
  std::vector<std::string> calls() const {
    std::lock_guard<std::mutex> lock(mu_);
    return calls_;
  }
  size_t count(const std::string& prefix) const {
    std::lock_guard<std::mutex> lock(mu_);
    size_t n = 0;
    for (const auto& c : calls_) n += c.rfind(prefix, 0) == 0 ? 1 : 0;
    return n;
  }
  bool bound() const { return wiring_.plc != nullptr; }
  StopEpoch epoch() const { return wiring_.stop_epoch; }
  FakePauseGate gate;

  // ---- MotionPort ----
  void bind(const Wiring& wiring) override { wiring_ = wiring; }

  Status startJob(std::string name, std::function<void(const AbortFlag&)> job, std::function<void()> on_done,
                  std::function<bool()> still_valid) override {
    std::lock_guard<std::mutex> lock(mu_);
    if (start_job_fails.load() > 0) {
      --start_job_fails;
      return Status::Error(err::kBusy, "worker busy (test)");
    }
    if (busy_) return Status::Error(err::kBusy, job_name_ + " still running");
    // rule 1: the fresh abort flag and "busy" in ONE critical section
    abort_ = AbortFlag();
    busy_ = true;
    job_name_ = std::move(name);
    job_ = std::move(job);
    on_done_ = std::move(on_done);
    still_valid_ = std::move(still_valid);
    calls_.push_back("startJob " + job_name_);
    cv_.notify_all();
    return Status::Ok();
  }
  bool jobBusy() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return busy_;
  }
  void abortJob() override {
    std::lock_guard<std::mutex> lock(mu_);
    if (busy_) abort_.set();
    calls_.push_back("abortJob");
  }
  bool waitJobIdle(int timeout_ms) override {
    std::unique_lock<std::mutex> lock(mu_);
    return idle_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] { return !busy_; });
  }

  Result<uint64_t> jogStartJoint(int joint, int sign, int speed_pct, uint64_t stop_epoch) override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back("jogStartJoint " + std::to_string(joint) + " " + std::to_string(sign) + " " +
                       std::to_string(speed_pct));
      if (!wiring_.stop_epoch.current(stop_epoch)) return Status::Error(err::kAborted, "stopped");
      if (jog_.active || busy_) return Status::Error(err::kBusy, "a jog session or job is active");
    }
    if (Status st = wiring_.plc->startBlocked(); !st.ok()) return st;
    wiring_.plc->armPosition();
    wiring_.plc->jogSpeed(speed_pct);
    wiring_.plc->jogBit(joint, sign, true);
    std::lock_guard<std::mutex> lock(mu_);
    if (!wiring_.stop_epoch.current(stop_epoch)) {  // a STOP came in between: the start undoes itself
      wiring_.plc->jogBit(joint, sign, false);
      return Status::Error(err::kAborted, "stopped");
    }
    return beginSessionLocked(motion::JogKind::Joint, joint, "", sign, "");
  }
  Result<uint64_t> jogStartCartStep(motion::CartAxis axis, int sign, Frame frame, double step, double speed_mms,
                                    uint64_t stop_epoch) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back(std::string("jogStartCartStep ") + motion::cartAxisName(axis) + " " + std::to_string(step) + " " +
                     std::to_string(speed_mms));
    if (!wiring_.stop_epoch.current(stop_epoch)) return Status::Error(err::kAborted, "stopped");
    if (jog_.active || busy_) return Status::Error(err::kBusy, "a jog session or job is active");
    return beginSessionLocked(motion::JogKind::CartStep, -1, motion::cartAxisName(axis), sign,
                              frame == Frame::World ? "world" : "tool");
  }
  Result<uint64_t> jogStartCartHold(motion::CartAxis axis, int sign, Frame frame, double speed_mms,
                                    uint64_t stop_epoch) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back(std::string("jogStartCartHold ") + motion::cartAxisName(axis) + " " + std::to_string(speed_mms));
    if (!wiring_.stop_epoch.current(stop_epoch)) return Status::Error(err::kAborted, "stopped");
    if (jog_.active || busy_) return Status::Error(err::kBusy, "a jog session or job is active");
    return beginSessionLocked(motion::JogKind::CartHold, -1, motion::cartAxisName(axis), sign,
                              frame == Frame::World ? "world" : "tool");
  }
  bool jogKeepalive(uint64_t session, double received_s) override {
    std::lock_guard<std::mutex> lock(mu_);
    if (!jog_.active || jog_.session != session || jog_.kind == motion::JogKind::CartStep) return false;
    last_keepalive_s_ = received_s;
    return true;
  }
  Status jogStop(const std::string& reason, uint64_t session) override {
    uint64_t ended = 0;
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back("jogStop " + reason);
      if (!jog_.active || (session != 0 && session != jog_.session)) return Status::Ok();
      ended = endSessionLocked(reason, true);
    }
    wiring_.plc->jogBit(0, 1, false);
    if (done_) done_(ended, true, reason);
    return Status::Ok();
  }
  void jogAbortAll() override {
    uint64_t ended = 0;
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back("jogAbortAll");
      if (!jog_.active) return;
      ended = endSessionLocked("stopped", false);
    }
    if (abort_all_reports.load() && done_) done_(ended, false, "stopped");
  }
  void jogTick(const plc::StatusSnapshot&) override {
    uint64_t ended = 0;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!jog_.active || jog_.kind == motion::JogKind::CartStep) return;
      if ((steadyNowS() - last_keepalive_s_) * 1000.0 <= wiring_.jog_options.keepalive_timeout_ms) return;
      ended = endSessionLocked("keepalive lost", false);
    }
    wiring_.plc->jogBit(0, 1, false);
    if (wiring_.events) wiring_.events(Event{Level::Warn, "motion", "jog_deadman", "jog keepalive lost"});
    if (done_) done_(ended, false, "keepalive lost");
  }
  bool jogActive() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return jog_.active;
  }
  motion::JogStatus jogStatus() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return jog_;
  }
  void setJogDoneCallback(std::function<void(uint64_t, bool, const std::string&)> cb) override { done_ = std::move(cb); }

  motion::PauseGate& pauseGate() override { return gate; }

  motion::MotionResult moveJoints(motion::MotionContext& ctx, const Joints6& target, int speed_pct,
                                  const motion::MoveJointsOptions& options) override {
    note(std::string("moveJoints ") + options.what + " " + std::to_string(speed_pct));
    return move(ctx, target);
  }
  motion::MotionResult goToPose(motion::MotionContext& ctx, const Pose& target, int speed_pct) override {
    note("goToPose " + std::to_string(speed_pct));
    return move(ctx, radToDeg(test::toyIk(target)));
  }
  motion::MotionResult moveLinear(motion::MotionContext& ctx, const Pose& target, int speed_pct,
                                  const motion::LadderOptions& options) override {
    note("moveLinear " + std::to_string(speed_pct) + " retries " + std::to_string(options.ct_retries) + "/" +
         std::to_string(options.plan_retries) + " prefill " + std::to_string(options.prefill));
    last_tip_cap_mms.store(options.max_tip_speed_mms);
    if (options.max_tip_speed_mms > 0.0 && ctx.on_phase) {  // what the real line reports under the cap
      motion::PhaseInfo info;
      info.phase = motion::MotionPhase::Moving;
      info.text = "tool speed limited (test)";
      info.tip_speed_mms = options.max_tip_speed_mms;
      ctx.on_phase(info);
    }
    return move(ctx, radToDeg(test::toyIk(target)));
  }
  motion::MotionResult bendManual(motion::MotionContext& ctx, const motion::BendRequest& request,
                                  double speed_dps) override {
    note("bendManual " + std::to_string(radToDeg(request.angle_rad)) + " " + std::to_string(speed_dps) +
         (request.pivot_world_m ? " pivot" : " offset"));
    return move(ctx, ctx.plc.snapshot().actual_model_deg);
  }
  /// The real zero-travel recovery against the injected Plc (it is header-only).
  motion::MotionResult clearStuckBusy(motion::MotionContext& ctx) override {
    note("clearStuckBusy");
    return motion::clearStuckBusy(ctx);
  }
  motion::MotionOps stepOps() override { return motion::MotionOps{}; }
  Result<Pose> verifiedTipPose(const AbortFlag*) override {
    note("verifiedTipPose");
    if (pose_fails.load()) return Status::Error(err::kNoPose, "no tool pose (TF) yet");
    const plc::StatusSnapshot s = wiring_.plc->snapshot();
    return wiring_.planner->computeFk(degToRad(s.actual_model_deg));
  }
  Result<motion::PivotSolution> solvePivot(const std::vector<motion::PivotSample>& samples) override {
    if (samples.size() < 3) return Status::Error(err::kCalibration, "need at least 3 samples");
    motion::PivotSolution s;
    for (const auto& sample : samples)
      for (int i = 0; i < 3; ++i) s.centre_m[i] += sample.tip.pos_m[i] / static_cast<double>(samples.size());
    s.tip_offset_m = {0.0, 0.0, 0.15};
    s.residuals_m.assign(samples.size(), 0.0002);
    s.rms_m = calib_low_quality.load() ? 0.003 : 0.0002;
    s.rank = calib_degenerate.load() ? 5 : 6;
    s.spread_deg = calib_spread_deg.load();
    s.degenerate = calib_degenerate.load() || s.spread_deg < motion::kCalibWarnAngleDeg;
    s.low_quality = calib_low_quality.load();
    return s;
  }
  double pairwiseMaxAngleDeg(const std::vector<motion::PivotSample>& samples) override {
    return samples.size() < 2 ? 0.0 : calib_spread_deg.load();
  }

 private:
  void note(const std::string& call) {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back(call);
  }
  /// What every motion primitive does: abort first, the planned path, the write, the (held) wait.
  motion::MotionResult move(motion::MotionContext& ctx, const Joints6& target_deg) {
    if (ctx.abort.isSet()) return {motion::MotionOutcome::Aborted, err::kAborted, "stopped"};
    if (ctx.on_phase) ctx.on_phase(motion::PhaseInfo{motion::MotionPhase::Moving, 0, 0, ""});
    if (ctx.path) {
      PlannedPath p;
      p.label = ctx.label;
      p.points_deg = {ctx.plc.snapshot().actual_model_deg, target_deg};
      p.times_s = {0.0, 0.0};
      ctx.path(p);
    }
    ctx.plc.pointMove(target_deg);
    while (hold_moves.load()) {
      if (ctx.abort.isSet()) return {motion::MotionOutcome::Aborted, err::kAborted, "stopped"};
      sleepMs(1);
    }
    if (ctx.abort.isSet()) return {motion::MotionOutcome::Aborted, err::kAborted, "stopped"};
    return {motion::MotionOutcome::Done, "", "done"};
  }
  Result<uint64_t> beginSessionLocked(motion::JogKind kind, int joint, const std::string& axis, int sign,
                                      const std::string& frame) {
    jog_ = motion::JogStatus{};
    jog_.active = true;
    jog_.session = ++session_counter_;
    jog_.kind = kind;
    jog_.joint = joint;
    jog_.axis = axis;
    jog_.sign = sign;
    jog_.frame = frame;
    jog_.phase = "moving";
    last_keepalive_s_ = steadyNowS();
    return jog_.session;
  }
  uint64_t endSessionLocked(const std::string& message, bool ok) {
    const uint64_t session = jog_.session;
    jog_ = motion::JogStatus{};
    jog_.last_message = message;
    jog_.last_ok = ok;
    return session;
  }
  void loop() {
    std::unique_lock<std::mutex> lock(mu_);
    for (;;) {
      cv_.wait(lock, [this] { return quit_ || job_; });
      if (quit_ && !job_) return;
      auto job = std::move(job_);
      job_ = nullptr;
      auto on_done = std::move(on_done_);
      auto still_valid = std::move(still_valid_);
      const AbortFlag abort = abort_;
      lock.unlock();
      // rule 2: still_valid on the worker, right before the job; false -> the flag is set, the job still runs
      if (still_valid && !still_valid()) abort.set();
      job(abort);
      lock.lock();
      busy_ = false;
      idle_cv_.notify_all();
      lock.unlock();
      if (on_done) on_done();
      lock.lock();
    }
  }

  Wiring wiring_;
  mutable std::mutex mu_;
  std::condition_variable cv_, idle_cv_;
  bool quit_{false};
  bool busy_{false};
  std::string job_name_;
  std::function<void(const AbortFlag&)> job_;
  std::function<void()> on_done_;
  std::function<bool()> still_valid_;
  AbortFlag abort_;
  std::vector<std::string> calls_;
  motion::JogStatus jog_;
  uint64_t session_counter_{0};
  double last_keepalive_s_{0.0};
  std::function<void(uint64_t, bool, const std::string&)> done_;
  std::thread worker_;
};

// ===========================================================================
/// seq::Sequencer: "runs" a program as one point_move per step.
class FakeSeq : public app::SequencerPort {
 public:
  std::atomic<bool> hold{false};          ///< the run blocks after its first step until cleared (or aborted)
  std::atomic<int> discarded{0};
  std::atomic<int> prepared{0};
  std::string prepare_error_code;         ///< set before the test starts a run
  std::string prepare_error_text;
  seq::RunRequest lastRequest() const {
    std::lock_guard<std::mutex> lock(mu_);
    return request_;
  }
  std::pair<bool, int> loopSetting() const {
    std::lock_guard<std::mutex> lock(mu_);
    return {loop_, loop_count_};
  }

  void bind(seq::SequencerDeps deps) override {
    plc_ = &deps.plc;
    gate_ = &deps.pause;
    path_ = deps.path;
    events_ = deps.events;
  }
  Status prepare(seq::RunRequest request) override {
    std::lock_guard<std::mutex> lock(mu_);
    ++prepared;
    if (!prepare_error_code.empty()) return Status::Error(prepare_error_code, prepare_error_text);
    if (running_) return Status::Error(err::kBusy, "a program is running");
    if (request.program.steps.empty()) return Status::Error(err::kBadArgs, "empty program");
    request_ = std::move(request);
    staged_ = true;
    return Status::Ok();
  }
  void discardPrepared() override {
    std::lock_guard<std::mutex> lock(mu_);
    ++discarded;
    if (!running_) staged_ = false;
  }
  seq::RunResult run(const AbortFlag& abort) override {
    seq::RunRequest request;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!staged_) return {seq::RunOutcome::Error, err::kBadState, "no run was prepared"};
      staged_ = false;
      running_ = true;
      request = request_;
      index_ = request.start_index;
    }
    gate_->reset();
    seq::RunResult result{seq::RunOutcome::Done, "", "done"};
    const int last = request.single ? request.start_index : static_cast<int>(request.program.steps.size()) - 1;
    for (int i = request.start_index; i <= last; ++i) {
      if (abort.isSet()) break;
      {
        std::lock_guard<std::mutex> lock(mu_);
        index_ = i;
      }
      if (events_) events_(Event{Level::Info, "seq", "step_dispatch", request.program.steps[static_cast<size_t>(i)].name});
      plc_->pointMove(radToDeg(request.program.steps[static_cast<size_t>(i)].joints_rad));
      while (hold.load() && !abort.isSet()) sleepMs(1);
      gate_->stall(motion::StallKind::Local, abort, "between steps");
    }
    if (abort.isSet()) result = {seq::RunOutcome::Stopped, err::kAborted, "stopped"};
    gate_->reset();
    std::lock_guard<std::mutex> lock(mu_);
    running_ = false;
    index_ = -1;
    last_result_ = result.message;
    last_ok_ = result.outcome == seq::RunOutcome::Done;
    return result;
  }
  Status pause() override {
    if (!running()) return Status::Error(err::kBadState, "no program is running");
    gate_->requestPause(currentStepLabel());
    return Status::Ok();
  }
  Status resume() override {
    if (!running()) return Status::Error(err::kBadState, "no program is running");
    gate_->requestResume();
    return Status::Ok();
  }
  void setLoop(bool enabled, int count) override {
    std::lock_guard<std::mutex> lock(mu_);
    loop_ = enabled;
    loop_count_ = count;
  }
  bool running() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return running_;
  }
  seq::Progress progress() const override {
    seq::Progress p;
    std::lock_guard<std::mutex> lock(mu_);
    p.running = running_;
    p.single = running_ && request_.single;
    p.state = running_ ? seq::SeqState::MoveJ : seq::SeqState::Idle;
    p.index = running_ ? index_ : -1;
    if (running_) {
      p.label = labelLocked();
      p.step_type = "MOVEJ";
      p.step_name = request_.program.steps[static_cast<size_t>(index_)].name;
      p.stack.push_back({request_.program.name, index_, 0, 0});
      p.frame_name = request_.program.name;
    }
    p.loop = loop_;
    p.loop_count = loop_count_;
    p.last_result = last_result_;
    p.last_ok = last_ok_;
    if (gate_ != nullptr) p.pause = gate_->view();
    return p;
  }
  std::string currentStepLabel() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return running_ ? labelLocked() : std::string();
  }

 private:
  std::string labelLocked() const {
    return std::to_string(index_ + 1) + ":" + request_.program.steps[static_cast<size_t>(index_)].name;
  }
  mutable std::mutex mu_;
  plc::Plc* plc_{nullptr};
  motion::PauseGate* gate_{nullptr};
  PathSink path_;
  EventSink events_;
  seq::RunRequest request_;
  bool staged_{false};
  bool running_{false};
  int index_{-1};
  bool loop_{false};
  int loop_count_{0};
  std::string last_result_;
  bool last_ok_{true};
};

// ===========================================================================
class FakeAccounts : public app::AccountsPort {
 public:
  struct Account {
    Role role;
    bool disabled;
    std::string password;
  };
  std::map<std::string, Account> users{{"eng1", {Role::Engineer, false, "engineer-pw"}},
                                       {"op1", {Role::Operator, false, "operator-pw"}}};
  std::vector<std::string> revoked;
  int failures{0};
  int retry_after_s{0};

  std::vector<server::UserInfo> list() const override {
    std::vector<server::UserInfo> out;
    for (const auto& [name, a] : users) out.push_back({name, a.role, a.disabled});
    return out;
  }
  std::optional<server::UserInfo> find(const std::string& name) const override {
    const auto it = users.find(name);
    if (it == users.end()) return std::nullopt;
    return server::UserInfo{name, it->second.role, it->second.disabled};
  }
  Role verify(const std::string& name, const std::string& password) override {
    const auto it = users.find(name);
    if (it == users.end() || it->second.disabled || it->second.password != password) return Role::None;
    return it->second.role;
  }
  server::AuthStatus add(const std::string& name, const std::string& password, Role role) override {
    if (name.empty() || name.size() > 32 || name.find(' ') != std::string::npos)
      return server::AuthStatus::Error("bad_args", "name: 1..32 characters of A-Z a-z 0-9 _ . -");
    if (users.count(name)) return server::AuthStatus::Error("exists", "account '" + name + "' already exists");
    users[name] = {role, false, password};
    return server::AuthStatus::Ok();
  }
  server::AuthStatus remove(const std::string& name) override {
    if (!users.count(name)) return server::AuthStatus::Error("not_found", "no account '" + name + "'");
    if (lastEngineer(name)) return server::AuthStatus::Error("last_engineer", "the last enabled engineer stays");
    users.erase(name);
    return server::AuthStatus::Ok();
  }
  server::AuthStatus setPassword(const std::string& name, const std::string& password) override {
    if (!users.count(name)) return server::AuthStatus::Error("not_found", "no account '" + name + "'");
    users[name].password = password;
    return server::AuthStatus::Ok();
  }
  server::AuthStatus setRole(const std::string& name, Role role) override {
    if (!users.count(name)) return server::AuthStatus::Error("not_found", "no account '" + name + "'");
    if (role != Role::Engineer && lastEngineer(name))
      return server::AuthStatus::Error("last_engineer", "the last enabled engineer stays");
    users[name].role = role;
    return server::AuthStatus::Ok();
  }
  server::AuthStatus setDisabled(const std::string& name, bool disabled) override {
    if (!users.count(name)) return server::AuthStatus::Error("not_found", "no account '" + name + "'");
    if (disabled && lastEngineer(name))
      return server::AuthStatus::Error("last_engineer", "the last enabled engineer stays");
    users[name].disabled = disabled;
    return server::AuthStatus::Ok();
  }
  std::vector<std::string> revokeUser(const std::string& user) override {
    revoked.push_back(user);
    return {"sess-" + user};
  }
  std::vector<std::string> revokeUserExcept(const std::string& user, const std::string& keep) override {
    revoked.push_back(user + " except " + keep);
    return {"other-" + user};
  }
  int retryAfter(const std::string&, const std::string&, bool) override { return retry_after_s; }
  int delayMs(const std::string&, const std::string&, bool) override {
    ++delay_queries;
    return delay_ms;
  }
  int delay_ms{0};
  int delay_queries{0};
  void onFailure(const std::string&, const std::string&, bool) override { ++failures; }
  void onSuccess(const std::string&, const std::string&, bool) override {}

 private:
  bool lastEngineer(const std::string& name) const {
    const auto it = users.find(name);
    if (it == users.end() || it->second.role != Role::Engineer || it->second.disabled) return false;
    int engineers = 0;
    for (const auto& [n, a] : users) engineers += (a.role == Role::Engineer && !a.disabled) ? 1 : 0;
    return engineers <= 1;
  }
};

// ===========================================================================
/// A CoreApp wired to the fakes. No ROS node, no HTTP server.
struct Rig {
  TempDir dir;
  FakePlc plc;
  test::ToyPlanner planner;
  test::ToyPoseSource pose{plc};
  FakeData data;
  FakeMotion motion;
  FakeSeq seq;
  FakeAccounts accounts;
  FakeBroadcaster out;
  std::function<void(const std::string&)> after_checks;  ///< forwarded from CoreAppOptions::after_checks
  std::unique_ptr<app::CoreApp> app;

  ClientInfo viewer, op, eng;

  explicit Rig(const std::function<void(app::CoreConfig&)>& tweak = {},
               const std::function<void(app::CoreAppOptions&)>& option_tweak = {}) {
    viewer = client(1, "view1", Role::Viewer);
    op = client(2, "op1", Role::Operator);
    eng = client(3, "eng1", Role::Engineer);
    eng.session_id = "s-eng";
    out.setClients({viewer, op, eng});

    app::CoreConfig config = app::defaultConfig();
    config.paths.data_dir = dir.path();
    if (tweak) tweak(config);
    app::CoreAppOptions options;
    options.start_server = false;
    options.spin_node = false;
    options.broadcaster = &out;
    options.plc = &plc;
    options.planner = &planner;
    options.pose = &pose;
    options.ports.data = &data;
    options.ports.motion = &motion;
    options.ports.seq = &seq;
    options.ports.accounts = &accounts;
    options.after_checks = [this](const std::string& cmd) {
      if (after_checks) after_checks(cmd);
    };
    if (option_tweak) option_tweak(options);
    app = std::make_unique<app::CoreApp>(config, nullptr, options);
    init_status = app->init();
  }
  ~Rig() {
    motion.hold_moves = false;
    seq.hold = false;
    app.reset();
  }

  Status init_status;

  static ClientInfo client(uint64_t conn, const std::string& user, Role role) {
    ClientInfo c;
    c.conn_id = conn;
    c.user = user;
    c.role = role;
    c.remote_addr = "192.168.3." + std::to_string(20 + conn) + ":5000";
    c.since_s = 1763535700.0;
    return c;
  }

  CommandReply cmd(const ClientInfo& who, const std::string& name, const json& args = json::object(),
                   double received_s = 0.0) {
    server::CommandMeta meta;
    meta.received_s = received_s > 0.0 ? received_s : steadyNowS();
    return app->handleCommand(who, name, args, meta);
  }
  json data_of(const CommandReply& r) const { return r.data ? *r.data : json(); }
  void tick() { app->tick(steadyNowS()); }
  app::CoreState state() const { return app->state(); }

  /// eng takes the token and connects -> IDLE.
  bool connect(const ClientInfo& who) {
    if (!cmd(who, "control.take").ok) return false;
    if (!cmd(who, "plc.connect").ok) return false;
    if (!app->waitConnectorIdle(3000)) return false;
    tick();
    return state() == app::CoreState::Idle;
  }
  bool connect() { return connect(eng); }

  /// Drive the core into `target` with `who` holding the token.
  bool enter(app::CoreState target, const ClientInfo& who) {
    using app::CoreState;
    if (target == CoreState::Disconnected) {
      tick();
      return cmd(who, "control.take").ok && state() == target;
    }
    if (!connect(who)) return false;
    switch (target) {
      case CoreState::Idle: break;
      case CoreState::Connecting:
        plc.edit([](plc::StatusSnapshot& s) { s.valid = false; });
        break;
      case CoreState::MonitorOnly:
        plc.edit([](plc::StatusSnapshot& s) { s.monitor_only = true; });
        break;
      case CoreState::Fault:
        plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
        break;
      case CoreState::Jog:
        if (!cmd(who, "jog.cart.start",
                 {{"axis", "x"}, {"dir", 1}, {"frame", "world"}, {"mode", "step"}, {"step", 1.0}, {"speed_mms", 20}})
                 .ok)
          return false;
        break;
      case CoreState::Moving:
        motion.hold_moves = true;
        if (!cmd(who, "move.joints", {{"joints_deg", {0, 0, 0, 0, 0, 0}}, {"speed_pct", 10}}).ok) return false;
        // the job's own write has happened: later writes are the test's
        if (!waitFor([this] { return plc.count("pointMove") >= 1; })) return false;
        break;
      case CoreState::Running:
      case CoreState::Paused:
        data.putProgram("A3", 3);
        seq.hold = true;
        if (!cmd(who, "program.open", {{"name", "A3"}, {"discard", true}}).ok) return false;
        if (!cmd(who, "program.run").ok) return false;
        if (!waitFor([this] { return seq.running() && plc.count("pointMove") >= 1; })) return false;
        if (target == CoreState::Paused && !cmd(who, "program.pause").ok) return false;
        break;
      default: break;
    }
    tick();
    return state() == target;
  }
};

}  // namespace rmc::apptest
