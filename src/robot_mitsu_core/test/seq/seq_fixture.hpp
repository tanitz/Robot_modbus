// test/seq/seq_fixture.hpp - the fakes the sequencer tests are built on.
//
// Everything the Sequencer talks to is a fake here (the pattern of
// test_seams.cpp, grown into a scriptable fixture):
//   FakeClock     the sequencer's clock: sleep_ms advances now_s, a hook runs
//                 after every sleep (inject a STOP / a fault / a pause at an
//                 exact time) - a run takes no wall time and is repeatable
//   ScriptPlc     NullPlc + recorded outputs / mirror writes / stops, input
//                 reads that can fail or change at the n-th read
//   ScriptGate    a PauseGate whose pause "holds" for a scripted time (it
//                 advances the FakeClock) and then resumes / is cancelled /
//                 loses the PLC / is stopped
//   BlockingGate  a PauseGate that really blocks (threaded tests)
//   VarRegistry   D0..D15 with the contract of store::VariableStore (clamp,
//                 D1000+ mirror, a save failure is an error RESULT with the
//                 value kept)
//   motion ops    recorded in `calls`; `on_motion` scripts the result
#pragma once

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "null_plc.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/seq/sequencer.hpp"
#include "toy_kinematics.hpp"

namespace seqtest {

using namespace rmc;  // NOLINT(google-build-using-namespace)

// UTF-8 pieces of the reference texts
inline const std::string kArrow = " \xE2\x86\x92 ";  // " → "
inline const std::string kTimes = "\xC3\x97";        // "×"

// ---------------------------------------------------------------------------
class FakeClock {
 public:
  double now() const { return t_.load(); }
  void advance(double seconds) { t_.store(t_.load() + seconds); }
  int sleeps{0};
  /// Runs on the worker after every sleep, with the new time.
  std::function<void(double now_s)> on_sleep;

  seq::SequencerClock make() {
    seq::SequencerClock c;
    c.now_s = [this] { return now(); };
    c.sleep_ms = [this](double ms) {
      advance(ms / 1000.0);
      ++sleeps;
      if (on_sleep) on_sleep(now());
    };
    return c;
  }

 private:
  std::atomic<double> t_{1000.0};
};

// ---------------------------------------------------------------------------
class ScriptPlc : public test::NullPlc {
 public:
  struct Output {
    int index;
    bool on;
    bool operator==(const Output& o) const { return index == o.index && on == o.on; }
  };
  std::vector<Output> outputs;                     ///< every writeOutput call
  std::vector<std::pair<int, int>> mirror_writes;  ///< (register, value) of every mirrorVariable call
  int io_reads{0};
  int stops{0};
  bool io_fail{false};
  bool out_fail{false};
  bool mirror_fail{false};
  /// Runs before the n-th (1-based) readIo answers.
  std::function<void(int n)> on_read_io;

  /// Change the status picture under the lock (threaded tests).
  void edit(const std::function<void(plc::StatusSnapshot&)>& fn) {
    std::lock_guard<std::mutex> lock(m_);
    fn(snap);
  }
  plc::StatusSnapshot snapshot() const override {
    std::lock_guard<std::mutex> lock(m_);
    return snap;
  }
  void setInput(int index, bool on) {
    if (on) {
      io_snap.inputs = static_cast<uint16_t>(io_snap.inputs | (1u << index));
    } else {
      io_snap.inputs = static_cast<uint16_t>(io_snap.inputs & ~(1u << index));
    }
  }

  Result<plc::IoSnapshot> readIo() override {
    ++io_reads;
    if (on_read_io) on_read_io(io_reads);
    if (io_fail) return Status::Error(err::kPlcIo, "X read failed");
    return io_snap;
  }
  Status writeOutput(int index, bool on) override {
    outputs.push_back({index, on});
    if (out_fail) return Status::Error(err::kPlcIo, "Y write failed");
    return Status::Ok();
  }
  Status mirrorVariable(int index, int value) override {
    mirror_writes.emplace_back(1000 + index, value);
    if (mirror_fail) return Status::Error(err::kPlcIo, "D write failed");
    return Status::Ok();
  }
  Status stop() override {
    ++stops;
    return Status::Ok();
  }

 private:
  mutable std::mutex m_;
};

// ---------------------------------------------------------------------------
/// A pause that holds for `hold_s` of FAKE time and then ends as scripted.
class ScriptGate : public motion::PauseGate {
 public:
  enum class End { Resume, Cancelled, PlcLost, Stop };

  explicit ScriptGate(FakeClock& clock) : clock_(clock) {}

  double hold_s{0.0};
  End end{End::Resume};
  /// Runs at the start of every stall() (n = 1-based count): request a pause
  /// at an exact stall point.
  std::function<void(int n, motion::StallKind kind, const std::string& where)> on_stall;

  // ---- record ----
  int stalls{0};
  int resets{0};
  int pause_requests{0};
  int resume_requests{0};
  std::string requested_where;
  struct Held {
    motion::StallKind kind;
    std::string where;
    double at_s;
  };
  std::vector<Held> held;  ///< every stall that really paused

  void requestPause(const std::string& where = "") override {
    ++pause_requests;
    if (!requested_) requested_where = where;
    requested_ = true;
  }
  void requestResume() override { ++resume_requests; }
  void reset() override {
    ++resets;
    requested_ = false;
    failure_ = Status::Ok();
  }
  motion::PauseView view() const override {
    motion::PauseView v;
    v.requested = requested_;
    v.phase = requested_ ? motion::PausePhase::Paused : motion::PausePhase::None;
    return v;
  }
  bool pauseRequested() const override { return requested_; }
  Status lastFailure() const override { return failure_; }

  motion::StallResult stall(motion::StallKind kind, const AbortFlag& abort, const char* where) override {
    ++stalls;
    const std::string w = where != nullptr ? where : "";
    if (on_stall) on_stall(stalls, kind, w);
    motion::StallResult r;
    if (abort.isSet()) {
      r.outcome = motion::StallOutcome::Aborted;
      return r;
    }
    if (!requested_) return r;  // NotPaused
    held.push_back({kind, w, clock_.now()});
    clock_.advance(hold_s);
    r.stalled_s = hold_s;
    requested_ = false;
    switch (end) {
      case End::Resume:
        r.outcome = motion::StallOutcome::Resumed;
        break;
      case End::Cancelled:
        r.outcome = motion::StallOutcome::Cancelled;
        r.message = "pause cancelled by the PLC (stop) - program stopped";
        failure_ = Status::Error(err::kMotionFailed, r.message);
        break;
      case End::PlcLost:
        r.outcome = motion::StallOutcome::PlcLost;
        r.message = "PLC lost (no status while paused) - program stopped";
        failure_ = Status::Error(err::kPlcLost, r.message);
        break;
      case End::Stop:
        abort.set();
        r.outcome = motion::StallOutcome::Aborted;
        break;
    }
    return r;
  }

 private:
  FakeClock& clock_;
  bool requested_{false};
  Status failure_{Status::Ok()};
};

/// A gate that really blocks the worker until resume / abort / reset.
class BlockingGate : public motion::PauseGate {
 public:
  void requestPause(const std::string& where = "") override {
    std::lock_guard<std::mutex> lock(m_);
    requested_ = true;
    where_ = where;
  }
  void requestResume() override {
    std::lock_guard<std::mutex> lock(m_);
    if (requested_) resume_ = true;
  }
  void reset() override {
    std::lock_guard<std::mutex> lock(m_);
    requested_ = false;
    resume_ = false;
    holding_ = false;
    ++generation_;
  }
  motion::PauseView view() const override {
    std::lock_guard<std::mutex> lock(m_);
    motion::PauseView v;
    v.requested = requested_;
    v.phase = !requested_ ? motion::PausePhase::None
              : resume_   ? motion::PausePhase::Resuming
              : holding_  ? motion::PausePhase::Paused
                          : motion::PausePhase::Pausing;
    return v;
  }
  bool pauseRequested() const override {
    std::lock_guard<std::mutex> lock(m_);
    return requested_;
  }
  Status lastFailure() const override { return Status::Ok(); }
  bool holding() const {
    std::lock_guard<std::mutex> lock(m_);
    return holding_;
  }
  std::string where() const {
    std::lock_guard<std::mutex> lock(m_);
    return where_;
  }

  motion::StallResult stall(motion::StallKind, const AbortFlag& abort, const char*) override {
    motion::StallResult r;
    uint64_t generation = 0;
    {
      std::lock_guard<std::mutex> lock(m_);
      if (abort.isSet()) {
        r.outcome = motion::StallOutcome::Aborted;
        return r;
      }
      if (!requested_) return r;
      generation = generation_;
      holding_ = true;
    }
    // a plain poll (no condition variable: GCC 11's ThreadSanitizer does not
    // understand condition_variable::wait_for and reports false races)
    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
      {
        std::lock_guard<std::mutex> lock(m_);
        if (resume_ || abort.isSet() || generation != generation_) break;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    std::lock_guard<std::mutex> lock(m_);
    holding_ = false;
    r.stalled_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (abort.isSet()) {
      r.outcome = motion::StallOutcome::Aborted;
      return r;
    }
    if (generation == generation_) {
      requested_ = false;
      resume_ = false;
    }
    r.outcome = motion::StallOutcome::Resumed;
    return r;
  }

 private:
  mutable std::mutex m_;
  bool requested_{false};
  bool resume_{false};
  bool holding_{false};
  uint64_t generation_{0};
  std::string where_;
};

// ---------------------------------------------------------------------------
/// D0..D15 as store::VariableStore keeps them: clamp to one 16-bit register,
/// mirror every change to D1000+n (best effort: a failed mirror is an event of
/// the store, not an error), a failed save is an error result with the value
/// still correct in memory.
class VarRegistry {
 public:
  explicit VarRegistry(ScriptPlc& plc) : plc_(plc) {}
  store::VarValues values{};
  bool save_fail{false};
  std::vector<Event>* events{nullptr};
  int applies{0};

  int get(int index) const {
    return (index >= 0 && index < store::kVarCount) ? values[static_cast<size_t>(index)] : 0;
  }
  Result<int> apply(int index, const std::string& op, long long operand) {
    ++applies;
    if (index < 0 || index >= store::kVarCount) return Status::Error(err::kBadArgs, "variable index out of range");
    long long v = store::applyVarOp(op, values[static_cast<size_t>(index)], operand);
    if (v < store::kVarMin) v = store::kVarMin;
    if (v > store::kVarMax) v = store::kVarMax;
    values[static_cast<size_t>(index)] = static_cast<int>(v);
    if (!plc_.mirrorVariable(index, static_cast<int>(v)).ok() && events != nullptr)
      events->push_back(Event{Level::Warn, "store", "var_mirror_fail", "D" + std::to_string(index)});
    if (save_fail) return Status::Error(err::kIo, "Variables were NOT saved (disk full)");
    return static_cast<int>(v);
  }

 private:
  ScriptPlc& plc_;
};

// ---------------------------------------------------------------------------
struct MotionCall {
  std::string kind;                  ///< "MOVEJ" / "HOME" (options.what), "MOVEL", "BEND"
  std::string label;                 ///< MotionContext::label
  int speed{0};
  Joints6 joints_deg{};              ///< MOVEJ / HOME
  Pose pose{};                       ///< MOVEL
  motion::BendRequest bend{};        ///< BEND
  motion::LadderOptions ladder{};    ///< MOVEL / BEND
  double at_s{0.0};                  ///< fake-clock time of the call
};

/// "MOVEJ 2:P003 @50"
inline std::string traceOf(const MotionCall& c) { return c.kind + " " + c.label + " @" + std::to_string(c.speed); }

// ---- step builders -------------------------------------------------------------
inline store::Step mkStep(store::StepType type, const std::string& name) {
  store::Step s;
  s.type = type;
  s.name = name;
  return s;
}
inline store::Step movej(const std::string& name, const Joints6& joints_deg, int speed = 50) {
  store::Step s = mkStep(store::StepType::MoveJ, name);
  s.joints_rad = degToRad(joints_deg);
  s.speed_pct = speed;
  return s;
}
inline store::Step movejRef(const std::string& name, const std::string& point, int speed = 50) {
  store::Step s = mkStep(store::StepType::MoveJ, name);
  s.point_ref = point;
  s.speed_pct = speed;
  return s;
}
inline store::Step movel(const std::string& name, const Vec3& pos_m, const Vec3& euler_rad = {0, 0, 0}, int speed = 50) {
  store::Step s = mkStep(store::StepType::MoveL, name);
  s.pos_m = pos_m;
  s.euler_rad = euler_rad;
  s.speed_pct = speed;
  return s;
}
inline store::Step movelRef(const std::string& name, const std::string& point, const Vec3& off_pos_m = {0, 0, 0},
                            const Vec3& off_rot_rad = {0, 0, 0}, const std::string& frame = "world") {
  store::Step s = mkStep(store::StepType::MoveL, name);
  s.point_ref = point;
  s.off_pos_m = off_pos_m;
  s.off_rot_rad = off_rot_rad;
  s.off_frame = frame;
  return s;
}
inline store::Step bend(const std::string& name, double angle_rad, const Vec3& offset_m = {0, 0, 0},
                        const std::string& die = "") {
  store::Step s = mkStep(store::StepType::Bend, name);
  s.bend_angle_rad = angle_rad;
  s.offset_m = offset_m;
  s.point_ref = die;
  return s;
}
inline store::Step delay(const std::string& name, int ms) {
  store::Step s = mkStep(store::StepType::Delay, name);
  s.delay_ms = ms;
  return s;
}
inline store::Step comment(const std::string& text) { return mkStep(store::StepType::Comment, text); }
inline store::Step label(const std::string& name, const std::string& target) {
  store::Step s = mkStep(store::StepType::Label, name);
  s.target = target;
  return s;
}
inline store::Step jump(const std::string& name, const std::string& target) {
  store::Step s = mkStep(store::StepType::Jump, name);
  s.target = target;
  return s;
}
inline store::Step ifInput(const std::string& name, int x, bool state, const std::string& target) {
  store::Step s = mkStep(store::StepType::If, name);
  s.if_src = "input";
  s.io_index = x;
  s.io_state = state;
  s.target = target;
  return s;
}
inline store::Step ifVar(const std::string& name, int d, const std::string& op, int value, const std::string& target) {
  store::Step s = mkStep(store::StepType::If, name);
  s.if_src = "var";
  s.var_index = d;
  s.cmp_op = op;
  s.var_value = value;
  s.target = target;
  return s;
}
inline store::Step setOut(const std::string& name, int y, bool state) {
  store::Step s = mkStep(store::StepType::SetOut, name);
  s.io_index = y;
  s.io_state = state;
  return s;
}
inline store::Step waitIn(const std::string& name, int x, bool state, int timeout_ms) {
  store::Step s = mkStep(store::StepType::WaitIn, name);
  s.io_index = x;
  s.io_state = state;
  s.timeout_ms = timeout_ms;
  return s;
}
inline store::Step call(const std::string& name, const std::string& program, int repeat = 1) {
  store::Step s = mkStep(store::StepType::Call, name);
  s.target = program;
  s.repeat = repeat;
  return s;
}
inline store::Step setVar(const std::string& name, int d, const std::string& op, int value) {
  store::Step s = mkStep(store::StepType::SetVar, name);
  s.var_index = d;
  s.var_op = op;
  s.var_value = value;
  return s;
}
inline store::Program prog(const std::string& name, std::vector<store::Step> steps) {
  store::Program p;
  p.name = name;
  p.steps = std::move(steps);
  return p;
}

// ---------------------------------------------------------------------------
struct Fixture {
  FakeClock clock;
  ScriptPlc plc;
  test::ToyPlanner planner;
  test::ToyPoseSource pose{plc};
  ScriptGate gate{clock};
  /// When set, the sequencer is built on this gate instead of `gate`.
  motion::PauseGate* custom_gate{nullptr};
  bool real_clock{false};

  std::map<std::string, store::Point> points;
  VarRegistry vars{plc};
  std::map<std::string, store::Program> programs;  ///< what the loader finds
  int loads{0};
  motion::LadderOptions ladder{};

  std::vector<Event> events;
  std::mutex events_mu;
  /// Runs for every event (worker thread), after it was recorded.
  std::function<void(const Event&)> on_event;
  std::vector<MotionCall> calls;
  /// Fake-clock seconds every motion takes.
  double motion_time_s{0.5};
  /// Script of the motion ops: return a result to end the motion with it,
  /// nullopt for the default (move the fake robot, Done). n = 1-based count.
  std::function<std::optional<motion::MotionResult>(int n, const MotionCall&, motion::MotionContext&)> on_motion;
  int tip_calls{0};
  Status tip_error{Status::Ok()};

  AbortFlag abort;
  std::unique_ptr<seq::Sequencer> sequencer;

  Fixture() { vars.events = &events; }

  seq::Sequencer& seq() {
    if (!sequencer) {
      sequencer = real_clock ? std::make_unique<seq::Sequencer>(deps())
                             : std::make_unique<seq::Sequencer>(deps(), clock.make());
    }
    return *sequencer;
  }

  /// prepare() + run() on the calling thread.
  seq::RunResult run(store::Program program, bool loop = false, int loop_count = 0) {
    seq::RunRequest req;
    req.program = std::move(program);
    req.loop = loop;
    req.loop_count = loop_count;
    return run(std::move(req));
  }
  seq::RunResult runTo(store::Program program, int index) {
    seq::RunRequest req;
    req.program = std::move(program);
    req.start_index = index;
    req.single = true;
    return run(std::move(req));
  }
  seq::RunResult run(seq::RunRequest req) {
    const Status st = seq().prepare(std::move(req));
    if (!st.ok()) return seq::RunResult{seq::RunOutcome::Error, "prepare:" + st.code, st.message};
    return seq().run(abort);
  }

  // ---- views on what was recorded ----
  std::vector<std::string> trace() const {
    std::vector<std::string> out;
    for (const MotionCall& c : calls) out.push_back(traceOf(c));
    return out;
  }
  /// "code:text" of the sequencer's own events (source "seq").
  std::vector<std::string> seqEvents(const std::string& only_code = "") {
    std::lock_guard<std::mutex> lock(events_mu);
    std::vector<std::string> out;
    for (const Event& e : events)
      if (e.source == "seq" && (only_code.empty() || e.code == only_code)) out.push_back(e.code + ":" + e.text);
    return out;
  }
  /// The rows that were dispatched, as "TYPE name".
  std::vector<std::string> dispatched() {
    std::lock_guard<std::mutex> lock(events_mu);
    std::vector<std::string> out;
    for (const Event& e : events)
      if (e.source == "seq" && e.code == "step_dispatch") out.push_back(e.text);
    return out;
  }

  // ---- the wiring: fakes only ----
  seq::SequencerDeps deps() {
    motion::MotionOps ops;
    ops.moveJoints = [this](motion::MotionContext& ctx, const Joints6& target_deg, int speed,
                            const motion::MoveJointsOptions& options) {
      MotionCall c;
      c.kind = options.what;
      c.label = ctx.label;
      c.speed = speed;
      c.joints_deg = target_deg;
      return finishMotion(c, ctx, [this, target_deg] { plc.edit([&](plc::StatusSnapshot& s) { s.actual_model_deg = target_deg; }); });
    };
    ops.moveLinear = [this](motion::MotionContext& ctx, const Pose& target, int speed,
                            const motion::LadderOptions& options) {
      MotionCall c;
      c.kind = "MOVEL";
      c.label = ctx.label;
      c.speed = speed;
      c.pose = target;
      c.ladder = options;
      return finishMotion(c, ctx, [this, target] {
        const Joints6 deg = radToDeg(test::toyIk(target));
        plc.edit([&](plc::StatusSnapshot& s) { s.actual_model_deg = deg; });
      });
    };
    ops.bendProgram = [this](motion::MotionContext& ctx, const motion::BendRequest& request, int speed,
                             const motion::LadderOptions& options) {
      MotionCall c;
      c.kind = "BEND";
      c.label = ctx.label;
      c.speed = speed;
      c.bend = request;
      c.ladder = options;
      return finishMotion(c, ctx, [] {});
    };
    ops.tipPose = [this](motion::MotionContext&) -> Result<Pose> {
      ++tip_calls;
      if (!tip_error.ok()) return tip_error;
      auto p = pose.tipPose();
      if (!p) return Status::Error(err::kNoPose, "no tool pose (TF) yet");
      return *p;
    };
    motion::PauseGate& g = custom_gate != nullptr ? *custom_gate : gate;
    return seq::SequencerDeps{
        plc, planner, pose, g, ops,
        [this](const std::string& name) -> std::optional<store::Point> {
          auto it = points.find(name);
          if (it == points.end()) return std::nullopt;
          return it->second;
        },
        [this](int index) { return vars.get(index); },
        [this](int index, const std::string& op, long long operand) { return vars.apply(index, op, operand); },
        [this](const std::string& name) -> Result<store::Program> {
          ++loads;
          auto it = programs.find(name);
          if (it == programs.end()) return Status::Error(err::kNotFound, name + ".json: cannot read (No such file or directory)");
          return it->second;
        },
        ladder,
        [this](const Event& e) {
          {
            std::lock_guard<std::mutex> lock(events_mu);
            events.push_back(e);
          }
          if (on_event) on_event(e);
        },
        PathSink{}};
  }

 private:
  /// What every fake motion does: record, obey a set abort flag, run the
  /// script, hold at a hardware pause like the real motion jobs, "move".
  motion::MotionResult finishMotion(MotionCall c, motion::MotionContext& ctx, const std::function<void()>& arrive) {
    c.at_s = clock.now();
    calls.push_back(c);
    const int n = static_cast<int>(calls.size());
    if (ctx.abort.isSet()) return motion::abortCause(ctx.plc, ctx.pause);
    if (on_motion) {
      if (auto scripted = on_motion(n, c, ctx)) return *scripted;
    }
    if (ctx.pause != nullptr) {
      const motion::StallResult stalled = ctx.pause->stall(motion::StallKind::Hardware, ctx.abort, ctx.label.c_str());
      if (!stalled.proceed()) return motion::abortCause(ctx.plc, ctx.pause);
    }
    if (ctx.abort.isSet() || motion::plcFaulted(ctx.plc)) return motion::abortCause(ctx.plc, ctx.pause);
    clock.advance(motion_time_s);
    arrive();
    return motion::MotionResult{motion::MotionOutcome::Done, "", ""};
  }
};

inline std::vector<std::string> strs(std::initializer_list<const char*> items) {
  return std::vector<std::string>(items.begin(), items.end());
}

}  // namespace seqtest
