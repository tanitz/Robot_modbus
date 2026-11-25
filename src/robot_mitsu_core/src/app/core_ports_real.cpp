// The production adapters of app/core_ports.hpp. NO logic: every method
// forwards to the lower-module object named in the header.
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/core_ports.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"
#include "robot_mitsu_core/store/json_api.hpp"
#include "robot_mitsu_core/store/point_store.hpp"
#include "robot_mitsu_core/store/validate.hpp"
#include "robot_mitsu_core/store/variable_meta_store.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"

namespace rmc::app {

namespace {

// ---------------------------------------------------------------------------
class RealDataPort final : public DataPort {
 public:
  RealDataPort(const std::string& programs_dir, const std::string& variable_dir)
      : programs_(programs_dir),
        points_(variable_dir + "/global_points.json"),
        vars_(variable_dir + "/variables.json"),
        meta_(variable_dir + "/variables_meta.json") {}

  Status loadPoints() override { return points_.load(); }
  std::string pointsWarning() const override { return points_.loadWarning(); }
  Status loadVariables() override { return vars_.load(); }
  std::string variablesWarning() const override { return vars_.loadWarning(); }

  Status checkProgramName(const std::string& name) const override { return store::checkProgramName(name); }
  std::vector<store::ProgramInfo> programList() const override { return programs_.list(); }
  bool programExists(const std::string& name) const override { return programs_.exists(name); }
  Result<store::Program> programLoad(const std::string& name) const override { return programs_.load(name); }
  Status programSave(const std::string& name, const store::Program& program, bool overwrite) override {
    return programs_.save(name, program, overwrite);
  }
  Status programRemove(const std::string& name) override { return programs_.remove(name); }

  Status checkPointName(const std::string& name) const override { return store::checkPointName(name); }
  std::vector<store::Point> points() const override { return points_.all(); }
  std::optional<store::Point> point(const std::string& name) const override { return points_.get(name); }
  uint64_t pointsRevision() const override { return points_.revision(); }
  Status pointSet(const store::Point& point, bool overwrite) override { return points_.set(point, overwrite); }
  Status pointRename(const std::string& old_name, const std::string& new_name) override {
    return points_.rename(old_name, new_name);
  }
  Status pointRemove(const std::string& name) override { return points_.remove(name); }

  store::VarValues vars() const override { return vars_.all(); }
  int var(int index) const override { return vars_.get(index); }
  Result<int> varSet(int index, long long value) override { return vars_.set(index, value); }
  Result<int> varApply(int index, const std::string& op, long long operand) override {
    return vars_.apply(index, op, operand);
  }
  Status varResetAll() override { return vars_.resetAll(); }
  void varMirrorAll() override { vars_.mirrorAll(); }
  void setVarMirror(std::function<bool(int, int)> mirror,
                    std::function<bool(const store::VarValues&)> mirror_all) override {
    vars_.setMirror(std::move(mirror));
    vars_.setMirrorAll(std::move(mirror_all));
  }
  Status loadVarMeta() override { return meta_.load(); }
  std::string varMetaWarning() const override { return meta_.loadWarning(); }
  store::VarMetaList varMeta() const override { return meta_.all(); }
  uint64_t varMetaRevision() const override { return meta_.revision(); }
  Result<store::VarMeta> varMetaUpdate(int index, const store::VarMetaPatch& patch) override {
    return meta_.update(index, patch);
  }
  void setEventSink(EventSink sink) override { vars_.setEventSink(std::move(sink)); }

  nlohmann::json stepToApi(const store::Step& step) const override {
    nlohmann::json j = store::stepToApiJson(step);
    if (j.is_object()) j["summary"] = store::stepSummary(step);
    return j;
  }
  Result<store::Step> stepFromApi(const nlohmann::json& api_step) const override {
    return store::stepFromApiJson(api_step);
  }
  Result<store::Step> stepUpdateFromApi(const store::Step& base, const nlohmann::json& api_step,
                                        bool merge) const override {
    return store::stepUpdateFromApiJson(base, api_step, merge);
  }
  nlohmann::json programToApi(const store::Program& program) const override {
    return store::programToApiJson(program);
  }
  nlohmann::json pointToApi(const store::Point& point) const override { return store::pointToApiJson(point); }

 private:
  store::ProgramStore programs_;
  store::PointStore points_;
  store::VariableStore vars_;
  store::VariableMetaStore meta_;
};

// ---------------------------------------------------------------------------
class RealMotionPort final : public MotionPort {
 public:
  ~RealMotionPort() override {
    // A job still on the worker uses the pause gate and the jog controller:
    // end it before either is destroyed (CoreApp::shutdown() has already
    // run the STOP SEQUENCE; this is the last line of defence).
    if (jog_) jog_->abortAll();
    runner_.abort();
    runner_.waitIdle(10000);
  }

  void bind(const Wiring& wiring) override {
    wiring_ = wiring;
    runner_.setEventSink(wiring.events);  // exceptions escaping a job -> "internal" event
    pause_ = std::make_unique<motion::PauseCoordinator>(*wiring.plc, wiring.events);
    motion::JogDeps deps{*wiring.plc,  *wiring.planner, *wiring.pose,        runner_,
                         wiring.events, wiring.path,     wiring.stop_epoch, wiring.jog_options};
    jog_ = std::make_unique<motion::JogController>(std::move(deps));
  }

  Status startJob(std::string name, std::function<void(const AbortFlag&)> job, std::function<void()> on_done,
                  std::function<bool()> still_valid) override {
    return runner_.start(std::move(name), std::move(job), std::move(on_done), std::move(still_valid));
  }
  bool jobBusy() const override { return runner_.busy(); }
  void abortJob() override { runner_.abort(); }
  bool waitJobIdle(int timeout_ms) override { return runner_.waitIdle(timeout_ms); }

  Result<uint64_t> jogStartJoint(int joint, int sign, int speed_pct, uint64_t stop_epoch) override {
    return jog_->startJoint(joint, sign, speed_pct, stop_epoch);
  }
  Result<uint64_t> jogStartCartStep(motion::CartAxis axis, int sign, Frame frame, double step_m_or_rad,
                                    double speed_mms, uint64_t stop_epoch) override {
    return jog_->startCartStep(axis, sign, frame, step_m_or_rad, speed_mms, stop_epoch);
  }
  Result<uint64_t> jogStartCartHold(motion::CartAxis axis, int sign, Frame frame, double speed_mms,
                                    uint64_t stop_epoch) override {
    return jog_->startCartHold(axis, sign, frame, speed_mms, stop_epoch);
  }
  bool jogKeepalive(uint64_t session, double received_s) override { return jog_->keepalive(session, received_s); }
  Status jogStop(const std::string& reason, uint64_t session) override { return jog_->stop(reason, session); }
  void jogAbortAll() override { jog_->abortAll(); }
  void jogTick(const plc::StatusSnapshot& snapshot) override { jog_->tick(snapshot); }
  bool jogActive() const override { return jog_->active(); }
  motion::JogStatus jogStatus() const override { return jog_->status(); }
  void setJogDoneCallback(std::function<void(uint64_t, bool, const std::string&)> cb) override {
    jog_->setDoneCallback(std::move(cb));
  }

  motion::PauseGate& pauseGate() override { return *pause_; }

  motion::MotionResult moveJoints(motion::MotionContext& ctx, const Joints6& target_model_deg, int speed_pct,
                                  const motion::MoveJointsOptions& options) override {
    return motion::moveJoints(ctx, target_model_deg, speed_pct, options);
  }
  motion::MotionResult goToPose(motion::MotionContext& ctx, const Pose& target, int speed_pct) override {
    return motion::goToPose(ctx, target, speed_pct, false);
  }
  motion::MotionResult moveLinear(motion::MotionContext& ctx, const Pose& target, int speed_pct,
                                  const motion::LadderOptions& options) override {
    return motion::moveLinear(ctx, target, speed_pct, options);
  }
  motion::MotionResult bendManual(motion::MotionContext& ctx, const motion::BendRequest& request,
                                  double speed_dps) override {
    return motion::bendManual(ctx, request, speed_dps);
  }
  motion::MotionResult clearStuckBusy(motion::MotionContext& ctx) override { return motion::clearStuckBusy(ctx); }
  motion::MotionOps stepOps() override { return motion::MotionOps::real(); }
  Result<Pose> verifiedTipPose(const AbortFlag* abort) override {
    return motion::verifiedTipPose(*wiring_.plc, *wiring_.planner, *wiring_.pose, abort);
  }

  Result<motion::PivotSolution> solvePivot(const std::vector<motion::PivotSample>& samples) override {
    return motion::solvePivot(samples);
  }
  double pairwiseMaxAngleDeg(const std::vector<motion::PivotSample>& samples) override {
    return motion::pairwiseMaxAngleDeg(samples);
  }

 private:
  Wiring wiring_;
  // Destruction order (reverse of declaration): the jog controller first (it
  // uses the runner), then the pause gate, then the runner (abort + join).
  motion::JobRunner runner_;
  std::unique_ptr<motion::PauseCoordinator> pause_;
  std::unique_ptr<motion::JogController> jog_;
};

// ---------------------------------------------------------------------------
class RealSequencerPort final : public SequencerPort {
 public:
  void bind(seq::SequencerDeps deps) override { seq_ = std::make_unique<seq::Sequencer>(std::move(deps)); }
  Status prepare(seq::RunRequest request) override { return seq_->prepare(std::move(request)); }
  void discardPrepared() override { seq_->discardPrepared(); }
  seq::RunResult run(const AbortFlag& abort) override { return seq_->run(abort); }
  Status pause() override { return seq_->pause(); }
  Status resume() override { return seq_->resume(); }
  void setLoop(bool enabled, int count) override { seq_->setLoop(enabled, count); }
  bool running() const override { return seq_->running(); }
  seq::Progress progress() const override { return seq_->progress(); }
  std::string currentStepLabel() const override { return seq_->currentStepLabel(); }

 private:
  std::unique_ptr<seq::Sequencer> seq_;
};

// ---------------------------------------------------------------------------
class RealAccountsPort final : public AccountsPort {
 public:
  RealAccountsPort(server::UserDb& users, server::SessionStore& sessions, server::LoginRateLimiter& limiter)
      : users_(users), sessions_(sessions), limiter_(limiter) {}

  std::vector<server::UserInfo> list() const override { return users_.list(); }
  std::optional<server::UserInfo> find(const std::string& name) const override { return users_.find(name); }
  server::Role verify(const std::string& name, const std::string& password) override {
    return users_.verify(name, password);
  }
  server::AuthStatus add(const std::string& name, const std::string& password, server::Role role) override {
    return users_.add(name, password, role);
  }
  server::AuthStatus remove(const std::string& name) override { return users_.remove(name); }
  server::AuthStatus setPassword(const std::string& name, const std::string& password) override {
    return users_.setPassword(name, password);
  }
  server::AuthStatus setRole(const std::string& name, server::Role role) override {
    return users_.setRole(name, role);
  }
  server::AuthStatus setDisabled(const std::string& name, bool disabled) override {
    return users_.setDisabled(name, disabled);
  }
  std::vector<std::string> revokeUser(const std::string& user) override { return sessions_.revokeUser(user); }
  std::vector<std::string> revokeUserExcept(const std::string& user, const std::string& keep_session_id) override {
    return sessions_.revokeUserExcept(user, keep_session_id);
  }
  int retryAfter(const std::string& remote_ip, const std::string& user, bool loopback) override {
    return limiter_.retryAfter(remote_ip, user, loopback);
  }
  int delayMs(const std::string& remote_ip, const std::string& user, bool loopback) override {
    return limiter_.delayMs(remote_ip, user, loopback);
  }
  void onFailure(const std::string& remote_ip, const std::string& user, bool loopback) override {
    limiter_.onFailure(remote_ip, user, loopback);
  }
  void onSuccess(const std::string& remote_ip, const std::string& user, bool loopback) override {
    limiter_.onSuccess(remote_ip, user, loopback);
  }

 private:
  server::UserDb& users_;
  server::SessionStore& sessions_;
  server::LoginRateLimiter& limiter_;
};

}  // namespace

std::unique_ptr<DataPort> makeRealDataPort(const std::string& programs_dir, const std::string& variable_dir) {
  return std::make_unique<RealDataPort>(programs_dir, variable_dir);
}
std::unique_ptr<MotionPort> makeRealMotionPort() { return std::make_unique<RealMotionPort>(); }
std::unique_ptr<SequencerPort> makeRealSequencerPort() { return std::make_unique<RealSequencerPort>(); }
std::unique_ptr<AccountsPort> makeRealAccountsPort(server::UserDb& users, server::SessionStore& sessions,
                                                   server::LoginRateLimiter& limiter) {
  return std::make_unique<RealAccountsPort>(users, sessions, limiter);
}

}  // namespace rmc::app
