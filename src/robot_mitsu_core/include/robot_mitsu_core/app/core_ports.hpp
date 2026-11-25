// robot_mitsu_core/app/core_ports.hpp
//
// The SEAMS between CoreApp and the lower modules (added by the app
// implementer; additive - nothing here changes a declaration of the
// skeleton).
//
// WHY: CoreApp is the integration module. store/, motion/, seq/ and the
// account side of server/ are concrete classes, so a unit test of the
// command layer would need all of them to be finished. CoreApp therefore
// talks to them through the four small interfaces below. Each one mirrors the
// public interface of the class(es) behind it one to one - there is NO logic
// in the production adapters (src/app/core_ports_real.cpp), they only
// forward:
//
//   DataPort       store::ProgramStore, PointStore, VariableStore and the
//                  pure helpers of store/json_api.hpp / validate.hpp
//   MotionPort     motion::JobRunner, JogController, PauseCoordinator, the
//                  blocking primitives of motion_jobs.hpp, pivot_calibration
//   SequencerPort  seq::Sequencer
//   AccountsPort   server::UserDb, SessionStore (revocation), LoginRateLimiter
//
// plc::Plc, motion::Planner, motion::PoseSource and server::Broadcaster are
// interfaces already and are injected through CoreAppOptions as before.
//
// PRODUCTION: CoreAppOptions::ports is empty and CoreApp builds the real
// adapters itself (makeReal*Port below).
// TESTS: test/app/fakes.hpp implements the four ports in memory.
//
// THREADING: every port method has the threading contract of the method it
// forwards to (see the header named in each section).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/motion/busy_recovery.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"
#include "robot_mitsu_core/motion/pivot_calibration.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"
#include "robot_mitsu_core/seq/sequencer.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/store/program_store.hpp"
#include "robot_mitsu_core/store/types.hpp"
#include "robot_mitsu_core/store/variable_meta_store.hpp"

namespace rmc::app {

// ---------------------------------------------------------------------------
/// store/ as CoreApp uses it.
class DataPort {
 public:
  virtual ~DataPort() = default;

  // ---- start-up (PointStore::load / VariableStore::load + loadWarning) ----
  virtual Status loadPoints() = 0;
  virtual std::string pointsWarning() const = 0;
  virtual Status loadVariables() = 0;
  virtual std::string variablesWarning() const = 0;

  // ---- saved programs (store/program_store.hpp, store/validate.hpp) ----
  virtual Status checkProgramName(const std::string& name) const = 0;
  virtual std::vector<store::ProgramInfo> programList() const = 0;
  virtual bool programExists(const std::string& name) const = 0;
  virtual Result<store::Program> programLoad(const std::string& name) const = 0;
  virtual Status programSave(const std::string& name, const store::Program& program, bool overwrite) = 0;
  virtual Status programRemove(const std::string& name) = 0;

  // ---- global points (store/point_store.hpp) ----
  virtual Status checkPointName(const std::string& name) const = 0;
  virtual std::vector<store::Point> points() const = 0;
  virtual std::optional<store::Point> point(const std::string& name) const = 0;
  virtual uint64_t pointsRevision() const = 0;
  virtual Status pointSet(const store::Point& point, bool overwrite) = 0;
  virtual Status pointRename(const std::string& old_name, const std::string& new_name) = 0;
  virtual Status pointRemove(const std::string& name) = 0;

  // ---- variables (store/variable_store.hpp) ----
  virtual store::VarValues vars() const = 0;
  virtual int var(int index) const = 0;
  virtual Result<int> varSet(int index, long long value) = 0;
  virtual Result<int> varApply(int index, const std::string& op, long long operand) = 0;
  virtual Status varResetAll() = 0;
  virtual void varMirrorAll() = 0;
  virtual void setVarMirror(std::function<bool(int index, int value)> mirror,
                            std::function<bool(const store::VarValues& values)> mirror_all) = 0;
  // ---- variable metadata (store/variable_meta_store.hpp; added for vars.meta.*) ----
  virtual Status loadVarMeta() = 0;
  virtual std::string varMetaWarning() const = 0;
  virtual store::VarMetaList varMeta() const = 0;
  virtual uint64_t varMetaRevision() const = 0;
  virtual Result<store::VarMeta> varMetaUpdate(int index, const store::VarMetaPatch& patch) = 0;
  /// Events of the stores (var_mirror_fail ...).
  virtual void setEventSink(EventSink sink) = 0;

  // ---- API <-> struct (store/json_api.hpp: the ONLY unit conversion) ----
  /// stepToApiJson() plus the read-only key "summary" (stepSummary()).
  virtual nlohmann::json stepToApi(const store::Step& step) const = 0;
  virtual Result<store::Step> stepFromApi(const nlohmann::json& api_step) const = 0;
  virtual Result<store::Step> stepUpdateFromApi(const store::Step& base, const nlohmann::json& api_step,
                                                bool merge) const = 0;
  /// programToApiJson(): {"name","steps":[step + summary],"warnings"}.
  virtual nlohmann::json programToApi(const store::Program& program) const = 0;
  virtual nlohmann::json pointToApi(const store::Point& point) const = 0;
};

// ---------------------------------------------------------------------------
/// motion/ as CoreApp uses it.
class MotionPort {
 public:
  virtual ~MotionPort() = default;

  /// What the motion objects are built from (motion::JogDeps without the
  /// runner, which the port owns). bind() is called exactly once, by
  /// CoreApp::init(), before any other method.
  struct Wiring {
    plc::Plc* plc{nullptr};
    motion::Planner* planner{nullptr};
    motion::PoseSource* pose{nullptr};
    EventSink events;
    PathSink path;
    StopEpoch stop_epoch;
    motion::JogOptions jog_options{};
  };
  virtual void bind(const Wiring& wiring) = 0;

  // ---- motion::JobRunner ----
  virtual Status startJob(std::string name, std::function<void(const AbortFlag& abort)> job,
                          std::function<void()> on_done, std::function<bool()> still_valid) = 0;
  virtual bool jobBusy() const = 0;
  virtual void abortJob() = 0;
  virtual bool waitJobIdle(int timeout_ms) = 0;

  // ---- motion::JogController ----
  virtual Result<uint64_t> jogStartJoint(int joint, int sign, int speed_pct, uint64_t stop_epoch) = 0;
  virtual Result<uint64_t> jogStartCartStep(motion::CartAxis axis, int sign, Frame frame, double step_m_or_rad,
                                            double speed_mms, uint64_t stop_epoch) = 0;
  virtual Result<uint64_t> jogStartCartHold(motion::CartAxis axis, int sign, Frame frame, double speed_mms,
                                            uint64_t stop_epoch) = 0;
  virtual bool jogKeepalive(uint64_t session, double received_s) = 0;
  virtual Status jogStop(const std::string& reason, uint64_t session) = 0;
  virtual void jogAbortAll() = 0;
  virtual void jogTick(const plc::StatusSnapshot& snapshot) = 0;
  virtual bool jogActive() const = 0;
  virtual motion::JogStatus jogStatus() const = 0;
  virtual void setJogDoneCallback(std::function<void(uint64_t session, bool ok, const std::string& message)> cb) = 0;

  // ---- motion::PauseCoordinator ----
  virtual motion::PauseGate& pauseGate() = 0;

  // ---- blocking primitives of motion_jobs.hpp (worker thread only) ----
  virtual motion::MotionResult moveJoints(motion::MotionContext& ctx, const Joints6& target_model_deg, int speed_pct,
                                          const motion::MoveJointsOptions& options) = 0;
  /// goToPose(ctx, target, speed_pct, linear = false): IK + classic joint move.
  virtual motion::MotionResult goToPose(motion::MotionContext& ctx, const Pose& target, int speed_pct) = 0;
  virtual motion::MotionResult moveLinear(motion::MotionContext& ctx, const Pose& target, int speed_pct,
                                          const motion::LadderOptions& options) = 0;
  virtual motion::MotionResult bendManual(motion::MotionContext& ctx, const motion::BendRequest& request,
                                          double speed_dps) = 0;
  /// Final round (LAD-2): motion::clearStuckBusy() - the zero-travel move
  /// that clears a BUSY bit left set by a stop (motion/busy_recovery.hpp).
  virtual motion::MotionResult clearStuckBusy(motion::MotionContext& ctx) = 0;
  /// The step motions of the sequencer (SequencerDeps::ops). Production:
  /// motion::MotionOps::real().
  virtual motion::MotionOps stepOps() = 0;
  /// motion::verifiedTipPose() with the bound plc / planner / pose (command
  /// pool thread; blocks up to the FK time-out + kPoseAgreeWaitMs).
  virtual Result<Pose> verifiedTipPose(const AbortFlag* abort) = 0;

  // ---- motion/pivot_calibration.hpp ----
  virtual Result<motion::PivotSolution> solvePivot(const std::vector<motion::PivotSample>& samples) = 0;
  virtual double pairwiseMaxAngleDeg(const std::vector<motion::PivotSample>& samples) = 0;
};

// ---------------------------------------------------------------------------
/// seq::Sequencer as CoreApp uses it.
class SequencerPort {
 public:
  virtual ~SequencerPort() = default;
  /// Called exactly once, by CoreApp::init() (the real adapter builds the
  /// Sequencer from it).
  virtual void bind(seq::SequencerDeps deps) = 0;

  virtual Status prepare(seq::RunRequest request) = 0;
  virtual void discardPrepared() = 0;
  virtual seq::RunResult run(const AbortFlag& abort) = 0;
  virtual Status pause() = 0;
  virtual Status resume() = 0;
  virtual void setLoop(bool enabled, int count) = 0;
  virtual bool running() const = 0;
  virtual seq::Progress progress() const = 0;
  virtual std::string currentStepLabel() const = 0;
};

// ---------------------------------------------------------------------------
/// The account side of server/ as CoreApp uses it (users.*,
/// account.set_password).
class AccountsPort {
 public:
  virtual ~AccountsPort() = default;

  // ---- server::UserDb ----
  virtual std::vector<server::UserInfo> list() const = 0;
  virtual std::optional<server::UserInfo> find(const std::string& name) const = 0;
  /// Blocks for one PBKDF2 (command pool thread).
  virtual server::Role verify(const std::string& name, const std::string& password) = 0;
  virtual server::AuthStatus add(const std::string& name, const std::string& password, server::Role role) = 0;
  virtual server::AuthStatus remove(const std::string& name) = 0;
  virtual server::AuthStatus setPassword(const std::string& name, const std::string& password) = 0;
  virtual server::AuthStatus setRole(const std::string& name, server::Role role) = 0;
  virtual server::AuthStatus setDisabled(const std::string& name, bool disabled) = 0;

  // ---- server::SessionStore ----
  virtual std::vector<std::string> revokeUser(const std::string& user) = 0;
  virtual std::vector<std::string> revokeUserExcept(const std::string& user, const std::string& keep_session_id) = 0;

  // ---- server::LoginRateLimiter (a wrong old password counts like a failed login) ----
  virtual int retryAfter(const std::string& remote_ip, const std::string& user, bool loopback) = 0;
  /// LoginRateLimiter::delayMs() (final round, SEC-4): how long the password
  /// check of this client must be held back (0 = not at all).
  virtual int delayMs(const std::string& remote_ip, const std::string& user, bool loopback) = 0;
  virtual void onFailure(const std::string& remote_ip, const std::string& user, bool loopback) = 0;
  virtual void onSuccess(const std::string& remote_ip, const std::string& user, bool loopback) = 0;
};

/// Injection for tests (CoreAppOptions::ports). A null member = the real
/// adapter. Injected objects must outlive the CoreApp.
struct CorePorts {
  DataPort* data{nullptr};
  MotionPort* motion{nullptr};
  SequencerPort* seq{nullptr};
  AccountsPort* accounts{nullptr};
};

// ---- the production adapters (src/app/core_ports_real.cpp) --------------------
/// ProgramStore(programs_dir), PointStore(<variable_dir>/global_points.json),
/// VariableStore(<variable_dir>/variables.json),
/// VariableMetaStore(<variable_dir>/variables_meta.json).
std::unique_ptr<DataPort> makeRealDataPort(const std::string& programs_dir, const std::string& variable_dir);
/// JobRunner + PauseCoordinator + JogController, built in bind().
std::unique_ptr<MotionPort> makeRealMotionPort();
std::unique_ptr<SequencerPort> makeRealSequencerPort();
/// The three objects must outlive the port.
std::unique_ptr<AccountsPort> makeRealAccountsPort(server::UserDb& users, server::SessionStore& sessions,
                                                   server::LoginRateLimiter& limiter);

}  // namespace rmc::app
