// src/app/core_app_impl.hpp - PRIVATE to the app module (not installed, not a
// module contract): the definition of CoreApp::Impl shared by
//   core_app.cpp           life-cycle, main loop, events, STOP / CONNECT SEQUENCE
//   core_app_commands.cpp  the central checks + session / control / safety /
//                          connection / jog / manual motion / monitor / settings / users
//   core_app_data.cpp      points / calibration / variables / programs / run
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/app/control_token.hpp"
#include "robot_mitsu_core/app/core_app.hpp"
#include "robot_mitsu_core/app/core_ports.hpp"
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/app/event_history.hpp"
#include "robot_mitsu_core/app/event_log.hpp"
#include "robot_mitsu_core/app/motion_log.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"
#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/motion/busy_recovery.hpp"
#include "robot_mitsu_core/motion/joint_state_publisher.hpp"
#include "robot_mitsu_core/motion/moveit_client.hpp"
#include "robot_mitsu_core/motion/tcp_pose_provider.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "robot_mitsu_core/server/audit.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/server/http_server.hpp"

namespace rmc::app {

namespace detail {

using json = nlohmann::json;

inline double wallNowS() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

/// One serialisation for all clients. Invalid UTF-8 (a file name from disk)
/// is replaced, never thrown on.
inline std::shared_ptr<const std::string> dumpFrame(const json& frame) {
  return std::make_shared<const std::string>(frame.dump(-1, ' ', false, json::error_handler_t::replace));
}

/// "ip:port" / "[v6]:port" -> the address without the port.
inline std::string ipOf(const std::string& remote_addr) {
  if (!remote_addr.empty() && remote_addr[0] == '[') {
    const size_t close = remote_addr.find(']');
    return close == std::string::npos ? remote_addr : remote_addr.substr(1, close - 1);
  }
  const size_t colon = remote_addr.rfind(':');
  if (colon == std::string::npos || remote_addr.find(':') != colon) return remote_addr;  // bare ip / bare v6
  return remote_addr.substr(0, colon);
}

// ---- replies -------------------------------------------------------------------
inline server::CommandReply okReply(json data = json::object()) {
  server::CommandReply r;
  r.ok = true;
  r.data = std::make_shared<json>(std::move(data));
  return r;
}
inline server::CommandReply errReply(const std::string& code, const std::string& text) {
  server::CommandReply r;
  r.ok = false;
  r.error_code = code;
  r.error_text = text.empty() ? code : text;
  return r;
}
inline server::CommandReply fromStatus(const Status& st) {
  return st.ok() ? okReply() : errReply(st.code, st.message);
}
inline server::CommandReply fromAuth(const server::AuthStatus& st) {
  return st.ok ? okReply() : errReply(st.code.empty() ? std::string(err::kInternal) : st.code, st.text);
}

// ---- argument reader -------------------------------------------------------------
/// Reads the `args` object of one command. Every getter names the key in its
/// error text; the FIRST problem wins and later getters do nothing. finish()
/// refuses keys nobody read (docs/API.md 1: unknown keys are bad_args).
/// Nothing here throws, whatever the client sent.
class Args {
 public:
  explicit Args(const json& args) : args_(args) {
    if (!args_.is_object() && !args_.is_null()) fail("args must be an object");
  }

  bool ok() const { return status_.ok(); }
  bool has(const char* key) const { return args_.is_object() && args_.contains(key); }

  /// Required whole number lo..hi.
  bool integer(const char* key, long long lo, long long hi, long long& out) {
    const json* v = need(key);
    if (v == nullptr) return false;
    const std::string what = std::string(key) + ": must be a whole number " + std::to_string(lo) + ".." +
                             std::to_string(hi);
    if (!v->is_number_integer()) return fail(what);
    if (v->is_number_unsigned()) {
      const auto u = v->get<unsigned long long>();
      if (hi < 0 || u > static_cast<unsigned long long>(hi)) return fail(what);
      if (static_cast<long long>(u) < lo) return fail(what);
      out = static_cast<long long>(u);
      return true;
    }
    const long long n = v->get<long long>();
    if (n < lo || n > hi) return fail(what);
    out = n;
    return true;
  }
  bool integer(const char* key, long long lo, long long hi, int& out) {
    long long v = 0;
    if (!integer(key, lo, hi, v)) return false;
    out = static_cast<int>(v);
    return true;
  }
  bool optInteger(const char* key, long long lo, long long hi, int& out) { return !has(key) ? ok() : integer(key, lo, hi, out); }
  /// A connection / session / revision id: a whole number >= min.
  bool id(const char* key, uint64_t min, uint64_t& out) {
    const json* v = need(key);
    if (v == nullptr) return false;
    const std::string what = std::string(key) + ": must be a whole number >= " + std::to_string(min);
    if (!v->is_number_unsigned() && !(v->is_number_integer() && v->get<long long>() >= 0)) return fail(what);
    const auto u = v->get<unsigned long long>();
    if (u < min) return fail(what);
    out = u;
    return true;
  }
  /// Required finite number lo..hi (lo_open: lo itself is excluded).
  bool number(const char* key, double lo, double hi, double& out, bool lo_open = false) {
    const json* v = need(key);
    if (v == nullptr) return false;
    char range[96];
    std::snprintf(range, sizeof(range), "%s%g..%g", lo_open ? "above " : "", lo, hi);
    const std::string what = std::string(key) + ": must be a number " + range;
    if (!v->is_number()) return fail(what);
    const double d = v->get<double>();
    if (!std::isfinite(d) || d > hi || (lo_open ? d <= lo : d < lo)) return fail(what);
    out = d;
    return true;
  }
  bool boolean(const char* key, bool& out) {
    const json* v = need(key);
    if (v == nullptr) return false;
    if (!v->is_boolean()) return fail(std::string(key) + ": must be true or false");
    out = v->get<bool>();
    return true;
  }
  bool optBoolean(const char* key, bool& out) { return !has(key) ? ok() : boolean(key, out); }
  bool text(const char* key, std::string& out, size_t max_bytes = 256) {
    const json* v = need(key);
    if (v == nullptr) return false;
    if (!v->is_string()) return fail(std::string(key) + ": must be a text");
    const std::string& s = v->get_ref<const std::string&>();
    if (s.size() > max_bytes)
      return fail(std::string(key) + ": is too long (more than " + std::to_string(max_bytes) + " bytes)");
    out = s;
    return true;
  }
  bool optText(const char* key, std::string& out, size_t max_bytes = 256) {
    return !has(key) ? ok() : text(key, out, max_bytes);
  }
  /// One of `choices`; -> its index.
  bool choice(const char* key, std::initializer_list<const char*> choices, int& index) {
    std::string s;
    std::string list;
    for (const char* c : choices) list += (list.empty() ? "\"" : ", \"") + std::string(c) + "\"";
    if (!need(key)) return false;
    const json& v = args_[key];
    if (!v.is_string()) return fail(std::string(key) + ": must be one of " + list);
    s = v.get<std::string>();
    int i = 0;
    for (const char* c : choices) {
      if (s == c) {
        index = i;
        return true;
      }
      ++i;
    }
    return fail(std::string(key) + ": must be one of " + list);
  }
  /// Exactly N finite numbers.
  template <size_t N>
  bool numbers(const char* key, std::array<double, N>& out) {
    const json* v = need(key);
    if (v == nullptr) return false;
    const std::string what = std::string(key) + ": must be a list of " + std::to_string(N) + " numbers";
    if (!v->is_array() || v->size() != N) return fail(what);
    std::array<double, N> tmp{};
    for (size_t i = 0; i < N; ++i) {
      const json& e = (*v)[i];
      if (!e.is_number()) return fail(what);
      const double d = e.get<double>();
      if (!std::isfinite(d)) return fail(what);
      tmp[i] = d;
    }
    out = tmp;
    return true;
  }
  /// A list of unique whole numbers 0..limit-1 (`allow_empty` false: at least one).
  bool indices(const char* key, size_t limit, std::vector<int>& out) {
    const json* v = need(key);
    if (v == nullptr) return false;
    const std::string what = std::string(key) + ": must be a non-empty list of different row numbers 0.." +
                             (limit == 0 ? std::string("-") : std::to_string(limit - 1));
    if (!v->is_array() || v->empty() || v->size() > limit) return fail(what);
    std::set<int> seen;
    std::vector<int> tmp;
    for (const json& e : *v) {
      if (!e.is_number_integer()) return fail(what);
      if (e.is_number_unsigned() && e.get<unsigned long long>() >= limit) return fail(what);
      const long long n = e.get<long long>();
      if (n < 0 || static_cast<unsigned long long>(n) >= limit) return fail(what);
      if (!seen.insert(static_cast<int>(n)).second) return fail(what);
      tmp.push_back(static_cast<int>(n));
    }
    out = std::move(tmp);
    return true;
  }
  /// A required object; nullptr on error.
  const json* object(const char* key) {
    const json* v = need(key);
    if (v == nullptr) return nullptr;
    if (!v->is_object()) {
      fail(std::string(key) + ": must be an object");
      return nullptr;
    }
    return v;
  }
  /// Mark a key as known without reading it.
  void allow(const char* key) { seen_.insert(key); }

  bool fail(const std::string& text) {
    if (status_.ok()) status_ = Status::Error(err::kBadArgs, text);
    return false;
  }
  /// The first error, or bad_args for a key nobody read.
  Status finish() {
    if (!status_.ok()) return status_;
    if (args_.is_object()) {
      for (auto it = args_.begin(); it != args_.end(); ++it) {
        if (seen_.count(it.key()) != 0) continue;
        std::string key = it.key().substr(0, 64);
        for (char& c : key)
          if (static_cast<unsigned char>(c) < 0x20 || c == 0x7F) c = '?';
        return Status::Error(err::kBadArgs, "unknown key '" + key + "'");
      }
    }
    return Status::Ok();
  }

 private:
  const json* need(const char* key) {
    seen_.insert(key);
    if (!status_.ok()) return nullptr;
    if (!args_.is_object() || !args_.contains(key)) {
      fail(std::string(key) + ": missing");
      return nullptr;
    }
    return &args_[key];
  }

  const json& args_;
  std::set<std::string> seen_;
  Status status_;
};

// ---- helper thread ------------------------------------------------------------------
/// One thread that runs posted tasks in order (the connector; the stop lane).
class TaskThread {
 public:
  TaskThread() : thread_([this] { loop(); }) {}
  ~TaskThread() { stop(); }
  TaskThread(const TaskThread&) = delete;
  TaskThread& operator=(const TaskThread&) = delete;

  /// false when the thread is stopping (the task is dropped).
  bool post(std::function<void()> task) {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (stopping_) return false;
      queue_.push_back(std::move(task));
    }
    cv_.notify_all();
    return true;
  }
  bool waitIdle(int timeout_ms) {
    std::unique_lock<std::mutex> lock(mu_);
    return idle_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                             [this] { return queue_.empty() && !running_; });
  }
  /// Drop what is queued, finish the running task, join. Idempotent.
  void stop() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (stopping_ && !thread_.joinable()) return;
      stopping_ = true;
      queue_.clear();
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
  }
  bool stopping() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stopping_;
  }

 private:
  void loop() {
    std::unique_lock<std::mutex> lock(mu_);
    for (;;) {
      cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
      if (stopping_) break;
      std::function<void()> task = std::move(queue_.front());
      queue_.pop_front();
      running_ = true;
      lock.unlock();
      try {
        task();
      } catch (const std::exception& e) {
        std::fprintf(stderr, "robot_mitsu_core: helper task failed: %s\n", e.what());
      } catch (...) {
        std::fprintf(stderr, "robot_mitsu_core: helper task failed (unknown exception)\n");
      }
      lock.lock();
      running_ = false;
      idle_cv_.notify_all();
    }
    running_ = false;
    idle_cv_.notify_all();
  }

  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::condition_variable idle_cv_;
  std::deque<std::function<void()>> queue_;
  bool running_{false};
  bool stopping_{false};
  std::thread thread_;
};

}  // namespace detail

/// What a handler gets.
struct CommandContext {
  const server::ClientInfo& client;
  const std::string& cmd;
  const nlohmann::json& args;
  const server::CommandMeta& meta;
  const CommandSpec& spec;
  uint64_t epoch;  ///< the stop epoch sampled BEFORE check 1 (STOP VERSUS START)
};

struct CoreApp::Impl {
  using json = nlohmann::json;
  using Reply = server::CommandReply;
  using Handler = Reply (Impl::*)(const CommandContext&);

  Impl(CoreConfig config_in, rclcpp::Node::SharedPtr node_in, CoreAppOptions options_in);
  ~Impl();

  // ======================= configuration =======================================
  CoreConfig config;            ///< the runtime-settings fields are guarded by cfg_mu
  mutable std::mutex cfg_mu;
  rclcpp::Node::SharedPtr node;
  CoreAppOptions options;
  std::string ui_build;
  server::CommandHandler* this_handler{nullptr};  ///< the CoreApp (what the HttpServer calls)

  // ======================= lower modules =========================================
  std::unique_ptr<plc::PlcDriver> driver;   ///< null when a Plc is injected
  plc::Plc* plc{nullptr};
  std::unique_ptr<motion::MoveItClient> moveit;
  std::unique_ptr<motion::TcpPoseProvider> tcp;
  std::unique_ptr<motion::JointStatePublisher> jsp;
  std::unique_ptr<motion::Planner> null_planner;
  std::unique_ptr<motion::PoseSource> null_pose;
  motion::Planner* planner{nullptr};
  motion::PoseSource* pose{nullptr};

  std::unique_ptr<DataPort> data_own;
  std::unique_ptr<MotionPort> motion_own;
  std::unique_ptr<SequencerPort> seq_own;
  std::unique_ptr<AccountsPort> accounts_own;
  DataPort* data{nullptr};
  MotionPort* motion{nullptr};
  SequencerPort* seq{nullptr};
  AccountsPort* accounts{nullptr};

  std::unique_ptr<server::UserDb> users;
  std::unique_ptr<server::SessionStore> sessions;
  std::unique_ptr<server::LoginRateLimiter> limiter;
  std::unique_ptr<server::AuditLog> audit;
  std::unique_ptr<server::HttpServer> http;
  std::unique_ptr<server::Broadcaster> null_out;
  server::Broadcaster* out{nullptr};

  // ======================= core objects ============================================
  CoreStateMachine sm;
  ControlToken token;
  StopEpoch epoch;
  std::unique_ptr<MotionLog> mlog;
  EventHistory history;
  /// events-YYYYMMDD.jsonl (DEP-5); null when not written (unit tests).
  std::unique_ptr<EventLog> event_log;

  // ======================= life-cycle =================================================
  std::atomic<bool> initialized{false};
  std::atomic<bool> shutdown_requested{false};
  std::atomic<bool> shut_down{false};
  std::mutex shutdown_mu;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::thread executor_thread;
  std::unique_ptr<detail::TaskThread> connector;   ///< plc connect, CONNECT SEQUENCE, motion-log files
  std::unique_ptr<detail::TaskThread> stop_lane;   ///< the jog stop of a closed connection / a takeover

  // ======================= connection ===================================================
  std::atomic<bool> link_wanted{false};       ///< plc.connect was accepted and not undone
  std::atomic<bool> connect_pending{false};   ///< a connect job is queued or running
  std::atomic<bool> user_disconnected{false}; ///< plc.disconnect: no auto-connect until the next plc.connect
  std::atomic<bool> auto_blocked{false};      ///< sim_only refusal: do not retry by ourselves
  std::atomic<bool> sim_verified{false};      ///< Plc::isSimulator() of the current connection
  std::atomic<bool> sim_known{false};         ///< sim_verified is valid (a CONNECT SEQUENCE ran on this link)
  double next_auto_connect_s{0.0};            ///< main loop only

  // ======================= main loop ======================================================
  std::mutex state_mu;                        ///< serialises CoreStateMachine::update + link tracking
  bool seen_lost{false};                      ///< under state_mu: the link was Lost since the last CONNECT SEQUENCE
  bool stale_reported{false};                 ///< under state_mu: the stale-status event was sent
  uint64_t frame_seq{0};                      ///< main loop only
  double next_frame_s{0.0};
  double next_sample_s{0.0};
  bool mlog_full_reported{false};
  double next_log_check_s{0.0};               ///< main loop only: audit / event log write errors (DEP-6)
  uint64_t audit_failures_seen{0};            ///< main loop only: AuditHealth::failures already reported
  bool audit_failing_seen{false};             ///< main loop only
  std::string event_log_error_seen;           ///< main loop only

  // ======================= BUSY stuck after a stop (LAD-2) =================================
  /// motion/busy_recovery.hpp. busy_mu guards the watch (main loop, the
  /// recovery job's on_done on the worker, `reset` on a command thread);
  /// busy_stuck mirrors BusyStuckWatch::stuck() for the command checks.
  std::mutex busy_mu;
  motion::BusyStuckWatch busy_watch;
  std::atomic<bool> busy_stuck{false};
  void busyWatchTick(const plc::StatusSnapshot& snapshot, double now_s);
  void startBusyRecovery(double now_s);
  /// app.on_control_lost (SAF-6) for the program / go-to that is running.
  void applyControlLost(const std::string& why);

  // ======================= events ============================================================
  struct PendingEvent {
    uint64_t seq;
    double time_s;
    Event event;
    std::shared_ptr<const json> data;
  };
  std::mutex ev_mu;
  uint64_t ev_seq{0};
  std::vector<PendingEvent> ev_pending;

  // ======================= planned path =========================================================
  mutable std::mutex path_mu;
  PlannedPath last_path;
  uint64_t path_rev{0};

  // ======================= notice ==================================================================
  mutable std::mutex notice_mu;
  uint64_t notice_id{0};
  uint64_t notice_counter{0};
  std::string notice_text;

  // ======================= manual job ================================================================
  mutable std::mutex job_mu;
  JobView job;

  // ======================= the open program ===========================================================
  /// doc_mu guards the document and is taken by the main loop (state frame):
  /// it is NEVER held across file I/O. doc_io_mu serialises the commands that
  /// read / write the document's file (open, save, new, programs.delete).
  mutable std::mutex doc_mu;
  std::mutex doc_io_mu;
  store::Program doc;
  uint64_t doc_rev{1};
  bool doc_dirty{false};
  bool loop_enabled{false};
  int loop_count{0};

  // ======================= calibration session =========================================================
  mutable std::mutex calib_mu;
  std::vector<motion::PivotSample> calib_samples;
  /// Written under calib_mu, read by the main loop WITHOUT it (calib.save
  /// holds calib_mu across a file write).
  std::atomic<uint64_t> calib_rev{0};

  // ======================= motion log ===================================================================
  std::atomic<bool> mlog_saving{false};

  // ======================= jog bookkeeping ================================================================
  /// > 0 while a jog start command is between CoreStateMachine::begin(Jog)
  /// and the return of JogController::start* (the main loop must not take
  /// "no session yet" for "the session is over" in that window).
  std::atomic<int> jog_starting{0};
  /// The jog session the app started last and the generation of its JOG
  /// activity (CoreStateMachine::begin): the done callback of a session ends
  /// only the activity that session began.
  std::mutex jog_owner_mu;
  uint64_t jog_owner_session{0};
  uint64_t jog_owner_gen{0};

  // ======================= STOP versus a queued start ===================================
  /// Receive time (steady s) of the newest `stop`. A motion start whose frame
  /// was received at or before it is refused `aborted`: the STOP overtook it
  /// on the urgent lane while it waited in its connection's queue (API.md 3.2
  /// "STOP against a start"; the stop epoch alone only covers a STOP that
  /// comes after the start's handler began).
  std::atomic<double> last_stop_rx{0.0};
  /// Per connection: receive time of the newest session-less `jog.stop`. A
  /// jog start of that connection received at or before it is refused / ended
  /// (OPEN_ISSUES MR2: the urgent jog.stop overtook the start it was meant for).
  std::mutex jog_stop_mu;
  std::unordered_map<uint64_t, double> jog_stop_rx;
  void noteJogStop(uint64_t conn_id, double received_s);
  bool jogStopAfter(uint64_t conn_id, double received_s);

  // ======================= jobs in flight ====================================================
  /// Jobs handed to MotionPort::startJob() whose on_done has not RETURNED yet.
  /// JobRunner reports "idle" BEFORE it calls on_done (job_runner.hpp), so
  /// waitJobIdle() alone does not mean that on_done - which uses this Impl -
  /// is over; shutdown() waits for this count before anything is destroyed.
  std::mutex jobs_mu;
  std::condition_variable jobs_cv;
  int jobs_in_flight{0};
  void jobBegins();
  void jobEnded();
  bool waitJobsEnded(int timeout_ms);

  // ---- core_app.cpp -----------------------------------------------------------------------------------
  Status init();
  void shutdown();
  void tick(double now_s);
  plc::StatusSnapshot snapshotNow() const;
  /// plcViewOf() plus the app's own staleness check: an Online link whose
  /// newest status is older than plc.lost_after_ms + kStaleMarginMs counts as
  /// Lost (a stalled PLC I/O thread must not keep the core in IDLE).
  PlcView viewOf(const plc::StatusSnapshot& snapshot) const;
  void evalState(double now_s);
  StateFrameInput stateInput() const;

  void emit(Level level, const std::string& source, const std::string& code, const std::string& text,
            json data = json());
  void emitEvent(const Event& event, std::shared_ptr<const json> data);
  EventSink sink(const char* default_source);
  PathSink pathSink();
  void drainEvents();
  std::string stepLabel() const;

  void setNotice(const std::string& text);

  /// THE STOP SEQUENCE (core_app.hpp). -> the status of Plc::safeStop().
  Status stopSequence();
  /// Drop the token of `conn_id` (closed / kicked); jog stop on the stop lane.
  void dropControl(const server::ClientInfo& client, const std::string& text);
  void postJogStop(const std::string& reason);
  static json holderJson(const ControlHolder& holder);

  bool autoConnectWanted() const;
  void requestConnect(double now_s);
  void connectJob();
  void postConnect(const std::string& address);
  std::string plcAddress() const;
  void saveMotionLogJob(bool automatic);

  // ---- core_app_commands.cpp ---------------------------------------------------------------------------
  Reply handle(const server::ClientInfo& client, const std::string& cmd, const json& args,
               const server::CommandMeta& meta);
  static Handler findHandler(std::string_view name);

  Reply cmdHello(const CommandContext& c);
  Reply cmdPing(const CommandContext& c);
  Reply cmdAccountSetPassword(const CommandContext& c);
  Reply cmdControlTake(const CommandContext& c);
  Reply cmdControlRelease(const CommandContext& c);
  Reply cmdStop(const CommandContext& c);
  Reply cmdReset(const CommandContext& c);
  Reply cmdServoSet(const CommandContext& c);
  Reply cmdPlcConnect(const CommandContext& c);
  Reply cmdPlcDisconnect(const CommandContext& c);
  Reply cmdJogJointStart(const CommandContext& c);
  Reply cmdJogCartStart(const CommandContext& c);
  Reply cmdJogKeepalive(const CommandContext& c);
  Reply cmdJogStop(const CommandContext& c);
  Reply cmdMoveJoints(const CommandContext& c);
  Reply cmdMovePose(const CommandContext& c);
  Reply cmdMovePoint(const CommandContext& c);
  Reply cmdMoveBend(const CommandContext& c);
  Reply cmdIoSetOutput(const CommandContext& c);
  Reply cmdMonitorRegisters(const CommandContext& c);
  Reply cmdPathGet(const CommandContext& c);
  Reply cmdLogHistory(const CommandContext& c);
  Reply cmdNoticeDismiss(const CommandContext& c);
  Reply cmdMotionlogStart(const CommandContext& c);
  Reply cmdMotionlogStop(const CommandContext& c);
  Reply cmdMotionlogList(const CommandContext& c);
  Reply cmdSettingsGet(const CommandContext& c);
  Reply cmdSettingsSet(const CommandContext& c);
  Reply cmdUsersList(const CommandContext& c);
  Reply cmdUsersAdd(const CommandContext& c);
  Reply cmdUsersRemove(const CommandContext& c);
  Reply cmdUsersSetPassword(const CommandContext& c);
  Reply cmdUsersSetRole(const CommandContext& c);
  Reply cmdUsersSetDisabled(const CommandContext& c);
  Reply cmdClientsList(const CommandContext& c);
  Reply cmdClientsKick(const CommandContext& c);

  /// Shared tail of jog.joint.start / jog.cart.start once the session runs.
  Reply jogStarted(const CommandContext& c, uint64_t session, uint64_t generation);
  /// Start a manual motion job (5.6): MOVING, reply at once, `job_done` later.
  Reply startManualJob(const CommandContext& c, const std::string& kind, const std::string& text,
                       std::function<motion::MotionResult(motion::MotionContext&)> fn);
  /// no_pose / planner_unavailable when the tool pose cannot be used right now.
  Status poseUsable(bool need_planner) const;
  int clampSpeedPct(int speed_pct) const;
  void accountChanged(const std::string& user);

  // ---- core_app_data.cpp ----------------------------------------------------------------------------------
  Reply cmdPointsList(const CommandContext& c);
  Reply cmdPointsTeach(const CommandContext& c);
  Reply cmdPointsRename(const CommandContext& c);
  Reply cmdPointsDelete(const CommandContext& c);
  Reply cmdCalibGet(const CommandContext& c);
  Reply cmdCalibAddSample(const CommandContext& c);
  Reply cmdCalibRemoveLast(const CommandContext& c);
  Reply cmdCalibClear(const CommandContext& c);
  Reply cmdCalibSave(const CommandContext& c);
  Reply cmdVarsSet(const CommandContext& c);
  Reply cmdVarsReset(const CommandContext& c);
  Reply cmdVarsMetaList(const CommandContext& c);
  Reply cmdVarsMetaSet(const CommandContext& c);
  Reply cmdProgramsList(const CommandContext& c);
  Reply cmdProgramsRead(const CommandContext& c);
  Reply cmdProgramsDelete(const CommandContext& c);
  Reply cmdProgramGet(const CommandContext& c);
  Reply cmdProgramOpen(const CommandContext& c);
  Reply cmdProgramNew(const CommandContext& c);
  Reply cmdProgramSave(const CommandContext& c);
  Reply cmdStepAdd(const CommandContext& c);
  Reply cmdStepRecord(const CommandContext& c);
  Reply cmdStepUpdate(const CommandContext& c);
  Reply cmdStepDelete(const CommandContext& c);
  Reply cmdStepMove(const CommandContext& c);
  Reply cmdStepDuplicate(const CommandContext& c);
  Reply cmdProgramRun(const CommandContext& c);
  Reply cmdProgramRunTo(const CommandContext& c);
  Reply cmdProgramPause(const CommandContext& c);
  Reply cmdProgramResume(const CommandContext& c);
  Reply cmdProgramSetLoop(const CommandContext& c);

  /// {"name","rev","dirty","steps","warnings"} of the open program (doc_mu held).
  json docJsonLocked() const;
  /// rev++ and the `program_changed` event (doc_mu held by the caller; the
  /// event is queued, not sent, so no lock order problem).
  void docChangedLocked(const std::string& reason);
  Status checkRevLocked(uint64_t rev) const;
  json calibJsonLocked();
  void pointsChanged();
  Reply startRun(const CommandContext& c, int start_index, bool single, std::optional<bool> loop,
                 std::optional<int> count);
  /// The current joints (deg, model frame) or no_pose.
  Result<Joints6> actualJointsDeg() const;
};

}  // namespace rmc::app
