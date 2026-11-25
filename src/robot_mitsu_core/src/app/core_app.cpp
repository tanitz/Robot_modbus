// app/core_app.hpp - CoreApp: wiring, the main loop, events, the STOP and
// CONNECT sequences. The command handlers are in core_app_commands.cpp and
// core_app_data.cpp; the shared Impl is declared in core_app_impl.hpp.
#include <dirent.h>
#include <sys/stat.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

#include "core_app_impl.hpp"
#include "robot_mitsu_core/common/units.hpp"

namespace rmc::app {

using detail::dumpFrame;
using detail::ipOf;
using detail::wallNowS;
using nlohmann::json;

namespace {

constexpr double kTickPeriodS = 0.010;
constexpr double kAutoConnectRetryS = 3.0;
/// The app treats a snapshot older than plc.lost_after_ms + this as a lost
/// link (the driver normally reports Lost first).
constexpr int kStaleSnapshotMarginMs = 100;
/// Added to plc.lost_after_ms before the app itself calls a status stale (the
/// driver declares Lost at lost_after_ms; this only catches a driver that
/// stopped reporting at all).
constexpr double kStaleMarginMs = 200.0;

/// Stand-ins when nothing real is available (no ROS node, no server).
class NullPlanner final : public motion::Planner {
 public:
  bool ready() const override { return false; }
  Result<motion::CartesianPath> computeCartesianPath(const Joints6&, const std::vector<Pose>&, double,
                                                     int) override {
    return Status::Error(err::kPlannerUnavailable, "no planner (the core runs without a ROS node)");
  }
  Result<Joints6> computeIk(const Pose&, const Joints6&, bool, int) override {
    return Status::Error(err::kPlannerUnavailable, "no planner (the core runs without a ROS node)");
  }
  Result<Pose> computeFk(const Joints6&, int) override {
    return Status::Error(err::kPlannerUnavailable, "no planner (the core runs without a ROS node)");
  }
};
class NullPose final : public motion::PoseSource {
 public:
  std::optional<Pose> tipPose(double) const override { return std::nullopt; }
};
class NullBroadcaster final : public server::Broadcaster {
 public:
  void broadcastState(std::shared_ptr<const std::string>) override {}
  void broadcast(std::shared_ptr<const std::string>) override {}
  void broadcastMinRole(server::Role, std::shared_ptr<const std::string>) override {}
  void sendTo(uint64_t, std::shared_ptr<const std::string>) override {}
  void disconnect(uint64_t, const std::string&) override {}
  void disconnectUser(const std::string&, const std::string&) override {}
  void disconnectSessions(const std::vector<std::string>&, const std::string&) override {}
  size_t clientCount() const override { return 0; }
  std::vector<server::ClientInfo> clients() const override { return {}; }
};

}  // namespace

// ============================================================================
// construction / start-up / shutdown
// ============================================================================
CoreApp::Impl::Impl(CoreConfig config_in, rclcpp::Node::SharedPtr node_in, CoreAppOptions options_in)
    : config(std::move(config_in)), node(std::move(node_in)), options(std::move(options_in)) {}

CoreApp::Impl::~Impl() {
  shutdown();
  // The owned motion port first: its JobRunner joins the worker (and with it
  // a Cartesian jog's done callback) while everything the worker uses -
  // the state machine, the event queue, the sequencer, the stores - is alive.
  motion_own.reset();
  seq_own.reset();
}

void CoreApp::Impl::jobBegins() {
  std::lock_guard<std::mutex> lock(jobs_mu);
  ++jobs_in_flight;
}
void CoreApp::Impl::jobEnded() {
  // Notify WHILE holding the lock: shutdown() may return from
  // waitJobsEnded() the moment the count reaches 0 and destroy this Impl -
  // a notify after the unlock would touch a destroyed condition variable
  // (found by ThreadSanitizer, app review).
  std::lock_guard<std::mutex> lock(jobs_mu);
  --jobs_in_flight;
  jobs_cv.notify_all();
}
bool CoreApp::Impl::waitJobsEnded(int timeout_ms) {
  std::unique_lock<std::mutex> lock(jobs_mu);
  return jobs_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] { return jobs_in_flight <= 0; });
}

Status CoreApp::Impl::init() {
  if (initialized.load()) return Status::Error(err::kBadState, "the core is already initialised");
  std::vector<std::string> notices;
  if (!options.startup_notice.empty()) notices.push_back(options.startup_notice);

  // ---- configuration ----
  if (Status st = resolveConfig(config); !st.ok()) return st;
  if (options.load_runtime_settings) {
    const Status st = loadRuntimeSettings(config);
    if (!st.ok()) return st;
    if (!st.message.empty()) notices.push_back(st.message);
  }

  connector = std::make_unique<detail::TaskThread>();
  stop_lane = std::make_unique<detail::TaskThread>();

  // ---- data ----
  if (options.ports.data != nullptr) {
    data = options.ports.data;
  } else {
    data_own = makeRealDataPort(config.paths.programs_dir, config.paths.variable_dir);
    data = data_own.get();
  }
  if (Status st = data->loadPoints(); !st.ok()) notices.push_back("Global points: " + st.message);
  if (const std::string w = data->pointsWarning(); !w.empty()) notices.push_back(w);
  if (Status st = data->loadVariables(); !st.ok()) notices.push_back("Variables: " + st.message);
  if (const std::string w = data->variablesWarning(); !w.empty()) notices.push_back(w);
  if (Status st = data->loadVarMeta(); !st.ok()) notices.push_back("Variable names: " + st.message);
  if (const std::string w = data->varMetaWarning(); !w.empty()) notices.push_back(w);
  data->setEventSink(sink("store"));

  // ---- PLC ----
  if (options.plc != nullptr) {
    plc = options.plc;
  } else {
    driver = std::make_unique<plc::PlcDriver>();
    driver->setEventSink(sink("plc"));
    plc = driver.get();
  }
  // Variables are mirrored only while a ladder we know is online (offline
  // the registry still works: the callbacks report success without writing).
  data->setVarMirror(
      [this](int index, int value) {
        const plc::StatusSnapshot s = snapshotNow();
        if (s.link != plc::LinkState::Online || !s.valid || s.monitor_only) return true;
        return plc->mirrorVariable(index, value).ok();
      },
      [this](const store::VarValues& values) {
        const plc::StatusSnapshot s = snapshotNow();
        if (s.link != plc::LinkState::Online || !s.valid || s.monitor_only) return true;
        return plc->mirrorVariables(values).ok();
      });

  // ---- planner / pose (ROS helpers) ----
  if (options.planner != nullptr) {
    planner = options.planner;
  } else if (node) {
    moveit = std::make_unique<motion::MoveItClient>(node, plannerTimeoutsOf(config));
    planner = moveit.get();
  } else {
    null_planner = std::make_unique<NullPlanner>();
    planner = null_planner.get();
  }
  if (options.pose != nullptr) {
    pose = options.pose;
  } else if (node) {
    tcp = std::make_unique<motion::TcpPoseProvider>(node);
    pose = tcp.get();
  } else {
    null_pose = std::make_unique<NullPose>();
    pose = null_pose.get();
  }
  if (node) {
    jsp = std::make_unique<motion::JointStatePublisher>(
        node,
        [this]() -> std::optional<Joints6> {
          const plc::StatusSnapshot s = snapshotNow();
          if (s.link != plc::LinkState::Online || !s.valid) return std::nullopt;
          return degToRad(s.actual_model_deg);
        },
        config.ros.joint_state_rate_hz, sink("motion"));
  }

  // ---- motion / sequencer ----
  if (options.ports.motion != nullptr) {
    motion = options.ports.motion;
  } else {
    motion_own = makeRealMotionPort();
    motion = motion_own.get();
  }
  {
    MotionPort::Wiring w;
    w.plc = plc;
    w.planner = planner;
    w.pose = pose;
    w.events = sink("motion");
    w.path = pathSink();
    w.stop_epoch = epoch;
    w.jog_options = jogOptionsOf(config);
    motion->bind(w);
  }
  motion->setJogDoneCallback([this](uint64_t session, bool ok, const std::string& message) {
    // End only the JOG activity THIS session began: a late callback must not
    // end the activity of a newer session (the main loop's safety net may
    // have ended the old one first). Not recorded yet = the start command is
    // still returning; it ends the activity itself (jogStarted()).
    bool mine = false;
    uint64_t gen = 0;
    {
      std::lock_guard<std::mutex> lock(jog_owner_mu);
      if (session != 0 && session == jog_owner_session) {
        mine = true;
        gen = jog_owner_gen;
      }
    }
    if (mine) sm.end(Activity::Jog, gen);
    emit(ok ? Level::Info : Level::Warn, "motion", "jog_done", "Jog: " + message,
         json{{"session", session}, {"ok", ok}, {"text", message}});
  });
  if (options.ports.seq != nullptr) {
    seq = options.ports.seq;
  } else {
    seq_own = makeRealSequencerPort();
    seq = seq_own.get();
  }
  {
    seq::SequencerDeps deps{*plc,
                            *planner,
                            *pose,
                            motion->pauseGate(),
                            motion->stepOps(),
                            [this](const std::string& name) { return data->point(name); },
                            [this](int index) { return data->var(index); },
                            [this](int index, const std::string& op, long long operand) {
                              return data->varApply(index, op, operand);
                            },
                            [this](const std::string& name) { return data->programLoad(name); },
                            ladderOptionsOf(config),
                            sink("seq"),
                            pathSink()};
    seq->bind(std::move(deps));
  }

  mlog = std::make_unique<MotionLog>(config.paths.motion_logs_dir, config.motion.motion_log_keep);
  mlog->setLimits(config.motion.motion_log_max_mb, config.motion.motion_log_max_minutes * 60.0);
  // DEP-5: faults and state changes on disk, next to the audit log and with its retention
  if (options.start_server || options.event_log)
    event_log = std::make_unique<EventLog>(config.paths.logs_dir, config.server.audit_keep_days);

  // ---- accounts / server ----
  ui_build = uiBuildId(config.server.web_root);
  if (options.ports.accounts != nullptr) {
    accounts = options.ports.accounts;
  }
  if (options.start_server || accounts == nullptr) {
    users = std::make_unique<server::UserDb>(config.server.users_file);
    sessions = std::make_unique<server::SessionStore>(sessionConfigOf(config));
    limiter = std::make_unique<server::LoginRateLimiter>();
    if (accounts == nullptr) {
      accounts_own = makeRealAccountsPort(*users, *sessions, *limiter);
      accounts = accounts_own.get();
    }
  }
  if (options.start_server) {
    const server::AuthStatus loaded = users->load();
    if (!loaded.ok)
      notices.push_back("The users file " + config.server.users_file + " is not usable: " + loaded.text +
                        "\nNobody can log in until it is repaired (robot_mitsu_passwd).");
    if (config.server.web_root.empty())
      return Status::Error(err::kInvalidFile,
                           "server.web_root: the package robot_mitsu_core is not in the ament index - set "
                           "server.web_root to the directory that holds index.html");
    audit = std::make_unique<server::AuditLog>(config.paths.logs_dir, config.server.audit_keep_days);
    server::ServerConfig sc = serverConfigOf(config);
    sc.core_version = RMC_VERSION;
    sc.ui_build = ui_build;
    if (!config.paths.urdf_file.empty())
      sc.file_routes.push_back({"/robot/urdf", config.paths.urdf_file, "application/xml", server::Role::Viewer});
    if (!config.paths.meshes_dir.empty()) {
      // Integration round: an install made with `colcon build --symlink-install`
      // (the cell PC's) holds every mesh as a SYMLINK into the source tree; the
      // server's mount refuses a file whose real path leaves the mount
      // directory, so every mesh was a 404 and the 3D view had no robot. The
      // meshes present in the configured directory at start-up are therefore
      // served as explicit file routes (an allow-list of exactly those files);
      // the mount stays for files added later that are not symlinks.
      if (DIR* d = ::opendir(config.paths.meshes_dir.c_str())) {
        while (const dirent* e = ::readdir(d)) {
          const std::string name = e->d_name;
          if (name.empty() || name.front() == '.') continue;
          if (!std::all_of(name.begin(), name.end(), [](char c) {
                return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '.' || c == '_' || c == '-';
              }))
            continue;
          const std::string file = config.paths.meshes_dir + "/" + name;
          struct stat st {};
          if (::stat(file.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
          sc.file_routes.push_back({"/robot/meshes/" + name, file, "", server::Role::Viewer});
        }
        ::closedir(d);
      }
      sc.mounts.push_back({"/robot/meshes/", config.paths.meshes_dir, server::Role::Viewer, false});
    }
    sc.mounts.push_back({"/api/motion_logs/", config.paths.motion_logs_dir, server::Role::Viewer, true});
    if (config.paths.urdf_file.empty() || config.paths.meshes_dir.empty())
      notices.push_back("The robot model (package robot_mitsu_description) was not found: the 3D view has no "
                        "robot. Set paths.urdf_file and paths.meshes_dir.");
    http = std::make_unique<server::HttpServer>(std::move(sc), *users, *sessions, *limiter, *this_handler, *audit);
    if (options.broadcaster == nullptr) out = &http->broadcaster();
  }
  if (options.broadcaster != nullptr) out = options.broadcaster;
  if (out == nullptr) {
    null_out = std::make_unique<NullBroadcaster>();
    out = null_out.get();
  }
  if (http) {
    const server::ServerStatus started = http->start();
    if (!started.ok) {
      const Status st = Status::Error(err::kIo, "the HTTP server did not start: " + started.text);
      shutdown();
      return st;
    }
  }

  // ---- ROS executor ----
  if (node && options.spin_node) {
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
    executor_thread = std::thread([this] {
      try {
        executor->spin();
      } catch (const std::exception& e) {
        std::fprintf(stderr, "robot_mitsu_core: ROS executor stopped: %s\n", e.what());
        sm.raiseInternalFault(std::string("ROS executor stopped: ") + e.what());
      }
    });
  }

  if (!notices.empty()) {
    std::string text;
    for (const auto& n : notices) text += (text.empty() ? "" : "\n\n") + n;
    setNotice(text);
  }
  if (!listenIsLoopback(config) && config.server.local_role != "none" && options.start_server)
    emit(Level::Warn, "core", "local_role",
         "listening beyond loopback with server.local_role '" + config.server.local_role +
             "': behind a reverse proxy / port forward every client would get that role - use \"none\" there");

  initialized.store(true);
  if (autoConnectWanted()) requestConnect(steadyNowS());
  return Status::Ok();
}

void CoreApp::Impl::shutdown() {
  std::lock_guard<std::mutex> lock(shutdown_mu);
  if (shut_down.exchange(true)) return;
  shutdown_requested.store(true);

  // SAFE STOP FIRST - before anything is torn down.
  if (plc != nullptr && motion != nullptr) {
    const Status st = stopSequence();
    if (!st.ok() && st.code != err::kNotConnected)
      std::fprintf(stderr, "robot_mitsu_core: shutdown STOP not confirmed: %s\n", st.message.c_str());
    if (!motion->waitJobIdle(5000) || !waitJobsEnded(2000))
      std::fprintf(stderr, "robot_mitsu_core: the motion job did not end within 5 s of the shutdown STOP\n");
  }
  if (http) http->stop();
  if (connector) connector->stop();
  if (stop_lane) stop_lane->stop();
  link_wanted.store(false);
  if (driver) driver->disconnect();
  if (event_log) event_log->flush(2000);  // the shutdown STOP and the last state are on disk
  if (executor) {
    executor->cancel();
    if (executor_thread.joinable()) executor_thread.join();
    executor.reset();
  }
  initialized.store(false);
}

// ============================================================================
// snapshots
// ============================================================================
plc::StatusSnapshot CoreApp::Impl::snapshotNow() const {
  plc::StatusSnapshot s = plc->snapshot();
  if (!link_wanted.load()) {
    // An injected Plc is "connected" only between plc.connect and
    // plc.disconnect; the owned driver is Disconnected by itself then.
    if (s.link != plc::LinkState::Disconnected) {
      const Joints6 wire = s.actual_wire_deg, model = s.actual_model_deg;
      s = plc::StatusSnapshot{};
      s.actual_wire_deg = wire;
      s.actual_model_deg = model;
    }
    s.link = plc::LinkState::Disconnected;
    s.valid = false;
  } else if (connect_pending.load() && s.link == plc::LinkState::Disconnected) {
    s.link = plc::LinkState::Connecting;  // accepted, the connector has not reached the driver yet
  } else if (s.link == plc::LinkState::Online && s.valid &&
             s.age_ms > static_cast<double>(config.plc.lost_after_ms + kStaleSnapshotMarginMs)) {
    // STALENESS (ARCHITECTURE 4, "no successful status read for 300 ms"):
    // the driver flips to Lost by itself; this layer does not rely on it - a
    // driver whose I/O thread hangs must not keep the core in IDLE / RUNNING
    // on a frozen picture.
    s.link = plc::LinkState::Lost;
  }
  return s;
}

PlcView CoreApp::Impl::viewOf(const plc::StatusSnapshot& snapshot) const {
  PlcView view = plcViewOf(snapshot);
  if (view.link == plc::LinkState::Online && view.valid) {
    int lost_after_ms = 0;
    {
      std::lock_guard<std::mutex> lock(cfg_mu);
      lost_after_ms = config.plc.lost_after_ms;
    }
    if (!(snapshot.age_ms <= lost_after_ms + kStaleMarginMs)) view.link = plc::LinkState::Lost;  // also NaN
  }
  return view;
}

StateFrameInput CoreApp::Impl::stateInput() const {
  StateFrameInput in;
  in.time_s = wallNowS();
  in.state = sm.state();
  in.fault_reasons = sm.faultReasons();
  in.fault_text = sm.faultText();
  in.fault_alarm = sm.faultAlarmCode();
  in.plc = snapshotNow();
  const bool linked = in.plc.link == plc::LinkState::Online;
  {
    std::lock_guard<std::mutex> lock(cfg_mu);
    in.sim = (linked && sim_known.load()) ? sim_verified.load() : config.sim.enabled;
    if (config.sim.enabled) {
      in.plc_ip = config.sim.host;
      in.plc_port = config.sim.port;
      in.plc_unit_id = config.sim.unit_id;
    } else {
      in.plc_ip = config.plc.ip;
      in.plc_port = config.plc.port;
      in.plc_unit_id = config.plc.unit_id;
    }
    in.plc_auto_connect = config.plc.auto_connect;
  }
  {
    std::lock_guard<std::mutex> lock(notice_mu);
    in.notice_id = notice_id;
    in.notice = notice_text;
  }
  if (link_wanted.load()) {
    in.io = plc->io();
    in.io_stats = plc->stats();
  }
  in.tcp = pose->tipPose();
  in.control = token.holder();
  in.clients = static_cast<int>(out != nullptr ? out->clientCount() : 0);
  in.jog = motion->jogStatus();
  {
    std::lock_guard<std::mutex> lock(job_mu);
    in.job = job;
  }
  in.progress = seq->progress();
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    in.program.name = doc.name;
    in.program.rev = doc_rev;
    in.program.dirty = doc_dirty;
    in.program.steps = static_cast<int>(doc.steps.size());
    if (!in.progress.running) {
      in.progress.loop = loop_enabled;
      in.progress.loop_count = loop_count;
    }
  }
  in.vars = data->vars();
  in.vars_meta_rev = data->varMetaRevision();
  const bool saving = mlog_saving.load();
  in.motion_log_active = mlog->active() && !saving;
  in.motion_log_saving = saving;
  in.motion_log_rows = saving ? 0 : mlog->rows();
  in.moveit_ready = planner->ready();
  in.moveit_conflict = jsp ? jsp->conflict() : false;
  in.points_rev = data->pointsRevision();
  {
    std::lock_guard<std::mutex> lock(path_mu);
    in.path_rev = path_rev;
  }
  in.calib_rev = calib_rev.load();  // atomic: calib.save holds calib_mu across a file write
  return in;
}

// ============================================================================
// events
// ============================================================================
std::string CoreApp::Impl::stepLabel() const { return seq != nullptr ? seq->currentStepLabel() : std::string(); }

void CoreApp::Impl::emitEvent(const Event& event, std::shared_ptr<const json> data) {
  // (a) the motion log, all levels
  if (mlog && !mlog_saving.load() && mlog->active()) mlog->addEvent(stepLabel(), event.code, event.text);
  if (event.level == Level::Debug) return;
  // (b) clients + history
  std::lock_guard<std::mutex> lock(ev_mu);
  PendingEvent p{++ev_seq, wallNowS(), event, std::move(data)};
  history.add(HistoryEvent{p.seq, p.time_s, p.event, p.data});
  // (c) the file (DEP-5): queued only - the writer thread owns the disk
  if (event_log && EventLog::wanted(p.event)) event_log->add(p.seq, p.time_s, p.event, p.data.get());
  ev_pending.push_back(std::move(p));
}

void CoreApp::Impl::emit(Level level, const std::string& source, const std::string& code, const std::string& text,
                         json data) {
  Event e;
  e.level = level;
  e.source = source;
  e.code = code;
  e.text = text;
  emitEvent(e, data.is_object() ? std::make_shared<const json>(std::move(data)) : nullptr);
}

EventSink CoreApp::Impl::sink(const char* default_source) {
  const std::string source = default_source;
  return [this, source](const Event& event) {
    if (event.source.empty()) {
      Event e = event;
      e.source = source;
      emitEvent(e, nullptr);
    } else {
      emitEvent(event, nullptr);
    }
  };
}

PathSink CoreApp::Impl::pathSink() {
  return [this](const PlannedPath& path) {
    {
      std::lock_guard<std::mutex> lock(path_mu);
      last_path = path;
      if (last_path.times_s.size() != last_path.points_deg.size()) last_path.times_s.resize(last_path.points_deg.size(), 0.0);
      ++path_rev;
    }
    if (mlog && !mlog_saving.load() && mlog->active()) mlog->addPath(path);
  };
}

void CoreApp::Impl::drainEvents() {
  std::vector<PendingEvent> pending;
  {
    std::lock_guard<std::mutex> lock(ev_mu);
    pending.swap(ev_pending);
  }
  for (const PendingEvent& p : pending) {
    auto frame = dumpFrame(buildEventFrame(p.seq, p.time_s, p.event, p.data.get()));
    if (p.event.source == "auth") out->broadcastMinRole(server::Role::Engineer, std::move(frame));
    else out->broadcast(std::move(frame));
  }
}

void CoreApp::Impl::setNotice(const std::string& text) {
  uint64_t id = 0;
  {
    std::lock_guard<std::mutex> lock(notice_mu);
    id = ++notice_counter;
    notice_id = id;
    notice_text = text;
  }
  emit(Level::Warn, "core", "notice", text, json{{"id", id}});
}

// ============================================================================
// STOP SEQUENCE
// ============================================================================
Status CoreApp::Impl::stopSequence() {
  epoch.bump();                    // 1. every start that sampled an older epoch is dead
  motion->abortJob();              // 2. the running job's abort flag
  motion->jogAbortAll();           // 3. forget every jog ...
  motion->pauseGate().reset();     //    ... and drop a pending pause (a stalled worker sees its abort flag)
  return plc->safeStop();          // 4. the PLC write
}

json CoreApp::Impl::holderJson(const ControlHolder& holder) {
  return json{{"conn", holder.conn_id}, {"user", holder.user}, {"role", server::roleName(holder.role)}};
}

void CoreApp::Impl::noteJogStop(uint64_t conn_id, double received_s) {
  if (conn_id == 0) return;
  std::lock_guard<std::mutex> lock(jog_stop_mu);
  double& t = jog_stop_rx[conn_id];
  t = std::max(t, received_s);
}

bool CoreApp::Impl::jogStopAfter(uint64_t conn_id, double received_s) {
  std::lock_guard<std::mutex> lock(jog_stop_mu);
  const auto it = jog_stop_rx.find(conn_id);
  return it != jog_stop_rx.end() && it->second >= received_s;
}

void CoreApp::Impl::postJogStop(const std::string& reason) {
  // Only the session that is active NOW (it belongs to the connection that
  // lost the token): a later session of the new holder must not be ended by
  // this stop when the lane runs it. A start of the old holder that is still
  // in flight stops itself (the token re-check after the start).
  const motion::JogStatus js = motion->jogStatus();
  if (!js.active || js.session == 0) return;
  const uint64_t session = js.session;
  // Never on an I/O thread, never behind a slow command: the app's own stop lane.
  if (!stop_lane || !stop_lane->post([this, reason, session] {
        const Status st = motion->jogStop(reason, session);
        if (!st.ok())
          emit(Level::Error, "core", "jog_stop_failed", "Jog stop (" + reason + ") was not confirmed: " + st.message);
      })) {
    motion->jogAbortAll();  // shutting down: flags only, the shutdown STOP does the rest
  }
}

void CoreApp::Impl::dropControl(const server::ClientInfo& client, const std::string& text) {
  const std::optional<ControlHolder> holder = token.holder();
  if (!token.drop(client.conn_id)) return;
  postJogStop("control lost");
  emit(Level::Info, "core", "control", text,
       json{{"holder", nullptr},
            {"previous", holder ? holderJson(*holder) : json(nullptr)},
            {"reason", "disconnect"}});
  applyControlLost(text);
}

void CoreApp::Impl::applyControlLost(const std::string& why) {
  // SAF-6 / OPEN_ISSUES B3. "continue" (default): a running program / go-to
  // keeps running without a control holder, as before. config.app is never
  // changed after init(): read without the lock.
  const std::string& policy = config.app.on_control_lost;
  if (policy != "pause" && policy != "stop") return;
  const CoreState state = sm.state();
  if (state != CoreState::Running && state != CoreState::Paused && state != CoreState::Moving) return;
  if (policy == "pause") {
    if (state == CoreState::Paused) return;  // it waits for the next holder already
    if (state == CoreState::Running) {
      const Status paused = seq->pause();  // non-blocking: the protocol runs on the worker
      if (paused.ok()) {
        sm.setPaused(true);
        emit(Level::Warn, "core", "control_lost", "Control holder gone (" + why + ") - the program was PAUSED "
                                                   "(app.on_control_lost = pause)",
             json{{"action", "pause"}});
        return;
      }
      // a program that cannot be paused right now is stopped instead
    }
    // a go-to / bend cannot be paused: stop it
  }
  // Never on a server I/O thread: the PLC write goes to the app's stop lane.
  const std::string action_text =
      "Control holder gone (" + why + ") - STOP sent (app.on_control_lost = " + policy + ")";
  const auto do_stop = [this, action_text] {
    const Status st = stopSequence();
    const bool sent = st.ok() || st.code == err::kNotConnected;
    emit(sent ? Level::Warn : Level::Error, "core", "control_lost",
         sent ? action_text : action_text + " - STOP WRITE FAILED: " + st.message, json{{"action", "stop"}});
  };
  if (!stop_lane || !stop_lane->post(do_stop)) {
    // shutting down: flags only, the shutdown STOP does the rest
    epoch.bump();
    motion->abortJob();
    motion->jogAbortAll();
  }
}

// ============================================================================
// CONNECT SEQUENCE (connector thread)
// ============================================================================
bool CoreApp::Impl::autoConnectWanted() const {
  std::lock_guard<std::mutex> lock(cfg_mu);
  return config.sim.enabled || config.plc.auto_connect;
}

std::string CoreApp::Impl::plcAddress() const {
  std::lock_guard<std::mutex> lock(cfg_mu);
  const plc::PlcConfig pc = plcConfigOf(config);
  return pc.ip + ":" + std::to_string(pc.port);
}

void CoreApp::Impl::requestConnect(double now_s) {
  if (connect_pending.exchange(true)) return;
  link_wanted.store(true);
  sim_known.store(false);
  sm.noteConnectRequested(now_s);
  if (!connector || !connector->post([this] { connectJob(); })) {
    connect_pending.store(false);
    link_wanted.store(false);
  }
}

void CoreApp::Impl::connectJob() {
  const std::string address = plcAddress();
  const auto failed = [&](const std::string& code, const std::string& text) {
    link_wanted.store(false);
    connect_pending.store(false);
    emit(Level::Error, "plc", "plc_connect", text,
         json{{"ok", false}, {"monitor_only", false}, {"sim", false}, {"code", code}});
  };
  // 1. the link
  if (driver) {
    plc::PlcConfig pc;
    {
      std::lock_guard<std::mutex> lock(cfg_mu);
      pc = plcConfigOf(config);
    }
    const Status st = driver->connect(pc);
    if (!st.ok()) return failed(st.code, "PLC connect to " + address + " failed: " + st.message);
  } else if (!plc->online()) {
    return failed(err::kNotConnected, "PLC connect failed: the link is not online");
  }
  if (!link_wanted.load()) {  // plc.disconnect / shutdown came in meanwhile
    if (driver) driver->disconnect();
    connect_pending.store(false);
    return;
  }
  postConnect(address);
  connect_pending.store(false);
}

void CoreApp::Impl::postConnect(const std::string& address) {
  bool configured_sim = false;
  {
    std::lock_guard<std::mutex> lock(cfg_mu);
    configured_sim = config.sim.enabled;
  }
  // 2. what is really on the wire
  Result<bool> is_sim = plc->isSimulator();
  if (!is_sim.ok()) {
    for (int i = 0; i < 20 && !shutdown_requested.load(); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    is_sim = plc->isSimulator();
  }
  const bool peer_is_sim = is_sim.ok() && is_sim.value();
  if (configured_sim && !peer_is_sim) {
    auto_blocked.store(true);
    link_wanted.store(false);
    stopSequence();
    if (driver) driver->disconnect();
    emit(Level::Error, "plc", "plc_connect",
         "SIM mode, but the peer at " + address + " is not robot_mitsu_plcsim - refusing to drive it",
         json{{"ok", false}, {"monitor_only", false}, {"sim", false}, {"code", err::kSimOnly}});
    return;
  }
  sim_verified.store(peer_is_sim);
  sim_known.store(true);
  if (!configured_sim && peer_is_sim)
    setNotice("REAL mode is configured, but " + address + " is the PLC simulator");

  // 3. the variable mirror (ONE write)
  const plc::StatusSnapshot snap = plc->snapshot();
  if (!snap.monitor_only) data->varMirrorAll();

  // 4. report
  std::string text = "PLC connected (" + address + (peer_is_sim ? ", SIMULATOR)" : ")");
  if (snap.monitor_only)
    text += " - MONITOR ONLY: the PLC program lacks the protocol marker D212.E, motion and outputs are refused";
  emit(snap.monitor_only ? Level::Warn : Level::Info, "plc", "plc_connect", text,
       json{{"ok", true}, {"monitor_only", snap.monitor_only}, {"sim", peer_is_sim}, {"code", ""}});
}

void CoreApp::Impl::saveMotionLogJob(bool automatic) {
  Result<MotionLogSaved> saved = mlog->stop();
  mlog_saving.store(false);
  json data{{"active", false}, {"saving", false}, {"ok", saved.ok()}, {"base", ""}, {"files", json::array()}};
  if (!saved.ok()) {
    emit(Level::Error, "core", "motion_log", saved.message(), std::move(data));
    return;
  }
  const MotionLogSaved& s = saved.value();
  data["base"] = s.base_name;
  for (size_t i = 0; i < s.files.size(); ++i)
    if (!s.files[i].empty())
      data["files"].push_back(
          {{"name", s.files[i]}, {"rows", s.rows[i]}, {"url", "/api/motion_logs/" + s.files[i]}});
  std::string text;
  if (data["files"].empty()) {
    text = "Log stopped - no rows captured";
  } else {
    text = "Saved " + std::to_string(s.rows[0]) + " path + " + std::to_string(s.rows[1]) + " track + " +
           std::to_string(s.rows[2]) + " event rows -> " + s.base_name + "_*.csv";
  }
  if (automatic) text = "Motion log full - " + text;
  emit(Level::Info, "core", "motion_log", text, std::move(data));
}

// ============================================================================
// the main loop
// ============================================================================
void CoreApp::Impl::evalState(double now_s) {
  Transition tr;
  bool reconnected = false;
  std::string stale_text;
  {
    std::lock_guard<std::mutex> lock(state_mu);
    const plc::StatusSnapshot snap = snapshotNow();
    const PlcView view = viewOf(snap);
    tr = sm.update(view, now_s);
    const bool stale = snap.link == plc::LinkState::Online && view.link == plc::LinkState::Lost;
    if (stale && !stale_reported) {
      char text[160];
      std::snprintf(text, sizeof(text), "PLC status is %.0f ms old although the link reports online - treated as "
                                        "link lost", std::isfinite(snap.age_ms) ? snap.age_ms : -1.0);
      stale_text = text;
    }
    stale_reported = stale;
    if (snap.link == plc::LinkState::Lost) {
      seen_lost = true;
      sim_known.store(false);
    } else if (snap.link == plc::LinkState::Disconnected) {
      seen_lost = false;
    } else if (snap.link == plc::LinkState::Online && snap.valid && seen_lost) {
      seen_lost = false;
      reconnected = true;  // the driver re-connected in the background
    }
  }
  if (!stale_text.empty()) emit(Level::Error, "plc", "status_stale", stale_text);
  if (tr.entered_fault) {
    // R8: once, and before anything else is told about it.
    const Status st = stopSequence();
    if (!st.ok() && st.code != err::kPlcLost && st.code != err::kNotConnected)
      emit(Level::Error, "core", "safe_stop", "FAULT: STOP WRITE FAILED - check the PLC link / use the E-stop (" +
                                                  st.message + ")");
  }
  if (tr.changed) {
    const bool fault = tr.to == CoreState::Fault;
    std::string text = std::string(coreStateName(tr.from)) + " -> " + coreStateName(tr.to);
    if (fault) text += ": " + sm.faultText();
    emit(fault ? Level::Error : Level::Info, "core", "core_state", text,
         json{{"from", coreStateName(tr.from)},
              {"to", coreStateName(tr.to)},
              {"reasons", fault ? json(faultReasonNames(sm.faultReasons())) : json::array()}});
  } else if (tr.new_reasons != 0) {
    emit(Level::Error, "core", "fault", "FAULT: " + sm.faultText());
  }
  if (reconnected && connector) {
    // CONNECT SEQUENCE from step 2; never acknowledges a trip, never leaves FAULT.
    const std::string address = plcAddress();
    connector->post([this, address] {
      if (link_wanted.load() && plc->online()) postConnect(address);
    });
  }
}

// ============================================================================
// BUSY stuck after a stop (LAD-2, motion/busy_recovery.hpp)
// ============================================================================
void CoreApp::Impl::busyWatchTick(const plc::StatusSnapshot& snapshot, double now_s) {
  const bool idle = sm.state() == CoreState::Idle && !motion->jobBusy() && !motion->jogActive() &&
                    jog_starting.load() == 0 && !shutdown_requested.load();
  motion::BusyStuckWatch::Action action;
  {
    std::lock_guard<std::mutex> lock(busy_mu);
    action = busy_watch.update(snapshot, now_s, idle);
    busy_stuck.store(busy_watch.stuck());
  }
  switch (action) {
    case motion::BusyStuckWatch::Action::None: break;
    case motion::BusyStuckWatch::Action::Start: startBusyRecovery(now_s); break;
    case motion::BusyStuckWatch::Action::Cleared:
      emit(Level::Warn, "motion", "busy_recovery", motion::kBusyClearedText, json{{"ok", true}, {"stuck", false}});
      break;
    case motion::BusyStuckWatch::Action::Stuck:
      emit(Level::Error, "motion", "busy_recovery", motion::kBusyStuckText, json{{"ok", false}, {"stuck", true}});
      setNotice(std::string(motion::kBusyStuckText) +
                "\nThe PLC still reports an axis BUSY (D212.D) although nothing moves, and one zero-travel move did "
                "not clear it. Motion starts are refused until the bit drops; Reset tries once more.");
      break;
    case motion::BusyStuckWatch::Action::StuckCleared:
      emit(Level::Info, "motion", "busy_recovery", "PLC axes are no longer BUSY - motion starts are accepted again",
           json{{"ok", true}, {"stuck", false}});
      break;
  }
}

void CoreApp::Impl::startBusyRecovery(double now_s) {
  const auto not_started = [this, now_s] {
    std::lock_guard<std::mutex> lock(busy_mu);
    busy_watch.attemptNotStarted(now_s);
  };
  const uint64_t e = epoch.now();  // a STOP from here on kills the recovery like any other start
  uint64_t gen = 0;
  if (!sm.begin(Activity::Moving, gen).ok()) return not_started();
  const std::string kind = "busy_recovery";
  {
    std::lock_guard<std::mutex> lock(job_mu);
    job.active = true;
    job.kind = kind;
    job.text = "Clearing BUSY after the stop (zero-travel move)...";
    job.phase = "";
    job.tip_speed_mms = 0.0;
  }
  {
    std::lock_guard<std::mutex> lock(busy_mu);
    busy_watch.attemptStarted();  // before the job can end
  }
  emit(Level::Warn, "motion", "busy_recovery",
       "PLC axes still BUSY (D212.D) after the stop although nothing moves - sending ONE zero-travel move to clear it");
  auto result = std::make_shared<motion::MotionResult>();
  const StopEpoch ep = epoch;
  jobBegins();
  const Status started = motion->startJob(
      kind,
      [this, kind, result](const AbortFlag& abort) {
        motion::MotionContext ctx{*plc, *planner, *pose, abort, nullptr, sink("motion"), nullptr, kind, nullptr};
        try {
          *result = motion->clearStuckBusy(ctx);
        } catch (const std::exception& ex) {
          *result = motion::MotionResult{motion::MotionOutcome::Failed, err::kInternal,
                                         std::string("unexpected error: ") + ex.what()};
        }
      },
      [this, kind, result, gen] {
        sm.end(Activity::Moving, gen);
        const bool ok = result->ok();
        const std::string message = result->message.empty() ? (ok ? "done" : result->code) : result->message;
        {
          std::lock_guard<std::mutex> lock(job_mu);
          job.active = false;
          job.phase = "";
          job.last_ok = ok;
          job.last_result = message;
        }
        {
          std::lock_guard<std::mutex> lock(busy_mu);
          busy_watch.attemptEnded(plc->snapshot(), steadyNowS(), ok);
        }
        if (!ok)
          emit(result->outcome == motion::MotionOutcome::Aborted ? Level::Info : Level::Warn, "motion", "job_done",
               kind + ": " + message, json{{"kind", kind}, {"ok", ok}, {"code", result->code}, {"text", message}});
        jobEnded();
      },
      [ep, e] { return ep.current(e); });
  if (!started.ok()) {
    jobEnded();
    sm.end(Activity::Moving, gen);
    {
      std::lock_guard<std::mutex> lock(job_mu);
      job.active = false;
    }
    not_started();
  }
}

void CoreApp::Impl::tick(double now_s) {
  if (!initialized.load()) return;
  plc->notifyAlive();  // the heartbeat only beats while this loop runs
  evalState(now_s);

  const plc::StatusSnapshot snap = snapshotNow();
  motion->jogTick(snap);
  // Safety net: the JOG state must not outlive the session, whichever way
  // the session ended (the done callback normally ends it first).
  if (jog_starting.load() == 0 && sm.activity() == Activity::Jog && !motion->jogActive() &&
      jog_starting.load() == 0)
    sm.end(Activity::Jog);

  // PAUSED -> RUNNING when the resume has completed (program.resume replies at once)
  if (sm.state() == CoreState::Paused && !seq->progress().pause.requested) sm.setPaused(false);

  // motion log: track page
  if (mlog->active() && !mlog_saving.load()) {
    if (now_s >= next_sample_s) {
      next_sample_s = now_s + 1.0 / std::max(1, config.motion.motion_log_rate_hz);
      if (snap.link == plc::LinkState::Online && snap.valid)
        mlog->addSample(stepLabel(), snap.last_target_model_deg, snap.actual_model_deg, snap.status_word,
                        snap.alarm_code);
    }
    if (mlog->full() && !mlog_saving.exchange(true)) {
      emit(Level::Warn, "core", "motion_log_full",
           "Motion log reached " + std::to_string(kMotionLogMaxRows) + " rows on one page - recording stopped");
      if (!connector->post([this] { saveMotionLogJob(true); })) mlog_saving.store(false);
    } else if (mlog->timedOut() && !mlog_saving.exchange(true)) {
      // DEP-9: the rows live in RAM until the save - a forgotten recording ends by itself
      emit(Level::Warn, "core", "motion_log_full",
           "Motion log has been recording for " + std::to_string(config.motion.motion_log_max_minutes) +
               " min (motion.motion_log_max_minutes) - recording stopped");
      if (!connector->post([this] { saveMotionLogJob(true); })) mlog_saving.store(false);
    }
  }

  // LAD-2: a BUSY bit left set by a stop is cleared with ONE zero-travel move
  busyWatchTick(snap, now_s);

  // DEP-6 / DEP-5: a log that can no longer be written must not go unnoticed
  if (now_s >= next_log_check_s) {
    next_log_check_s = now_s + 1.0;
    if (audit) {
      const server::AuditHealth health = audit->health();
      if (health.failures > audit_failures_seen) {
        // once per failing period (and again when a new one begins) - not once per lost line
        if (!audit_failing_seen) {
          const std::string why = health.last_failure_text.empty() ? std::string("unknown reason")
                                                                   : health.last_failure_text;
          emit(Level::Error, "core", "audit_log", "audit log not written: " + why,
               json{{"failing", true}, {"failures", health.failures}});
          setNotice("audit log not written: " + why + "\nCommands are still carried out, but they are NOT "
                    "recorded. Check the disk / " + config.paths.logs_dir);
        }
        audit_failures_seen = health.failures;
        audit_failing_seen = health.failing;
      }
      if (audit_failing_seen && !health.failing) {
        audit_failing_seen = false;
        emit(Level::Info, "core", "audit_log", "the audit log is written again",
             json{{"failing", false}, {"failures", health.failures}});
        // the notice of the failure goes with it (another notice stays)
        std::lock_guard<std::mutex> lock(notice_mu);
        if (notice_text.rfind("audit log not written", 0) == 0) {
          notice_id = 0;
          notice_text.clear();
        }
      }
    }
    const std::string event_error = event_log ? event_log->lastError() : std::string();
    if (event_error != event_log_error_seen) {
      event_log_error_seen = event_error;
      if (!event_error.empty())
        emit(Level::Error, "core", "event_log", "The event log cannot be written: " + event_error);
    }
  }

  // auto-connect (start-up and "keep reconnecting")
  if (now_s >= next_auto_connect_s) {
    next_auto_connect_s = now_s + kAutoConnectRetryS;
    if (sm.state() == CoreState::Disconnected && !connect_pending.load() && !user_disconnected.load() &&
        !auto_blocked.load() && autoConnectWanted())
      requestConnect(now_s);
  }

  // state frame
  if (now_s >= next_frame_s) {
    const double period = 1.0 / std::max(1, config.state_rate_hz);
    next_frame_s = (next_frame_s <= 0.0 || now_s - next_frame_s > period) ? now_s + period : next_frame_s + period;
    ++frame_seq;
    if (out->clientCount() > 0) {
      StateFrameInput in = stateInput();
      in.seq = frame_seq;
      out->broadcastState(dumpFrame(buildStateFrame(in)));
    }
  }
  drainEvents();
}

// ============================================================================
// CoreApp
// ============================================================================
CoreApp::CoreApp(CoreConfig config, rclcpp::Node::SharedPtr node, CoreAppOptions options)
    : impl_(new Impl(std::move(config), std::move(node), std::move(options))) {
  impl_->this_handler = this;
}
CoreApp::~CoreApp() { impl_->shutdown(); }

Status CoreApp::init() {
  if (impl_->initialized.load()) return Status::Error(err::kBadState, "the core is already initialised");
  Status st;
  try {
    st = impl_->init();
  } catch (const std::exception& e) {
    st = Status::Error(err::kInternal, std::string("start-up failed: ") + e.what());
  }
  if (!st.ok()) impl_->shutdown();  // on an error nothing keeps running
  return st;
}

int CoreApp::run() {
  if (!impl_->initialized.load()) return 1;
  auto next = std::chrono::steady_clock::now();
  while (!impl_->shutdown_requested.load()) {
    if (impl_->node && !rclcpp::ok()) break;
    try {
      impl_->tick(steadyNowS());
    } catch (const std::exception& e) {
      // A throwing tick must not kill the loop that feeds the heartbeat.
      std::fprintf(stderr, "robot_mitsu_core: main loop error: %s\n", e.what());
      impl_->sm.raiseInternalFault(e.what());
    }
    next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(kTickPeriodS));
    const auto now = std::chrono::steady_clock::now();
    if (next < now) next = now;  // overran: do not try to catch up
    std::this_thread::sleep_until(next);
  }
  impl_->shutdown();
  return 0;
}

void CoreApp::requestShutdown() { impl_->shutdown_requested.store(true); }
void CoreApp::shutdown() { impl_->shutdown(); }
void CoreApp::tick(double now_s) { impl_->tick(now_s); }

void CoreApp::onConnect(const server::ClientInfo&) {}

void CoreApp::onDisconnect(const server::ClientInfo& client) {
  if (!impl_->initialized.load()) return;
  // Token dropped at once; the jog stop goes to the stop lane. A running
  // program / go-to keeps running (OPEN_ISSUES B3).
  impl_->dropControl(client, client.user + " disconnected - control released");
  std::lock_guard<std::mutex> lock(impl_->jog_stop_mu);
  impl_->jog_stop_rx.erase(client.conn_id);  // bounded: one entry per OPEN connection
}

void CoreApp::onAuthEvent(const server::AuthEvent& event) {
  if (!impl_->initialized.load()) return;
  const std::string ip = ipOf(event.remote_addr);
  switch (event.kind) {
    case server::AuthEvent::Kind::Login:
      impl_->emit(Level::Info, "auth", "login", event.user + " logged in (" + server::roleName(event.role) + ") from " + ip,
                  json{{"user", event.user}, {"role", server::roleName(event.role)}, {"remote", ip}});
      break;
    case server::AuthEvent::Kind::Logout:
    case server::AuthEvent::Kind::SessionExpired:
      impl_->emit(Level::Info, "auth", "logout",
                  event.kind == server::AuthEvent::Kind::Logout ? event.user + " logged out"
                                                               : "session of " + event.user + " expired",
                  json{{"user", event.user}, {"role", server::roleName(event.role)}, {"remote", ip}});
      break;
    case server::AuthEvent::Kind::LoginFailed:
      // the attempted name may be a mistyped password: remote address only
      impl_->emit(Level::Warn, "auth", "login_failed", "login refused from " + ip, json{{"remote", ip}});
      break;
  }
}

server::CommandReply CoreApp::handleCommand(const server::ClientInfo& client, const std::string& cmd,
                                            const nlohmann::json& args, const server::CommandMeta& meta) {
  if (!impl_->initialized.load())
    return detail::errReply(err::kBadState, "the core is not running (start-up failed or shutting down)");
  // Shutting down: the safe stop has been (or is being) sent and the main loop
  // - deadman, FAULT watch, heartbeat - no longer runs. Nothing may start now;
  // STOP is still carried out.
  if (impl_->shutdown_requested.load() && cmd != "stop")
    return detail::errReply(err::kBadState, "the core is shutting down");
  try {
    return impl_->handle(client, cmd, args, meta);
  } catch (const std::exception& e) {
    return detail::errReply(err::kInternal, std::string("unexpected error in '") + cmd.substr(0, 64) + "': " + e.what());
  } catch (...) {
    return detail::errReply(err::kInternal, "unexpected error in '" + cmd.substr(0, 64) + "'");
  }
}

CoreState CoreApp::state() const { return impl_->sm.state(); }
const CoreConfig& CoreApp::config() const { return impl_->config; }
StateFrameInput CoreApp::stateInput() const {
  if (!impl_->initialized.load()) return {};
  return impl_->stateInput();
}
int CoreApp::serverPort() const { return (impl_->http && impl_->http->running()) ? impl_->http->port() : 0; }
bool CoreApp::waitConnectorIdle(int timeout_ms) {
  if (!impl_->connector || !impl_->stop_lane) return true;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  // The two lanes can feed each other's events but not each other's queues:
  // one pass over both is enough.
  if (!impl_->connector->waitIdle(timeout_ms)) return false;
  const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
  return impl_->stop_lane->waitIdle(static_cast<int>(std::max<long long>(1, left.count())));
}

}  // namespace rmc::app
