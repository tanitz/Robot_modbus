// robot_mitsu_core/app/core_app.hpp
//
// CoreApp - wires every module together and is the server's CommandHandler.
//
// OWNS: PlcDriver, ProgramStore / PointStore / VariableStore, the ROS helpers
// (MoveItClient, TcpPoseProvider, JointStatePublisher), JobRunner,
// PauseCoordinator, JogController, Sequencer, CoreStateMachine, ControlToken,
// MotionLog, THE StopEpoch, the open program (the server-side document every
// client edits), the pivot-calibration session, the event history, the last
// planned path, and the server side (UserDb, SessionStore, LoginRateLimiter,
// AuditLog, HttpServer). CoreAppOptions can replace the PLC, the planner and
// the pose source by injected ones (tests).
//
// THREADS (ARCHITECTURE 3)
//   main loop       run(): every 10 ms -> Plc::notifyAlive(); take the PLC
//                   snapshot; CoreStateMachine::update(); on entered_fault:
//                   STOP SEQUENCE below (once); JogController::tick()
//                   (deadman); motion-log sample at motion_log_rate_hz; every
//                   50 ms (state_rate_hz) build the `state` frame and
//                   Broadcaster::broadcastState() when a client is connected;
//                   drain the event queue into `event` frames. The loop never
//                   waits: no [W] / [L] PLC call, no file I/O, no MoveIt call;
//                   the only I/O it may issue is the short stop writes.
//   command pool    handleCommand() of ordinary commands (server/
//                   command_handler.hpp THREADING OF COMMANDS).
//   urgent lane     handleCommand() of `stop` / `jog.stop`, POST /api/stop,
//                   and the jog stop of a closed connection.
//   I/O threads     onConnect / onDisconnect / onAuthEvent: store + enqueue only.
//   connector       ONE app helper thread for everything slow that is not a
//                   motion: plc.connect / auto-connect (PlcDriver::connect,
//                   up to 1.6 s), the CONNECT SEQUENCE below, writing the
//                   motion-log files (MotionLog::stop). Jobs are queued; the
//                   commands that feed it reply at once.
//   worker          JobRunner (sequencer run, go-to, bend, Cartesian jog).
//   PLC I/O thread  status listener: only stores what it is given.
//   rclcpp executor one thread spinning the node (joint states, TF, service
//                   responses); started by init(), stopped by shutdown().
//   The heartbeat only beats while the main loop calls notifyAlive() - a
//   stuck main loop trips the ladder watchdog (ARCHITECTURE 5).
//
// STOP SEQUENCE (the `stop` command, FAULT entry, plc.disconnect, shutdown) -
// always in this order, and the first three steps never block:
//   1. StopEpoch::bump()
//   2. JobRunner::abort()            (the job's abort flag)
//   3. JogController::abortAll(), PauseCoordinator: drop a pending pause
//   4. Plc::safeStop()               (the PLC write)
// STOP VERSUS START (binding, common/cancel.hpp StopEpoch): handleCommand()
// takes e = epoch.now() BEFORE check 1 of command_table.hpp for every command
// that can start a motion (jog.*.start, move.*, program.run / run_to /
// resume, servo.set) and
//   * passes `e` to JogController::start*, or
//   * starts the job with JobRunner::start(..., still_valid = epoch.current(e)),
//     after Sequencer::prepare() / CoreStateMachine::begin(); when begin() or
//     start() fails, the staged run is withdrawn (Sequencer::discardPrepared())
//     and the activity ended.
// A STOP that arrives at any point after `e` was taken therefore wins: the
// start returns `aborted` or its job ends "stopped" without moving. After a
// successful jog start the handler checks once more that the caller still
// holds the control token and its connection is still open, else it stops
// that session (a takeover / disconnect raced the start).
// REQUIRED TEST (test/app, with an injected fake Plc that delays): `stop`
// executed between the state check and the start of jog.joint.start,
// move.joints and program.run - nothing is written to D100-D126 after the
// STOP except the stop itself.
//
// COMMANDS: handleCommand() looks the command up in app/command_table.hpp,
// applies the checks in the order given there, then dispatches. The
// semantics of every command are in docs/API.md section 5.
//   * `stop` (any role, any state): the STOP SEQUENCE; ALWAYS executed, the
//     reply says whether the STOP write was confirmed.
//   * onDisconnect: if that connection holds the control token -> the token
//     is dropped at once, the jog stop of the session active at that moment
//     (JogController::stop(reason, session)) is handed to app's own stop
//     lane (one thread that runs nothing else), `control` event. Decided in
//     the integration round: NOT HttpServer::postUrgent - the server's urgent
//     lane is ONE thread shared with every client's `stop`, and a jog stop
//     blocks up to ~150 ms for the D212.7 confirmation; on the own lane it
//     never delays somebody's STOP. A running program / go-to is NOT stopped
//     by a disconnect (see OPEN_ISSUES.md).
//   * motion commands start a job on the JobRunner and return at once;
//     progress and the result arrive through state frames and events. app/
//     emits `job_done` / `program_finish` from the job's result.
//   * `reset` waits up to 1 s for the status to clear ON ITS POOL THREAD and
//     then replies (it delays only later ordinary commands of the same
//     connection; `stop` overtakes it).
//   * `plc.connect` and `motionlog.stop` reply at once and finish on the
//     connector thread (events `plc_connect`, `motion_log`).
//   * commands that need the tool pose (points.teach, program.step.record,
//     calib.add_sample) use motion::verifiedTipPose() on their pool thread
//     and are refused with no_pose while JointStatePublisher::conflict().
//
// CONNECT SEQUENCE (connector thread; operator connect, auto-connect at
// start-up and after every background re-connect of the driver):
//   1. PlcDriver::connect() (an injected Plc is taken as it is).
//   2. Plc::isSimulator(), retried once after 200 ms when it gave no answer:
//        configured SIM (sim.enabled) and the peer IS the simulator -> core.sim = true;
//        configured SIM and it is not (or no answer)   -> disconnect, event
//          plc_connect {ok:false}, text "SIM mode, but the peer at <ip:port>
//          is not robot_mitsu_plcsim - refusing to drive it" (code sim_only);
//        configured REAL and the peer is the simulator -> stay connected,
//          core.sim = TRUE and a notice "REAL mode is configured, but
//          <ip:port> is the PLC simulator";
//        configured REAL, not the simulator / no answer -> core.sim = false.
//      The SIM / REAL badge of the UI shows this verified value.
//   3. unless monitor-only: VariableStore::mirrorAll() (ONE write, through
//      Plc::mirrorVariables).
//   4. event plc_connect.
//   A background re-connect never acknowledges a watchdog trip and never
//   leaves FAULT by itself (core_state.hpp R3).
//
// EVENTS: every Event of plc / store / motion / seq / core gets a sequence
// number and goes (a) to the motion log, all levels; (b) from Info up, to
// the clients as an `event` frame - source "auth" to engineers only
// (Broadcaster::broadcastMinRole) - and into the HISTORY: two rings, 500
// events of level warn / error and 500 of level info, so that a looping
// program cannot push the reason of a stop out (`log.history`).
// PLANNED PATH: the newest PlannedPath is kept (not in the history); its
// revision is `path_rev` of the state frame, `path.get` returns it.
//
// START-UP (init): resolve config -> load runtime settings -> load points /
// variables (their warnings become the sticky `notice`) -> rclcpp helpers ->
// server start (the LISTEN RULE may refuse) -> auto_connect / sim connect.
// SHUTDOWN: STOP SEQUENCE -> stop server -> PLC disconnect -> executor stop.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include <nlohmann/json_fwd.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/app/core_ports.hpp"
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"
#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::app {

struct CoreAppOptions {
  /// false: do not start the HTTP server (unit tests drive handleCommand()
  /// directly and pass a fake Broadcaster).
  bool start_server{true};
  /// false: do not spin an executor thread (tests without ROS traffic).
  bool spin_node{true};
  /// When set, frames go here instead of the HttpServer's hub.
  server::Broadcaster* broadcaster{nullptr};

  // ---- injection for tests (all three must outlive the CoreApp) -------------
  // With these, the whole command path  app -> seq -> motion -> plc  can be
  // exercised without move_group: against robot_mitsu_plcsim (a real
  // PlcDriver the test owns, or the app's own driver with sim.enabled) and
  // the toy planner of test/support/toy_kinematics.hpp.
  /// Used instead of MoveItClient.
  motion::Planner* planner{nullptr};
  /// Used instead of TcpPoseProvider.
  motion::PoseSource* pose{nullptr};
  /// Used instead of the owned PlcDriver. plc.connect / plc.disconnect then
  /// do not open or close anything: they run the CONNECT SEQUENCE from step
  /// 2 / the STOP SEQUENCE against the injected object, whose link state is
  /// whatever the test made it.
  plc::Plc* plc{nullptr};

  // ---- added by the app implementer (all optional, defaults = production) ----
  /// Seams to store / motion / seq / the account side of server
  /// (app/core_ports.hpp). A null member = the real adapter. With them the
  /// command layer is tested without the lower modules being finished.
  CorePorts ports;
  /// false: init() does not read <data_dir>/settings.json (coreMain() has
  /// already applied it, with the command line on top - config.hpp PRECEDENCE).
  bool load_runtime_settings{true};
  /// Extra text for the sticky start-up notice (coreMain(): the warning of a
  /// corrupt settings.json).
  std::string startup_notice;
  /// Test hook: called on the handler's thread AFTER the central checks 1-5
  /// of command_table.hpp passed and BEFORE the command's own handler runs
  /// (the REQUIRED TEST "stop between the state check and the start").
  std::function<void(const std::string& cmd)> after_checks;
  /// Final round (DEP-5, additive). The persistent event log
  /// <paths.logs_dir>/events-YYYYMMDD.jsonl (app/event_log.hpp) is written
  /// whenever the HTTP server is started (production). true: also without
  /// the server - a unit test that points paths.logs_dir at a temp directory.
  bool event_log{false};
};

class CoreApp final : public server::CommandHandler {
 public:
  /// `node` is created by main() after rclcpp::init. It may be null when
  /// CoreAppOptions injects the planner and the pose source (unit tests
  /// without ROS): then no ROS helper is created and no executor is spun.
  CoreApp(CoreConfig config, rclcpp::Node::SharedPtr node, CoreAppOptions options = {});
  ~CoreApp() override;
  CoreApp(const CoreApp&) = delete;
  CoreApp& operator=(const CoreApp&) = delete;

  /// START-UP. On an error nothing keeps running.
  Status init();
  /// The main loop; returns the process exit code after requestShutdown()
  /// (SIGINT / SIGTERM / rclcpp shutdown).
  int run();
  /// Thread-safe, async-signal-safe (sets an atomic flag).
  void requestShutdown();
  /// SHUTDOWN (also called by the destructor).
  void shutdown();

  /// One main-loop iteration (public for tests). `now_s` = rmc::steadyNowS()
  /// (monotonic; the wall-clock `t` of the frames is taken separately).
  void tick(double now_s);

  // ---- server::CommandHandler ----
  void onConnect(const server::ClientInfo& client) override;
  void onDisconnect(const server::ClientInfo& client) override;
  void onAuthEvent(const server::AuthEvent& event) override;
  server::CommandReply handleCommand(const server::ClientInfo& client, const std::string& cmd,
                                     const nlohmann::json& args, const server::CommandMeta& meta) override;

  // ---- introspection (tests, diagnostics) ----
  CoreState state() const;
  const CoreConfig& config() const;
  /// The newest state frame input (what buildStateFrame() would get now).
  StateFrameInput stateInput() const;
  /// Port the HTTP server listens on (0 when not started).
  int serverPort() const;
  /// Block until the connector thread has nothing queued or running (tests:
  /// after plc.connect / motionlog.stop). false on timeout. Also waits for
  /// the app's stop lane (the jog stop of a closed connection).
  bool waitConnectorIdle(int timeout_ms);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// main() of the robot_mitsu_core executable: parse the CLI, load the config,
/// rclcpp::init, CoreApp, signal handlers, run(). Returns the exit code.
int coreMain(int argc, char** argv);

}  // namespace rmc::app
