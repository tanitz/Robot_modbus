// robot_mitsu_core/app/config.hpp
//
// Core configuration. FORMAT: JSON (not YAML - see OPEN_ISSUES.md), parsed
// with nlohmann/json with comments allowed (// and /* */), so the example
// file can be annotated. Every key is optional; a missing key keeps the
// default below. An UNKNOWN key or a value of the wrong type / range is an
// error naming the key ("server.port: must be a whole number 1..65535") -
// a typo must not silently fall back to a default.
//
// FILE LAYOUT (config/core.example.json shows every key):
//   { "plc": {...}, "sim": {...}, "server": {...}, "paths": {...},
//     "motion": {...}, "ros": {...}, "state_rate_hz": 20 }
//
// PRECEDENCE: defaults < config file < <data_dir>/settings.json (the
// run-time settings an engineer changed from the UI, see RuntimeSettings)
// < command line (--sim, --sim-port, --listen, --port, --data-dir, --plc-ip,
//   --plc-port, --auto-connect).
//
// WHERE EVERY KEY GOES (so that no key is read and then dropped):
//   plc.*, sim.*               plcConfigOf() -> plc::PlcConfig
//   server.*                   serverConfigOf() -> server::ServerConfig,
//                              sessionConfigOf() -> server::SessionConfig,
//                              users_file -> UserDb, audit_keep_days -> AuditLog
//   paths.*                    the stores, MotionLog, the HTTP mounts
//   motion.jog_keepalive_timeout_ms, cart_jog_prefill
//                              jogOptionsOf() -> motion::JogOptions (JogDeps)
//   motion.movel_prefill       ladderOptionsOf() -> motion::LadderOptions
//                              (SequencerDeps::ladder, move.pose linear)
//   motion.*_speed_*           argument clamps of the commands + hello.limits / defaults
//   motion.motion_log_*        MotionLog
//   ros.*_timeout_ms           plannerTimeoutsOf() -> motion::PlannerTimeouts (MoveItClient)
//   ros.joint_state_rate_hz    JointStatePublisher
//   state_rate_hz              the main loop
#pragma once

#include <array>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/server/http_server.hpp"

namespace rmc::app {

struct PlcSection {
  std::string ip{"192.168.3.250"};
  int port{502};
  int unit_id{1};
  bool auto_connect{false};        ///< connect at start-up (and keep reconnecting)
  std::array<bool, kNumJoints> invert{plc::reg::kDefaultInvert};
  double servo_max_dps{plc::reg::kServoMaxDpsDefault};
  int connect_timeout_ms{1000};
  int response_timeout_ms{300};
  int status_period_ms{10};
  int status_period_busy_ms{20};
  int heartbeat_period_ms{50};
  int lost_after_ms{300};
  bool ack_trip_on_connect{true};
  bool ct_single_write{true};
  /// -> PlcConfig::ct_shape_zero_travel (OPEN_ISSUES PL1): an axis stops at
  /// its own last moving point of a CT block. (Added by the app implementer.)
  bool ct_shape_zero_travel{true};
  /// -> PlcConfig::scan_frozen_ms (final round, SAF-3): the PLC scan counter
  /// D220 standing still for this long while the PLC answers = FAULT
  /// plc_frozen. 0 = check off; else 100..10000.
  int scan_frozen_ms{300};
};

struct SimSection {
  bool enabled{false};             ///< SIM mode: talk to robot_mitsu_plcsim instead of the FX5U
  std::string host{"127.0.0.1"};
  int port{1502};
  int unit_id{1};
};

struct ServerSection {
  /// An IP address. Anything that is not a loopback IP (also "0.0.0.0", "::"
  /// and host names) is "non-loopback": it needs an account in users_file
  /// and TLS (or allow_insecure_remote) - server/http_server.hpp LISTEN RULE.
  std::string listen_address{"127.0.0.1"};
  int port{8080};
  bool tls{false};
  std::string tls_cert;            ///< PEM file
  std::string tls_key;             ///< PEM file
  /// true: accept a non-loopback listen WITHOUT TLS (passwords and cookies in
  /// clear text). The UI then shows a permanent warning (hello.insecure).
  bool allow_insecure_remote{false};
  /// "" = ~/.config/robot_mitsu_core/users.json (NOT under data_dir: the
  /// default data_dir is a git work tree).
  std::string users_file;
  /// Role of loopback clients without a login: none | viewer | operator |
  /// engineer. "none" = loopback clients must log in too - REQUIRED when a
  /// reverse proxy / port forward sits in front of the core.
  std::string local_role{"operator"};
  std::string web_root;            ///< "" = <share>/robot_mitsu_core/web (ament index)
  std::string hostnames;           ///< CSV of DNS names the UI is opened with (Host allow-list); IP literals and localhost need no entry
  std::string extra_origins;       ///< CSV of additional allowed Origin values
  int session_ttl_s{12 * 3600};
  int session_idle_s{30 * 60};     ///< no user activity for this long ends a session
  int threads{2};                  ///< I/O threads
  int command_threads{4};          ///< command pool (>= 2)
  int max_clients{16};             ///< WebSockets in total
  int max_clients_per_user{4};     ///< WebSockets per account
  int audit_keep_days{90};         ///< daily audit files kept (0 = all)
};

struct PathsSection {
  /// Root of the operator's data. "~" is expanded. The old GUI keeps its
  /// files in the workspace root, so pointing data_dir there shares programs
  /// and points with it.
  std::string data_dir{"~/Robot_mitsu"};
  std::string programs_dir;        ///< "" = <data_dir>/programs
  std::string variable_dir;        ///< "" = <data_dir>/variable (global_points.json, variables.json)
  std::string logs_dir;            ///< "" = <data_dir>/logs (audit-YYYYMMDD.jsonl)
  std::string motion_logs_dir;     ///< "" = <data_dir>/motion_logs
  std::string urdf_file;           ///< "" = <share>/robot_mitsu_description/urdf/robot_mitsu_szgh_2.urdf
  std::string meshes_dir;          ///< "" = <share>/robot_mitsu_description/meshes
};

struct MotionSection {
  int default_speed_pct{30};          ///< initial speed of the jog / go-to panels
  int max_speed_pct{100};             ///< upper clamp for every % speed a client may ask for
  double cart_speed_mms_default{50.0};
  double cart_speed_mms_max{250.0};   ///< hard cap 250 (ISO 10218-1 reduced speed)
  double bend_speed_dps_default{5.0};
  double bend_speed_dps_max{15.0};
  int jog_keepalive_timeout_ms{300};  ///< -> motion::JogOptions::keepalive_timeout_ms (150..2000)
  int movel_prefill{12};              ///< -> motion::LadderOptions::prefill (program MOVEL / BEND)
  int cart_jog_prefill{6};            ///< -> motion::JogOptions::prefill
  int motion_log_rate_hz{25};         ///< track-page sample rate
  int motion_log_keep{100};           ///< saved motion-log sessions kept; older ones are deleted at the next save (0 = all)
  /// Final round (DEP-9). Total size of the saved motion logs, MB: after a
  /// save the OLDEST sessions are deleted until the directory is below it
  /// (the session just saved is never deleted). 0 = no size cap.
  int motion_log_max_mb{500};
  /// A recording is stopped and saved by itself after this many minutes
  /// (rows are buffered in RAM until the save). 0 = only the row limit.
  int motion_log_max_minutes{120};
};

/// Final round (SAF-6 / OPEN_ISSUES B3).
struct AppSection {
  /// What happens to a running program / go-to / bend when the client that
  /// holds the control token DISCONNECTS (or is kicked):
  ///   "continue"  it keeps running (default - the behaviour so far);
  ///   "pause"     a running program is paused (a go-to / bend cannot be
  ///               paused and is stopped);
  ///   "stop"      THE STOP SEQUENCE.
  /// A jog always ends with the control (deadman layer 2), whatever is set.
  std::string on_control_lost{"continue"};
};

struct RosSection {
  std::string node_name{"robot_mitsu_core"};
  double joint_state_rate_hz{50.0};
  int cartesian_timeout_ms{10000};    ///< -> motion::PlannerTimeouts::cartesian_ms
  int ik_timeout_ms{2000};            ///< -> motion::PlannerTimeouts::ik_ms
  int fk_timeout_ms{1000};            ///< -> motion::PlannerTimeouts::fk_ms
};

struct CoreConfig {
  PlcSection plc;
  SimSection sim;
  ServerSection server;
  PathsSection paths;
  MotionSection motion;
  RosSection ros;
  AppSection app;
  int state_rate_hz{20};

  // ---- derived (filled by resolveConfig) ----
  std::string config_file;         ///< where it was loaded from ("" = defaults)
};

/// The subset an engineer may change at run time (`settings.set`), persisted
/// in <data_dir>/settings.json and applied over the config file at start-up.
struct RuntimeSettings {
  std::string plc_ip;
  int plc_port{502};
  int plc_unit_id{1};
  bool plc_auto_connect{false};
  double servo_max_dps{plc::reg::kServoMaxDpsDefault};
  int default_speed_pct{30};
  double cart_speed_mms_default{50.0};
};

CoreConfig defaultConfig();

/// true when server.listen_address parses as a loopback IP (127.0.0.0/8, ::1).
/// Wildcards, other addresses and host names ("localhost" included) are not:
/// the LISTEN RULE of server/http_server.hpp. (Added by the app implementer;
/// `hello.insecure` = !listenIsLoopback && !server.tls.)
bool listenIsLoopback(const CoreConfig& config);

/// Parse a config file (see FORMAT). Errors: io_error, invalid_file with the
/// key path in the message.
Result<CoreConfig> loadConfigFile(const std::string& path);
/// Parse config JSON text (for tests).
Result<CoreConfig> parseConfig(const std::string& json_text);
/// Complete JSON of a config (every key), for `settings.get` and --print-config.
nlohmann::json configToJson(const CoreConfig& config);

/// Expand "~", fill the empty derived paths from data_dir and the ament
/// index (users_file from ~/.config/robot_mitsu_core), validate cross-field
/// rules (tls needs cert + key; local_role is "none" or a role name; ports
/// and thread counts in range; a non-loopback listen_address without tls
/// needs allow_insecure_remote). Does not touch the file system except for
/// the ament index lookup.
Status resolveConfig(CoreConfig& config);

/// Apply the command line on top (argv without ROS arguments). Recognised:
///   --config <file>  --sim  --no-sim  --sim-port <n>  --listen <addr>
///   --port <n>  --data-dir <dir>  --plc-ip <ip>  --plc-port <n>
///   --auto-connect  --print-config  --help
/// (--sim sets sim.enabled, which also means "connect at start-up".)
/// Unknown options are an error. `config_path_out` receives --config.
struct CliOptions {
  std::string config_path;
  bool print_config{false};
  bool help{false};
  std::vector<std::string> overrides;  ///< "key=value" pairs produced from the flags, in order
};
Result<CliOptions> parseCli(const std::vector<std::string>& args);
Status applyCli(CoreConfig& config, const CliOptions& options);

RuntimeSettings runtimeSettingsOf(const CoreConfig& config);
void applyRuntimeSettings(CoreConfig& config, const RuntimeSettings& settings);
/// <data_dir>/settings.json; a missing file is ok (no change); a corrupt one
/// is backed up (store::backupCorrupt) and ignored with a warning message in
/// the returned status text (still ok()).
Status loadRuntimeSettings(CoreConfig& config);
Status saveRuntimeSettings(const CoreConfig& config);
/// Final round (DEP-7). Which run-time settings differ between two stages of
/// the PRECEDENCE chain, as "plc.ip 10.9.9.9 (configuration file:
/// 192.168.3.250)" items joined by ", "; "" when nothing differs. `lower` =
/// the values before <data_dir>/settings.json was applied, `effective` =
/// after it.
std::string describeSettingsOverride(const RuntimeSettings& lower, const RuntimeSettings& effective);
/// One line for the start-up log: the address the core will connect to and
/// where it comes from, e.g. "PLC 10.9.9.9:5020 unit 3 (from <dir>/settings.json)",
/// "PLC simulator 127.0.0.1:1502 unit 1 (SIM mode)". `source` = "command
/// line" / "<file>" / "built-in default".
std::string plcEndpointText(const CoreConfig& config, const std::string& source);
/// Validate + apply a `settings.set` patch object ({"plc_ip":..,"plc_port":..,
/// "plc_unit_id":..,"plc_auto_connect":..,"servo_max_dps":..,
/// "default_speed_pct":..,"cart_speed_mms_default":..}). Unknown key / bad
/// value -> bad_args naming the key; nothing is applied then.
Status patchRuntimeSettings(RuntimeSettings& settings, const nlohmann::json& patch);
nlohmann::json runtimeSettingsToJson(const RuntimeSettings& settings);

/// PlcConfig for the driver: the real PLC, or the simulator when sim.enabled.
plc::PlcConfig plcConfigOf(const CoreConfig& config);

// ---- the config -> module option mappings (see WHERE EVERY KEY GOES) ---------
motion::JogOptions jogOptionsOf(const CoreConfig& config);
/// kMoveLPrefill replaced by motion.movel_prefill; everything else default.
motion::LadderOptions ladderOptionsOf(const CoreConfig& config);
motion::PlannerTimeouts plannerTimeoutsOf(const CoreConfig& config);
server::SessionConfig sessionConfigOf(const CoreConfig& config);
/// Everything of ServerConfig that comes from the configuration: address,
/// port, TLS, local_role, hostnames, origins, thread counts, hub limits,
/// urgent_cmds = kUrgentCommands, sim. The caller adds web_root mounts /
/// file routes, core_version and ui_build.
server::ServerConfig serverConfigOf(const CoreConfig& config);
/// Build id of the web UI: a short hash over the relative path, size and
/// mtime of every file under `web_root` ("" when the directory is missing).
/// /api/version and `hello` carry it as `ui`.
std::string uiBuildId(const std::string& web_root);

}  // namespace rmc::app
