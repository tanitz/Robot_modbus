// robot_mitsu_core/app/state_frame.hpp
//
// Builders of the two server -> client frame types (docs/API.md section 4).
// Pure functions: the schema lives HERE and in API.md, and a unit test keeps
// them identical. Every key is ALWAYS present (fixed shape); "no value" is
// null or an empty string / array as documented, never a missing key.
//
// UNITS in the frame: joints deg (model frame), positions mm, orientation
// rpy deg (sxyz), ages ms, times s (wall clock, seconds since the epoch).
// `time_s` is the WALL clock (for display); everything the core measures
// with (ages, graces, deadlines) uses rmc::steadyNowS().
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/app/control_token.hpp"
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"
#include "robot_mitsu_core/seq/sequencer.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::app {

inline constexpr int kApiVersion = 1;            ///< `v` of every frame; bumped on an incompatible change
inline constexpr const char* kApiVersionText = "1.0";

/// A manual motion job (go-to / bend / run-to-step is a program run, not this).
struct JobView {
  bool active{false};
  std::string kind;   ///< "" | "move.joints" | "move.pose" | "move.point" | "move.bend"
  std::string text;   ///< progress line ("Go to 'A3'...", "plan failed - waiting 4s then retrying 2/4")
  std::string phase;  ///< "" | "planning" | "moving" | "backoff" | "settle" | "rehome"
  std::string last_result;  ///< message of the last finished job
  bool last_ok{true};
  /// Final round (SAF-2, additive): peak tool speed (mm/s) of the running
  /// job when it is paced under the manual tool-speed cap (move.pose linear);
  /// 0 = no cap applies. Frame key `job.tip_speed_mms`; `job.text` says the
  /// same in words ("tool speed limited to 250 mm/s (...)").
  double tip_speed_mms{0.0};
};

/// The open program as shown in the frame (the steps travel with program.get).
struct ProgramView {
  std::string name;      ///< "" = unsaved
  uint64_t rev{0};       ///< increments with every change of the open program
  bool dirty{false};     ///< changed since load / save
  int steps{0};
};

struct StateFrameInput {
  uint64_t seq{0};
  double time_s{0.0};            ///< wall clock, seconds since the epoch

  // core
  CoreState state{CoreState::Disconnected};
  uint32_t fault_reasons{0};
  std::string fault_text;
  int32_t fault_alarm{0};        ///< `core.fault.alarm`: CoreStateMachine::faultAlarmCode() (added by the app implementer)
  /// What the core is REALLY connected to: Plc::isSimulator() of the current
  /// connection; while not connected, the configured mode (sim.enabled).
  bool sim{false};
  /// Sticky operator notice (data-file warnings, "SIM address in REAL mode"
  /// ...): `core.notice` = {"id": n, "text": "..."}; id 0 / "" when none. A
  /// new notice gets a new id; `notice.dismiss {id}` clears it for everyone.
  uint64_t notice_id{0};
  std::string notice;

  // plc
  plc::StatusSnapshot plc;       ///< also the source of joints.valid / target_deg / goal_deg
  plc::IoSnapshot io;
  plc::IoStats io_stats;         ///< -> `plc.io`
  std::string plc_ip;
  int plc_port{0};
  int plc_unit_id{0};
  bool plc_auto_connect{false};

  // pose
  std::optional<Pose> tcp;       ///< nullopt -> tcp.valid false

  // who
  std::optional<ControlHolder> control;
  int clients{0};

  // activities
  motion::JogStatus jog;
  JobView job;
  ProgramView program;
  seq::Progress progress;

  store::VarValues vars{};
  uint64_t vars_meta_rev{1};     ///< VariableMetaStore::revision() - the UI refetches `vars.meta.list` when it changes
  bool motion_log_active{false};
  bool motion_log_saving{false}; ///< motionlog.stop was accepted, the files are being written
  uint64_t motion_log_rows{0};
  bool moveit_ready{false};
  bool moveit_conflict{false};   ///< JointStatePublisher::conflict(): another node publishes /joint_states
  uint64_t points_rev{0};        ///< PointStore::revision() - the UI refetches points.list when it changes
  uint64_t path_rev{0};          ///< changes with every planned block (0 = none yet) - the UI fetches `path.get`
  uint64_t calib_rev{0};         ///< changes with every change of the calibration session - the UI fetches `calib.get`
};

/// The `state` frame object (docs/API.md 4.1).
nlohmann::json buildStateFrame(const StateFrameInput& in);

/// The `event` frame object (docs/API.md 4.2): {"type":"event","v":1,
/// "seq":..,"t":..,"level":"info","source":"seq","code":"step_dispatch",
/// "text":"MOVEL L003","data":{...}|null}.
nlohmann::json buildEventFrame(uint64_t seq, double time_s, const Event& event, const nlohmann::json* data = nullptr);

/// "debug" | "info" | "warn" | "error" (header-only, complete).
inline const char* levelName(Level level) {
  switch (level) {
    case Level::Debug: return "debug";
    case Level::Info: return "info";
    case Level::Warn: return "warn";
    case Level::Error: return "error";
  }
  return "info";
}
/// ["alarm","estop","watchdog","plc_lost","internal"] for the bits set.
std::vector<std::string> faultReasonNames(uint32_t reasons);

}  // namespace rmc::app
