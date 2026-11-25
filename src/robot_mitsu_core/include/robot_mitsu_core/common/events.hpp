// robot_mitsu_core/common/events.hpp
//
// Event / log callback shared by plc/, store/, motion/, seq/ and app/.
// HEADER-ONLY, complete. Port of PlcServo.event_log + MainWindow.log_event +
// the status-bar messages of the reference.
//
// One Event becomes (in app/):
//   * a WebSocket `event` frame for the UI message log when level >= Info;
//   * a row of the motion log "events" page (code = event, text = detail)
//     at every level, while a motion log is recording.
#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace rmc {

enum class Level { Debug = 0, Info = 1, Warn = 2, Error = 3 };

struct Event {
  Level level{Level::Info};
  std::string source;  ///< "plc" | "store" | "motion" | "seq" | "core" | "auth"
  std::string code;    ///< machine name, snake_case, e.g. "ct_point", "step_dispatch"
  std::string text;    ///< human text / key=value detail string
};

/// May be called from ANY thread (I/O thread, worker, executor). The sink
/// must be thread-safe and must not block (app/ queues the event).
///
/// RE-ENTRANCY (binding for every emitter in plc/, store/, motion/, seq/):
/// an EventSink / PathSink is NEVER called while the emitter holds one of its
/// own locks. A sink may therefore call the emitter's non-blocking getters
/// (app/ calls Sequencer::currentStepLabel() to stamp motion-log rows,
/// JogController::status(), Plc::snapshot()). A sink must still not call a
/// blocking method of the emitter (for the PLC driver: no [S] / [L] call from
/// a sink that runs on the I/O thread).
using EventSink = std::function<void(const Event&)>;

/// Planned-path hook (port of MainWindow.log_path_points): the joint
/// waypoints (model DEGREES, start point first) of a block that is about to
/// run and the planned duration INTO each waypoint (seconds; times[0] = 0).
/// app/ keeps the newest one for the 3D view (state key `path_rev`, command
/// `path.get`) and writes it to the motion log. Called once per block, BEFORE
/// the block is loaded: by runCtPath for every CT block and by moveJoints
/// for a classic move (two points: current, target; times {0, 0}).
struct PlannedPath {
  std::string label;                   ///< step label ("3:L003") or job name ("jog x+")
  std::vector<std::array<double, 6>> points_deg;
  std::vector<double> times_s;         ///< same length as points_deg
};
using PathSink = std::function<void(const PlannedPath&)>;

}  // namespace rmc
