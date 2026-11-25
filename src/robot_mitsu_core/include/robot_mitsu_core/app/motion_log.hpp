// robot_mitsu_core/app/motion_log.hpp
//
// Motion-analysis log: three CSV pages per session, same format as the old
// GUI (gui/gui_main.py _toggle_log, log_path_points, _log_sample, log_event):
//
//   <base>_path.csv    step,t_s,j1_path_deg..j6_path_deg
//                      the PLANNED joint path of every block (one row per
//                      waypoint; t = dispatch time + cumulative planned time)
//   <base>_track.csv   step,t_s,j1_target_deg..j6_target_deg,
//                      j1_actual_deg..j6_actual_deg,status_word,alarm_word
//                      run-time samples at `rate_hz` (target = the most
//                      recent point_move / CT waypoint, "nan" when none)
//   <base>_events.csv  step,t_s,event,detail
//                      every Event of plc / motion / seq / core (all levels)
//   <base> = <dir>/motion_YYYYMMDD_HHMMSS (local time of start()).
// t_s = seconds since start(), 4 decimals; angles 4 decimals; standard CSV
// quoting. Rows are kept in memory and written by stop() (as in the
// reference); recording stops by itself with a warning event at
// kMaxRows rows per page.
//
// THREADING: thread-safe. The add* calls are cheap (append under a mutex)
// and may come from the I/O thread, the worker and the main loop. stop()
// WRITES THE FILES (up to 3 x kMotionLogMaxRows rows) and can take seconds:
// app/ calls it from its helper thread, never from a command handler - the
// `motionlog.stop` command replies at once and the result arrives as the
// `motion_log` event.
// RETENTION: after a successful stop() only the newest `keep_sessions`
// sessions (a session = the files sharing one <base>) are kept in `dir`.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"

namespace rmc::app {

inline constexpr size_t kMotionLogMaxRows = 2000000;

struct MotionLogSaved {
  std::string base_name;                 ///< "motion_20261119_140322"
  std::array<std::string, 3> files;      ///< file names (no directory): path, track, events; "" when a page had no rows
  std::array<uint64_t, 3> rows{0, 0, 0};
};

struct MotionLogFile {
  std::string name;
  int64_t size_bytes{0};
  int64_t mtime_s{0};
};

class MotionLog {
 public:
  /// `keep_sessions` = config motion.motion_log_keep (0 = keep all).
  explicit MotionLog(std::string dir, int keep_sessions = 100);
  ~MotionLog();
  MotionLog(const MotionLog&) = delete;
  MotionLog& operator=(const MotionLog&) = delete;

  /// Begin a session (clears the buffers). Errors: busy when already active.
  Status start();
  /// End the session and write the pages that have rows (BLOCKING file I/O,
  /// see THREADING). Recording ends at once; the rows are frozen. Errors:
  /// bad_state (not active), io_error. "no rows captured" is ok with empty
  /// files.
  Result<MotionLogSaved> stop();
  /// "<dir-less base>" of the session being recorded ("motion_20261119_140322"), "" when idle.
  std::string currentBase() const;
  bool active() const;
  uint64_t rows() const;  ///< total rows buffered (all pages)
  /// true once a page reached kMotionLogMaxRows during the active session:
  /// the rows are frozen (further add* calls are dropped) until stop(). app/
  /// then emits the warning event and saves the session. (Added by the app
  /// implementer.)
  bool full() const;
  /// Final round (DEP-9, additive). `max_total_mb`: after a successful stop()
  /// the OLDEST sessions are deleted until the saved logs in `dir` take less
  /// than this (the session just written is never deleted); 0 = no size cap.
  /// `max_duration_s`: timedOut() turns true once the active session is
  /// older than this (0 = never) - app/ then stops and saves it like a full
  /// one. Call before start(); thread-safe.
  void setLimits(int max_total_mb, double max_duration_s);
  /// true while the active session has been recording for longer than
  /// max_duration_s.
  bool timedOut() const;

  void addPath(const PlannedPath& path);
  void addSample(const std::string& step, const std::optional<Joints6>& target_deg, const Joints6& actual_deg,
                 uint32_t status_word, int32_t alarm_code);
  void addEvent(const std::string& step, const std::string& event, const std::string& detail);

  /// Saved files, newest first (for `motionlog.list`; downloads go through
  /// GET /api/motion_logs/<name>).
  std::vector<MotionLogFile> list() const;
  const std::string& dir() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::app
