// robot_mitsu_core/app/event_log.hpp
//
// ADDED in the final round (finding DEP-5). The persistent EVENT log: what
// went wrong and when, kept on disk so that a fault can be analysed after the
// core was restarted (the event history of the UI lives in memory only, the
// audit log holds commands only, and under `ros2 launch ... output='screen'`
// nothing the core prints is kept).
//
//   <dir>/events-YYYYMMDD.jsonl   (dir = paths.logs_dir, next to the audit log)
//   one JSON object per line, local date, append only, mode 0640:
//     {"t":"2026-11-20T14:03:22.512+0700","seq":812,"level":"error",
//      "source":"core","code":"core_state","text":"RUNNING -> FAULT: E-STOP active",
//      "data":{"from":"RUNNING","to":"FAULT","reasons":["estop"]}}
//
// WHAT IS WRITTEN (wanted()): every event of level warn or error, and the
// info events that mark a state change or the PLC link: core_state,
// plc_connect, plc_disconnect, link_online, link_reconnect, control,
// settings_changed. (job_done / program failures, faults, E-stop, alarms,
// plc_lost, plc_frozen, deadman, refused starts are warn / error already.)
//
// RETENTION: when a new day's file is opened, all but the newest `keep_files`
// events-*.jsonl files are deleted - the same rule and the same number
// (server.audit_keep_days) as the audit log. 0 = keep all.
//
// THREADING: add() never blocks on the disk and never throws: it appends to a
// bounded queue (kMaxQueued; when the disk is slower than the events, the
// oldest are dropped and counted - the next line that is written carries
// "dropped": n). ONE writer thread owns the file. A write error is reported
// once on stderr and through lastError(); nothing else depends on this log.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/events.hpp"

namespace rmc::app {

class EventLog {
 public:
  static constexpr size_t kMaxQueued = 4096;

  /// `dir` is created when missing. An empty dir disables the log.
  explicit EventLog(std::string dir, int keep_files = 90);
  /// Writes what is queued (bounded by ~2 s), then joins the writer.
  ~EventLog();
  EventLog(const EventLog&) = delete;
  EventLog& operator=(const EventLog&) = delete;

  /// true for the events this log keeps (see WHAT IS WRITTEN).
  static bool wanted(const Event& event);

  /// Queue one line. `time_s` = wall clock (seconds since the epoch), `seq` =
  /// the event's sequence number, `data` may be null. Any thread.
  void add(uint64_t seq, double time_s, const Event& event, const nlohmann::json* data);

  /// Block until everything queued so far is on disk (tests, shutdown).
  bool flush(int timeout_ms = 2000);
  /// Path of the file being written ("" when disabled / nothing written yet).
  std::string currentFile() const;
  /// "" or the newest write error (cleared by the next successful write).
  std::string lastError() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::app
