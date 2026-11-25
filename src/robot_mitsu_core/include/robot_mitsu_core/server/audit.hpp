// robot_mitsu_core/server/audit.hpp
//
// Audit log: one JSON object per line in <dir>/audit-YYYYMMDD.jsonl (local
// date; a new file every day; append only; fsync is NOT forced per line, the
// stream is flushed per line). Files are created with mode 0640. When a new
// day's file is opened, all but the newest `keep_files` (90) audit-*.jsonl
// files are deleted, so the directory is bounded.
//
// LINE FORMAT:
//   {"t":"2026-11-19T14:03:22.512+07:00","user":"eng1","role":"engineer",
//    "remote":"192.168.3.20:51234","conn":7,"cmd":"program.run",
//    "ok":true,"args":{"loop":false}}
//   {"t":...,"user":"op1",...,"cmd":"jog.joint.start","ok":false,
//    "error":"no_control","text":"control token required","args":{...}}
// `args` is the command's args object with every key containing "password"
// replaced by "***" and the whole object cut to kMaxArgsBytes (then
// "args_truncated": true). HTTP logins / logouts are written with cmd
// "http.login" / "http.logout" (failed logins included, without the
// password; the ATTEMPTED name of a failed login is in `user`), POST
// /api/stop with cmd "stop" and conn 0.
//
// HOSTILE INPUT (binding - the lowest role can make the core write here):
//   * `user` and `cmd` are cut to kMaxNameBytes (64), `text` to
//     kMaxTextBytes (256); bytes that are not valid UTF-8 are replaced
//     (json dump with error_handler_t::replace - write() never throws);
//   * `args` never exceeds the nesting depth kMaxJsonDepth: the server's
//     parser refuses deeper frames before a handler or the audit log sees
//     them, and redactArgs() itself replaces anything deeper by the string
//     "<too deep>" instead of recursing;
//   * repeated identical refusals carry `"repeats": n` (AuditEntry::repeats):
//     the server writes at most one line per second for the same
//     (connection, cmd, error code).
//     (final round, SEC-2) Only IDENTICAL refusals are merged, and a line
//     is never filed under the name of another command. A connection gets
//     256 distinct (cmd, code) per second their own line each (more than its
//     command rate limit lets through); HTTP refusals 256 distinct (address,
//     cmd, code) in total. Beyond that the further DIFFERENT refusals of
//     that second are written as one summary line:
//       {"cmd":"*","ok":false,"error":"merged","text":"...",
//        "args":{"merged":{"<cmd>|<code>":<count>, ... at most 16},"others":<count>}}
//     (HTTP: the keys are "<address>|<cmd>|<code>").
//
// THREADING: thread-safe; write() never throws. A write error is reported
// once on stderr and through lastError(); commands are NOT refused because
// the audit disk is full.
//
// (final round, DEP-6) A write failure must not stay on stderr only: the
// audit trail would stop silently while the cell keeps running. health()
// gives a counter and the time / text of the last failure; the application
// polls it (e.g. once a second, it is one mutex and a few copies) and raises
// an operator notice / error event when `failures` grew or `failing` is set,
// and may clear the notice when `failing` is false again.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::server {

inline constexpr int kMaxArgsBytes = 2048;
inline constexpr int kMaxNameBytes = 64;
inline constexpr int kMaxTextBytes = 256;
inline constexpr int kAuditKeepFiles = 90;

struct AuditEntry {
  std::string user;
  Role role{Role::None};
  std::string remote_addr;
  uint64_t conn_id{0};
  std::string cmd;
  bool ok{true};
  std::string error_code;
  std::string error_text;
  std::shared_ptr<const nlohmann::json> args;  ///< may be null
  uint32_t repeats{0};  ///< identical refusals suppressed since the previous line (0 = key omitted)
};

/// (final round) What became of the entries so far - see AuditLog::health().
struct AuditHealth {
  bool failing{false};            ///< the newest attempt to write failed (same condition as !lastError().empty())
  uint64_t failures{0};           ///< failed operations since start: an entry that was NOT written, or an old file that could not be pruned; never reset
  uint64_t written{0};            ///< entries written since start
  std::string last_failure_text;  ///< "<path>: <reason>" of the newest failure; kept after a later success
  std::string last_failure_time;  ///< its local time, ISO 8601 like "t" of a line ("" = none so far)
  int64_t last_failure_unix_ms{0};  ///< the same instant, ms since the epoch (0 = none so far)
};

class AuditLog {
 public:
  /// `dir` is created when missing (<data_dir>/logs). An empty dir disables
  /// the log (tests). `keep_files`: daily files kept (0 = keep all).
  explicit AuditLog(std::string dir, int keep_files = kAuditKeepFiles);
  ~AuditLog();
  AuditLog(const AuditLog&) = delete;
  AuditLog& operator=(const AuditLog&) = delete;

  void write(const AuditEntry& entry);
  /// Path of the file being written today ("" when disabled).
  std::string currentFile() const;
  /// "" while the newest write succeeded, else its error.
  std::string lastError() const;
  /// (final round) Counters and the last failure; thread-safe, cheap.
  AuditHealth health() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// The redaction + truncation described above (pure; used by write()).
nlohmann::json redactArgs(const nlohmann::json& args);

}  // namespace rmc::server
