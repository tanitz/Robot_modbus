// server/audit.hpp - the audit log (JSON lines, one file per local day).
//
// Every string that reaches a line comes from a client or from a handler:
// it is cut to a fixed size and serialised by the JSON library (control
// characters and line breaks are escaped, invalid UTF-8 is replaced), so one
// entry is always exactly one line and can not forge another one.
#include "robot_mitsu_core/server/audit.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <vector>

#include <nlohmann/json.hpp>

namespace rmc::server {

namespace {

using nlohmann::json;

std::string errnoText(int err) {
  char buf[128];
  return std::string(::strerror_r(err, buf, sizeof buf));
}

/// Cut to at most `max_bytes` without splitting a UTF-8 sequence.
std::string cutUtf8(const std::string& text, size_t max_bytes) {
  if (text.size() <= max_bytes) return text;
  size_t end = max_bytes;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) --end;
  return text.substr(0, end);
}

/// A JSON string literal; never throws (invalid UTF-8 is replaced by U+FFFD).
std::string quoted(const std::string& text) {
  return json(text).dump(-1, ' ', false, json::error_handler_t::replace);
}

std::string lowerAscii(std::string text) {
  for (char& c : text)
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
  return text;
}

json redactValue(const json& value, int depth) {
  if (value.is_object()) {
    if (depth > kMaxJsonDepth) return "<too deep>";
    json out = json::object();
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (lowerAscii(it.key()).find("password") != std::string::npos)
        out[it.key()] = "***";
      else
        out[it.key()] = redactValue(it.value(), depth + 1);
    }
    return out;
  }
  if (value.is_array()) {
    if (depth > kMaxJsonDepth) return "<too deep>";
    json out = json::array();
    for (const json& item : value) out.push_back(redactValue(item, depth + 1));
    return out;
  }
  return value;
}

/// Redacted args as JSON text of at most kMaxArgsBytes (+ quoting when cut).
std::string redactedText(const json& args, bool* truncated) {
  std::string text = redactValue(args, 1).dump(-1, ' ', false, json::error_handler_t::replace);
  *truncated = text.size() > static_cast<size_t>(kMaxArgsBytes);
  if (*truncated) text = quoted(cutUtf8(text, static_cast<size_t>(kMaxArgsBytes)));
  return text;
}

struct LocalTime {
  std::string stamp;  ///< 2026-11-19T14:03:22.512+07:00
  std::string day;    ///< 20261119
};

LocalTime localNow() {
  timespec ts{};
  ::clock_gettime(CLOCK_REALTIME, &ts);
  std::tm tm{};
  ::localtime_r(&ts.tv_sec, &tm);
  LocalTime out;
  char buf[160];
  const long offset = tm.tm_gmtoff;
  const long abs_offset = offset < 0 ? -offset : offset;
  std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%02d.%03ld%c%02ld:%02ld", tm.tm_year + 1900, tm.tm_mon + 1,
                tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec / 1000000, offset < 0 ? '-' : '+',
                abs_offset / 3600, (abs_offset % 3600) / 60);
  out.stamp = buf;
  std::snprintf(buf, sizeof buf, "%04d%02d%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
  out.day = buf;
  return out;
}

bool makeDirs(const std::string& dir, mode_t mode) {
  if (dir.empty() || dir == "/" || dir == ".") return true;
  struct stat st {};
  if (::stat(dir.c_str(), &st) == 0) return S_ISDIR(st.st_mode);
  const size_t slash = dir.find_last_of('/');
  if (slash != std::string::npos && slash > 0 && !makeDirs(dir.substr(0, slash), mode)) return false;
  return ::mkdir(dir.c_str(), mode) == 0 || errno == EEXIST;
}

/// "audit-YYYYMMDD.jsonl"
bool isAuditFileName(const char* name) {
  static const char kPrefix[] = "audit-";
  static const char kSuffix[] = ".jsonl";
  const size_t len = std::strlen(name);
  if (len != 6 + 8 + 6) return false;
  if (std::memcmp(name, kPrefix, 6) != 0 || std::memcmp(name + 14, kSuffix, 6) != 0) return false;
  for (int i = 6; i < 14; ++i)
    if (name[i] < '0' || name[i] > '9') return false;
  return true;
}

}  // namespace

struct AuditLog::Impl {
  Impl(std::string d, int keep) : dir(std::move(d)), keep_files(keep) {}
  ~Impl() {
    if (fd >= 0) ::close(fd);
  }

  const std::string dir;
  const int keep_files;
  mutable std::mutex mutex;
  int fd{-1};
  std::string day;        ///< day of the open file
  std::string file;       ///< its path
  std::string last_error;
  bool error_reported{false};
  // sticky record of failures, for health() (never cleared by a later success)
  uint64_t failures{0};
  uint64_t written{0};
  std::string last_failure_text;
  std::string last_failure_time;
  int64_t last_failure_unix_ms{0};

  void failLocked(const std::string& what) {
    last_error = what;
    ++failures;
    last_failure_text = what;
    try {
      last_failure_time = localNow().stamp;
    } catch (...) {
    }
    timespec ts{};
    ::clock_gettime(CLOCK_REALTIME, &ts);
    last_failure_unix_ms = static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
    if (!error_reported) {
      error_reported = true;  // once per episode; commands are never refused because of the audit disk
      std::fprintf(stderr, "[robot_mitsu_core] audit log: %s\n", what.c_str());
    }
  }

  void pruneLocked() {
    if (keep_files <= 0) return;
    DIR* d = ::opendir(dir.c_str());
    if (d == nullptr) return;
    std::vector<std::string> names;
    while (const dirent* entry = ::readdir(d))
      if (isAuditFileName(entry->d_name)) names.emplace_back(entry->d_name);
    ::closedir(d);
    if (names.size() <= static_cast<size_t>(keep_files)) return;
    std::sort(names.begin(), names.end());  // the date in the name sorts chronologically
    for (size_t i = 0; i + static_cast<size_t>(keep_files) < names.size(); ++i) {
      const std::string path = dir + "/" + names[i];
      if (::unlink(path.c_str()) != 0 && errno != ENOENT) failLocked(path + ": " + errnoText(errno));
    }
  }

  /// Make sure today's file is open. false = no file (error recorded).
  bool openLocked(const std::string& today) {
    if (fd >= 0 && day == today) return true;
    if (fd >= 0) {
      ::close(fd);
      fd = -1;
    }
    if (!makeDirs(dir, 0750)) {
      failLocked(dir + ": can not create the directory");
      return false;
    }
    const std::string path = dir + "/audit-" + today + ".jsonl";
    const int flags = O_WRONLY | O_APPEND | O_CLOEXEC | O_NOFOLLOW;
    int handle = ::open(path.c_str(), flags | O_CREAT | O_EXCL, 0640);
    if (handle >= 0) {
      ::fchmod(handle, 0640);  // exactly 0640 whatever the umask is
    } else if (errno == EEXIST) {
      handle = ::open(path.c_str(), flags);
    }
    if (handle < 0) {
      failLocked(path + ": " + errnoText(errno));
      return false;
    }
    struct stat st {};
    if (::fstat(handle, &st) != 0 || !S_ISREG(st.st_mode)) {
      ::close(handle);
      failLocked(path + ": not a regular file");
      return false;
    }
    fd = handle;
    day = today;
    file = path;
    pruneLocked();  // a new day's file was opened: keep the directory bounded
    return true;
  }
};

AuditLog::AuditLog(std::string dir, int keep_files) : impl_(new Impl(std::move(dir), keep_files)) {}
AuditLog::~AuditLog() = default;

void AuditLog::write(const AuditEntry& entry) {
  if (impl_->dir.empty()) return;
  try {
    const LocalTime now = localNow();
    std::string line;
    line.reserve(512);
    line += "{\"t\":" + quoted(now.stamp);
    line += ",\"user\":" + quoted(cutUtf8(entry.user, kMaxNameBytes));
    line += ",\"role\":" + quoted(roleName(entry.role));
    line += ",\"remote\":" + quoted(cutUtf8(entry.remote_addr, kMaxNameBytes));
    line += ",\"conn\":" + std::to_string(entry.conn_id);
    line += ",\"cmd\":" + quoted(cutUtf8(entry.cmd, kMaxNameBytes));
    line += entry.ok ? ",\"ok\":true" : ",\"ok\":false";
    if (!entry.ok) {
      line += ",\"error\":" + quoted(cutUtf8(entry.error_code, kMaxNameBytes));
      line += ",\"text\":" + quoted(cutUtf8(entry.error_text, kMaxTextBytes));
    }
    if (entry.repeats > 0) line += ",\"repeats\":" + std::to_string(entry.repeats);
    if (entry.args) {
      bool truncated = false;
      line += ",\"args\":" + redactedText(*entry.args, &truncated);
      if (truncated) line += ",\"args_truncated\":true";
    }
    line += "}\n";

    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->openLocked(now.day)) return;
    // one write() per line on an O_APPEND descriptor: lines never interleave
    size_t done = 0;
    while (done < line.size()) {
      const ssize_t n = ::write(impl_->fd, line.data() + done, line.size() - done);
      if (n < 0) {
        if (errno == EINTR) continue;
        impl_->failLocked(impl_->file + ": " + errnoText(errno));
        ::close(impl_->fd);  // try a fresh open at the next entry
        impl_->fd = -1;
        return;
      }
      done += static_cast<size_t>(n);
    }
    ++impl_->written;
    impl_->error_reported = false;
    impl_->last_error.clear();
  } catch (...) {
    // never throws: an entry that can not be built (out of memory) is dropped
    try {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      impl_->failLocked("entry dropped (out of memory)");
    } catch (...) {
    }
  }
}

std::string AuditLog::currentFile() const {
  if (impl_->dir.empty()) return "";
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd >= 0) return impl_->file;
  return impl_->dir + "/audit-" + localNow().day + ".jsonl";
}

std::string AuditLog::lastError() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->last_error;
}

AuditHealth AuditLog::health() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  AuditHealth h;
  h.failing = !impl_->last_error.empty();
  h.failures = impl_->failures;
  h.written = impl_->written;
  h.last_failure_text = impl_->last_failure_text;
  h.last_failure_time = impl_->last_failure_time;
  h.last_failure_unix_ms = impl_->last_failure_unix_ms;
  return h;
}

nlohmann::json redactArgs(const nlohmann::json& args) {
  bool truncated = false;
  const std::string text = redactedText(args, &truncated);
  // `text` is valid JSON by construction (a dump, or a quoted cut of one)
  return json::parse(text, nullptr, /*allow_exceptions=*/false);
}

}  // namespace rmc::server
