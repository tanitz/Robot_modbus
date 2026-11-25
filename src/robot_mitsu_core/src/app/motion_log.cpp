// app/motion_log.hpp - the motion-analysis log (three CSV pages per session).
// Port of gui/gui_main.py _toggle_log / log_path_points / _log_sample /
// log_event: rows are kept in memory and written when the session is stopped.
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <mutex>
#include <set>

#include "robot_mitsu_core/app/motion_log.hpp"
#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {

namespace fs = std::filesystem;

constexpr const char* kSuffix[3] = {"_path.csv", "_track.csv", "_events.csv"};

struct PathRow {
  std::string step;
  double t_s;
  Joints6 deg;
};
struct TrackRow {
  std::string step;
  double t_s;
  bool has_target;
  Joints6 target_deg;
  Joints6 actual_deg;
  uint32_t status_word;
  int32_t alarm_code;
};
struct EventRow {
  std::string step;
  double t_s;
  std::string event;
  std::string detail;
};

/// Standard CSV quoting (python csv.writer, QUOTE_MINIMAL): a field with a
/// comma, a quote or a line break is quoted, quotes are doubled.
void csvField(std::string& out, const std::string& text) {
  if (text.find_first_of(",\"\r\n") == std::string::npos) {
    out += text;
    return;
  }
  out += '"';
  for (char c : text) {
    if (c == '"') out += '"';
    out += c;
  }
  out += '"';
}

void csvNumber(std::string& out, double v) {
  if (!std::isfinite(v)) {
    out += "nan";
    return;
  }
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.4f", v);
  out += buf;
}

/// "motion_YYYYMMDD_HHMMSS[_n]" of a saved file name, "" when it is not one.
std::string sessionOf(const std::string& file_name) {
  if (file_name.rfind("motion_", 0) != 0) return "";
  for (const char* suffix : kSuffix) {
    const size_t n = std::strlen(suffix);
    if (file_name.size() > n && file_name.compare(file_name.size() - n, n, suffix) == 0)
      return file_name.substr(0, file_name.size() - n);
  }
  return "";
}

/// Length of "motion_YYYYMMDD_HHMMSS".
constexpr size_t kStampLen = 22;

/// Chronological order of two session names: the time stamp first, then the
/// counter of a session started in the same second ("_2", "_3" ... "_10" -
/// numerically, not as text). A session without a counter is number 1.
struct SessionKey {
  std::string stamp;
  long n{1};
  bool operator<(const SessionKey& o) const { return stamp != o.stamp ? stamp < o.stamp : n < o.n; }
  bool operator==(const SessionKey& o) const { return stamp == o.stamp && n == o.n; }
};
SessionKey sessionKey(const std::string& session) {
  SessionKey k;
  k.stamp = session.substr(0, kStampLen);
  if (session.size() > kStampLen + 1 && session[kStampLen] == '_') {
    const std::string tail = session.substr(kStampLen + 1);
    if (!tail.empty() && tail.size() <= 6 &&
        std::all_of(tail.begin(), tail.end(), [](char c) { return c >= '0' && c <= '9'; }))
      k.n = std::stol(tail);
    else
      k.stamp = session;  // not one of ours: sort by the whole name
  } else if (session.size() != kStampLen) {
    k.stamp = session;
  }
  return k;
}

class FileWriter {
 public:
  explicit FileWriter(std::string path) : path_(std::move(path)), tmp_(path_ + ".part") {
    file_ = std::fopen(tmp_.c_str(), "wb");
    if (file_ == nullptr) error_ = std::strerror(errno);
  }
  ~FileWriter() {
    if (file_ != nullptr) {
      std::fclose(file_);
      ::unlink(tmp_.c_str());
    }
  }
  bool ok() const { return error_.empty(); }
  const std::string& error() const { return error_; }
  void line(const std::string& text) {
    if (file_ == nullptr || !error_.empty()) return;
    if (std::fwrite(text.data(), 1, text.size(), file_) != text.size() || std::fputs("\r\n", file_) < 0)
      error_ = std::strerror(errno);
  }
  /// Flush and move the finished file into place.
  bool commit() {
    if (file_ == nullptr) return false;
    if (error_.empty() && std::fflush(file_) != 0) error_ = std::strerror(errno);
    if (error_.empty() && ::fsync(::fileno(file_)) != 0) error_ = std::strerror(errno);
    if (std::fclose(file_) != 0 && error_.empty()) error_ = std::strerror(errno);
    file_ = nullptr;
    if (error_.empty() && std::rename(tmp_.c_str(), path_.c_str()) != 0) error_ = std::strerror(errno);
    if (!error_.empty()) ::unlink(tmp_.c_str());
    return error_.empty();
  }

 private:
  std::string path_;
  std::string tmp_;
  std::FILE* file_{nullptr};
  std::string error_;
};

}  // namespace

struct MotionLog::Impl {
  Impl(std::string dir_in, int keep_in) : dir(std::move(dir_in)), keep_sessions(keep_in) {}

  std::string dir;
  int keep_sessions;
  int max_total_mb{0};          ///< guarded by mu
  double max_duration_s{0.0};   ///< guarded by mu

  mutable std::mutex mu;
  bool active{false};
  bool full{false};
  std::string base;
  std::string last_stamp;  ///< time stamp of the newest session started by this object
  long last_n{0};          ///< ... and its counter
  double t0_s{0.0};
  std::vector<PathRow> path;
  std::vector<TrackRow> track;
  std::vector<EventRow> events;

  /// Serialises stop() (file writing) against a second stop() and list().
  mutable std::mutex io_mu;

  double nowRel() const { return steadyNowS() - t0_s; }
  void noteFullLocked() {
    if (path.size() >= kMotionLogMaxRows || track.size() >= kMotionLogMaxRows || events.size() >= kMotionLogMaxRows)
      full = true;
  }
  void applyRetention(const std::string& just_saved, int max_mb) const;
};

/// Count rule (newest keep_sessions sessions), then the size rule (oldest
/// sessions go until the directory is below max_mb; `just_saved` stays).
void MotionLog::Impl::applyRetention(const std::string& just_saved, int max_mb) const {
  if (keep_sessions <= 0 && max_mb <= 0) return;
  std::error_code ec;
  struct Session {
    std::vector<fs::path> files;
    uintmax_t bytes{0};
  };
  std::map<SessionKey, Session> sessions;  // chronological
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (!entry.is_regular_file(ec)) continue;
    const std::string session = sessionOf(entry.path().filename().string());
    if (session.empty()) continue;
    Session& s = sessions[sessionKey(session)];
    s.files.push_back(entry.path());
    std::error_code size_ec;
    const uintmax_t size = fs::file_size(entry.path(), size_ec);
    if (!size_ec) s.bytes += size;
  }
  const auto remove = [&](std::map<SessionKey, Session>::iterator it) {
    for (const auto& file : it->second.files) fs::remove(file, ec);
    return sessions.erase(it);
  };
  if (keep_sessions > 0) {
    int excess = static_cast<int>(sessions.size()) - keep_sessions;
    for (auto it = sessions.begin(); it != sessions.end() && excess > 0; --excess) it = remove(it);
  }
  if (max_mb > 0) {
    const uintmax_t cap = static_cast<uintmax_t>(max_mb) * 1024u * 1024u;
    uintmax_t total = 0;
    for (const auto& kv : sessions) total += kv.second.bytes;
    const SessionKey keep = just_saved.empty() ? SessionKey{} : sessionKey(just_saved);
    for (auto it = sessions.begin(); it != sessions.end() && total > cap;) {
      if (!just_saved.empty() && it->first == keep) {
        ++it;
        continue;
      }
      total -= std::min(total, it->second.bytes);
      it = remove(it);
    }
  }
}

MotionLog::MotionLog(std::string dir, int keep_sessions) : impl_(new Impl(std::move(dir), keep_sessions)) {}
MotionLog::~MotionLog() = default;

Status MotionLog::start() {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->active) return Status::Error(err::kBusy, "a motion log is already recording");
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  char stamp[64];
  std::strftime(stamp, sizeof(stamp), "motion_%Y%m%d_%H%M%S", &tm);
  // Two sessions inside one second must not share (and overwrite) their
  // files - also when the first one wrote nothing or was deleted by the
  // retention meanwhile: the counter of this object only goes up.
  long n = impl_->last_stamp == stamp ? impl_->last_n + 1 : 1;
  std::error_code ec;
  const auto nameOf = [&](long k) { return k <= 1 ? std::string(stamp) : std::string(stamp) + "_" + std::to_string(k); };
  const auto taken = [&](const std::string& b) {
    for (const char* suffix : kSuffix)
      if (fs::exists(fs::path(impl_->dir) / (b + suffix), ec)) return true;
    return false;
  };
  while (taken(nameOf(n)) && n < 100000) ++n;
  impl_->base = nameOf(n);
  impl_->last_stamp = stamp;
  impl_->last_n = n;
  impl_->path.clear();
  impl_->track.clear();
  impl_->events.clear();
  impl_->t0_s = steadyNowS();
  impl_->full = false;
  impl_->active = true;
  return Status::Ok();
}

Result<MotionLogSaved> MotionLog::stop() {
  std::lock_guard<std::mutex> io_lock(impl_->io_mu);
  std::vector<PathRow> path;
  std::vector<TrackRow> track;
  std::vector<EventRow> events;
  MotionLogSaved saved;
  {
    std::lock_guard<std::mutex> lock(impl_->mu);
    if (!impl_->active) return Status::Error(err::kBadState, "no motion log is recording");
    impl_->active = false;  // recording ends at once; the rows are frozen
    impl_->full = false;
    saved.base_name = impl_->base;
    impl_->base.clear();
    path.swap(impl_->path);
    track.swap(impl_->track);
    events.swap(impl_->events);
  }
  saved.rows = {path.size(), track.size(), events.size()};
  if (path.empty() && track.empty() && events.empty()) return saved;  // "no rows captured"

  std::error_code ec;
  fs::create_directories(impl_->dir, ec);
  if (ec) return Status::Error(err::kIo, "Log save failed: cannot create " + impl_->dir + " (" + ec.message() + ")");

  const std::string base = (fs::path(impl_->dir) / saved.base_name).string();
  std::vector<std::string> written;
  const auto fail = [&](const std::string& file, const std::string& why) {
    for (const auto& w : written) ::unlink(w.c_str());
    return Status::Error(err::kIo, "Log save failed: " + file + ": " + why);
  };
  std::string line;

  if (!path.empty()) {
    FileWriter w(base + kSuffix[0]);
    w.line("step,t_s,j1_path_deg,j2_path_deg,j3_path_deg,j4_path_deg,j5_path_deg,j6_path_deg");
    for (const auto& r : path) {
      line.clear();
      csvField(line, r.step);
      line += ',';
      csvNumber(line, r.t_s);
      for (double v : r.deg) {
        line += ',';
        csvNumber(line, v);
      }
      w.line(line);
    }
    if (!w.commit()) return fail(saved.base_name + kSuffix[0], w.error());
    written.push_back(base + kSuffix[0]);
    saved.files[0] = saved.base_name + kSuffix[0];
  }
  if (!track.empty()) {
    FileWriter w(base + kSuffix[1]);
    w.line("step,t_s,j1_target_deg,j2_target_deg,j3_target_deg,j4_target_deg,j5_target_deg,j6_target_deg,"
           "j1_actual_deg,j2_actual_deg,j3_actual_deg,j4_actual_deg,j5_actual_deg,j6_actual_deg,"
           "status_word,alarm_word");
    for (const auto& r : track) {
      line.clear();
      csvField(line, r.step);
      line += ',';
      csvNumber(line, r.t_s);
      for (double v : r.target_deg) {
        line += ',';
        if (r.has_target) csvNumber(line, v);
        else line += "nan";
      }
      for (double v : r.actual_deg) {
        line += ',';
        csvNumber(line, v);
      }
      line += ',' + std::to_string(r.status_word) + ',' + std::to_string(r.alarm_code);
      w.line(line);
    }
    if (!w.commit()) return fail(saved.base_name + kSuffix[1], w.error());
    written.push_back(base + kSuffix[1]);
    saved.files[1] = saved.base_name + kSuffix[1];
  }
  if (!events.empty()) {
    FileWriter w(base + kSuffix[2]);
    w.line("step,t_s,event,detail");
    for (const auto& r : events) {
      line.clear();
      csvField(line, r.step);
      line += ',';
      csvNumber(line, r.t_s);
      line += ',';
      csvField(line, r.event);
      line += ',';
      csvField(line, r.detail);
      w.line(line);
    }
    if (!w.commit()) return fail(saved.base_name + kSuffix[2], w.error());
    written.push_back(base + kSuffix[2]);
    saved.files[2] = saved.base_name + kSuffix[2];
  }
  int max_mb = 0;
  {
    std::lock_guard<std::mutex> lock(impl_->mu);
    max_mb = impl_->max_total_mb;
  }
  impl_->applyRetention(saved.base_name, max_mb);
  return saved;
}

std::string MotionLog::currentBase() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->active ? impl_->base : std::string();
}
bool MotionLog::active() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->active;
}
bool MotionLog::full() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->active && impl_->full;
}
void MotionLog::setLimits(int max_total_mb, double max_duration_s) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  impl_->max_total_mb = std::max(0, max_total_mb);
  impl_->max_duration_s = std::isfinite(max_duration_s) && max_duration_s > 0.0 ? max_duration_s : 0.0;
}
bool MotionLog::timedOut() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->active && impl_->max_duration_s > 0.0 && impl_->nowRel() >= impl_->max_duration_s;
}
uint64_t MotionLog::rows() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->active ? impl_->path.size() + impl_->track.size() + impl_->events.size() : 0;
}

void MotionLog::addPath(const PlannedPath& path) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (!impl_->active || impl_->full) return;
  double t = impl_->nowRel();
  for (size_t k = 0; k < path.points_deg.size(); ++k) {
    if (k < path.times_s.size() && std::isfinite(path.times_s[k])) t += path.times_s[k];
    if (impl_->path.size() >= kMotionLogMaxRows) break;
    impl_->path.push_back(PathRow{path.label, t, path.points_deg[k]});
  }
  impl_->noteFullLocked();
}

void MotionLog::addSample(const std::string& step, const std::optional<Joints6>& target_deg,
                          const Joints6& actual_deg, uint32_t status_word, int32_t alarm_code) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (!impl_->active || impl_->full) return;
  TrackRow row;
  row.step = step;
  row.t_s = impl_->nowRel();
  row.has_target = target_deg.has_value();
  row.target_deg = target_deg.value_or(Joints6{0, 0, 0, 0, 0, 0});
  row.actual_deg = actual_deg;
  row.status_word = status_word;
  row.alarm_code = alarm_code;
  impl_->track.push_back(std::move(row));
  impl_->noteFullLocked();
}

void MotionLog::addEvent(const std::string& step, const std::string& event, const std::string& detail) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (!impl_->active || impl_->full) return;
  impl_->events.push_back(EventRow{step, impl_->nowRel(), event, detail});
  impl_->noteFullLocked();
}

std::vector<MotionLogFile> MotionLog::list() const {
  std::vector<MotionLogFile> out;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(impl_->dir, ec)) {
    if (!entry.is_regular_file(ec)) continue;
    const std::string name = entry.path().filename().string();
    if (sessionOf(name).empty()) continue;
    struct stat st {};
    if (::stat(entry.path().c_str(), &st) != 0) continue;
    out.push_back(MotionLogFile{name, static_cast<int64_t>(st.st_size), static_cast<int64_t>(st.st_mtime)});
  }
  // newest first: the name carries the start time of the session
  std::sort(out.begin(), out.end(), [](const MotionLogFile& a, const MotionLogFile& b) {
    const SessionKey sa = sessionKey(sessionOf(a.name)), sb = sessionKey(sessionOf(b.name));
    if (!(sa == sb)) return sb < sa;
    return a.name < b.name;
  });
  return out;
}

const std::string& MotionLog::dir() const { return impl_->dir; }

}  // namespace rmc::app
