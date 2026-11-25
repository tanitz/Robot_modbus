// app/event_log.hpp - the persistent event log (events-YYYYMMDD.jsonl).
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <mutex>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/event_log.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"

namespace rmc::app {

namespace {

namespace fs = std::filesystem;
using nlohmann::json;

constexpr const char* kPrefix = "events-";
constexpr const char* kSuffix = ".jsonl";

std::string isoLocal(double time_s) {
  if (!std::isfinite(time_s) || time_s < 0.0) time_s = 0.0;
  const auto secs = static_cast<std::time_t>(time_s);
  const int ms = static_cast<int>((time_s - static_cast<double>(secs)) * 1000.0);
  std::tm tm{};
  localtime_r(&secs, &tm);
  char date[32];
  char zone[16];
  std::strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &tm);
  std::strftime(zone, sizeof(zone), "%z", &tm);
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%s.%03d%s", date, std::max(0, std::min(999, ms)), zone);
  return buf;
}

std::string dayOf(double time_s) {
  if (!std::isfinite(time_s) || time_s < 0.0) time_s = 0.0;
  const auto secs = static_cast<std::time_t>(time_s);
  std::tm tm{};
  localtime_r(&secs, &tm);
  char buf[16];
  std::strftime(buf, sizeof(buf), "%Y%m%d", &tm);
  return buf;
}

bool isEventFile(const std::string& name) {
  const size_t pre = std::strlen(kPrefix), suf = std::strlen(kSuffix);
  if (name.size() != pre + 8 + suf) return false;
  if (name.compare(0, pre, kPrefix) != 0 || name.compare(name.size() - suf, suf, kSuffix) != 0) return false;
  return std::all_of(name.begin() + static_cast<long>(pre), name.begin() + static_cast<long>(pre) + 8,
                     [](char c) { return c >= '0' && c <= '9'; });
}

}  // namespace

struct EventLog::Impl {
  struct Line {
    std::string day;
    std::string text;
  };

  std::string dir;
  int keep_files{90};

  mutable std::mutex mu;
  std::condition_variable cv;
  std::condition_variable idle_cv;
  std::deque<Line> queue;
  uint64_t dropped{0};
  bool writing{false};
  bool quit{false};
  std::string current_file;
  std::string last_error;
  bool error_reported{false};

  // writer thread only
  int fd{-1};
  std::string open_day;
  std::thread thread;

  void closeFile() {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }

  void applyRetention() const {
    if (keep_files <= 0) return;
    std::error_code ec;
    std::vector<std::string> names;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
      const std::string name = entry.path().filename().string();
      if (isEventFile(name)) names.push_back(name);
    }
    std::sort(names.begin(), names.end());  // the date is in the name: oldest first
    const size_t keep = static_cast<size_t>(keep_files);
    for (size_t i = 0; names.size() > keep && i < names.size() - keep; ++i) fs::remove(fs::path(dir) / names[i], ec);
  }

  /// -> "" or the error text.
  std::string writeLine(const Line& line) {
    if (fd < 0 || open_day != line.day) {
      closeFile();
      std::error_code ec;
      fs::create_directories(dir, ec);
      if (ec) return "cannot create " + dir + " (" + ec.message() + ")";
      const std::string path = dir + "/" + kPrefix + line.day + kSuffix;
      fd = ::open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0640);
      if (fd < 0) return "cannot open " + path + " (" + std::strerror(errno) + ")";
      open_day = line.day;
      {
        std::lock_guard<std::mutex> lock(mu);
        current_file = path;
      }
      applyRetention();
    }
    size_t done = 0;
    while (done < line.text.size()) {
      const ssize_t n = ::write(fd, line.text.data() + done, line.text.size() - done);
      if (n < 0) {
        if (errno == EINTR) continue;
        const std::string why = std::strerror(errno);
        closeFile();  // opened again with the next line
        return "cannot write the event log (" + why + ")";
      }
      done += static_cast<size_t>(n);
    }
    return "";
  }

  void run() {
    std::unique_lock<std::mutex> lock(mu);
    for (;;) {
      cv.wait(lock, [this] { return quit || !queue.empty(); });
      if (queue.empty()) break;  // quit and nothing left
      Line line = std::move(queue.front());
      queue.pop_front();
      writing = true;
      lock.unlock();
      const std::string error = writeLine(line);
      lock.lock();
      writing = false;
      if (error.empty()) {
        last_error.clear();
        error_reported = false;
      } else {
        last_error = error;
        if (!error_reported) {
          error_reported = true;
          std::fprintf(stderr, "robot_mitsu_core: event log: %s\n", error.c_str());
        }
      }
      if (queue.empty()) idle_cv.notify_all();
    }
    lock.unlock();
    closeFile();
  }
};

EventLog::EventLog(std::string dir, int keep_files) : impl_(new Impl) {
  impl_->dir = std::move(dir);
  while (impl_->dir.size() > 1 && impl_->dir.back() == '/') impl_->dir.pop_back();
  impl_->keep_files = keep_files;
  if (!impl_->dir.empty()) impl_->thread = std::thread([this] { impl_->run(); });
}

EventLog::~EventLog() {
  if (!impl_->thread.joinable()) return;
  flush(2000);
  {
    std::lock_guard<std::mutex> lock(impl_->mu);
    impl_->quit = true;
    impl_->queue.clear();  // a disk that hangs must not hold the shutdown for ever
  }
  impl_->cv.notify_all();
  impl_->thread.join();
}

bool EventLog::wanted(const Event& event) {
  if (event.level == Level::Warn || event.level == Level::Error) return true;
  if (event.level != Level::Info) return false;
  static constexpr const char* kInfoCodes[] = {"core_state", "plc_connect",  "plc_disconnect",  "link_online",
                                               "link_reconnect", "control", "settings_changed"};
  for (const char* code : kInfoCodes)
    if (event.code == code) return true;
  return false;
}

void EventLog::add(uint64_t seq, double time_s, const Event& event, const nlohmann::json* data) {
  if (impl_->dir.empty()) return;
  Impl::Line line;
  try {
    json j = {{"t", isoLocal(time_s)},
              {"seq", seq},
              {"level", levelName(event.level)},
              {"source", event.source},
              {"code", event.code},
              {"text", event.text}};
    if (data != nullptr && !data->is_null()) j["data"] = *data;
    line.day = dayOf(time_s);
    {
      std::lock_guard<std::mutex> lock(impl_->mu);
      if (impl_->quit) return;
      if (impl_->dropped != 0) {
        j["dropped"] = impl_->dropped;
        impl_->dropped = 0;
      }
    }
    line.text = j.dump(-1, ' ', false, json::error_handler_t::replace) + "\n";
  } catch (const std::exception&) {
    return;  // never throws into an emitter
  }
  {
    std::lock_guard<std::mutex> lock(impl_->mu);
    if (impl_->quit) return;
    if (impl_->queue.size() >= kMaxQueued) {
      impl_->queue.pop_front();
      ++impl_->dropped;
    }
    impl_->queue.push_back(std::move(line));
  }
  impl_->cv.notify_one();
}

bool EventLog::flush(int timeout_ms) {
  if (!impl_->thread.joinable()) return true;
  std::unique_lock<std::mutex> lock(impl_->mu);
  return impl_->idle_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                 [this] { return impl_->queue.empty() && !impl_->writing; });
}

std::string EventLog::currentFile() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->current_file;
}

std::string EventLog::lastError() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->last_error;
}

}  // namespace rmc::app
