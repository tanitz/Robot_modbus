// store/point_store.hpp - the global teach-point registry. Port of
// gui/points.py GlobalPoints.
//
// LOCKS. Two mutexes, always taken in this order:
//   op_mutex    one mutation / load at a time, held for the whole operation
//               INCLUDING the file write - the file is always written from
//               the state that operation produced, in the order the
//               operations happened;
//   data_mutex  guards the in-memory state; held only to copy or to swap it,
//               never during file I/O - a getter never waits for the disk.
// The change listener is called after both are released.
#include "robot_mitsu_core/store/point_store.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <utility>

#include <sys/stat.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {

std::string baseName(const std::string& path) {
  const size_t slash = path.rfind('/');
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

bool allFinite(const Point& p) {
  for (double v : p.joints_rad)
    if (!std::isfinite(v)) return false;
  for (double v : p.pos_m)
    if (!std::isfinite(v)) return false;
  for (double v : p.euler_rad)
    if (!std::isfinite(v)) return false;
  return true;
}

}  // namespace

struct PointStore::Impl {
  explicit Impl(std::string p) : path(std::move(p)) {}

  const std::string path;
  std::mutex op_mutex;
  mutable std::mutex data_mutex;
  std::vector<Point> points;  // insertion order = file order
  std::string load_warning;
  uint64_t revision{0};
  std::function<void()> listener;

  std::vector<Point>::iterator find(const std::string& name) {
    return std::find_if(points.begin(), points.end(), [&](const Point& p) { return p.name == name; });
  }
  std::vector<Point>::const_iterator find(const std::string& name) const {
    return std::find_if(points.begin(), points.end(), [&](const Point& p) { return p.name == name; });
  }

  /// Write `snapshot` (op_mutex held, data_mutex NOT held).
  Status save(const std::vector<Point>& snapshot) const {
    Status st;
    try {
      st = atomicWriteJsonOrdered(path, pointsToFileJsonOrdered(snapshot));
    } catch (const std::exception& ex) {
      st = Status::Error(err::kIo, ex.what());
    }
    if (st.ok()) return st;
    return Status::Error(err::kIo, "Global points were NOT saved (" + st.message + ").\nFile: " + path +
                                       "\nThe change is only in memory and will be lost on restart.");
  }

  void notify() {
    std::function<void()> fn;
    {
      std::lock_guard<std::mutex> lock(data_mutex);
      fn = listener;
    }
    if (!fn) return;
    try {
      fn();
    } catch (const std::exception& ex) {
      // a listener must not throw; the mutation is done and saved - say so
      // where a developer will see it instead of unwinding into the caller
      std::fprintf(stderr, "robot_mitsu_core store: point change listener threw: %s\n", ex.what());
    } catch (...) {
      std::fprintf(stderr, "robot_mitsu_core store: point change listener threw\n");
    }
  }
};

PointStore::PointStore(std::string path) : impl_(new Impl(std::move(path))) {}
PointStore::~PointStore() = default;

const std::string& PointStore::path() const { return impl_->path; }

Status PointStore::load() {
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    std::vector<Point> points;
    std::string warning;
    struct stat st {};
    // no file at all = first run: empty, no warning. Anything else that keeps
    // us from the file (no permission on the folder ...) is reported.
    if (::stat(impl_->path.c_str(), &st) == 0 || (errno != ENOENT && errno != ENOTDIR)) {
      std::string why;
      Result<nlohmann::json> data = loadJsonStrict(impl_->path);
      if (!data.ok()) {
        why = data.message();
      } else {
        Result<ParsedPoints> parsed = parsePoints(data.value());
        if (!parsed.ok()) {
          why = parsed.message();
        } else {
          points = std::move(parsed.value().points);
          if (!parsed.value().notes.empty()) {
            warning = baseName(impl_->path) +
                      ": joints outside the limits (moves to these points will be refused):";
            for (const std::string& note : parsed.value().notes) warning += "\n" + note;
          }
        }
      }
      if (!why.empty()) {
        // NOT half-loaded and NOT ignored silently: a copy is kept, the
        // registry starts empty and the operator is told
        points.clear();
        warning = corruptFileWarning(
            impl_->path, why,
            "Starting with NO global points - programs that use one will stop with 'not in the registry'. "
            "Repair the file and restart; the next Teach/Update overwrites it.");
      }
    }
    std::lock_guard<std::mutex> lock(impl_->data_mutex);
    impl_->points = std::move(points);
    impl_->load_warning = std::move(warning);
    ++impl_->revision;
  }
  impl_->notify();
  return Status::Ok();
}

std::string PointStore::loadWarning() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->load_warning;
}

std::vector<std::string> PointStore::names() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  std::vector<std::string> out;
  out.reserve(impl_->points.size());
  for (const Point& p : impl_->points) out.push_back(p.name);
  return out;
}

std::vector<Point> PointStore::all() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->points;
}

std::optional<Point> PointStore::get(const std::string& name) const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  const auto it = std::as_const(*impl_).find(name);
  if (it == impl_->points.end()) return std::nullopt;
  return *it;
}

bool PointStore::has(const std::string& name) const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return std::as_const(*impl_).find(name) != impl_->points.end();
}

size_t PointStore::size() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->points.size();
}

uint64_t PointStore::revision() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->revision;
}

Status PointStore::set(const Point& point, bool overwrite) {
  if (Status st = checkPointName(point.name); !st.ok()) return st;
  if (!allFinite(point))
    return Status::Error(err::kBadArgs, "point '" + point.name + "': joints, pos and euler must be finite numbers");
  if (!py::isValidUtf8(point.kind))
    return Status::Error(err::kBadArgs, "point '" + point.name + "': field 'kind' must be a text");
  Status saved;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    std::vector<Point> snapshot;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      const auto it = impl_->find(point.name);
      if (it != impl_->points.end()) {
        if (!overwrite) return Status::Error(err::kExists, "a point named '" + point.name + "' already exists");
        *it = point;  // keeps its place in the order
      } else {
        impl_->points.push_back(point);
      }
      ++impl_->revision;
      snapshot = impl_->points;
    }
    saved = impl_->save(snapshot);
  }
  impl_->notify();  // also after a failed save: the registry did change (in memory)
  return saved;
}

Status PointStore::rename(const std::string& old_name, const std::string& new_name) {
  if (Status st = checkPointName(new_name); !st.ok()) return st;
  Status saved;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    std::vector<Point> snapshot;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      const auto it = impl_->find(old_name);
      if (it == impl_->points.end())
        return Status::Error(err::kNotFound, "point '" + old_name + "' is not in the registry");
      if (impl_->find(new_name) != impl_->points.end())
        return Status::Error(err::kExists, "a point named '" + new_name + "' already exists");
      it->name = new_name;  // re-key in place: the order is preserved
      ++impl_->revision;
      snapshot = impl_->points;
    }
    saved = impl_->save(snapshot);
  }
  impl_->notify();
  return saved;
}

Status PointStore::remove(const std::string& name) {
  Status saved;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    std::vector<Point> snapshot;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      const auto it = impl_->find(name);
      if (it == impl_->points.end())
        return Status::Error(err::kNotFound, "point '" + name + "' is not in the registry");
      impl_->points.erase(it);
      ++impl_->revision;
      snapshot = impl_->points;
    }
    saved = impl_->save(snapshot);
  }
  impl_->notify();
  return saved;
}

void PointStore::setChangeListener(std::function<void()> listener) {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  impl_->listener = std::move(listener);
}

}  // namespace rmc::store
