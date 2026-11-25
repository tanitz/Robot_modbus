// robot_mitsu_core/store/point_store.hpp
//
// The global teach-point registry, persisted to
// <data_dir>/variable/global_points.json. Port of gui/points.py GlobalPoints.
//
// THREADING: thread-safe (internal mutex). get()/all() return COPIES. The
// change listener is called on the mutating thread AFTER the lock is
// released.
//
// CORRUPT FILE BEHAVIOUR (binding, port of GlobalPoints.load): a file that
// cannot be read or fails parsePoints() is NOT half-loaded: a copy is kept as
// "<file>.corrupt-<n>", the registry starts EMPTY and loadWarning() holds the
// operator text (corruptFileWarning with "Starting with NO global points -
// programs that use one will stop with 'not in the registry'. Repair the file
// and restart; the next Teach/Update overwrites it."). No file at all = first
// run: empty, no warning. Points whose joints lie outside the limits load,
// with a warning listing them ("...: joints outside the limits (moves to
// these points will be refused):\n<notes>").
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

class PointStore {
 public:
  /// Does NOT read the file; call load().
  explicit PointStore(std::string path);
  ~PointStore();
  PointStore(const PointStore&) = delete;
  PointStore& operator=(const PointStore&) = delete;

  const std::string& path() const;

  /// (Re)read the file as described above. Returns ok also when the file was
  /// corrupt (the store is usable, empty) - check loadWarning().
  Status load();
  /// "" or the text to show the operator after load().
  std::string loadWarning() const;

  // ---- queries (insertion order = file order) ----
  std::vector<std::string> names() const;
  std::vector<Point> all() const;
  std::optional<Point> get(const std::string& name) const;
  bool has(const std::string& name) const;
  size_t size() const;
  /// Incremented by every successful mutation (for cheap change detection).
  uint64_t revision() const;

  // ---- mutations: each one saves atomically and then notifies ----
  /// Add a new point or overwrite the one with the same name (Teach / Update
  /// / die-centre save). `overwrite` false + existing -> exists. Name must
  /// pass checkPointName (bad_name); values must be finite (bad_args).
  /// A failed save returns io_error with "Global points were NOT saved (...)";
  /// the change is then held IN MEMORY (as in the reference) - the caller
  /// reports it.
  Status set(const Point& point, bool overwrite = true);
  /// Re-key old -> new keeping the position in the order. Errors: not_found,
  /// exists (new name taken), bad_name.
  Status rename(const std::string& old_name, const std::string& new_name);
  /// Errors: not_found.
  Status remove(const std::string& name);

  /// Called after every successful mutation and after load().
  void setChangeListener(std::function<void()> listener);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::store
