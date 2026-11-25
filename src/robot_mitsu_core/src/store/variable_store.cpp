// store/variable_store.hpp - program variables D0..D15. Port of
// gui/variables.py Variables.
//
// LOCKS. Two mutexes, always taken in this order:
//   op_mutex    one mutation / load / mirrorAll at a time, held for the whole
//               operation INCLUDING the mirror call and the file write: the
//               PLC receives the mirror writes in the order the values
//               changed, and the file is written from the state that
//               operation produced;
//   data_mutex  guards the values and the callbacks; held only to read or to
//               change them - never during a mirror call or file I/O, so
//               get() / all() never wait for Modbus or the disk.
// Events and the change listener are delivered after BOTH are released.
// Consequence for the callbacks: a mirror callback must not call a mutation
// of this store (it would wait for itself); getters are fine everywhere.
#include "robot_mitsu_core/store/variable_store.hpp"

#include <algorithm>
#include <cerrno>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include <sys/stat.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {

constexpr int kVarPlcBase = 1000;  // variable n mirrors to PLC D{1000+n} (gui/variables.py VAR_PLC_BASE)

int clampVar(long long value) {
  return static_cast<int>(std::max<long long>(kVarMin, std::min<long long>(kVarMax, value)));
}

}  // namespace

struct VariableStore::Impl {
  explicit Impl(std::string p) : path(std::move(p)) {}

  const std::string path;
  std::mutex op_mutex;
  mutable std::mutex data_mutex;
  VarValues values{};
  std::string load_warning;
  uint64_t revision{0};
  std::function<bool(int, int)> mirror;
  std::function<bool(const VarValues&)> mirror_all;
  EventSink sink;
  std::function<void()> listener;
  /// What the file is known to hold (op_mutex): a mutation that leaves the
  /// values as they are on disk does not write again.
  std::optional<VarValues> on_disk;

  struct Callbacks {
    std::function<bool(int, int)> mirror;
    std::function<bool(const VarValues&)> mirror_all;
  };
  Callbacks callbacks() const {
    std::lock_guard<std::mutex> lock(data_mutex);
    return Callbacks{mirror, mirror_all};
  }

  /// One mirror write (op_mutex held, data_mutex NOT held). A failure becomes
  /// an event for later delivery - the value in the core stays authoritative.
  void mirrorOne(const Callbacks& cb, int index, int value, std::vector<Event>& events) const {
    if (!cb.mirror) return;
    std::string detail;
    bool ok = false;
    try {
      ok = cb.mirror(index, value);
    } catch (const std::exception& ex) {
      detail = std::string(" (") + ex.what() + ")";
    } catch (...) {
      detail = " (exception)";
    }
    if (!ok)
      events.push_back(Event{Level::Warn, "store", "var_mirror_fail",
                             "D" + std::to_string(index) + "=" + std::to_string(value) + " -> PLC D" +
                                 std::to_string(kVarPlcBase + index) + ": mirror write failed" + detail +
                                 " (the value is still correct in the core)"});
  }

  /// All 16 with ONE call when a mirror-all callback is set, else one by one.
  void mirrorEvery(const Callbacks& cb, const VarValues& snapshot, std::vector<Event>& events) const {
    if (cb.mirror_all) {
      std::string detail;
      bool ok = false;
      try {
        ok = cb.mirror_all(snapshot);
      } catch (const std::exception& ex) {
        detail = std::string(" (") + ex.what() + ")";
      } catch (...) {
        detail = " (exception)";
      }
      if (!ok)
        events.push_back(Event{Level::Warn, "store", "var_mirror_fail",
                               "D0-D" + std::to_string(kVarCount - 1) + " -> PLC D" + std::to_string(kVarPlcBase) +
                                   "-D" + std::to_string(kVarPlcBase + kVarCount - 1) + ": mirror write failed" +
                                   detail + " (the values are still correct in the core)"});
      return;
    }
    for (int i = 0; i < kVarCount; ++i) mirrorOne(cb, i, snapshot[static_cast<size_t>(i)], events);
  }

  /// Write `snapshot` unless the file already holds it (op_mutex held).
  Status save(const VarValues& snapshot) {
    if (on_disk && *on_disk == snapshot) return Status::Ok();
    Status st;
    try {
      st = atomicWriteJsonOrdered(path, variablesToFileJsonOrdered(snapshot));
    } catch (const std::exception& ex) {
      st = Status::Error(err::kIo, ex.what());
    }
    if (st.ok()) {
      on_disk = snapshot;
      return st;
    }
    on_disk.reset();
    return Status::Error(err::kIo, "Variables were NOT saved (" + st.message + "). File: " + path +
                                       " - the values are only in memory and will be lost on restart.");
  }

  /// Deliver what an operation produced (NO lock held).
  void deliver(std::vector<Event>& events, bool changed) {
    EventSink sink_copy;
    std::function<void()> listener_copy;
    {
      std::lock_guard<std::mutex> lock(data_mutex);
      sink_copy = sink;
      if (changed) listener_copy = listener;
    }
    if (listener_copy) {
      try {
        listener_copy();
      } catch (const std::exception& ex) {
        events.push_back(Event{Level::Error, "store", "var_listener_fail",
                               std::string("variables change listener threw: ") + ex.what()});
      } catch (...) {
        events.push_back(Event{Level::Error, "store", "var_listener_fail", "variables change listener threw"});
      }
    }
    if (!sink_copy) return;
    for (const Event& ev : events) {
      try {
        sink_copy(ev);
      } catch (...) {
        // a sink must not throw (common/events.hpp); nothing is left to tell it to
      }
    }
  }

  /// D{index} := clamp(value): store, mirror, save. (op_mutex held)
  Result<int> assign(int index, long long value, std::vector<Event>& events) {
    const int v = clampVar(value);
    VarValues snapshot;
    {
      std::lock_guard<std::mutex> lock(data_mutex);
      values[static_cast<size_t>(index)] = v;
      ++revision;
      snapshot = values;
    }
    mirrorOne(callbacks(), index, v, events);
    const Status saved = save(snapshot);
    if (!saved.ok()) return saved;
    return v;
  }
};

VariableStore::VariableStore(std::string path) : impl_(new Impl(std::move(path))) {}
VariableStore::~VariableStore() = default;

const std::string& VariableStore::path() const { return impl_->path; }

Status VariableStore::load() {
  std::vector<Event> events;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    VarValues values{};
    std::string warning;
    std::optional<VarValues> on_disk;
    struct stat st {};
    // no file at all = first run: all zero, no warning. Anything else that
    // keeps us from the file is reported.
    if (::stat(impl_->path.c_str(), &st) == 0 || (errno != ENOENT && errno != ENOTDIR)) {
      std::string why;
      Result<nlohmann::json> data = loadJsonStrict(impl_->path);
      if (!data.ok()) {
        why = data.message();
      } else {
        Result<VarValues> parsed = parseVariables(data.value());
        if (!parsed.ok()) {
          why = parsed.message();
        } else {
          values = parsed.value();
          // only a file in exactly our form counts as "already on disk"; a
          // shorter / bare list is rewritten by the next mutation
          if (data.value() == variablesToFileJson(values)) on_disk = values;
        }
      }
      if (!why.empty()) {
        // all-or-nothing: a shift counter must never restart from a patched
        // value without a word - copy kept, everything 0, operator told
        values.fill(0);
        warning = corruptFileWarning(impl_->path, why,
                                     "ALL variables D0-D" + std::to_string(kVarCount - 1) +
                                         " start at 0 - check any counter a program relies on (Vars tab) before "
                                         "pressing Run.");
      }
    }
    impl_->on_disk = on_disk;
    std::lock_guard<std::mutex> lock(impl_->data_mutex);
    impl_->values = values;
    impl_->load_warning = std::move(warning);
    ++impl_->revision;
  }
  impl_->deliver(events, true);
  return Status::Ok();
}

std::string VariableStore::loadWarning() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->load_warning;
}

int VariableStore::get(int index) const {
  if (index < 0 || index >= kVarCount) return 0;
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->values[static_cast<size_t>(index)];
}

VarValues VariableStore::all() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->values;
}

uint64_t VariableStore::revision() const {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  return impl_->revision;
}

Result<int> VariableStore::set(int index, long long value) {
  if (index < 0 || index >= kVarCount)
    return Status::Error(err::kBadArgs, "variable index " + std::to_string(index) + " is not in 0.." +
                                            std::to_string(kVarCount - 1));
  std::vector<Event> events;
  std::optional<Result<int>> result;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    result.emplace(impl_->assign(index, value, events));
  }
  impl_->deliver(events, true);  // also after a failed save: the value did change (in memory)
  return std::move(*result);
}

Result<int> VariableStore::apply(int index, const std::string& op, long long operand) {
  if (index < 0 || index >= kVarCount)
    return Status::Error(err::kBadArgs, "variable index " + std::to_string(index) + " is not in 0.." +
                                            std::to_string(kVarCount - 1));
  // the result is clamped to 16 bits anyway: an operand beyond +-2^20 gives
  // the same clamped value as +-2^20 and can no longer overflow the addition
  constexpr long long kOperandLimit = 1LL << 20;
  const long long bounded = std::max(-kOperandLimit, std::min(kOperandLimit, operand));
  std::vector<Event> events;
  std::optional<Result<int>> result;
  {
    // read-modify-write under the operation lock: two SET_VAR += on the same
    // variable never lose an update
    std::lock_guard<std::mutex> lock_op(impl_->op_mutex);
    long long old_value = 0;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      old_value = impl_->values[static_cast<size_t>(index)];
    }
    result.emplace(impl_->assign(index, applyVarOp(op, old_value, bounded), events));
  }
  impl_->deliver(events, true);
  return std::move(*result);
}

Status VariableStore::resetAll() {
  std::vector<Event> events;
  Status saved;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    VarValues snapshot;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      impl_->values.fill(0);
      ++impl_->revision;
      snapshot = impl_->values;
    }
    impl_->mirrorEvery(impl_->callbacks(), snapshot, events);
    saved = impl_->save(snapshot);
  }
  impl_->deliver(events, true);
  return saved;
}

void VariableStore::mirrorAll() {
  std::vector<Event> events;
  {
    std::lock_guard<std::mutex> op(impl_->op_mutex);
    VarValues snapshot;
    {
      std::lock_guard<std::mutex> lock(impl_->data_mutex);
      snapshot = impl_->values;
    }
    impl_->mirrorEvery(impl_->callbacks(), snapshot, events);
  }
  impl_->deliver(events, false);
}

void VariableStore::setMirror(std::function<bool(int index, int value)> mirror) {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  impl_->mirror = std::move(mirror);
}

void VariableStore::setMirrorAll(std::function<bool(const VarValues& values)> mirror_all) {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  impl_->mirror_all = std::move(mirror_all);
}

void VariableStore::setEventSink(EventSink sink) {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  impl_->sink = std::move(sink);
}

void VariableStore::setChangeListener(std::function<void()> listener) {
  std::lock_guard<std::mutex> lock(impl_->data_mutex);
  impl_->listener = std::move(listener);
}

}  // namespace rmc::store
