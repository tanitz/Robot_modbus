// robot_mitsu_core/store/variable_store.hpp
//
// Program variables D0..D15: the core owns the values, persists them to
// <data_dir>/variable/variables.json and mirrors every change to the PLC
// (D1000+n) through a callback. Port of gui/variables.py Variables.
//
// OWNERSHIP RULES (binding, from the reference):
//   * conditions (IF var) are evaluated from this registry, never from the PLC;
//   * the mirror is one-way and BEST EFFORT: a failed mirror write is
//     reported through the event sink (code "var_mirror_fail", level Warn)
//     and does NOT fail the mutation;
//   * values persist across runs and restarts; set() clamps to
//     -32768..32767 (a counter sticks at the end, it never wraps).
//
// THREADING: thread-safe (internal mutex). The mirror callback and the
// change listener are called on the mutating thread after the lock is
// released; the mirror callback may block for a short Modbus write, so
// mutations are made from the worker / a server thread, never from the PLC
// I/O thread.
//
// CORRUPT FILE BEHAVIOUR (port of Variables.load): unreadable / invalid file
// -> backup "<file>.corrupt-<n>", ALL variables start at 0, loadWarning()
// = corruptFileWarning(..., "ALL variables D0-D15 start at 0 - check any
// counter a program relies on (Vars tab) before pressing Run."). No file =
// first run, all zero, no warning.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

class VariableStore {
 public:
  /// Does NOT read the file; call load().
  explicit VariableStore(std::string path);
  ~VariableStore();
  VariableStore(const VariableStore&) = delete;
  VariableStore& operator=(const VariableStore&) = delete;

  const std::string& path() const;
  Status load();
  std::string loadWarning() const;

  /// D{index}; 0 for an index outside 0..15.
  int get(int index) const;
  VarValues all() const;
  uint64_t revision() const;

  /// Set D{index} (clamped), mirror, save, notify. -> the value stored.
  /// Errors: bad_args (index); io_error when the save failed ("Variables were
  /// NOT saved (...)") - the value is then correct in memory only.
  Result<int> set(int index, long long value);
  /// SET_VAR: fold `operand` into D{index} with applyVarOp(op). -> new value.
  Result<int> apply(int index, const std::string& op, long long operand);
  /// All variables := 0 (one save, mirrored with ONE mirror-all call).
  Status resetAll();
  /// Push every variable to the PLC (call right after a (re)connect, from the
  /// app connector thread). Uses the mirror-all callback when one is set (ONE
  /// Modbus write of D1000-D1015), else 16 single mirror calls.
  void mirrorAll();

  /// mirror(index, value) -> true when the PLC write was confirmed. app/
  /// wires it to Plc::mirrorVariable; when the PLC is offline the callback
  /// returns true without writing (variables still work offline).
  void setMirror(std::function<bool(int index, int value)> mirror);
  /// mirror_all(values) -> true when the ONE write of all 16 was confirmed.
  /// app/ wires it to Plc::mirrorVariables (same offline rule as setMirror).
  void setMirrorAll(std::function<bool(const VarValues& values)> mirror_all);
  void setEventSink(EventSink sink);
  void setChangeListener(std::function<void()> listener);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::store
