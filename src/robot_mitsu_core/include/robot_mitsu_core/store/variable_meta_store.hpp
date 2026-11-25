// robot_mitsu_core/store/variable_meta_store.hpp
//
// Operator metadata of the program variables D0..D15: a name, a kind
// (plain value / production counter with a target / position in a pallet of
// `target` places), a target and the one variable the Run page shows as the
// production counter. Persisted in <variable_dir>/variables_meta.json, NEXT
// TO variables.json - never inside it: the old PyQt GUI (gui/variables.py)
// rewrites variables.json and drops keys it does not know.
//
// FILE (docs/API.md 5.9):
//   {"version": 1, "meta": [16 x {"name": "", "kind": "value", "target": 0, "show_on_run": false}]}
// Strict on load: exactly these keys, version 1, 16 entries, every value of
// the right type and in range, a name already in its normal form (see
// normalizeVarName), at most one show_on_run. Anything else: the file is
// backed up as "<file>.corrupt-<n>", EVERY variable gets the default
// metadata and loadWarning() holds the operator text (corruptFileWarning, as
// VariableStore / PointStore do). No file = first run, defaults, no warning.
//
// REVISION: revision() is 1 after construction and after load() (load is the
// start-up read, before any client exists); every update() that changes
// something adds 1. An update that changes nothing does not count and is not
// written (unless the last write failed - then it is written again).
//
// THREADING: thread-safe (internal mutex). The file is written under the
// mutex (an update is a rare operator action; nothing waits for it on a
// motion path).
//
// The pure helpers below are header-only so that the app's unit-test fakes
// can use the same rules without linking store/.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

inline constexpr int kVarMetaFileVersion = 1;
inline constexpr int kVarNameMaxChars = 32;    ///< characters (Unicode code points), after trimming
inline constexpr int kVarTargetMax = 32767;    ///< target 0..kVarTargetMax (0 = none)

enum class VarKind { Value, Counter, Pallet };

struct VarMeta {
  std::string name;              ///< "" = no name
  VarKind kind{VarKind::Value};
  int target{0};                 ///< meaningful for Counter / Pallet; 0 = none
  bool show_on_run{false};       ///< at most ONE variable has it
  bool operator==(const VarMeta& o) const {
    return name == o.name && kind == o.kind && target == o.target && show_on_run == o.show_on_run;
  }
  bool operator!=(const VarMeta& o) const { return !(*this == o); }
};
using VarMetaList = std::array<VarMeta, kVarCount>;

/// What vars.meta.set changes: an absent member keeps its value.
struct VarMetaPatch {
  std::optional<std::string> name;  ///< raw: normalised / checked by applyVarMetaPatch
  std::optional<VarKind> kind;
  std::optional<int> target;
  std::optional<bool> show_on_run;
};

inline const char* varKindName(VarKind kind) {
  switch (kind) {
    case VarKind::Value: return "value";
    case VarKind::Counter: return "counter";
    case VarKind::Pallet: return "pallet";
  }
  return "value";
}
inline std::optional<VarKind> varKindFromName(const std::string& name) {
  if (name == "value") return VarKind::Value;
  if (name == "counter") return VarKind::Counter;
  if (name == "pallet") return VarKind::Pallet;
  return std::nullopt;
}

/// The name rule: surrounding white space (space, tab, CR, LF) is trimmed;
/// the rest must be valid UTF-8 without control characters (U+0000-U+001F,
/// U+007F-U+009F) and at most kVarNameMaxChars characters. -> the normal
/// form, or bad_args naming the problem.
inline Result<std::string> normalizeVarName(const std::string& raw) {
  const char* ws = " \t\r\n";
  const size_t a = raw.find_first_not_of(ws);
  const std::string s = a == std::string::npos ? std::string() : raw.substr(a, raw.find_last_not_of(ws) - a + 1);
  int chars = 0;
  for (size_t i = 0; i < s.size();) {
    const auto c = static_cast<unsigned char>(s[i]);
    uint32_t cp = 0;
    size_t len = 0;
    if (c < 0x80) { cp = c; len = 1; }
    else if ((c & 0xE0) == 0xC0) { cp = c & 0x1Fu; len = 2; }
    else if ((c & 0xF0) == 0xE0) { cp = c & 0x0Fu; len = 3; }
    else if ((c & 0xF8) == 0xF0) { cp = c & 0x07u; len = 4; }
    else return Status::Error(err::kBadArgs, "name: is not valid UTF-8 text");
    if (i + len > s.size()) return Status::Error(err::kBadArgs, "name: is not valid UTF-8 text");
    for (size_t k = 1; k < len; ++k) {
      const auto cc = static_cast<unsigned char>(s[i + k]);
      if ((cc & 0xC0) != 0x80) return Status::Error(err::kBadArgs, "name: is not valid UTF-8 text");
      cp = (cp << 6) | (cc & 0x3Fu);
    }
    // overlong forms, surrogates and values beyond U+10FFFF are not UTF-8
    if ((len == 2 && cp < 0x80) || (len == 3 && cp < 0x800) || (len == 4 && cp < 0x10000) || cp > 0x10FFFF ||
        (cp >= 0xD800 && cp <= 0xDFFF))
      return Status::Error(err::kBadArgs, "name: is not valid UTF-8 text");
    if (cp < 0x20 || (cp >= 0x7F && cp <= 0x9F))
      return Status::Error(err::kBadArgs, "name: must not contain control characters");
    i += len;
    if (++chars > kVarNameMaxChars)
      return Status::Error(err::kBadArgs, "name: is too long (at most " + std::to_string(kVarNameMaxChars) +
                                              " characters)");
  }
  return s;
}

/// Apply `patch` to D{index} of `list` with every rule: index 0..15, the name
/// rule, target 0..kVarTargetMax, and show_on_run true on one variable
/// clears it on all others. Errors (bad_args) leave `list` untouched.
inline Status applyVarMetaPatch(VarMetaList& list, int index, const VarMetaPatch& patch) {
  if (index < 0 || index >= kVarCount)
    return Status::Error(err::kBadArgs, "index: must be a whole number 0.." + std::to_string(kVarCount - 1));
  VarMeta m = list[static_cast<size_t>(index)];
  if (patch.name) {
    Result<std::string> name = normalizeVarName(*patch.name);
    if (!name.ok()) return name.status();
    m.name = name.value();
  }
  if (patch.kind) m.kind = *patch.kind;
  if (patch.target) {
    if (*patch.target < 0 || *patch.target > kVarTargetMax)
      return Status::Error(err::kBadArgs, "target: must be a whole number 0.." + std::to_string(kVarTargetMax));
    m.target = *patch.target;
  }
  if (patch.show_on_run) m.show_on_run = *patch.show_on_run;
  if (m.show_on_run)
    for (int i = 0; i < kVarCount; ++i)
      if (i != index) list[static_cast<size_t>(i)].show_on_run = false;
  list[static_cast<size_t>(index)] = m;
  return Status::Ok();
}

class VariableMetaStore {
 public:
  /// Does NOT read the file; call load(). Starts with the defaults, revision 1.
  explicit VariableMetaStore(std::string path);
  ~VariableMetaStore();
  VariableMetaStore(const VariableMetaStore&) = delete;
  VariableMetaStore& operator=(const VariableMetaStore&) = delete;

  const std::string& path() const;
  /// Read the file (see FILE above). Always Ok: a broken file is reported
  /// through loadWarning(), the store then holds the defaults.
  Status load();
  std::string loadWarning() const;

  VarMetaList all() const;
  /// The metadata of D{index}; the default for an index outside 0..15.
  VarMeta get(int index) const;
  uint64_t revision() const;

  /// applyVarMetaPatch + save. -> the new metadata of D{index}.
  /// Errors: bad_args (nothing changed); io_error when the file could not be
  /// written - the change is then in memory only (and revision() counts it).
  Result<VarMeta> update(int index, const VarMetaPatch& patch);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::store
