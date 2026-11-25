// robot_mitsu_core/store/types.hpp
//
// Data model of programs, steps, global points and variables. HEADER-ONLY
// (plain structs + tiny inline helpers).
//
// UNITS: these structs hold FILE units - radians and metres - exactly like
// the Python dataclasses they port (gui/program_ui.py ProgramStep,
// gui/points.py GlobalPoint). The field names carry the unit; the JSON KEY
// of each field (identical to the Python attribute name, given in the
// comment) does not. The network API uses degrees / millimetres: the ONLY
// place that converts is store/json_api.hpp.
//
// FILE COMPATIBILITY (binding): files written by the core must load in the
// old GUI and vice versa. Every Step field is written for every step
// (ProgramStep.to_dict), integers stay JSON integers, `version` is 21 for
// programs and 1 for points / variables. A missing field takes the default
// below (old files lack the newer fields).
//
// FORWARD COMPATIBILITY (binding): the old GUI is still being developed. A
// program file written by a LATER version of it may carry step fields, top-
// level keys or a `version` the core does not know. They are KEPT, not
// stripped: Step::extra_json / Program::extra_json hold the unknown keys
// verbatim (the text of a JSON object, "" when there are none) and the saver
// writes them back; Program::version keeps the file's number when it is
// higher than ours. Extras travel with their row through update / move /
// duplicate. (Plain strings instead of a nlohmann::json member keep this
// header free of the JSON library.)
#pragma once

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "robot_mitsu_core/common/types.hpp"

namespace rmc::store {

// ---- step types (gui/program_ui.py STEP_TYPES, same order) -------------------
enum class StepType { MoveJ, MoveL, Home, Delay, Comment, Label, Jump, If, SetOut, WaitIn, Bend, Call, SetVar };

inline constexpr std::array<const char*, 13> kStepTypeNames{
    "MOVEJ", "MOVEL", "HOME", "DELAY", "COMMENT", "LABEL", "JUMP",
    "IF", "SET_OUT", "WAIT_IN", "BEND", "CALL", "SET_VAR"};

inline const char* stepTypeName(StepType t) { return kStepTypeNames[static_cast<int>(t)]; }
inline std::optional<StepType> stepTypeFromName(std::string_view name) {
  for (int i = 0; i < static_cast<int>(kStepTypeNames.size()); ++i)
    if (name == kStepTypeNames[i]) return static_cast<StepType>(i);
  return std::nullopt;
}

// ---- constants ----------------------------------------------------------------
inline constexpr int kProgramFileVersion = 21;
inline constexpr int kPointsFileVersion = 1;
inline constexpr int kVariablesFileVersion = 1;
/// Reserved point_ref: "base the MOVEL on the pose the robot is at right now"
/// (gui/points.py LAST_REF).
inline constexpr const char* kLastRef = "<last point>";
/// Point.kind of a calibrated die centre (gui/points.py DIE_KIND).
inline constexpr const char* kDieKind = "die";
inline constexpr int kMaxMs = 24 * 3600 * 1000;  ///< cap for delay_ms / timeout_ms
inline constexpr int kRepeatMax = 9999;
inline constexpr double kBendAngleMaxRad = 2.0 * 3.14159265358979323846;

inline constexpr int kVarCount = 16;        ///< D0..D15 (gui/variables.py VAR_COUNT)
inline constexpr int kVarMin = -32768;
inline constexpr int kVarMax = 32767;
inline constexpr std::array<const char*, 3> kVarOps{"=", "+=", "-="};
inline constexpr std::array<const char*, 6> kCmpOps{">", "<", ">=", "<=", "==", "!="};

// ---- Step -----------------------------------------------------------------------
/// One program row. JSON key in brackets.
struct Step {
  StepType type{StepType::Comment};        ///< [type]
  std::string name;                        ///< [name]
  Joints6 joints_rad{0, 0, 0, 0, 0, 0};    ///< [joints]  MOVEJ / HOME target; MOVEL: joints at teach time (info)
  Vec3 pos_m{0, 0, 0};                     ///< [pos]     MOVEL target position, world frame
  Vec3 euler_rad{0, 0, 0};                 ///< [euler]   MOVEL target orientation, sxyz
  int speed_pct{50};                       ///< [speed]   1..100, MOVEJ / MOVEL / HOME / BEND
  int delay_ms{1000};                      ///< [delay_ms] DELAY
  std::string target;                      ///< [target]  LABEL name / JUMP + IF destination / CALL program name
  int io_index{0};                         ///< [io_index] IF / WAIT_IN: X 0..15; SET_OUT: Y 0..15
  bool io_state{true};                     ///< [io_state] wanted level
  int timeout_ms{5000};                    ///< [timeout_ms] WAIT_IN
  Vec3 offset_m{0, 0, 0};                  ///< [offset]  BEND: link6 -> die, TOOL frame
  double bend_angle_rad{0.0};              ///< [bend_angle] BEND: swing about World-Y, sign = direction
  std::string point_ref;                   ///< [point_ref] MOVEJ / MOVEL: global point name or kLastRef; BEND: die point
  Vec3 off_pos_m{0, 0, 0};                 ///< [off_pos] MOVEL pose offset xyz
  Vec3 off_rot_rad{0, 0, 0};               ///< [off_rot] MOVEL pose offset rx / ry / rz
  std::string off_frame{"world"};          ///< [off_frame] "world" | "tool"
  int repeat{1};                           ///< [repeat]  CALL: run the sub-program this many times
  int var_index{0};                        ///< [var_index] SET_VAR / IF(var): 0..15
  std::string var_op{"="};                 ///< [var_op]  SET_VAR: "=" "+=" "-="
  int var_value{0};                        ///< [var_value] SET_VAR operand / IF(var) right-hand side
  std::string if_src{"input"};             ///< [if_src]  IF source: "input" (X) | "var" (D)
  std::string cmp_op{">"};                 ///< [cmp_op]  IF(var): ">" "<" ">=" "<=" "==" "!="
  /// Unknown keys of this step in the file, as the text of ONE JSON object
  /// ("" = none). Filled by parseProgram(), re-emitted by stepToFileJson()
  /// after the known keys, shown read-only as `extra` in the API. Never
  /// interpreted by the core.
  std::string extra_json;
};

struct Program {
  std::string name;          ///< file name without ".json"; "" = unsaved
  /// `version` of the file it was loaded from (kProgramFileVersion for a new
  /// program). Saved as max(version, kProgramFileVersion): a newer file keeps
  /// its number, an older one is brought up to ours.
  int version{kProgramFileVersion};
  std::vector<Step> steps;
  std::string extra_json;    ///< unknown TOP-LEVEL keys of the file (JSON object text, "" = none); saved back
  /// Remarks of the loader, never saved: "file version 22 is newer than 21 -
  /// unknown fields are kept but not understood", "step 3 (MOVEL 'L003'):
  /// unknown field 'blend' kept". Empty for a file the core fully understands.
  std::vector<std::string> warnings;
};

/// One named teach point (GlobalPoint). kind "" = ordinary, kDieKind = die
/// centre: then pos_m is the COMPUTED centre while joints / euler are the
/// last touch pose (pos != FK(joints)).
struct Point {
  std::string name;                      ///< [name]
  Joints6 joints_rad{0, 0, 0, 0, 0, 0};  ///< [joints]
  Vec3 pos_m{0, 0, 0};                   ///< [pos]
  Vec3 euler_rad{0, 0, 0};               ///< [euler]
  std::string kind;                      ///< [kind]
};

using VarValues = std::array<int, kVarCount>;

/// SET_VAR fold (gui/variables.py VAR_OPS); unknown op behaves like "=".
inline long long applyVarOp(std::string_view op, long long old_value, long long operand) {
  if (op == "+=") return old_value + operand;
  if (op == "-=") return old_value - operand;
  return operand;
}
/// IF(var) comparison (CMP_OPS); unknown op behaves like ">".
inline bool compareVar(std::string_view op, long long a, long long b) {
  if (op == "<") return a < b;
  if (op == ">=") return a >= b;
  if (op == "<=") return a <= b;
  if (op == "==") return a == b;
  if (op == "!=") return a != b;
  return a > b;
}

/// Number of steps of `program` that reference global point `name`
/// (ProgramPanel.count_point_ref).
inline int countPointRef(const Program& program, std::string_view name) {
  int n = 0;
  for (const auto& s : program.steps) n += (s.point_ref == name) ? 1 : 0;
  return n;
}
/// Rewrite point refs old -> new; returns how many steps changed
/// (ProgramPanel.rename_point_ref).
inline int renamePointRef(Program& program, std::string_view old_name, std::string_view new_name) {
  int n = 0;
  for (auto& s : program.steps)
    if (s.point_ref == old_name) { s.point_ref = std::string(new_name); ++n; }
  return n;
}

}  // namespace rmc::store
