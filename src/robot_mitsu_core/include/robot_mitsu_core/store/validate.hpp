// robot_mitsu_core/store/validate.hpp
//
// THE validators: one definition of "a valid program / points / variables
// file", used for loading, for saving (nothing is written that the loader
// would refuse) and for data arriving over the API. Ports
// gui/program_ui.py parse_program / program_path name rule / _STEP_FIELDS /
// _STEP_REQUIRED, gui/points.py parse_points, gui/variables.py
// parse_variables. Pure functions, thread-safe.
//
// All functions take FILE-format JSON (file units, Python key names).
// Error code: invalid_file (bad_name for names). Messages are the Python
// messages: "step 3 (MOVEJ 'P003'): field 'speed' must be a whole number
// 1..100, not 0".
#pragma once

#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

/// Program / CALL-target name rule (first half of program_path): a non-empty
/// UTF-8 text that does not start with '.', contains no '/', no '\\' and no
/// control / non-printable character (any byte < 0x20, 0x7F, and the C1
/// controls U+0080..U+009F); at most 200 bytes. Other text is fine (letters
/// of any language, brackets, '+', ','...). Error: bad_name.
Status checkProgramName(const std::string& name);

/// Point name rule: non-empty after trimming, no control characters, at most
/// 200 bytes, and not the reserved kLastRef. Error: bad_name.
Status checkPointName(const std::string& name);

/// Validate the content of a program file and build its steps
/// (parse_program). `data` is the top-level object {"version":..,"steps":[..]}
/// or the bare step list. Rules, all-or-nothing, first problem wins:
///   * top level must be an object with a 'steps' list (or a list);
///   * every step is an object with a known 'type'; 'name' is required;
///     MOVEJ / HOME require 'joints'; MOVEL requires 'pos' and 'euler';
///   * every field that is PRESENT is checked, whatever the step type:
///       name, target, point_ref : text
///       joints : 6 finite numbers;  pos, euler, offset, off_pos, off_rot : 3 finite numbers
///       speed 1..100; delay_ms, timeout_ms 0..kMaxMs; io_index 0..15;
///       repeat 1..9999; var_index 0..15; var_value -32768..32767
///         (whole numbers: a JSON integer, NOT a float, NOT a bool)
///       io_state : true / false
///       bend_angle : finite, |v| <= 2*pi
///       off_frame : "world" | "tool";  if_src : "input" | "var"
///       var_op in kVarOps;  cmp_op in kCmpOps
///   * MOVEJ / HOME without a point_ref: joints must pass checkTargetDeg().
/// A missing field takes the Step default. UNKNOWN KEYS ARE KEPT (see
/// store/types.hpp FORWARD COMPATIBILITY): an unknown step key goes into
/// Step::extra_json, an unknown top-level key (anything but "version" and
/// "steps") into ParsedProgram::extra_json, each with one warning line. A
/// `version` above kProgramFileVersion is not an error (warning); a
/// `version` that is present but not a whole number >= 1 is.
struct ParsedProgram {
  std::vector<Step> steps;
  int version{kProgramFileVersion};   ///< the file's `version` (kProgramFileVersion when absent / bare list)
  std::string extra_json;             ///< unknown top-level keys, JSON object text or ""
  std::vector<std::string> warnings;  ///< see Program::warnings
};
Result<ParsedProgram> parseProgram(const nlohmann::json& data);

/// Validate one Step struct with the same rules (for steps built in memory,
/// e.g. from the API). `where` prefixes the message ("step 4 (MOVEL 'L004')").
Status validateStep(const Step& step, const std::string& where = "step");

struct ParsedPoints {
  std::vector<Point> points;       ///< file order
  std::vector<std::string> notes;  ///< soft remarks: "point 2 ('A3'): J2 target ... is above its limit ..."
};
/// Validate a global-points file (parse_points): object with a 'points'
/// list; each point an object with a non-empty unique text 'name', 'joints'
/// (6), 'pos' (3), 'euler' (3) finite numbers, optional text 'kind'. Joints
/// outside the limits are NOT an error (a note).
Result<ParsedPoints> parsePoints(const nlohmann::json& data);

/// Validate a variables file (parse_variables): {"values":[..]} or the bare
/// list, at most 16 whole numbers in -32768..32767; padded with 0.
Result<VarValues> parseVariables(const nlohmann::json& data);

// ---- additions of the store implementer (nothing above was changed) -----------

/// parseProgram for an order-preserving document (loadJsonStrictOrdered): the
/// same rules and messages; the unknown keys land in extra_json in the order
/// of the file instead of sorted. ProgramStore::load / save use this one.
Result<ParsedProgram> parseProgramOrdered(const nlohmann::ordered_json& data);

/// "" or the reason why `extra_json` (Step::extra_json / Program::extra_json)
/// cannot be saved: it must be empty or the text of ONE JSON object without
/// non-finite numbers.
std::string checkExtraJson(const std::string& extra_json);

// NOTES ON THE RULES AS IMPLEMENTED (where the header text above leaves room):
//   * checkProgramName refuses exactly what program_path() of the old GUI
//     refuses - every code point for which Python's str.isprintable() is
//     False (controls, format characters such as U+200B, separators such as
//     U+00A0 / U+3000, private use, unassigned; table of Python 3.10 /
//     Unicode 13.0, store/py_compat.hpp) - plus text that is not UTF-8 and
//     names longer than 200 bytes. OPEN_ISSUES B11 no longer applies.
//   * checkPointName refuses control characters (below U+0020, U+007F,
//     U+0080..U+009F), text that is not UTF-8, names that are empty after
//     str.strip(), longer than 200 bytes, or equal to kLastRef. It is the rule
//     for names that are CREATED (PointStore::set / rename); a points FILE is
//     read with parse_points' own rule (non-empty text, unique).
//   * a `version` that is present must be a whole number 1..2147483647; it is
//     checked after the steps, so a file with a bad step reports the step.
//   * a text field must also be valid UTF-8 (matters only for data built in
//     memory; a parsed file is always UTF-8).

}  // namespace rmc::store
