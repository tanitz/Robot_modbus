// robot_mitsu_core/seq/call_resolver.hpp
//
// CALL-tree validation BEFORE a run. Port of gui/program_ui.py
// ProgramPanel._resolve_calls / _load_sub. Pure logic over a loader function,
// so it is unit-testable without files.
#pragma once

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::seq {

inline constexpr int kCallMaxDepth = 5;  ///< PROG_CALL_MAX_DEPTH

/// Loads + validates a saved program by name (production:
/// store::ProgramStore::load, which also applies the name / path rule).
using ProgramLoader = std::function<Result<store::Program>(const std::string& name)>;

/// Every program reachable by CALL, by (trimmed) name.
using SubPrograms = std::map<std::string, std::vector<store::Step>>;

/// Load every program reachable by CALL from `roots` and check the whole
/// tree. `root_name` = name of the program being run ("" when unsaved): a
/// name that reappears on the current call path is recursion. Errors (code
/// program_error), first problem wins, texts of the reference:
///   "CALL '<step name>': no program selected"
///   "CALL '<name>': recursive call (A -> B -> A)"
///   "CALL '<name>': nested deeper than 5 levels"
///   "CALL '<name>': cannot load (<loader message>)"
Result<SubPrograms> resolveCalls(const std::vector<store::Step>& roots, const std::string& root_name,
                                 const ProgramLoader& loader, int max_depth = kCallMaxDepth);

// ---- additions of the seq implementer (additive) -----------------------------

/// The program name a CALL step refers to: its `target` with leading and
/// trailing white space removed (the reference's `s.target.strip()`). THE
/// key of SubPrograms - resolveCalls() and the sequencer both use it.
inline std::string callTargetName(const std::string& target) {
  const char* ws = " \t\n\r\f\v";
  const size_t a = target.find_first_not_of(ws);
  if (a == std::string::npos) return "";
  const size_t b = target.find_last_not_of(ws);
  return target.substr(a, b - a + 1);
}

// ALIASES: the loader returns a store::Program whose `name` is the name the
// store resolved the request to. When it differs from the CALL target (two
// spellings of one file) the recursion check uses BOTH: a program that is
// already on the call path under either name is a recursive call, reported
// as "CALL '<name>': recursive call (A -> <name> = A)". In the real texts the arrow
// "->" is the reference's U+2192 (UTF-8), as in docs/API.md.

}  // namespace rmc::seq
