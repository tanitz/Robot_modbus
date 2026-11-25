// robot_mitsu_core/store/py_compat.hpp
//
// Text helpers that make the store behave like the Python reference BYTE FOR
// BYTE where the data files and the operator messages are concerned (added
// by the store implementer; used by src/store/*.cpp, public so that the unit
// tests can pin them against the real Python):
//   * str.isprintable() / str.isspace() / str.strip()   (program-name rule,
//     point-name rule) - tables generated from Python 3.10 (Unicode 13.0.0);
//   * repr() of a JSON value                             ("..., not 'abc'");
//   * the text json.dump(data, indent=1) writes          (the data files).
// Pure functions, thread-safe. No function here throws.
#pragma once

#include <cstddef>
#include <string>
#include <string_view>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/result.hpp"

namespace rmc::store::py {

/// Decode one UTF-8 sequence of `s` at `pos` (strict: no overlong form, no
/// surrogate, nothing above U+10FFFF). On success `pos` is advanced and `cp`
/// set; on failure both are left alone.
bool decodeUtf8(std::string_view s, size_t& pos, char32_t& cp);
bool isValidUtf8(std::string_view s);

/// str.isprintable() / str.isspace() of ONE code point.
bool isPrintable(char32_t cp);
bool isSpace(char32_t cp);
/// str.strip() (white space as str.isspace()). `s` must be valid UTF-8;
/// invalid bytes count as non-space.
std::string_view strip(std::string_view s);

/// repr(str): quotes chosen like Python, control / non-printable characters
/// escaped. A byte that is not valid UTF-8 is shown as \xNN.
std::string reprStr(std::string_view s);
/// repr(float): shortest digits that read back to the same double, "1e-05",
/// "0.0", "nan", "inf".
std::string reprFloat(double v);
/// repr() of the Python object json.load would build: None / True / False /
/// 5 / 0.5 / 'text' / [1, 2] / {'a': 1}. Longer than `max_bytes` -> cut and
/// "..." appended (0 = no limit).
std::string repr(const nlohmann::json& v, size_t max_bytes = 400);
std::string repr(const nlohmann::ordered_json& v, size_t max_bytes = 400);

/// The exact text of json.dump(v, indent=1) (ensure_ascii, allow_nan=False):
/// one space per level, "key": value, floats as repr(float), every non-ASCII
/// character as \uXXXX. Object keys in the order of the container (insertion
/// order for ordered_json, sorted for json).
/// Errors (invalid_file): a non-finite number ("Out of range float values are
/// not JSON compliant"), a text that is not valid UTF-8, nesting deeper than
/// 256 levels.
Result<std::string> dumpIndent1(const nlohmann::json& v);
Result<std::string> dumpIndent1(const nlohmann::ordered_json& v);

}  // namespace rmc::store::py
