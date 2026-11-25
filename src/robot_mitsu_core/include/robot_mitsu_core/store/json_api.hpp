// robot_mitsu_core/store/json_api.hpp
//
// Struct <-> API-format JSON. THIS IS THE ONLY PLACE where program / point
// data changes units between the files (rad, m) and the network API
// (deg, mm - ARCHITECTURE 2.9). app/ calls these functions; it never
// converts a step or a point itself. Pure functions.
//
// API step object (docs/API.md "Step object") - key : type, unit:
//   type : string          name : string
//   joints_deg : [6]       pos_mm : [3]          rpy_deg : [3]
//   speed_pct : int        delay_ms : int        target : string
//   io_index : int         io_state : bool       timeout_ms : int
//   offset_mm : [3]        bend_angle_deg : number
//   point_ref : string     off_pos_mm : [3]      off_rot_deg : [3]
//   off_frame : "world"|"tool"                   repeat : int
//   var_index : int        var_op : string       var_value : int
//   if_src : "input"|"var" cmp_op : string
//   extra : object         (output only: Step::extra_json, {} when none)
// API point object: {name, joints_deg[6], pos_mm[3], rpy_deg[3], kind}.
//
// Conversion is value * (180/pi) and * 1000 on output, the exact inverse on
// input, with NO rounding (the UI rounds for display). A step that is not
// edited is never converted back, so untouched steps stay bit-exact.
#pragma once

#include <string>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

nlohmann::json stepToApiJson(const Step& step);
/// Build a Step from an API step object. 'type' is required; every other key
/// is optional and takes the Step default. The result is validated with the
/// SAME rules as a file step (validateStep + required fields), after the unit
/// conversion. The read-only keys `summary` and `extra` are accepted and
/// IGNORED (a client may send back what program.get gave it); any other
/// unknown key is bad_args. extra_json of the result is empty.
/// Errors: bad_args, message names the API key.
Result<Step> stepFromApiJson(const nlohmann::json& api_step);
/// `program.step.update`: build the new row from the row it replaces.
///   merge == false: stepFromApiJson(api_step) - a missing key takes the
///                   DEFAULT (the client sent the complete object);
///   merge == true : only the keys present in api_step change, every other
///                   field keeps `base`'s value ('type' may be absent).
/// In both cases the result carries base.extra_json (unknown file fields
/// stay with their row) and is validated as a whole; changing `type` is
/// allowed and resets nothing.
Result<Step> stepUpdateFromApiJson(const Step& base, const nlohmann::json& api_step, bool merge);

/// {"name":..,"steps":[api steps + "summary"],"warnings":[...]}.
nlohmann::json programToApiJson(const Program& program);
/// Accepts {"steps":[...]} (name optional). All-or-nothing.
Result<Program> programFromApiJson(const nlohmann::json& api_program);

nlohmann::json pointToApiJson(const Point& point);
Result<Point> pointFromApiJson(const nlohmann::json& api_point);

/// One-line summary of a step for tables and logs - port of
/// ProgramPanel._data_str / _spd_str (API units: deg, mm; English).
std::string stepSummary(const Step& step);

}  // namespace rmc::store
