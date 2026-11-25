// robot_mitsu_core/app/register_table.hpp
//
// The live register table of `monitor.registers` (docs/API.md 5.12): the
// rows of the old PlcRegisterTable (gui/PLC.py) plus the CT block, formatted
// by the core. Pure function over the cached blocks of Plc::monitor().
// (Added by the app implementer.)
#pragma once

#include <array>
#include <cstdint>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"

namespace rmc::app {

/// Operator text of a Last_Reject code (D184). plc::reg::rejectText() plus
/// the code 8 that plc_v3_4.st gained after the register map was frozen
/// ("classic point_move refused: gate closed ...").
const char* lastRejectText(int32_t code);

/// {"rows":[{key,name,dir,address,type,unit,raw,value}, ...],
///  "last_reject":{"code":n,"text":".."}} - the caller adds "t" and "age_ms".
/// Row order: t.j1..t.j6, t.speed, t.accel, t.decel, t.move_type, t.cmd_seq,
/// t.heartbeat, s.j1..s.j6, s.status, s.alarm, s.cmd_ack, s.hb_echo, s.scan,
/// j.word, j.0..j.11, b.0..b.8, c.cmd, c.seq, c.slot, c.ack, c.start_ok,
/// c.last_reject. `raw` / `value` are "—" for a block that was not read
/// (`registers.valid` false: D100-D126 and D150-D185; `status_valid` false:
/// D200-D221). Joint rows: raw = the wire value, value = the model value
/// with the direction factor. `fallback_last_reject` is reported while the
/// CT block has not been read.
nlohmann::json buildRegisterTable(const plc::MonitorRegisters& registers, bool status_valid,
                                  const std::array<bool, kNumJoints>& invert, const Joints6& offset_deg,
                                  int32_t fallback_last_reject);

}  // namespace rmc::app
