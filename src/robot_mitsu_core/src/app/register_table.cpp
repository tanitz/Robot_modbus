// app/register_table.hpp - rows of `monitor.registers` (port of
// PlcRegisterTable.refresh in gui/PLC.py, plus the CT block).
#include <cstdio>
#include <string>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/register_table.hpp"
#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

namespace rmc::app {

namespace {

using nlohmann::json;
namespace reg = plc::reg;

constexpr const char* kDash = "\xE2\x80\x94";  // "—"

json row(const std::string& key, const std::string& name, const char* dir, const std::string& address,
         const char* type, const char* unit, const std::string& raw, const std::string& value) {
  return json{{"key", key},   {"name", name}, {"dir", dir}, {"address", address},
              {"type", type}, {"unit", unit}, {"raw", raw}, {"value", value}};
}

std::string pairAddress(int base) { return "D" + std::to_string(base) + "-" + std::to_string(base + 1); }

std::string fmt(const char* format, double v) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), format, v);
  return buf;
}

std::string binary15(int32_t v) {
  uint32_t x = static_cast<uint32_t>(v) & 0x7FFFu;
  std::string out;
  while (x != 0) {
    out.insert(out.begin(), (x & 1u) ? '1' : '0');
    x >>= 1;
  }
  return "0b" + (out.empty() ? std::string("0") : out);
}

}  // namespace

const char* lastRejectText(int32_t code) {
  if (code == 8)
    return "classic point_move refused: gate closed (manual mode off, module not ready, forced stop or servo OFF)";
  return reg::rejectText(code);
}

nlohmann::json buildRegisterTable(const plc::MonitorRegisters& m, bool status_valid,
                                  const std::array<bool, kNumJoints>& invert, const Joints6& offset_deg,
                                  int32_t fallback_last_reject) {
  json rows = json::array();
  const auto a = [&m](int address) { return m.d100[static_cast<size_t>(address - reg::kMonitorABase)]; };
  const auto b = [&m](int address) { return m.d150[static_cast<size_t>(address - reg::kMonitorBBase)]; };
  const auto s = [&m](int address) { return m.d200[static_cast<size_t>(address - reg::kStatusBase)]; };

  const auto jointRow = [&](const std::string& key, const std::string& name, const char* dir, int address,
                            bool valid, uint16_t low, uint16_t high, int joint) {
    std::string raw = kDash, value = kDash;
    if (valid) {
      const double wire = static_cast<double>(plc::decFloat32(low, high));
      const int direction = invert[static_cast<size_t>(joint)] ? -1 : 1;
      const double model = (wire - offset_deg[static_cast<size_t>(joint)]) / direction;
      raw = fmt("%.4f", wire);
      value = fmt("%+.3f", model) + "\xC2\xB0 (\xC3\x97" + std::to_string(direction) + ")";
    }
    rows.push_back(row(key, name, dir, pairAddress(address), "FLOAT32", "deg", raw, value));
  };
  const auto dintRow = [&](const std::string& key, const std::string& name, const char* dir, int address,
                           const char* unit, bool valid, uint16_t low, uint16_t high, bool as_bits = false) {
    std::string raw = kDash, value = kDash;
    if (valid) {
      const int32_t v = plc::decDint(low, high);
      raw = std::to_string(v);
      value = as_bits ? binary15(v) : raw;
    }
    rows.push_back(row(key, name, dir, pairAddress(address), "DINT", unit, raw, value));
  };

  // ---- targets D100-D123 ----
  for (int i = 0; i < kNumJoints; ++i) {
    const int addr = reg::targetJoint(i);
    jointRow("t.j" + std::to_string(i + 1), std::string(kJointLabels[static_cast<size_t>(i)]) + " target", "W", addr,
             m.valid, m.valid ? a(addr) : 0, m.valid ? a(addr + 1) : 0, i);
  }
  struct Dint {
    const char* key;
    const char* name;
    int address;
    const char* unit;
  };
  const Dint targets[] = {{"t.speed", "Speed", reg::kSpeed, "%"},          {"t.accel", "Accel", reg::kAccel, "%"},
                          {"t.decel", "Decel", reg::kDecel, "%"},          {"t.move_type", "Move type", reg::kMoveType, "0=J 1=L"},
                          {"t.cmd_seq", "Cmd Seq", reg::kCmdSeq, "cnt"},   {"t.heartbeat", "Heartbeat", reg::kHeartbeat, "cnt"}};
  for (const Dint& d : targets)
    dintRow(d.key, d.name, "W", d.address, d.unit, m.valid, m.valid ? a(d.address) : 0,
            m.valid ? a(d.address + 1) : 0);

  // ---- status D200-D221 ----
  for (int i = 0; i < kNumJoints; ++i) {
    const int addr = reg::actualJoint(i);
    jointRow("s.j" + std::to_string(i + 1), std::string(kJointLabels[static_cast<size_t>(i)]) + " actual", "R", addr,
             status_valid, s(addr), s(addr + 1), i);
  }
  dintRow("s.status", "Status word", "R", reg::kStatusWord, "bits", status_valid, s(reg::kStatusWord),
          s(reg::kStatusWord + 1), true);
  dintRow("s.alarm", "Alarm code", "R", reg::kAlarmCode, "-", status_valid, s(reg::kAlarmCode),
          s(reg::kAlarmCode + 1));
  dintRow("s.cmd_ack", "Cmd Ack", "R", reg::kCmdAck, "cnt", status_valid, s(reg::kCmdAck), s(reg::kCmdAck + 1));
  dintRow("s.hb_echo", "Heartbeat echo", "R", reg::kHeartbeatEcho, "cnt", status_valid, s(reg::kHeartbeatEcho),
          s(reg::kHeartbeatEcho + 1));
  dintRow("s.scan", "Scan Counter", "R", reg::kScanCounter, "cnt", status_valid, s(reg::kScanCounter),
          s(reg::kScanCounter + 1));

  // ---- jog word D126 ----
  const uint16_t d126 = m.valid ? a(reg::kJogBits) : 0;
  {
    std::string raw = kDash, value = kDash;
    if (m.valid) {
      raw = std::to_string(d126);
      char buf[16];
      std::snprintf(buf, sizeof(buf), "0x%04X", d126);
      value = buf;
    }
    rows.push_back(row("j.word", "Jog word", "W", "D" + std::to_string(reg::kJogBits), "WORD", "", raw, value));
  }
  for (int bit = 0; bit < 2 * kNumJoints; ++bit) {
    const std::string name = std::string(kJointLabels[static_cast<size_t>(bit / 2)]) + (bit % 2 == 0 ? "+" : "-");
    const bool on = ((d126 >> bit) & 1u) != 0;
    rows.push_back(row("j." + std::to_string(bit), name, "W",
                       "D" + std::to_string(reg::kJogBits) + "." + std::to_string(bit), "BIT", "",
                       m.valid ? (on ? "1" : "0") : kDash, m.valid ? (on ? "ON" : "OFF") : kDash));
  }

  // ---- command bits D124 ----
  const uint16_t d124 = m.valid ? a(reg::kCmdBits) : 0;
  const char* const bit_names[] = {"Servo ON",        "Start Move",      "Stop",      "Reset Alarm", "Manual Mode",
                                   "Reserved (M211)", "CT owner (M212)", "Pause Req", "Resume Req"};
  for (int bit = 0; bit < 9; ++bit) {
    const bool on = ((d124 >> bit) & 1u) != 0;
    rows.push_back(row("b." + std::to_string(bit), bit_names[bit], "W",
                       "D" + std::to_string(reg::kCmdBits) + "." + std::to_string(bit), "BIT", "",
                       m.valid ? (on ? "1" : "0") : kDash, m.valid ? (on ? "ON" : "OFF") : kDash));
  }

  // ---- CT block D150-D155, D180-D185 ----
  const auto ct = [&](const char* key, const char* name, const char* dir, int address, const char* unit) {
    dintRow(key, name, dir, address, unit, m.valid, m.valid ? b(address) : 0, m.valid ? b(address + 1) : 0);
  };
  ct("c.cmd", "Ct Cmd", "W", reg::kCtCmd, "0/1/2");
  ct("c.seq", "Ct Seq", "W", reg::kCtSeq, "cnt");
  ct("c.slot", "Ct Slot", "W", reg::kCtSlot, "No.");
  ct("c.ack", "Ct Ack", "R", reg::kCtAck, "cnt");
  ct("c.start_ok", "Ct Start OK", "R", reg::kCtStartOk, "0/1");
  int32_t last_reject = fallback_last_reject;
  {
    std::string raw = kDash, value = kDash;
    if (m.valid) {
      last_reject = plc::decDint(b(reg::kLastReject), b(reg::kLastReject + 1));
      raw = std::to_string(last_reject);
      value = lastRejectText(last_reject);
    }
    rows.push_back(row("c.last_reject", "Last Reject", "R", pairAddress(reg::kLastReject), "DINT", "code", raw, value));
  }

  json out = json::object();
  out["rows"] = std::move(rows);
  out["last_reject"] = {{"code", last_reject}, {"text", lastRejectText(last_reject)}};
  return out;
}

}  // namespace rmc::app
