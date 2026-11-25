// robot_mitsu_plcsim/src/plc.cpp - device memory, scan cycle, test hooks.
#include "plc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace plcsim {

namespace {

int versionWord() {
#ifdef PLCSIM_VERSION
  int major = 0, minor = 0;
  if (std::sscanf(PLCSIM_VERSION, "%d.%d", &major, &minor) >= 1) return major * 100 + minor;
#endif
  return 0;
}

bool parseLong(const std::string& s, long& out) {
  if (s.empty()) return false;
  char* end = nullptr;
  out = std::strtol(s.c_str(), &end, 10);
  return end != nullptr && *end == '\0';
}

std::string num(double v) {
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.5f", v);
  std::string s = buf;
  while (!s.empty() && s.back() == '0') s.pop_back();
  if (!s.empty() && s.back() == '.') s.pop_back();
  if (s == "-0") s = "0";
  return s;
}

const char* tf(bool b) { return b ? "true" : "false"; }

}  // namespace

Plc::Plc(const PlcConfig& cfg) : cfg_(cfg), mod_(cfg.module) {
  for (int n = 0; n < 6; ++n) mod_.setPosition(n, cfg_.start_deg[static_cast<size_t>(n)]);
  estop_stdin_ = cfg_.estop_pressed;
  hooks_.old_ladder = cfg_.old_ladder;
  hooks_.drop_ct_write = &d_.w[treg::kDropCtWrite];
  hooks_.drop_ct_ack = &d_.w[treg::kDropCtAck];
  hooks_.drop_move_start = &d_.w[treg::kDropMoveStart];
  hooks_.drop_ct_start = &d_.w[treg::kDropCtStart];
  refreshInputs();
  refreshTestRegs();
}

// ---------------------------------------------------------------------------
// Device access
// ---------------------------------------------------------------------------

int Plc::readHolding(int addr, int count, uint16_t* out) const {
  if (count < 1) return 3;
  if (addr < 0 || addr + count > kHoldingCount) return 2;
  for (int i = 0; i < count; ++i) out[i] = d_.w[static_cast<size_t>(addr + i)];
  return 0;
}

int Plc::writeHolding(int addr, int count, const uint16_t* in) {
  if (count < 1) return 3;
  if (addr < 0 || addr + count > kHoldingCount) return 2;
  for (int a = addr; a < addr + count; ++a) {
    if (a >= treg::kFirst && (a < treg::kHookFirst || a > treg::kHookLast)) return 2;
  }
  // Plain values first, the action registers after them: one FC16 that
  // carries D9114-D9125 AND D9126 teleports to the values it brought.
  bool do_teleport = false;
  bool do_reboot = false;
  for (int i = 0; i < count; ++i) {
    const int a = addr + i;
    if (a == treg::kDisconnect) {
      if (in[i] != 0) disconnect_ = true;  // reads back 0
      continue;
    }
    if (a == treg::kReboot) {
      do_reboot = in[i] != 0;  // reads back 0
      continue;
    }
    if (a == treg::kTeleport) {
      do_teleport = in[i] != 0;
      if (in[i] == 0) d_.w[treg::kTeleport] = 0;  // the PC clears a "2 = refused"
      continue;
    }
    d_.w[static_cast<size_t>(a)] = in[i];
  }
  if (addr <= dev::kCtSpeed + 11 && addr + count > dev::kCtCmd) ++hooks_.ct_cmd_gen;
  if (do_teleport) {
    // The raw float32 words decide: a NaN / INF pattern is refused before it
    // is ever used as a number.
    std::array<double, 6> deg{};
    for (int n = 0; n < 6; ++n) deg[static_cast<size_t>(n)] = static_cast<double>(d_.real(treg::kTeleportDeg + 2 * n));
    d_.w[treg::kTeleport] = (teleport(deg) == Teleport::Done) ? 0 : 2;
  }
  if (do_reboot) reboot();
  return 0;
}

int Plc::readCoils(int addr, int count, bool* out) const {
  if (count < 1) return 3;
  if (addr < 0 || addr + count > 16) return 2;
  for (int i = 0; i < count; ++i) out[i] = ((y_ >> (addr + i)) & 1u) != 0;
  return 0;
}

int Plc::writeCoils(int addr, int count, const bool* in) {
  if (count < 1) return 3;
  if (addr < 0 || addr + count > 16) return 2;
  for (int i = 0; i < count; ++i) {
    const auto m = static_cast<uint16_t>(1u << (addr + i));
    y_ = static_cast<uint16_t>(in[i] ? (y_ | m) : (y_ & ~m));
  }
  return 0;
}

int Plc::readInputs(int addr, int count, bool* out) const {
  if (count < 1) return 3;
  if (addr < 0 || addr + count > 16) return 2;
  // X0 follows the E-stop hooks at once (input refresh), the rest D9107.
  const bool pressed = estop_stdin_ || estop_file_ || d_.w[treg::kEstop] != 0;
  const auto x = static_cast<uint16_t>((d_.w[treg::kXMask] & 0xFFFEu) | (pressed ? 0u : 1u));
  for (int i = 0; i < count; ++i) out[i] = ((x >> (addr + i)) & 1u) != 0;
  return 0;
}

// ---------------------------------------------------------------------------
// Scan cycle
// ---------------------------------------------------------------------------

void Plc::refreshInputs() {
  const bool pressed = estop_stdin_ || estop_file_ || d_.w[treg::kEstop] != 0;
  x_ = static_cast<uint16_t>((d_.w[treg::kXMask] & 0xFFFEu) | (pressed ? 0u : 1u));
}

void Plc::event(const std::string& text) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "EVT %lld ", static_cast<long long>(std::llround(timeMs())));
  events_.push_back(buf + text);
}

void Plc::scan() {
  // Input refresh. The PC's writes since the last scan are already in the
  // device memory (END processing).
  refreshInputs();
  const uint16_t pct = d_.w[treg::kSpeedPct];
  mod_.setSpeedScale(pct == 0 ? 1.0 : static_cast<double>(pct) / 100.0);

  // Alarm injection: a new non-zero code latches an error on axis 1.
  const int32_t inj = d_.d32(treg::kAlarmCode);
  if (inj != last_inj_) {
    if (inj != 0) {
      auto code = static_cast<uint16_t>(static_cast<uint32_t>(inj) & 0xFFFFu);
      if (code == 0) code = 1;
      mod_.injectError(0, code);
    }
    last_inj_ = inj;
  }
  mod_.setErrorHeld(0, d_.w[treg::kAlarmSticky] != 0 && inj != 0);

  const uint16_t busy_before = mod_.busyMask();
  std::vector<std::string> ev;
  if (d_.w[treg::kFreeze] == 0) {
    ladder_.scan(d_, mod_, (x_ & 1u) != 0, hooks_, ev);
  }
  mod_.step(cfg_.scan_ms / 1000.0);

  // A reset that cleared the injected error also consumes its cause
  // (non-sticky alarm: D9101 reads 0 again).
  if ((mod_.takeResetCleared() & 1u) != 0 && d_.d32(treg::kAlarmCode) != 0) {
    d_.setD32(treg::kAlarmCode, 0);
    last_inj_ = 0;
  }

  for (const std::string& e : ev) event(e);
  for (const std::string& e : mod_.takeEvents()) event(e);
  if (busy_before != 0 && mod_.busyMask() == 0) event("motion_done");

  ++cycles_;
  refreshTestRegs();
}

Plc::Teleport Plc::teleport(const std::array<double, 6>& deg) {
  for (const double v : deg) {
    if (!std::isfinite(v) || std::fabs(v) > kTeleportMaxDeg) return Teleport::OutOfRange;
  }
  if (!mod_.allAtRest()) return Teleport::Moving;
  for (int n = 0; n < 6; ++n) mod_.setPosition(n, deg[static_cast<size_t>(n)]);
  refreshTestRegs();
  return Teleport::Done;
}

void Plc::reboot() {
  // Everything a power cycle loses: the CPU's devices and labels, the
  // module's buffer memory and operation state. What it keeps is listed in
  // the README: the axis positions (absolute encoders), the E-stop and X
  // inputs (wired signals), the scan time, the test hooks D9100-D9111.
  const int32_t scan_counter = d_.d32(dev::kScanCounter);
  std::fill(d_.w.begin(), d_.w.begin() + treg::kFirst, static_cast<uint16_t>(0));
  if (cfg_.retain_scan_counter) d_.setD32(dev::kScanCounter, scan_counter);  // VAR_GLOBAL_RETAIN reading
  y_ = 0;
  ladder_ = Ladder{};
  hooks_.ack_dropped = false;
  hooks_.ack_dropped_seq = 0;
  hooks_.ack_dropped_gen = 0;
  mod_.powerCycle();
  last_inj_ = 0;  // an injected alarm (D9101-D9102) is latched again by the next scan
  d_.w[treg::kReboot] = 0;
  disconnect_ = true;
  event("reboot");
  // The restarted ladder's first scan, before any client can connect again
  // (as before the READY line): D212.E and the actual positions are there
  // for the first read. While `freeze` is on only the test registers and the
  // module are refreshed, like in every frozen cycle.
  scan();
}

bool Plc::ctRunning() const {
  for (int n = 0; n < 6; ++n) {
    const Axis& ax = mod_.axis(n);
    if (ax.start_no == 1 && (ax.st == AxState::Positioning || ax.st == AxState::StopDecel)) return true;
  }
  return false;
}

int Plc::ctSlot() const {
  int slot = 0;
  for (int n = 0; n < 6; ++n) {
    const Axis& ax = mod_.axis(n);
    if (ax.start_no == 1 && (ax.st == AxState::Positioning || ax.st == AxState::StopDecel)) {
      if (slot == 0 || ax.slot < slot) slot = ax.slot;
    }
  }
  return slot;
}

void Plc::setClientCount(int n) {
  clients_ = n;
  d_.w[treg::kClients] = static_cast<uint16_t>(n);
}

void Plc::refreshTestRegs() {
  const LadderVars& s = ladder_.v;
  d_.w[treg::kMagic] = treg::kMagicValue;
  d_.w[treg::kVersion] = static_cast<uint16_t>(versionWord());
  d_.w[treg::kScanUs] = static_cast<uint16_t>(static_cast<uint32_t>(std::lround(cfg_.scan_ms * 1000.0)) & 0xFFFFu);
  uint16_t bits = 0;
  auto put = [&bits](int b, bool on) {
    if (on) bits = static_cast<uint16_t>(bits | (1u << b));
  };
  put(0, s.M_Stop_Latch);
  put(1, s.M_EStop);
  put(2, s.M_Start_Inhibit);
  put(3, s.M_HB_Alive);
  put(4, s.M_HB_Trip);
  put(5, s.M_Pause_Latch);
  put(6, s.M_Pause_Ready);
  put(7, s.M_Pause_Allow);
  put(8, s.M_Pause_Pend);
  put(9, s.Ct_Start_Hold);
  put(10, s.M_Target_OK);
  put(11, s.M_Cmd_Rej);
  put(12, ctRunning());
  put(13, mod_.servoOn());
  put(14, s.M_Any_Busy);
  d_.w[treg::kBits] = bits;
  d_.w[treg::kBusyMask] = mod_.busyMask();
  d_.w[treg::kCtSlot] = static_cast<uint16_t>(ctSlot());
  d_.w[treg::kCtSlotsWritten] = static_cast<uint16_t>(ladder_.cnt.ct_slots_written);
  d_.w[treg::kMoveStarts] = static_cast<uint16_t>(ladder_.cnt.move_starts);
  d_.w[treg::kCtArms] = static_cast<uint16_t>(ladder_.cnt.ct_arms);
  d_.w[treg::kStopTrigs] = static_cast<uint16_t>(ladder_.cnt.stop_trigs);
  for (int n = 0; n < 6; ++n) {
    d_.setReal(treg::kCommandDeg + 2 * n, static_cast<float>(mod_.axis(n).pos_deg));
  }
  d_.w[treg::kClients] = static_cast<uint16_t>(clients_);
  d_.w[treg::kRestarts] = static_cast<uint16_t>(ladder_.cnt.restarts);
  d_.w[treg::kDisconnect] = 0;
}

std::vector<std::string> Plc::takeEvents() {
  std::vector<std::string> out;
  out.swap(events_);
  return out;
}

bool Plc::takeDisconnectRequest() {
  const bool r = disconnect_;
  disconnect_ = false;
  return r;
}

// ---------------------------------------------------------------------------
// State dump
// ---------------------------------------------------------------------------

std::string Plc::stateJson() const {
  const LadderVars& s = ladder_.v;
  std::ostringstream o;
  o << "{\"t_ms\": " << std::llround(timeMs()) << ", \"scan\": " << cycles_ << ", \"clients\": " << clients_;
  o << ", \"actual_deg\": [";
  for (int n = 0; n < 6; ++n) o << (n ? "," : "") << num(static_cast<double>(d_.real(dev::kActualDeg + 2 * n)));
  o << "], \"command_deg\": [";
  for (int n = 0; n < 6; ++n) o << (n ? "," : "") << num(mod_.axis(n).pos_deg);
  o << "], \"feedrate\": [";
  for (int n = 0; n < 6; ++n) o << (n ? "," : "") << mod_.g32(bm::feedrate(n));
  o << "], \"busy\": [";
  for (int n = 0; n < 6; ++n) o << (n ? "," : "") << tf(mod_.axis(n).busy);
  o << "], \"status_word\": " << d_.d32(dev::kStatusWord);
  o << ", \"alarm_code\": " << d_.d32(dev::kAlarmCode);
  o << ", \"cmd_seq\": " << d_.d32(dev::kCmdSeq) << ", \"cmd_ack\": " << d_.d32(dev::kCmdAck);
  o << ", \"ct_seq\": " << d_.d32(dev::kCtSeq) << ", \"ct_ack\": " << d_.d32(dev::kCtAck);
  o << ", \"ct_start_ok\": " << d_.d32(dev::kCtStartOk) << ", \"last_reject\": " << d_.d32(dev::kLastReject);
  o << ", \"d124\": " << d_.w[dev::kCmdBits] << ", \"d126\": " << d_.w[dev::kJogBits];
  o << ", \"servo_on\": " << tf(mod_.servoOn()) << ", \"manual_mode\": " << tf(d_.bit(dev::kCmdBits, 4));
  o << ", \"estop\": " << tf(estopPressed()) << ", \"stop_latch\": " << tf(s.M_Stop_Latch);
  o << ", \"start_inhibit\": " << tf(s.M_Start_Inhibit);
  o << ", \"hb_alive\": " << tf(s.M_HB_Alive) << ", \"hb_trip\": " << tf(s.M_HB_Trip);
  o << ", \"pause_latch\": " << tf(s.M_Pause_Latch) << ", \"pause_ready\": " << tf(s.M_Pause_Ready);
  o << ", \"pause_allow\": " << tf(s.M_Pause_Allow);
  o << ", \"ct_owner\": " << tf(d_.bit(dev::kCmdBits, 6)) << ", \"ct_running\": " << tf(ctRunning());
  o << ", \"ct_slot\": " << ctSlot() << ", \"ct_slots_written\": " << ladder_.cnt.ct_slots_written;
  o << ", \"x\": " << x_ << ", \"y\": " << y_;
  o << ", \"counters\": {\"move_starts\": " << ladder_.cnt.move_starts << ", \"ct_arms\": " << ladder_.cnt.ct_arms;
  o << ", \"stop_trigs\": " << ladder_.cnt.stop_trigs << ", \"restarts\": " << ladder_.cnt.restarts;
  o << ", \"rejects\": " << ladder_.cnt.rejects << "}}";
  return o.str();
}

// ---------------------------------------------------------------------------
// stdin commands
// ---------------------------------------------------------------------------

std::string Plc::command(const std::string& line) {
  std::istringstream in(line);
  std::vector<std::string> t;
  for (std::string w; in >> w;) t.push_back(w);
  if (t.empty()) return "ERR empty command";
  const std::string& c = t[0];
  auto onOff = [&](size_t i, bool& out) {
    if (t.size() <= i) return false;
    if (t[i] == "on" || t[i] == "1") {
      out = true;
      return true;
    }
    if (t[i] == "off" || t[i] == "0") {
      out = false;
      return true;
    }
    return false;
  };
  long v = 0;

  if (c == "quit" || c == "exit") {
    quit_ = true;
    return "OK";
  }
  if (c == "estop") {
    bool on = false;
    if (t.size() != 2 || !onOff(1, on)) return "ERR usage: estop on|off";
    estop_stdin_ = on;
    return "OK";
  }
  if (c == "alarm") {
    if (t.size() == 2 && t[1] == "clear") {
      d_.setD32(treg::kAlarmCode, 0);
      return "OK";
    }
    if (t.size() == 3 && t[1] == "sticky") {
      bool on = false;
      if (!onOff(2, on)) return "ERR usage: alarm sticky on|off";
      d_.w[treg::kAlarmSticky] = on ? 1 : 0;
      return "OK";
    }
    if (t.size() == 2 && parseLong(t[1], v) && v != 0 && v >= INT32_MIN && v <= INT32_MAX) {
      // Written through 0 first so that the same code injected twice is a new error.
      last_inj_ = 0;
      d_.setD32(treg::kAlarmCode, static_cast<int32_t>(v));
      return "OK";
    }
    return "ERR usage: alarm <code>|clear|sticky on|off";
  }
  if (c == "x") {
    long idx = 0;
    if (t.size() != 3 || !parseLong(t[1], idx) || !parseLong(t[2], v) || idx < 1 || idx > 15 || (v != 0 && v != 1)) {
      return "ERR usage: x <1..15> <0|1>";
    }
    d_.setBit(treg::kXMask, static_cast<int>(idx), v == 1);
    return "OK";
  }
  if (c == "drop") {
    if (t.size() != 3 || !parseLong(t[2], v) || v < 0 || v > 65535) {
      return "ERR usage: drop ct_write|ct_ack|ct_start|move_start <n>";
    }
    int reg = 0;
    if (t[1] == "ct_write") reg = treg::kDropCtWrite;
    else if (t[1] == "ct_ack") reg = treg::kDropCtAck;
    else if (t[1] == "ct_start") reg = treg::kDropCtStart;
    else if (t[1] == "move_start") reg = treg::kDropMoveStart;
    else return "ERR usage: drop ct_write|ct_ack|ct_start|move_start <n>";
    d_.w[static_cast<size_t>(reg)] = static_cast<uint16_t>(v);
    return "OK";
  }
  if (c == "freeze") {
    bool on = false;
    if (t.size() != 2 || !onOff(1, on)) return "ERR usage: freeze on|off";
    d_.w[treg::kFreeze] = on ? 1 : 0;
    return "OK";
  }
  if (c == "delay") {
    if (t.size() != 2 || !parseLong(t[1], v) || v < 0 || v > 65535) return "ERR usage: delay <ms>";
    d_.w[treg::kDelayMs] = static_cast<uint16_t>(v);
    return "OK";
  }
  if (c == "disconnect") {
    disconnect_ = true;
    return "OK";
  }
  if (c == "speed") {
    if (t.size() != 2 || !parseLong(t[1], v) || v < 1 || v > 65535) return "ERR usage: speed <pct>";
    d_.w[treg::kSpeedPct] = static_cast<uint16_t>(v);
    return "OK";
  }
  if (c == "pos") {
    if (t.size() != 2) return "ERR usage: pos a,b,c,d,e,f";
    std::stringstream ss(t[1]);
    std::string item;
    std::vector<double> vals;
    while (std::getline(ss, item, ',')) {
      char* end = nullptr;
      const double dv = std::strtod(item.c_str(), &end);
      if (item.empty() || end == nullptr || *end != '\0' || !std::isfinite(dv)) return "ERR usage: pos a,b,c,d,e,f";
      vals.push_back(dv);
    }
    if (vals.size() != 6) return "ERR usage: pos a,b,c,d,e,f";
    std::array<double, 6> deg{};
    for (int n = 0; n < 6; ++n) deg[static_cast<size_t>(n)] = vals[static_cast<size_t>(n)];
    switch (teleport(deg)) {
      case Teleport::Done: return "OK";
      case Teleport::Moving: return "ERR axes are moving";
      case Teleport::OutOfRange: return "ERR position out of range";
    }
    return "ERR position out of range";
  }
  if (c == "reboot") {
    if (t.size() != 1) return "ERR usage: reboot";
    reboot();
    return "OK";
  }
  if (c == "set") {
    long addr = 0;
    if (t.size() != 3 || !parseLong(t[1], addr) || !parseLong(t[2], v) || v < -32768 || v > 65535) {
      return "ERR usage: set <address> <value>";
    }
    if (addr < 0 || addr >= kHoldingCount) return "ERR illegal address";
    const auto w = static_cast<uint16_t>(static_cast<uint32_t>(v) & 0xFFFFu);
    if (writeHolding(static_cast<int>(addr), 1, &w) != 0) return "ERR register is read-only";
    return "OK";
  }
  if (c == "get") {
    long addr = 0;
    long count = 1;
    if (t.size() < 2 || t.size() > 3 || !parseLong(t[1], addr) || (t.size() == 3 && !parseLong(t[2], count))) {
      return "ERR usage: get <address> [count]";
    }
    // `count` is a parsed long: compared without adding it to `addr` (overflow).
    if (count < 1 || addr < 0 || addr >= kHoldingCount || count > kHoldingCount - addr) return "ERR illegal address";
    std::string out = "OK";
    for (long i = 0; i < count; ++i) out += " " + std::to_string(d_.w[static_cast<size_t>(addr + i)]);
    return out;
  }
  if (c == "dump") {
    return "OK " + stateJson();
  }
  return "ERR unknown command: " + c;
}

}  // namespace plcsim
