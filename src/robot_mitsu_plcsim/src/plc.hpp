// robot_mitsu_plcsim/src/plc.hpp - the simulated PLC: device memory, the
// ladder program, the simple-motion module and the simulator's test hooks.
//
// Plc has no clock and no threads: scan() is one PLC cycle of
// PlcConfig::scan_ms (END processing is whatever the caller wrote since the
// previous scan(), then the program scan, then one module cycle). Unit tests
// step it directly; the executable calls it from its scan thread and guards
// every call with one mutex, which is what makes a Modbus write atomic with
// respect to a scan.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "devices.hpp"
#include "ladder.hpp"
#include "module.hpp"

namespace plcsim {

struct PlcConfig {
  double scan_ms{4.0};
  std::array<double, 6> start_deg{{0, 0, 0, 0, 0, 0}};
  bool estop_pressed{false};
  bool old_ladder{false};
  /// `reboot`: keep PLC_Scan_Counter (D220-D221) instead of clearing it. The
  /// ST header declares that label VAR_GLOBAL_RETAIN; the README's "Power
  /// cycle" clears D0-D8999. Default = the README (see "Model assumptions").
  bool retain_scan_counter{false};
  ModuleConfig module;
};

/// Test registers (README "Test registers").
namespace treg {
constexpr int kMagic = 9000;
constexpr int kVersion = 9001;
constexpr int kScanUs = 9002;
constexpr int kBits = 9003;
constexpr int kBusyMask = 9004;
constexpr int kCtSlot = 9005;
constexpr int kCtSlotsWritten = 9006;
constexpr int kMoveStarts = 9007;
constexpr int kCtArms = 9008;
constexpr int kStopTrigs = 9009;
constexpr int kCommandDeg = 9010;  // ..9021
constexpr int kClients = 9022;
constexpr int kRestarts = 9023;
constexpr int kEstop = 9100;
constexpr int kAlarmCode = 9101;   // DINT
constexpr int kAlarmSticky = 9103;
constexpr int kDropCtWrite = 9104;
constexpr int kDropCtAck = 9105;
constexpr int kFreeze = 9106;
constexpr int kXMask = 9107;
constexpr int kDropMoveStart = 9108;
constexpr int kDropCtStart = 9109;
constexpr int kSpeedPct = 9110;
constexpr int kDelayMs = 9111;
constexpr int kDisconnect = 9112;
constexpr int kReboot = 9113;       // write != 0: PLC power cycle, reads back 0
constexpr int kTeleportDeg = 9114;  // ..9125, float32 WIRE deg, plain storage
constexpr int kTeleport = 9126;     // write != 0: teleport; reads back 0 = applied, 2 = refused
constexpr int kFirst = 9000;
constexpr int kHookFirst = 9100;
constexpr int kHookLast = 9126;
constexpr uint16_t kMagicValue = 0x5349;
}  // namespace treg

class Plc {
 public:
  explicit Plc(const PlcConfig& cfg = PlcConfig{});

  // ---- device access for the Modbus server: 0 = done, else exception code ----
  int readHolding(int addr, int count, uint16_t* out) const;
  int writeHolding(int addr, int count, const uint16_t* in);
  int readCoils(int addr, int count, bool* out) const;    ///< Y
  int writeCoils(int addr, int count, const bool* in);
  int readInputs(int addr, int count, bool* out) const;   ///< X

  /// One PLC cycle (scan_ms of simulated time).
  void scan();

  /// PLC power cycle (README "Power cycle"): D0-D8999, Y, the ladder's
  /// internal labels and the module's buffer memory are cleared, the axes
  /// stand still where they are, the counters restart, every client is to be
  /// disconnected (takeDisconnectRequest()). Kept: axis positions, E-stop
  /// state, X inputs, the hooks D9100-D9111. The first scan of the restarted
  /// ladder runs before this returns.
  void reboot();

  enum class Teleport { Done, Moving, OutOfRange };
  /// Put the axes at `deg` (WIRE frame) - the `pos` command and D9126.
  /// Refused, with nothing changed, while an axis is not at rest or when a
  /// value is not finite / beyond what the DINT feed value can hold.
  Teleport teleport(const std::array<double, 6>& deg);
  /// Largest |position| a teleport accepts, degrees (feed value = DINT, 1e-5 deg).
  static constexpr double kTeleportMaxDeg = 21474.0;

  // ---- hooks that do not live in a register ----
  void setEstopStdin(bool pressed) { estop_stdin_ = pressed; }
  void setEstopFile(bool pressed) { estop_file_ = pressed; }
  void setClientCount(int n);
  /// One stdin command line; returns the reply line ("OK ..." / "ERR ...").
  std::string command(const std::string& line);
  bool quitRequested() const { return quit_; }
  bool takeDisconnectRequest();
  int responseDelayMs() const { return d_.w[treg::kDelayMs]; }

  std::string stateJson() const;
  /// Event lines since the last call, complete ("EVT <ms> <name> ...").
  std::vector<std::string> takeEvents();

  // ---- direct access (unit tests, state dump) ----
  DMem& d() { return d_; }
  const DMem& d() const { return d_; }
  MotionModule& module() { return mod_; }
  const MotionModule& module() const { return mod_; }
  Ladder& ladder() { return ladder_; }
  const Ladder& ladder() const { return ladder_; }
  uint64_t cycles() const { return cycles_; }
  double timeMs() const { return static_cast<double>(cycles_) * cfg_.scan_ms; }
  uint16_t x() const { return x_; }
  uint16_t y() const { return y_; }
  bool estopPressed() const { return (x_ & 1u) == 0; }
  bool ctRunning() const;
  int ctSlot() const;

 private:
  void refreshInputs();
  void refreshTestRegs();
  void event(const std::string& text);

  PlcConfig cfg_;
  DMem d_;
  MotionModule mod_;
  Ladder ladder_;
  LadderHooks hooks_;
  std::vector<std::string> events_;
  uint64_t cycles_{0};
  uint16_t x_{1};
  uint16_t y_{0};
  bool estop_stdin_{false};
  bool estop_file_{false};
  bool quit_{false};
  bool disconnect_{false};
  int clients_{0};
  int32_t last_inj_{0};
};

}  // namespace plcsim
