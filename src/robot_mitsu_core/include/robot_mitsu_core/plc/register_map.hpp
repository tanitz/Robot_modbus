// robot_mitsu_core/plc/register_map.hpp
//
// The complete register / bit / code map of plc_v3_4.st (FX5U + FX5-80SSC-G)
// as seen over Modbus TCP, as constexpr. HEADER-ONLY, complete.
// Source of truth: the "Register Map" block and the set A-D notes at the top
// of plc_v3_4.st; cross-checked with gui/PLC.py (_T, _S, _B, _CT, ST_*_BIT,
// REJECT_TEXT, HB_*).
//
// Addressing: holding register N = D<N> (FC03 / FC06 / FC16, zero based).
// 32-bit values (DINT, REAL/float32) occupy two registers, LOW WORD FIRST.
// Discrete input N = X index N (FC02), coil N = Y index N (FC01 / FC05) -
// FX5 "dedicated" device allocation, see OPEN_ISSUES.md about octal labels.
#pragma once

#include <array>
#include <cstdint>

namespace rmc::plc::reg {

// ---- PC -> PLC target block D100-D123 (one FC16 for a point_move) ----------
inline constexpr int kTargetBase = 100;      ///< D100-D111 J1..J6 target, float32 deg, WIRE frame
inline constexpr int kSpeed = 112;           ///< D112-113 Common_Speed, DINT 1..100 % (also JOG speed)
inline constexpr int kAccel = 114;           ///< D114-115 DINT %
inline constexpr int kDecel = 116;           ///< D116-117 DINT %
inline constexpr int kMoveType = 118;        ///< D118-119 DINT 0 = joint
inline constexpr int kCmdSeq = 120;          ///< D120-121 DINT, new value per point_move
inline constexpr int kHeartbeat = 122;       ///< D122-123 DINT, must keep changing (watchdog)
inline constexpr int kTargetBlockCount = 24; ///< D100-D123
inline constexpr int kTargetJointsCount = 12;///< D100-D111
constexpr int targetJoint(int joint) { return kTargetBase + 2 * joint; }

inline constexpr int kCmdBits = 124;         ///< D124 command bits (word)
inline constexpr int kJogBits = 126;         ///< D126 JOG bits (word)
inline constexpr int kMaxSpeedReg = 132;     ///< D132-133 cmd units at 100 % (0 = keep); NOT written by the core

/// D124 bit numbers.
namespace cmd {
inline constexpr int kServoOn = 0;      ///< LEVEL, held by the PC
inline constexpr int kStartMove = 1;    ///< set per point_move; PLC clears it when it triggers / drops
inline constexpr int kStop = 2;         ///< PULSE; PLC clears it itself -> clear the shadow too
inline constexpr int kResetAlarm = 3;   ///< PULSE; PLC clears it itself -> clear the shadow too
inline constexpr int kManualMode = 4;   ///< LEVEL
inline constexpr int kReserved5 = 5;    ///< M211, former Follow: the PC ALWAYS writes 0
inline constexpr int kCtOwner = 6;      ///< LEVEL, M212 "CT owns the axes"
inline constexpr int kPauseReq = 7;     ///< request, CONSUMED (cleared) by the PLC (v3.4 set D)
inline constexpr int kResumeReq = 8;    ///< request, CONSUMED (cleared) by the PLC (v3.4 set D)
}  // namespace cmd
constexpr uint16_t bit(int n) { return static_cast<uint16_t>(1u << n); }

/// D126: axis i '+' is bit 2*i, '-' is bit 2*i+1, in the WIRE direction.
constexpr int jogBit(int joint, bool wire_positive) { return joint * 2 + (wire_positive ? 0 : 1); }

// ---- Continuous-Trajectory engine D150-D185 (ladder section 22) -------------
inline constexpr int kCtCmd = 150;       ///< D150-151 DINT 0 idle / 1 write slot / 2 arm+start
inline constexpr int kCtSeq = 152;       ///< D152-153 DINT handshake counter (PC increments)
inline constexpr int kCtSlot = 154;      ///< D154-155 DINT positioning data No.
inline constexpr int kCtPattern = 156;   ///< D156-167 6 x DINT per axis: 3 continuous / 0 stop
inline constexpr int kCtSpeed = 168;     ///< D168-179 6 x DINT per axis [Da.8], deg/s * 60000
inline constexpr int kCtWriteBase = 150; ///< D150-D179: Cmd, Seq, Slot, patterns, speeds
inline constexpr int kCtWriteCount = 30; ///<   -> ONE FC16 (ARCHITECTURE 2.2)
inline constexpr int kCtAck = 180;       ///< D180-181 DINT echo of Ct_Seq (PLC -> PC)
inline constexpr int kCtStartOk = 182;   ///< D182-183 DINT 1 = arm gate passed, 0 = refused
inline constexpr int kLastReject = 184;  ///< D184-185 DINT, see Reject
inline constexpr int kCtReadBase = 180;  ///< D180-D185: Ack, Start_OK, Last_Reject
inline constexpr int kCtReadCount = 6;   ///<   -> ONE FC03 per handshake poll

inline constexpr int kCtCmdIdle = 0;
inline constexpr int kCtCmdWriteSlot = 1;
inline constexpr int kCtCmdArm = 2;
inline constexpr int kCtPatternStop = 0;
inline constexpr int kCtPatternContinuous = 3;

inline constexpr double kCtSpeedScale = 60000.0;  ///< Da.8 = deg/s * 60000
inline constexpr double kCtMinSpeedDps = 0.01;    ///< floor so a segment never gets speed 0
inline constexpr int kCtSlotMaxPlc = 100;         ///< ladder accepts Ct_Slot 1..100
inline constexpr int kCtMaxSlots = 99;            ///< slots the PC uses (gui/PLC.py _CT_MAX_SLOTS)
inline constexpr int kCtMaxPoints = kCtMaxSlots - 1;  ///< waypoints per block; slot n+1 = guard terminator
inline constexpr int kCtClassicSlot = 2;          ///< classic point_move uses positioning data No.2

/// Common_Speed 100 % = 2,000,000 command units; 1 deg/s = 60,000 CU
/// -> the servo's 100 % reference speed (gui/PLC.py SERVO_MAX_DPS).
inline constexpr double kSpeed100PctCu = 2000000.0;
inline constexpr double kServoMaxDpsDefault = kSpeed100PctCu / kCtSpeedScale;  // 33.33 deg/s

// ---- PLC -> PC status block D200-D221 (ONE FC03, 22 registers) --------------
inline constexpr int kStatusBase = 200;    ///< D200-D211 J1..J6 actual, float32 deg, WIRE frame
inline constexpr int kStatusWord = 212;    ///< D212-213 DINT, bits below
inline constexpr int kAlarmCode = 214;     ///< D214-215 DINT, 0 = none
inline constexpr int kCmdAck = 216;        ///< D216-217 DINT echo of Cmd_Seq
inline constexpr int kHeartbeatEcho = 218; ///< D218-219 DINT
inline constexpr int kScanCounter = 220;   ///< D220-221 DINT
inline constexpr int kStatusCount = 22;
constexpr int actualJoint(int joint) { return kStatusBase + 2 * joint; }

/// D212 Status_Word bit numbers.
namespace st {
inline constexpr int kModuleReady = 0;
inline constexpr int kServoOn = 1;
inline constexpr int kForcedStopReleased = 2;
inline constexpr int kManualMode = 3;
inline constexpr int kStartRequest = 4;
inline constexpr int kStopRequest = 5;
inline constexpr int kResetRequest = 6;
inline constexpr int kJogActive = 7;      ///< echo of D126 <> 0
inline constexpr int kPauseLatched = 8;   ///< set D: pause latched
inline constexpr int kPauseReady = 9;     ///< set D: latched AND at rest -> Resume accepted
inline constexpr int kEstop = 10;         ///< D212.A  E-stop pressed (X0 OFF)
inline constexpr int kStopLatch = 11;     ///< D212.B  stop latch active ("stopping")
inline constexpr int kHbTrip = 12;        ///< D212.C  PC heartbeat lost / trip not acknowledged
inline constexpr int kAnyBusy = 13;       ///< D212.D  any of the six axes BUSY ([Md.141]); only with the marker
inline constexpr int kProtocol34 = 14;    ///< D212.E  PROTOCOL MARKER (sets C/D); absent -> MONITOR-ONLY
}  // namespace st

/// Last_Reject (D184) codes.
enum class Reject : int32_t {
  None = 0,
  CtSlotRange = 1,
  CtPattern = 2,
  CtSpeed = 3,
  CtTarget = 4,
  CtArmRefused = 5,  ///< start gate closed, or (final round, FL4) an axis is still BUSY (D212.D)
  CtUnknownCmd = 6,
  MoveTarget = 7,
  /// classic point_move refused: gate closed (manual mode off, module not
  /// ready, forced stop or servo OFF), or - ladder of the final round, FL2 -
  /// a JOG bit (D126) / D124.5 is set. Handled like MoveTarget: D124.1
  /// cleared, Cmd_Ack NOT advanced, the refused sequence remembered.
  MoveGate = 8,
};

/// Operator text of a Last_Reject code (gui/PLC.py REJECT_TEXT).
constexpr const char* rejectText(int32_t code) {
  switch (code) {
    case 0: return "accepted";
    case 1: return "Ct_Slot out of range";
    case 2: return "Ct_Pattern is not 0 or 3";
    case 3: return "Ct_Speed below 1";
    case 4: return "target is not a valid number or outside the axis range";
    case 5: return "CT arm refused by the start gate (gate closed, or an axis is still BUSY - D212.D)";
    case 6: return "unknown Ct_Cmd";
    case 7: return "point_move target is not a valid number or outside the axis range";
    case 8:
      return "point_move refused: gate closed (manual mode off, module not ready, forced stop or servo OFF) or a JOG "
             "bit / D124.5 is set";
    default: return "unknown reason";
  }
}

// ---- program variables mirror (gui/variables.py) -----------------------------
inline constexpr int kVarBase = 1000;   ///< variable n -> D(1000+n), signed 16 bit
inline constexpr int kVarCount = 16;
inline constexpr int kVarMin = -32768;
inline constexpr int kVarMax = 32767;

// ---- digital I/O ---------------------------------------------------------------
inline constexpr int kInputBase = 0;    ///< discrete input address of X index 0
inline constexpr int kOutputBase = 0;   ///< coil address of Y index 0
inline constexpr int kIoCount = 16;     ///< X0..X15 / Y0..Y15 (indices, see OPEN_ISSUES)
inline constexpr int kEstopInput = 0;   ///< X0 = E-stop, NC: ON = normal

// ---- directions -------------------------------------------------------------------
/// Per-joint "servo runs opposite to the URDF" flags (gui/PLC.py
/// DEFAULT_INVERT). wire = dir * model + offset, dir = -1 when inverted.
inline constexpr std::array<bool, 6> kDefaultInvert{false, true, false, true, true, true};

/// Ladder-side target limits, WIRE frame, degrees (section 5 Tgt_Min/Max_Jn).
/// Informational: the core checks in the model frame (common/limits.hpp).
inline constexpr std::array<double, 6> kLadderTgtMinWire{-186.0, -61.0, -221.0, -361.0, -126.0, -361.0};
inline constexpr std::array<double, 6> kLadderTgtMaxWire{186.0, 77.0, 151.0, 361.0, 126.0, 361.0};

// ---- ladder timing (assumes the 4 ms scan of plc_v3_4.st) ----------------------
inline constexpr int kLadderHbStaleMs = 500;     ///< HB_Stale_Limit 125 scans
inline constexpr int kLadderCtStartHoldMs = 200; ///< Ct_Start_Hold_Cnt 50 scans
inline constexpr int kLadderStopMinHoldMs = 40;  ///< Stop_MinHold_Scans 10
/// Section 23: for 20 scans after D124.6 (CT owner) fell, the ladder holds
/// the axis-stop signals [Cd.180] WITHOUT showing it in D212. A point_move /
/// CT arm sent in that window is acknowledged and then refused by the
/// module; a JOG does not start (OPEN_ISSUES "From plcsim" P2.3). The
/// reference never met it (its 100 ms tick was slower than the hold).
inline constexpr int kLadderCtReleaseHoldMs = 80;   ///< Ct_Cleanup_Cnt 20 scans
/// What the driver waits after releasing CT ownership before it lets a start
/// through (the hold + a margin for scan-time jitter and the Modbus latency).
inline constexpr int kCtReleaseSettleMs = 120;

// ---- simulator identification (robot_mitsu_plcsim README "Test registers") ------
/// The ONE register of the simulator the core reads (Plc::isSimulator(), once
/// after every (re)connect): D9000 holds the magic "SI". The FX5U has no such
/// register (Modbus exception) or holds something else. The core never
/// writes above D8999 and never reads another test register.
inline constexpr int kSimMagicReg = 9000;
inline constexpr uint16_t kSimMagic = 0x5349;

// ---- register-monitor table (gui/PLC.py PlcRegisterTable._ROWS) ----------------
/// Raw blocks the monitor needs: D100-D126 and D150-D185.
inline constexpr int kMonitorABase = 100;
inline constexpr int kMonitorACount = 27;
inline constexpr int kMonitorBBase = 150;
inline constexpr int kMonitorBCount = 36;

}  // namespace rmc::plc::reg
