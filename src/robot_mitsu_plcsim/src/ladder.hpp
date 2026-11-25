// robot_mitsu_plcsim/src/ladder.hpp - plc_v3_4.st, one scan at a time.
//
// Ladder::scan() is a statement-by-statement transcription of the
// executable part of plc_v3_4.st ("1. Decode Command Bits" to the end), in
// the same order, so that "which section writes last" is the same as in the
// PLC. Labels keep the names of the ST file.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "devices.hpp"
#include "module.hpp"

namespace plcsim {

/// Device assignment of the global labels (register map of the ST header).
namespace dev {
constexpr int kTargetDeg = 100;    ///< J1..J6_Target_Deg REAL, D100-D111
constexpr int kCommonSpeed = 112;  ///< DINT
constexpr int kCmdSeq = 120;       ///< DINT
constexpr int kHeartbeat = 122;    ///< DINT
constexpr int kCmdBits = 124;
constexpr int kJogBits = 126;
constexpr int kMaxSpeedReg = 132;  ///< DINT
constexpr int kCtCmd = 150;        ///< DINT
constexpr int kCtSeq = 152;        ///< DINT
constexpr int kCtSlot = 154;       ///< DINT
constexpr int kCtPattern = 156;    ///< Ct_Pattern_1..6 DINT, D156-D167
constexpr int kCtSpeed = 168;      ///< Ct_Speed_1..6 DINT, D168-D179
constexpr int kCtAck = 180;        ///< DINT
constexpr int kCtStartOk = 182;    ///< DINT
constexpr int kLastReject = 184;   ///< DINT
constexpr int kActualDeg = 200;    ///< J1..J6_Actual_Deg REAL, D200-D211
constexpr int kStatusWord = 212;   ///< DINT
constexpr int kAlarmCode = 214;    ///< DINT
constexpr int kCmdAck = 216;       ///< DINT
constexpr int kHeartbeatEcho = 218;  ///< DINT
constexpr int kScanCounter = 220;  ///< DINT
}  // namespace dev

/// Internal labels of the program (no device assigned). All start at 0 /
/// FALSE, like non-retained labels after power-up.
struct LadderVars {
  bool M120{}, M124{}, M125{}, M126{}, M127{}, M128{};
  bool M210{}, M211{}, M212{}, M213{}, M214{}, M215{};
  std::array<bool, 12> Mjog{};  ///< M300..M311
  bool M320{}, M330{}, M331{};
  bool M500{}, M501{}, M502{};
  bool M_EStop{}, M_EStop_Prev{}, M_EStop_Trig{};
  bool M_Alarm_Prev{}, M_Alarm_Trig{};
  bool M_Stop_Trig{}, M_Stop_Latch{}, M_Start_Inhibit{};
  bool M_All_AxStop{}, M_Any_Busy{}, M_SrvOff_Pend{}, M_CtRej_Stop{};
  bool M_HB_Trig{}, M_HB_Lost_Prev{}, M_HB_Trip{}, M_HB_Init{}, M_HB_Alive{};
  bool M_Tgt_Raw_OK{}, M_Target_OK{};
  bool M_JOG_Active{}, M_MoveJ_Busy{};
  bool M_Pause_Latch{}, M_Pause_Rel{}, M_Pause_Ready{}, M_Pause_Pend{}, M_Pause_Allow{};
  bool M_Cmd_Rej{};
  bool Ct_Start_Hold{};
  std::array<bool, 6> M_CtSeen{};  ///< M_CtSeen1..6: axis n has shown BUSY since the CT arm (section 24)
  int32_t Stop_MinHold_Scans{}, Stop_GiveUp_Scans{}, Servo_Off_Cap_Scans{};
  int32_t Stop_Min_Cnt{}, Stop_Cap_Cnt{}, Servo_Off_Cnt{};
  int32_t HB_Stale_Limit{}, HB_Last_Value{}, HB_Stale_Count{};
  int32_t Speed_Per_Pct{}, Common_Speed_Cmd{};
  std::array<int32_t, 6> J_Target_Cmd{};
  std::array<int32_t, 6> Raw_J{};
  std::array<float, 6> Tgt_Min{}, Tgt_Max{};
  int32_t Cmd_Rej_Seq{}, Pause_Min_Cnt{};
  int32_t Ct_Cleanup_Cnt{}, Ct_Start_Hold_Cnt{}, Z0{};
  std::array<uint16_t, 6> Ct_Ident{};
};

/// Simulator-only seams (test hooks). Not part of the ST program.
struct LadderHooks {
  bool old_ladder{false};            ///< --old-ladder: never set D212.E
  uint16_t* drop_ct_write{nullptr};  ///< D9104
  uint16_t* drop_ct_ack{nullptr};    ///< D9105
  uint16_t* drop_move_start{nullptr};  ///< D9108
  uint16_t* drop_ct_start{nullptr};  ///< D9109
  uint32_t ct_cmd_gen{0};            ///< bumped by every client write that touches D150-D179
  bool ack_dropped{false};           ///< a CT command was swallowed by `drop ct_ack`
  int32_t ack_dropped_seq{0};
  uint32_t ack_dropped_gen{0};
};

struct LadderCounters {
  uint32_t move_starts{0};
  uint32_t ct_arms{0};
  uint32_t stop_trigs{0};
  uint32_t restarts{0};
  uint32_t rejects{0};
  uint32_t ct_slots_written{0};  ///< since the last accepted arm
};

class Ladder {
 public:
  LadderVars v;
  LadderCounters cnt;

  /// One program scan. `x0` is the input image of X0 for this scan; `ev`
  /// receives event texts (without the "EVT <ms>" prefix).
  void scan(DMem& D, MotionModule& U, bool x0, LadderHooks& hk, std::vector<std::string>& ev);
};

}  // namespace plcsim
