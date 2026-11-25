// robot_mitsu_plcsim/src/ladder.cpp - transcription of plc_v3_4.st.
//
// Read next to the ST file: the section numbers and label names are the ST
// file's own, the statements are in the same order. Lines marked [hook] or
// [evt] are simulator additions (test hooks / event log) and change nothing
// the ST program computes unless a hook is armed.
//
// Reading decisions where the ST text does not settle the semantics:
//  L1 REAL_TO_DINT rounds to nearest (ties away from zero); the product
//     J_Target_Deg * 100000.0 is single precision.
//  L2 "Alarm_Code := U1\G2406" assigns a 16-bit word to a DINT: taken as
//     signed (INT -> DINT), so a code >= 8000H reads negative in D214-D215.
//  L3 "Ct_Ident_n := H0100 + Ct_Pattern_n" (DINT into a Word): low 16 bits.
//     It is only stored after Ct_Pattern_n was checked to be 0 or 3.
//  L4 "Common_Speed * Speed_Per_Pct" wraps like a 32-bit multiplication.
//  L5 Bits of a DINT label are addressed through its low word (D212.x,
//     D124.x), "Status_Word := 0" clears D212 and D213.
//
// Transcribed from the ST file as of 2026-11-20, "final round" (section 15
// refuses a point_move requested while a JOG bit or D124.5 is set with
// Last_Reject = 8, only D124.6 still holds one back; section 24 starts every
// axis at most once per arm, M_CtSeen1..6; the CT arm is refused while any
// axis is BUSY). After a change of the ST file,
// diff it against this file section by section.
#include "ladder.hpp"

#include <cmath>
#include <cstdio>

namespace plcsim {

namespace {
std::string fmt(const char* f, long a = 0, long b = 0) {
  char buf[96];
  std::snprintf(buf, sizeof(buf), f, a, b);
  return buf;
}
}  // namespace

void Ladder::scan(DMem& D, MotionModule& U, bool X0, LadderHooks& hk, std::vector<std::string>& ev) {
  LadderVars& s = v;
  using namespace dev;

  // [evt] values at the start of the scan, for edge reporting only
  const bool e_latch = s.M_Stop_Latch;
  const bool e_trip = s.M_HB_Trip;
  const bool e_pause = s.M_Pause_Latch;
  const bool e_ready = s.M_Pause_Ready;
  const bool e_servo = U.gbit(bm::kServoOn, 0);
  const bool e_estop = s.M_EStop;
  bool e_resumed = false;

  auto Cmd_Seq = [&] { return D.d32(kCmdSeq); };
  auto Cmd_Ack = [&] { return D.d32(kCmdAck); };
  auto Last_Reject = [&] { return D.d32(kLastReject); };
  auto Alarm_Code = [&] { return D.d32(kAlarmCode); };
  auto stopBits = [&](bool on) {
    for (int n = 0; n < 6; ++n) U.setGbit(bm::axisStop(n), 0, on);
  };
  auto startBits = [&](bool on) {
    for (int n = 0; n < 6; ++n) U.setGbit(bm::posStart(n), 0, on);
  };
  auto jogBitsOff = [&] {
    for (int n = 0; n < 6; ++n) {
      U.setGbit(bm::jogFwd(n), 0, false);
      U.setGbit(bm::jogRev(n), 0, false);
    }
  };

  // ======================================================
  // 1. Decode Command Bits
  // ======================================================
  s.M120 = D.bit(kCmdBits, 0);
  s.M126 = D.bit(kCmdBits, 1);
  s.M124 = D.bit(kCmdBits, 2);
  s.M125 = D.bit(kCmdBits, 3);
  s.M210 = D.bit(kCmdBits, 4);
  s.M211 = D.bit(kCmdBits, 5);
  s.M212 = D.bit(kCmdBits, 6);
  s.M214 = D.bit(kCmdBits, 7);
  s.M215 = D.bit(kCmdBits, 8);

  // ======================================================
  // 2. Decode JOG Bits
  // ======================================================
  for (int i = 0; i < 12; ++i) s.Mjog[static_cast<size_t>(i)] = D.bit(kJogBits, i);

  // ======================================================
  // 3. PLC Ready / Forced Stop / Module Ready
  // ======================================================
  U.setGbit(bm::kPlcReady, 0, X0);
  U.setG(bm::kForcedStopValid, 1);
  s.M320 = U.gbit(bm::kModuleStatus, 0);
  s.M330 = (U.g(bm::kForcedStopStatus) == 1);
  s.M331 = (U.g(bm::kForcedStopStatus) == 0);

  // ======================================================
  // 3.5 Stop Latch / E-stop supervisor
  // ======================================================
  s.Stop_MinHold_Scans = 10;
  s.Stop_GiveUp_Scans = 750;
  s.Servo_Off_Cap_Scans = 1000;
  s.HB_Stale_Limit = 125;

  s.M_EStop = !X0;
  s.M_EStop_Trig = s.M_EStop && !s.M_EStop_Prev;
  s.M_EStop_Prev = s.M_EStop;

  s.M_Alarm_Trig = (Alarm_Code() != 0) && !s.M_Alarm_Prev;
  s.M_Alarm_Prev = (Alarm_Code() != 0);

  s.M_All_AxStop = true;
  for (int n = 0; n < 6; ++n) {
    if (U.g(bm::feedrate(n)) != 0 || U.g(bm::feedrate(n) + 1) != 0) s.M_All_AxStop = false;
  }

  s.M_Any_Busy = (U.g(bm::kBusy) & 0x003F) != 0;

  s.M_HB_Trig = !s.M_HB_Alive && !s.M_HB_Lost_Prev;
  s.M_HB_Lost_Prev = !s.M_HB_Alive;

  if (s.M_HB_Trig) s.M_HB_Trip = true;
  if (s.M_HB_Trip && s.M_HB_Alive && (s.M124 || s.M125)) s.M_HB_Trip = false;

  if (s.M_EStop_Trig) ev.push_back("estop on");                      // [evt]
  if (!s.M_EStop && e_estop) ev.push_back("estop off");              // [evt]
  s.M_Stop_Trig = s.M124 || s.M_EStop_Trig || s.M_Alarm_Trig || s.M_HB_Trig || s.M_CtRej_Stop;
  if (s.M_Stop_Trig) {  // [evt]
    std::string why;
    auto add = [&why](bool c, const char* name) {
      if (c) why += (why.empty() ? "" : "+") + std::string(name);
    };
    add(s.M124, "pc_stop");
    add(s.M_EStop_Trig, "estop");
    add(s.M_Alarm_Trig, "alarm");
    add(s.M_HB_Trig, "hb");
    add(s.M_CtRej_Stop, "ct_reject");
    ev.push_back(std::string(e_latch ? "stop_latch retrig trig=" : "stop_latch on trig=") + why);
    ++cnt.stop_trigs;
  }
  s.M_CtRej_Stop = false;

  if (s.M124) D.setBit(kCmdBits, 2, false);

  if (s.M_Stop_Trig) {
    s.M_Stop_Latch = true;
    s.Stop_Min_Cnt = s.Stop_MinHold_Scans;
    s.Stop_Cap_Cnt = s.Stop_GiveUp_Scans;
  }

  if (s.M_Stop_Latch) {
    if ((s.M_All_AxStop && (s.Stop_Min_Cnt < 1)) || (s.Stop_Cap_Cnt < 1)) {
      s.M_Stop_Latch = false;
      ev.push_back(s.M_All_AxStop ? "stop_latch off" : "stop_latch off reason=give_up");  // [evt]
    } else {
      if (s.Stop_Min_Cnt > 0) s.Stop_Min_Cnt = s.Stop_Min_Cnt - 1;
      if (s.Stop_Cap_Cnt > 0) s.Stop_Cap_Cnt = s.Stop_Cap_Cnt - 1;
    }
  }

  s.M_Start_Inhibit = s.M_Stop_Latch || s.M_EStop || !s.M_HB_Alive || s.M_HB_Trip;

  if (s.M_HB_Trip && !e_trip) ev.push_back("hb_trip");               // [evt]
  if (!s.M_HB_Trip && e_trip) ev.push_back("hb_ack");                // [evt]

  // ======================================================
  // 4. Default Common Speed (Percentage Input)
  // ======================================================
  if (D.d32(kCommonSpeed) < 1) D.setD32(kCommonSpeed, 10);  // "< 1", not "= 0": a negative value too
  if (D.d32(kCommonSpeed) < 0) D.setD32(kCommonSpeed, 0);    // (never true any more; kept as in the ST file)
  if (D.d32(kCommonSpeed) > 100) D.setD32(kCommonSpeed, 100);

  if (D.d32(kMaxSpeedReg) > 0) {
    s.Speed_Per_Pct = D.d32(kMaxSpeedReg) / 100;
  } else {
    s.Speed_Per_Pct = 20000;
  }
  s.Common_Speed_Cmd =
      static_cast<int32_t>(static_cast<uint32_t>(static_cast<int64_t>(D.d32(kCommonSpeed)) * s.Speed_Per_Pct));

  // ======================================================
  // 5. Validate Target, then Convert REAL Degree to DINT
  // ======================================================
  s.Tgt_Min = {{-186.0f, -61.0f, -221.0f, -361.0f, -126.0f, -361.0f}};
  s.Tgt_Max = {{186.0f, 77.0f, 151.0f, 361.0f, 126.0f, 361.0f}};

  // Step 1: raw exponent bits of the high words (bits 7..E all TRUE = NaN/INF).
  s.M_Tgt_Raw_OK = true;
  for (int n = 0; n < 6; ++n) {
    const int hi = kTargetDeg + 2 * n + 1;
    if (D.bit(hi, 7) && D.bit(hi, 8) && D.bit(hi, 9) && D.bit(hi, 10) && D.bit(hi, 11) && D.bit(hi, 12) &&
        D.bit(hi, 13) && D.bit(hi, 14)) {
      s.M_Tgt_Raw_OK = false;
    }
  }

  // Step 2: range check, REAL compares only inside this IF.
  s.M_Target_OK = false;
  if (s.M_Tgt_Raw_OK) {
    s.M_Target_OK = true;
    for (int n = 0; n < 6; ++n) {
      const float deg = D.real(kTargetDeg + 2 * n);
      if ((deg < s.Tgt_Min[static_cast<size_t>(n)]) || (deg > s.Tgt_Max[static_cast<size_t>(n)])) {
        s.M_Target_OK = false;
      }
    }
  }

  if (s.M_Target_OK) {
    for (int n = 0; n < 6; ++n) {
      const float prod = D.real(kTargetDeg + 2 * n) * 100000.0f;
      s.J_Target_Cmd[static_cast<size_t>(n)] = static_cast<int32_t>(std::lround(static_cast<double>(prod)));
    }
  }

  // ======================================================
  // 6. Servo ON / OFF
  // ======================================================
  if (s.M_EStop || (Alarm_Code() != 0) || s.M_SrvOff_Pend) {
    D.setBit(kCmdBits, 0, false);
    s.M120 = false;
  }

  if (s.M120 && s.M320 && s.M330 && !s.M_EStop && (Alarm_Code() == 0)) {
    U.setGbit(bm::kServoOn, 0, true);
  }

  if (s.M_EStop || (Alarm_Code() != 0)) {
    if (U.gbit(bm::kServoOn, 0) && !s.M_SrvOff_Pend) {
      s.M_SrvOff_Pend = true;
      s.Servo_Off_Cnt = s.Servo_Off_Cap_Scans;
    }
  }

  if (s.M_SrvOff_Pend) {
    if (!s.M_Stop_Latch || (s.Servo_Off_Cnt < 1)) {
      U.setGbit(bm::kServoOn, 0, false);
      s.M_SrvOff_Pend = false;
    } else {
      s.Servo_Off_Cnt = s.Servo_Off_Cnt - 1;
    }
  }

  if (s.M331 || (!s.M120 && !s.M_SrvOff_Pend)) {
    U.setGbit(bm::kServoOn, 0, false);
  }

  // ======================================================
  // 7. JOG Speed Update
  // ======================================================
  for (int n = 0; n < 6; ++n) U.setG32(bm::jogSpeed(n), s.Common_Speed_Cmd);

  // ======================================================
  // 7.5 Mode Arbitration
  // ======================================================
  s.M_JOG_Active = (D.w[kJogBits] != 0);
  s.M_MoveJ_Busy = (U.g(bm::kBusy) != 0);
  if (s.M124) s.M_MoveJ_Busy = false;

  // ======================================================
  // 8. JOG Master Enable
  // ======================================================
  s.M500 = s.M210 && s.M320 && s.M330 && U.gbit(bm::kServoOn, 0) && !s.M_Pause_Latch && !s.M_Start_Inhibit &&
           (!s.M_MoveJ_Busy || s.M_JOG_Active);

  // ======================================================
  // 9. JOG Safety
  // ======================================================
  if (!s.M500) {
    D.w[kJogBits] = 0;
    jogBitsOff();
  }

  // ======================================================
  // 10. Same Axis Direction Interlock
  // ======================================================
  for (int n = 0; n < 6; ++n) {
    if (D.bit(kJogBits, 2 * n) && D.bit(kJogBits, 2 * n + 1)) {
      D.setBit(kJogBits, 2 * n, false);
      D.setBit(kJogBits, 2 * n + 1, false);
    }
  }

  // ======================================================
  // 11. Re-Decode JOG Bits After Interlock Cleanup
  // ======================================================
  for (int i = 0; i < 12; ++i) s.Mjog[static_cast<size_t>(i)] = D.bit(kJogBits, i);

  // ======================================================
  // 12. JOG Command Output
  // ======================================================
  if (s.M500) {
    for (int n = 0; n < 6; ++n) {
      const bool plus = s.Mjog[static_cast<size_t>(2 * n)];
      const bool minus = s.Mjog[static_cast<size_t>(2 * n + 1)];
      U.setGbit(bm::jogFwd(n), 0, plus && !minus);
      U.setGbit(bm::jogRev(n), 0, minus && !plus);
    }
  }

  // ======================================================
  // 13. STOP Request
  // ======================================================
  if (s.M_Stop_Latch) {
    D.w[kJogBits] = 0;
    startBits(false);
    jogBitsOff();
    stopBits(true);

    s.M_Pause_Latch = false;
    D.setBit(kCmdBits, 7, false);
    D.setBit(kCmdBits, 8, false);
    s.M214 = false;
    s.M215 = false;

    D.setBit(kCmdBits, 2, false);
  } else {
    stopBits(false);
  }

  if (s.M_Start_Inhibit) {
    if (s.M126 && (Cmd_Seq() != Cmd_Ack()) && ((Last_Reject() == 7) || (Last_Reject() == 8))) {
      D.setD32(kLastReject, 0);
    }
    if (s.M126 && (Cmd_Seq() != Cmd_Ack())) {  // [evt]
      ev.push_back(fmt("move_drop seq=%ld reason=inhibit", Cmd_Seq()));
    }
    D.setD32(kCmdAck, Cmd_Seq());
    D.setBit(kCmdBits, 1, false);
    s.M126 = false;
    D.w[kJogBits] = 0;
    s.Ct_Start_Hold = false;
    s.M_Pause_Latch = false;
    s.M_Pause_Allow = false;
    D.setBit(kCmdBits, 7, false);
    D.setBit(kCmdBits, 8, false);
    s.M214 = false;
    s.M215 = false;
  }

  // ======================================================
  // 13.5 Pause / Resume with feedback
  // ======================================================
  if (s.M_Start_Inhibit) {
    for (int n = 0; n < 6; ++n) U.setG(bm::restart(n), 0);
    s.M_Pause_Pend = false;
  }

  // ---- pause request ----
  if (s.M214) {
    s.M_Pause_Pend = true;
    D.setBit(kCmdBits, 7, false);
    s.M214 = false;
  }

  if (s.M_Pause_Pend && !s.Ct_Start_Hold) {
    if (s.M_Any_Busy && s.M_Pause_Allow && !s.M_Start_Inhibit && !s.M_Pause_Latch) {
      s.M_Pause_Latch = true;
      s.M_Pause_Rel = false;
      s.Pause_Min_Cnt = s.Stop_MinHold_Scans;
      ev.push_back("pause latched");  // [evt]
    } else {
      ev.push_back(fmt("pause dropped busy=%ld allow=%ld", s.M_Any_Busy ? 1 : 0, s.M_Pause_Allow ? 1 : 0));  // [evt]
    }
    s.M_Pause_Pend = false;
  }

  if (s.M_Pause_Latch && s.M126) {
    if ((Cmd_Seq() != Cmd_Ack()) && ((Last_Reject() == 7) || (Last_Reject() == 8))) {
      D.setD32(kLastReject, 0);
    }
    if (Cmd_Seq() != Cmd_Ack()) ev.push_back(fmt("move_drop seq=%ld reason=pause", Cmd_Seq()));  // [evt]
    D.setD32(kCmdAck, Cmd_Seq());
    D.setBit(kCmdBits, 1, false);
    s.M126 = false;
  }

  if (s.M_Pause_Latch && !U.gbit(bm::kServoOn, 0)) {
    s.M_Pause_Latch = false;
  }

  // ---- hold the stop level, then release it ----
  if (s.M_Pause_Latch && !s.M_Pause_Rel) {
    if (s.M_All_AxStop && (s.Pause_Min_Cnt < 1)) {
      s.M_Pause_Rel = true;
      s.Pause_Min_Cnt = s.Stop_MinHold_Scans;
    } else {
      if (s.Pause_Min_Cnt > 0) s.Pause_Min_Cnt = s.Pause_Min_Cnt - 1;
      stopBits(true);
    }
  } else if (s.M_Pause_Latch) {
    if (s.Pause_Min_Cnt > 0) s.Pause_Min_Cnt = s.Pause_Min_Cnt - 1;
  }

  if (s.M_Pause_Latch && s.M_Pause_Rel && ((s.Ct_Cleanup_Cnt > 0) || (s.M213 && !s.M212))) {
    s.Pause_Min_Cnt = s.Stop_MinHold_Scans;
  }

  // ---- paused and ready (D212.9) ----
  s.M_Pause_Ready =
      s.M_Pause_Latch && s.M_Pause_Rel && s.M_All_AxStop && (s.Pause_Min_Cnt < 1) && (s.Ct_Cleanup_Cnt < 1);
  if (s.M_Pause_Ready && !e_ready) ev.push_back("pause ready");  // [evt]

  // ---- resume request ----
  if (s.M215) {
    if (!s.M_Pause_Latch) {
      D.setBit(kCmdBits, 8, false);
      s.M215 = false;
      ev.push_back("resume ignored reason=no_pause");  // [evt]
    } else if (s.M_Pause_Ready) {
      for (int n = 0; n < 6; ++n) U.setG(bm::restart(n), 1);
      s.M_Pause_Latch = false;
      s.M_Pause_Rel = false;
      s.M_Pause_Ready = false;
      D.setBit(kCmdBits, 8, false);
      s.M215 = false;
      ++cnt.restarts;            // [evt]
      e_resumed = true;
      ev.push_back("resume");    // [evt]
    }
    // latched but not ready: the request stays pending.
  }
  if (e_pause && !s.M_Pause_Latch && !e_resumed) ev.push_back("pause cancelled");  // [evt]

  // ======================================================
  // 14. Alarm Reset (Pulse Version)
  // ======================================================
  s.M502 = s.M125 && !s.M128;
  s.M128 = s.M125;

  if (s.M502) {
    for (int n = 0; n < 6; ++n) U.setG(bm::errorReset(n), 1);
    D.setBit(kCmdBits, 3, false);
    ev.push_back("alarm_reset");  // [evt]
  } else {
    for (int n = 0; n < 6; ++n) U.setG(bm::errorReset(n), 0);
  }

  // ======================================================
  // 15. Move 6 Axis (Sequence-Number Triggered Version)
  // ======================================================
  s.M501 = s.M126 && (Cmd_Seq() != Cmd_Ack()) && !s.M212 && !s.M_Pause_Latch && !s.M_Start_Inhibit;

  if (Cmd_Seq() != s.Cmd_Rej_Seq) {
    s.M_Cmd_Rej = false;
  }

  if (s.M501 && (s.M_Cmd_Rej || !s.M_Target_OK)) {
    if (s.M_Target_OK && (Last_Reject() == 8)) {
      D.setD32(kLastReject, 8);  // re-submitted sequence that was refused with 8
    } else {
      D.setD32(kLastReject, 7);
    }
    D.setBit(kCmdBits, 1, false);
    s.M501 = false;
    s.Cmd_Rej_Seq = Cmd_Seq();
    s.M_Cmd_Rej = true;
    ++cnt.rejects;                                                            // [evt]
    ev.push_back(fmt("reject code=%ld seq=%ld", Last_Reject(), Cmd_Seq()));   // [evt]
  }

  // A request the gate below cannot start NOW (manual mode off, module not
  // ready, forced stop, servo OFF) is refused, not queued: Last_Reject = 8,
  // same bookkeeping as code 7. Final round: the same while a JOG bit is set
  // or D124.5 (M211) is 1. The CT owner bit (M212) still only holds back.
  if (s.M501 && (s.M_JOG_Active || s.M211 || !(s.M210 && s.M320 && s.M330 && U.gbit(bm::kServoOn, 0)))) {
    D.setD32(kLastReject, 8);
    D.setBit(kCmdBits, 1, false);
    s.M501 = false;
    s.Cmd_Rej_Seq = Cmd_Seq();
    s.M_Cmd_Rej = true;
    ++cnt.rejects;                                              // [evt]
    ev.push_back(fmt("reject code=8 seq=%ld", Cmd_Seq()));      // [evt]
  }

  if (s.M501 && s.M210 && s.M320 && s.M330 && U.gbit(bm::kServoOn, 0)) {
    D.setD32(kLastReject, 0);
    s.M_Pause_Allow = true;
    D.w[kJogBits] = 0;

    for (int n = 0; n < 6; ++n) {
      const int no2 = bm::posData(n, 2);
      U.setG(no2, 0x0100);                                        // No.2 identifier
      U.setG32(no2 + 4, s.Common_Speed_Cmd);                      // No.2 command speed
      U.setG32(no2 + 6, s.J_Target_Cmd[static_cast<size_t>(n)]);  // No.2 target position
      U.setG(bm::startNo(n), 2);                                  // positioning start No.2
    }
    startBits(true);

    ++cnt.move_starts;                                            // [evt]
    ev.push_back(fmt("move_start seq=%ld", Cmd_Seq()));           // [evt]
    if (hk.drop_move_start != nullptr && *hk.drop_move_start > 0) {  // [hook] drop move_start
      *hk.drop_move_start = static_cast<uint16_t>(*hk.drop_move_start - 1);
      U.dropNextStart();
      ev.push_back("hook drop move_start");
    }

    D.setD32(kCmdAck, Cmd_Seq());
    D.setBit(kCmdBits, 1, false);
  } else {
    startBits(false);
  }

  s.M127 = s.M126;

  // ======================================================
  // 16. Actual Position Monitor as REAL Degree
  // ======================================================
  for (int n = 0; n < 6; ++n) {
    s.Raw_J[static_cast<size_t>(n)] = U.g32(bm::feedValue(n));
    D.setReal(kActualDeg + 2 * n, static_cast<float>(s.Raw_J[static_cast<size_t>(n)]) / 100000.0f);
  }

  // ======================================================
  // 17. Status Word
  // ======================================================
  D.setD32(kStatusWord, 0);
  if (s.M320) D.setBit(kStatusWord, 0, true);
  if (U.gbit(bm::kServoOn, 0)) D.setBit(kStatusWord, 1, true);
  if (s.M330) D.setBit(kStatusWord, 2, true);
  if (s.M210) D.setBit(kStatusWord, 3, true);
  if (s.M126) D.setBit(kStatusWord, 4, true);
  if (s.M124) D.setBit(kStatusWord, 5, true);
  if (s.M125) D.setBit(kStatusWord, 6, true);
  if (D.w[kJogBits] != 0) D.setBit(kStatusWord, 7, true);
  if (s.M_Pause_Latch) D.setBit(kStatusWord, 8, true);
  if (s.M_Pause_Ready) D.setBit(kStatusWord, 9, true);
  if (s.M_EStop) D.setBit(kStatusWord, 10, true);
  if (s.M_Stop_Latch) D.setBit(kStatusWord, 11, true);
  if (s.M_HB_Trip || !s.M_HB_Alive) D.setBit(kStatusWord, 12, true);
  if (!hk.old_ladder) D.setBit(kStatusWord, 14, true);  // [hook] --old-ladder never sets the marker
  // v3.4 (core review, integrator I1): D212.D = any axis BUSY (M_Any_Busy of
  // section 3.5, this scan). A pre-v3.4 ladder (--old-ladder) has no such bit.
  if (s.M_Any_Busy && !hk.old_ladder) D.setBit(kStatusWord, 13, true);

  // ======================================================
  // 18. Alarm Code (Real Per-Axis Value)
  // ======================================================
  {
    const int32_t before = Alarm_Code();
    D.setD32(kAlarmCode, 0);
    for (int n = 0; n < 6; ++n) {
      if (U.g(bm::errorNo(n)) != 0) {
        D.setD32(kAlarmCode, static_cast<int16_t>(U.g(bm::errorNo(n))));  // L2
        break;
      }
    }
    if (Alarm_Code() != before) ev.push_back(fmt("alarm code=%ld", Alarm_Code()));  // [evt]
  }

  // ======================================================
  // 19. Heartbeat Echo + PLC Independent Watchdog Counter
  // ======================================================
  D.setD32(kHeartbeatEcho, D.d32(kHeartbeat));
  // D220-D221 is an ordinary device a client can write: the DINT addition
  // wraps like the CPU's (no signed overflow in the simulator).
  D.setD32(kScanCounter, static_cast<int32_t>(static_cast<uint32_t>(D.d32(kScanCounter)) + 1u));
  if (D.d32(kScanCounter) > 32000) D.setD32(kScanCounter, 0);

  // ======================================================
  // 20. Heartbeat Watchdog
  // ======================================================
  {
    const bool before = s.M_HB_Alive;
    if (!s.M_HB_Init) {
      s.M_HB_Init = true;
      s.HB_Last_Value = D.d32(kHeartbeat);
      s.HB_Stale_Count = s.HB_Stale_Limit + 1;
    }

    if (D.d32(kHeartbeat) != s.HB_Last_Value) {
      s.HB_Last_Value = D.d32(kHeartbeat);
      s.HB_Stale_Count = 0;
    } else {
      if (!(s.HB_Stale_Count > s.HB_Stale_Limit)) {
        s.HB_Stale_Count = s.HB_Stale_Count + 1;
      }
    }

    if (s.HB_Stale_Count > s.HB_Stale_Limit) {
      s.M_HB_Alive = false;
    } else {
      s.M_HB_Alive = true;
    }
    if (s.M_HB_Alive != before) ev.push_back(s.M_HB_Alive ? "hb_alive" : "hb_lost");  // [evt]
  }

  // ======================================================
  // 21. Position-Follow Mode - REMOVED in v3.4 set D
  // ======================================================

  // ======================================================
  // 22. Continuous Trajectory Positioning Control
  // ======================================================
  for (int n = 0; n < 6; ++n) {
    s.Ct_Ident[static_cast<size_t>(n)] =
        static_cast<uint16_t>(0x0100 + static_cast<uint32_t>(D.d32(kCtPattern + 2 * n)));  // L3
  }

  bool ct_evaluate = (D.d32(kCtSeq) != D.d32(kCtAck));
  if (ct_evaluate) {  // [hook] drop ct_ack: the command is swallowed, no evaluation, no acknowledge
    if (hk.ack_dropped && hk.ack_dropped_seq == D.d32(kCtSeq) && hk.ack_dropped_gen == hk.ct_cmd_gen) {
      ct_evaluate = false;
    } else {
      hk.ack_dropped = false;
      if (hk.drop_ct_ack != nullptr && *hk.drop_ct_ack > 0) {
        *hk.drop_ct_ack = static_cast<uint16_t>(*hk.drop_ct_ack - 1);
        hk.ack_dropped = true;
        hk.ack_dropped_seq = D.d32(kCtSeq);
        hk.ack_dropped_gen = hk.ct_cmd_gen;
        ct_evaluate = false;
        ev.push_back(fmt("hook drop ct_ack seq=%ld", D.d32(kCtSeq)));
      }
    }
  }

  if (ct_evaluate) {
    const int32_t Ct_Cmd = D.d32(kCtCmd);
    const int32_t Ct_Slot = D.d32(kCtSlot);

    if (Ct_Cmd == 1) {
      D.setD32(kLastReject, 0);
      bool bad_pattern = false;
      bool bad_speed = false;
      for (int n = 0; n < 6; ++n) {
        const int32_t p = D.d32(kCtPattern + 2 * n);
        if ((p != 0) && (p != 3)) bad_pattern = true;
        if (D.d32(kCtSpeed + 2 * n) < 1) bad_speed = true;
      }
      if ((Ct_Slot < 1) || (Ct_Slot > 100)) {
        D.setD32(kLastReject, 1);
      } else if (bad_pattern) {
        D.setD32(kLastReject, 2);
      } else if (bad_speed) {
        D.setD32(kLastReject, 3);
      } else if (!s.M_Target_OK) {
        D.setD32(kLastReject, 4);
      }

      if (Last_Reject() == 0) {
        if (hk.drop_ct_write != nullptr && *hk.drop_ct_write > 0) {  // [hook] drop ct_write: nothing stored
          *hk.drop_ct_write = static_cast<uint16_t>(*hk.drop_ct_write - 1);
          ev.push_back(fmt("hook drop ct_write slot=%ld", Ct_Slot));
        } else {
          s.Z0 = 10 * (Ct_Slot - 1);
          for (int n = 0; n < 6; ++n) {
            const int base = 6000 + 1000 * n + s.Z0;
            U.setG(base, s.Ct_Ident[static_cast<size_t>(n)]);
            U.setG32(base + 4, D.d32(kCtSpeed + 2 * n));
            U.setG32(base + 6, s.J_Target_Cmd[static_cast<size_t>(n)]);
          }
          ++cnt.ct_slots_written;  // [evt]
        }
      } else {
        if (s.M212 && (s.M_Any_Busy || s.Ct_Start_Hold)) {
          s.M_CtRej_Stop = true;
        }
        ++cnt.rejects;                                                           // [evt]
        ev.push_back(fmt("reject code=%ld slot=%ld", Last_Reject(), Ct_Slot));   // [evt]
      }

    } else if (Ct_Cmd == 2) {
      if (s.M210 && s.M320 && s.M330 && U.gbit(bm::kServoOn, 0) && !s.M_JOG_Active && !s.M_Pause_Latch &&
          !s.M_Start_Inhibit && s.M212 && (Alarm_Code() == 0) && !s.M_Any_Busy) {
        for (int n = 0; n < 6; ++n) U.setG(bm::startNo(n), 1);
        s.Ct_Start_Hold = true;
        s.Ct_Start_Hold_Cnt = 50;
        for (int n = 0; n < 6; ++n) s.M_CtSeen[static_cast<size_t>(n)] = false;
        D.setD32(kCtStartOk, 1);
        D.setD32(kLastReject, 0);
        s.M_Pause_Allow = true;
        ++cnt.ct_arms;                                                                  // [evt]
        ev.push_back(fmt("ct_arm ok=1 slots=%ld", static_cast<long>(cnt.ct_slots_written)));  // [evt]
        cnt.ct_slots_written = 0;
        if (hk.drop_ct_start != nullptr && *hk.drop_ct_start > 0) {  // [hook] drop ct_start
          *hk.drop_ct_start = static_cast<uint16_t>(*hk.drop_ct_start - 1);
          U.dropNextStart();
          ev.push_back("hook drop ct_start");
        }
      } else {
        D.setD32(kCtStartOk, 0);
        D.setD32(kLastReject, 5);
        ++cnt.rejects;                               // [evt]
        ev.push_back("ct_arm ok=0");                 // [evt]
        ev.push_back("reject code=5");               // [evt]
      }

    } else {
      D.setD32(kLastReject, 6);
      ++cnt.rejects;                                             // [evt]
      ev.push_back(fmt("reject code=6 cmd=%ld", Ct_Cmd));        // [evt]
    }

    D.setD32(kCtAck, D.d32(kCtSeq));
  }

  // ======================================================
  // 23. Continuous-Trajectory RELEASE cleanup
  // ======================================================
  if (s.M213 && !s.M212) {
    s.Ct_Cleanup_Cnt = 20;
    s.M_Pause_Allow = false;
  }
  s.M213 = s.M212;

  if (s.M212 || s.M_Stop_Trig || s.M_Stop_Latch) {
    s.Ct_Cleanup_Cnt = 0;
  }

  if (s.Ct_Cleanup_Cnt > 0) {
    if (s.Ct_Cleanup_Cnt == 20) ev.push_back("ct_release hold=20");  // [evt]
    s.Ct_Cleanup_Cnt = s.Ct_Cleanup_Cnt - 1;
    stopBits(true);
  }

  // ======================================================
  // 24. CT start-signal hold
  // ======================================================
  if (s.M_Start_Inhibit) {
    s.Ct_Start_Hold = false;
  }

  if (s.Ct_Start_Hold) {
    // Final round: an axis that has shown BUSY since the arm is remembered
    // (M_CtSeen1..6) and is not started again when its BUSY drops.
    for (int n = 0; n < 6; ++n) {
      if (U.gbit(bm::kBusy, n)) s.M_CtSeen[static_cast<size_t>(n)] = true;
    }
    if (s.M_CtSeen[0] && s.M_CtSeen[1] && s.M_CtSeen[2] && s.M_CtSeen[3] && s.M_CtSeen[4] && s.M_CtSeen[5]) {
      s.Ct_Start_Hold = false;
    } else if (s.Ct_Start_Hold_Cnt > 0) {
      s.Ct_Start_Hold_Cnt = s.Ct_Start_Hold_Cnt - 1;
      for (int n = 0; n < 6; ++n) {
        if (!s.M_CtSeen[static_cast<size_t>(n)]) U.setGbit(bm::posStart(n), 0, true);
      }
    } else {
      s.Ct_Start_Hold = false;
      ev.push_back("ct_start_hold give_up");  // [evt]
    }
  }

  // [evt] edges that are easiest to see at the end of the scan
  const bool servo_now = U.gbit(bm::kServoOn, 0);
  if (servo_now != e_servo) ev.push_back(servo_now ? "servo on" : "servo off");
}

}  // namespace plcsim
