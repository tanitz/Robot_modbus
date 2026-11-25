// robot_mitsu_core/plc/plc_types.hpp
//
// Value types of the PLC driver interface. HEADER-ONLY (plain structs).
// Port of the dict returned by PlcServo.read_status() plus the cached flags
// (estop / stopping / hb_trip / proto34 / pause_latched / alarm_code).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

namespace rmc::plc {

/// Connection settings + driver tunables. Defaults = the reference values.
struct PlcConfig {
  std::string ip{"192.168.3.250"};
  int port{502};
  int unit_id{1};

  /// true = the servo runs opposite to the URDF for that joint
  /// (wire = -model). gui/PLC.py DEFAULT_INVERT.
  std::array<bool, kNumJoints> invert{reg::kDefaultInvert};
  /// wire = dir * model + offset (deg). Reserved for calibration; all 0.
  Joints6 offset_deg{0, 0, 0, 0, 0, 0};

  int connect_timeout_ms{1000};
  int response_timeout_ms{300};   ///< per Modbus transaction (MODBUS_TIMEOUT_S)

  int status_period_ms{10};       ///< cyclic FC03 D200-D221
  /// While commands are waiting in the queue (a CT handshake is in progress)
  /// the cyclic read is done at most this often, so that it does not take
  /// half of the link's transactions away from the handshake.
  int status_period_busy_ms{20};
  /// true (ARCHITECTURE 2.2): a CT command is ONE FC16 of D150-D179 (Ct_Cmd,
  /// Ct_Seq, Ct_Slot, patterns, speeds). false: the reference's order -
  /// everything else first, Ct_Seq (D152) last in its own write - for a PLC
  /// where a multi-register write turns out not to be applied within one
  /// scan (ladder VERIFY item 13).
  bool ct_single_write{true};
  /// true: ctStream() / ctRunTrajectory() shape a block so that no axis
  /// has a ZERO-travel point inside the range it still moves in (OPEN_ISSUES
  /// "From plcsim" PF5, P2.2): an axis stops (pattern 0) at its own last
  /// moving point instead of flowing on, a zero-travel point before that is
  /// given a dither of 0.001-0.01 deg, and an axis that does not move at all
  /// gets that dither in its first point and stops in its second (or in the
  /// guard slot). Without it, a module that executes a zero-travel point in
  /// no time lets that axis run ahead of the drip feed into unloaded or
  /// STALE slots. The final target of every axis is never changed.
  /// false: the reference's shape (every axis continuous up to the last point).
  bool ct_shape_zero_travel{true};
  int heartbeat_period_ms{50};    ///< D122 write (HB_PERIOD_S)
  int io_poll_period_ms{100};     ///< X0-15 (FC02) and Y0-15 (FC01) refresh
  /// Register-monitor blocks D100-D126 / D150-D185 (Plc::monitor()): refreshed
  /// by the I/O thread in its lowest priority class, at most this often, and
  /// only while somebody asked for them within the last 2 s.
  int monitor_period_ms{200};
  int monitor_period_busy_ms{500};  ///< ... while commands are queued (a motion is in progress)
  int lost_after_ms{300};         ///< no good status read for this long -> link Lost
  bool auto_reconnect{true};      ///< reconnect in the background after a loss
  int reconnect_period_ms{1000};

  /// Heartbeat is withheld when notifyAlive() was not called for this long
  /// (HB_UI_STALE_S) / while a jog bit is held (HB_UI_STALE_JOG_S).
  int alive_stale_ms{1500};
  int alive_stale_jog_ms{400};

  /// On an operator-initiated connect(): acknowledge the watchdog trip the
  /// ladder latched while no PC was beating (port of _hb_ack_connect: after
  /// 6 beats, STOP re-sent every 0.5 s, max 10x, only while D212.C is seen).
  /// NEVER applied to a background re-connect - see OPEN_ISSUES.md.
  bool ack_trip_on_connect{true};

  /// 100 % reference speed for CT pacing (deg/s per axis). PC-side only
  /// (set_servo_max_dps in the reference).
  double servo_max_dps{reg::kServoMaxDpsDefault};

  /// ADDED in the final round (SAF-3, additive). PLC SCAN FREEZE: the ladder
  /// counts its scans in D220 (section 19). When that counter did not change
  /// for this long although the status reads succeed (CPU in STOP / hung, the
  /// built-in Modbus server still answering), the link is treated as LOST:
  /// one best-effort STOP + D126 := 0 is written (the ladder finds it in its
  /// first scan), the link closes with StatusSnapshot::scan_frozen set and
  /// event `plc_frozen`, and the background re-connect stays away until D220
  /// has moved on. Only with the protocol marker D212.E. 0 = check off (a
  /// ladder whose D220 is not mapped).
  int scan_frozen_ms{300};
};

enum class LinkState {
  Disconnected,  ///< no connection wanted
  Connecting,    ///< connect() in progress
  Online,        ///< status reads succeed
  Lost,          ///< was Online, no status for lost_after_ms; reconnecting when auto_reconnect
};
constexpr const char* linkStateName(LinkState s) {
  switch (s) {
    case LinkState::Disconnected: return "disconnected";
    case LinkState::Connecting: return "connecting";
    case LinkState::Online: return "online";
    case LinkState::Lost: return "lost";
  }
  return "?";
}

/// Decoded D212 Status_Word.
struct StatusFlags {
  bool module_ready{false};          ///< bit 0
  bool servo_on{false};              ///< bit 1
  bool forced_stop_released{false};  ///< bit 2
  bool manual_mode{false};           ///< bit 3
  bool start_request{false};         ///< bit 4
  bool stop_request{false};          ///< bit 5
  bool reset_request{false};         ///< bit 6
  bool jog_active{false};            ///< bit 7
  bool pause_latched{false};         ///< bit 8 (only believed with proto34)
  bool pause_ready{false};           ///< bit 9 (only believed with proto34)
  bool estop{false};                 ///< bit 10
  bool stopping{false};              ///< bit 11 stop latch
  bool hb_trip{false};               ///< bit 12 watchdog tripped / not acknowledged
  bool proto34{false};               ///< bit 14 protocol marker
  /// bit 13 (D212.D): at least one of the six axes is BUSY ([Md.141] -
  /// positioning, CT block or JOG in operation). Only believed with proto34
  /// (a ladder without the marker never sets it); a ladder revision with the
  /// marker but without this bit reads false, so use it only as an ADDITIONAL
  /// "not at rest" signal next to the position-based test.
  bool any_busy{false};
};

/// One consistent picture of the PLC, produced by the I/O thread after every
/// cyclic status read. Copied out under a mutex; never a reference into the
/// driver.
struct StatusSnapshot {
  LinkState link{LinkState::Disconnected};
  bool valid{false};          ///< at least one status read succeeded on this connection
  uint64_t seq{0};            ///< increments with every successful status read (never reset)
  double age_ms{0.0};         ///< time since that read, computed when the copy is taken
  double stamp_s{0.0};        ///< steady-clock seconds of that read (monotonic, arbitrary origin)

  Joints6 actual_wire_deg{0, 0, 0, 0, 0, 0};   ///< D200-D211 as read
  Joints6 actual_model_deg{0, 0, 0, 0, 0, 0};  ///< (wire - offset) / dir

  uint32_t status_word{0};    ///< D212-213 raw
  StatusFlags flags{};
  int32_t alarm_code{0};      ///< D214-215
  int32_t cmd_ack{0};         ///< D216-217
  int32_t heartbeat_echo{0};  ///< D218-219
  int32_t scan_counter{0};    ///< D220-221

  /// true when the link is Online but the ladder does not show the protocol
  /// marker D212.E: every motion / output command is refused (ARCHITECTURE 2.1).
  bool monitor_only{false};

  // ---- PC-side bookkeeping (not registers read in the status cycle) ----
  uint16_t d124_shadow{0};    ///< the driver's shadow of D124
  uint16_t d126_shadow{0};    ///< the driver's shadow of D126
  int32_t last_reject{0};     ///< Last_Reject seen by the most recent handshake / reject check
  double last_ack_ms{0.0};    ///< Ct_Seq -> Ct_Ack latency of the most recent CT handshake
  bool ct_owner{false};       ///< D124.6 currently claimed by the driver
  bool ct_active{false};      ///< a CT block was armed and its final target is not reached yet
  bool heartbeat_ok{false};   ///< the last heartbeat write succeeded and beats are not withheld
  std::optional<Joints6> last_target_model_deg;  ///< most recent point_move / CT waypoint target
  /// Where the motion in flight will END: the target of the point_move that
  /// was triggered, or the FINAL waypoint of the CT block that was armed.
  /// nullopt when nothing was started, after the target was reached, and
  /// after any stop / link loss (state frame `joints.goal_deg`, the ghost
  /// robot of the 3D view). A joint jog has no goal.
  std::optional<Joints6> goal_model_deg;

  // ---- ADDED in the final round (additive) ----
  /// The link is Lost BECAUSE the PLC scan counter D220 stopped while the
  /// PLC still answered (PlcConfig::scan_frozen_ms). Stays set until the link
  /// is Online again or disconnected.
  bool scan_frozen{false};
  /// Stops seen on this connection: STOP writes of this driver plus rising
  /// edges of the stop latch D212.B (E-stop, alarm, watchdog, a rejected CT
  /// point ...). 0 after every (re)connect.
  uint32_t stop_count{0};
  /// steady-clock seconds (the clock of stamp_s) of the newest of: our last
  /// STOP write / the last status read that showed the stop latch. 0 = none
  /// on this connection.
  double last_stop_s{0.0};
  /// steady-clock seconds of the last status read in which an axis position
  /// differed from the read before (0 = no status yet). Positions only -
  /// D212.D is not part of it.
  double last_motion_s{0.0};
};

/// Digital I/O picture (X0-15 discrete inputs, Y0-15 coils), refreshed every
/// io_poll_period_ms by the I/O thread.
struct IoSnapshot {
  bool valid{false};
  double age_ms{0.0};
  uint16_t inputs{0};   ///< bit i = X index i
  uint16_t outputs{0};  ///< bit i = Y index i
  bool input(int i) const { return (inputs >> i) & 1u; }
  bool output(int i) const { return (outputs >> i) & 1u; }
};

/// Raw registers for the register-monitor table (PlcRegisterTable). A CACHED
/// picture kept by the I/O thread (see Plc::monitor()).
struct MonitorRegisters {
  bool valid{false};          ///< d100 / d150 were read at least once on this connection
  double age_ms{0.0};         ///< age of d100 / d150, computed when the copy is taken
  std::array<uint16_t, reg::kMonitorACount> d100{};  ///< D100..D126
  std::array<uint16_t, reg::kMonitorBCount> d150{};  ///< D150..D185
  std::array<uint16_t, reg::kStatusCount> d200{};    ///< D200..D221 (from the last status read)
};

/// Pause feedback bits (PlcServo.pause_state).
struct PauseState {
  bool latched{false};  ///< D212.8
  bool ready{false};    ///< D212.9
};

/// Result of the CT arm-gate check (PlcServo.ct_arm_ready).
struct CtGate {
  bool ok{false};
  std::vector<std::string> missing;  ///< e.g. "Servo ON", "JOG Active", "E-STOP active", "Alarm 123"
};

/// Outcome of waiting for Cmd_Ack after pointMove().
enum class AckOutcome {
  Acked,     ///< Cmd_Ack == seq: the ladder consumed the request - see AckResult::dropped
  Rejected,  ///< Last_Reject == 7 and D124.1 consumed: target refused by the ladder
  Timeout,   ///< no ack within the timeout ("refused by PLC (check servo/mode)")
  Aborted,   ///< abort flag set
  Lost,      ///< link lost while waiting
};
struct AckResult {
  AckOutcome outcome{AckOutcome::Timeout};
  std::string message;
  /// Acked only. The ladder advances Cmd_Ack BOTH when it triggers the move
  /// and when it DROPS the request (start inhibit, section 13.5 / 15). Both
  /// fields are taken from the ONE status read that first showed
  /// Cmd_Ack == seq - never from a later snapshot:
  ///   flags_at_ack  the decoded D212 of that read;
  ///   dropped       flags_at_ack.estop || .stopping || .hb_trip. With one of
  ///                 these the move is dead whether it was triggered or not;
  ///                 `message` then carries the startBlocked() text and
  ///                 `code` its code.
  /// flags_at_ack.pause_latched alone is NOT a drop: the same picture arises
  /// when a move that did start is paused within the next scan (see
  /// motion::moveJoints for how that case is settled).
  StatusFlags flags_at_ack{};
  bool dropped{false};
  std::string code;  ///< "" for a clean ack; estop / stopping / watchdog when dropped; else the outcome's code
};

/// Stall points of a CT stream (the `where` strings of PlcServo._pause_stall).
enum class CtPhase {
  Prefill,  ///< before a prefill point load - nothing is moving
  PreArm,   ///< all prefill points + guard loaded, about to arm - nothing is moving
  Drip,     ///< block is running, before a drip-fed point load
  Wait,     ///< block is running, all points loaded, waiting for the final target
};

/// RE-ENTRANCY (binding for the driver): ctStream() holds NO internal lock
/// while it calls pause_stall or on_started. Both hooks run on the calling
/// (worker) thread and MAY call back into the same Plc: every [N] method,
/// every [S] method (pauseRequest, resumeRequest, safeStop ...) and
/// readStatus(). They must not call an [L] method.
struct CtStreamHooks {
  /// Set by STOP / release. Checked before every point load, before the arm
  /// and in the done-wait. The CALLER also sends stop()/safeStop() itself for
  /// the fastest reaction; the stream only quits.
  AbortFlag abort;

  /// Pause hook (port of `pause` + _pause_stall). Called on the calling
  /// (worker) thread at every stall point with the phase and whether the
  /// block is already armed. It must BLOCK for as long as the job is to stay
  /// stalled and return the seconds it blocked (0.0 = not paused); the stream
  /// extends its done-wait deadline by that amount. While `armed` is false a
  /// stall is purely local (the PLC pause bit must NOT be set, or the arm
  /// gate refuses the start); once armed the hook is responsible for the
  /// hardware pause protocol (motion/pause_coordinator.hpp does that).
  /// Empty = never pauses.
  std::function<double(CtPhase phase, bool armed)> pause_stall;

  /// Fired once, right after the ladder accepted the start (arm OK).
  std::function<void()> on_started;
};

struct CtStreamOptions {
  int prefill{6};               ///< points loaded before the start (MOVEL uses 12)
  double done_tol_deg{0.1};     ///< every axis this close to the final target = done
  double timeout_extra_s{5.0};  ///< done-wait budget = sum(seg_times) + this
};

/// LINK LOSS is never reported as Timeout (a retry ladder must not start its
/// settle / rehome sequence on a dead link): link Lost before the arm ->
/// Refused, after the arm -> Stopped, both with code plc_lost. The driver
/// notices the loss at once (every posted transaction and readStatus()
/// return plc_lost) - it does not wait for the done-wait deadline.
enum class CtStreamOutcome {
  Done,     ///< final target reached
  Timeout,  ///< all points sent, target not reached in time - NOT a success
  Aborted,  ///< abort flag
  Stopped,  ///< a point could not be loaded while the block was running (STOP was sent), or the link was lost after the arm
  Refused,  ///< start refused / load failed / link lost BEFORE the start, or alarm / E-stop / watchdog in the wait
};
struct CtStreamResult {
  CtStreamOutcome outcome{CtStreamOutcome::Refused};
  std::string code;      ///< common/error_codes.hpp, empty for Done
  std::string message;   ///< the reason (PlcServo.last_error equivalent)
  double elapsed_s{0.0};
  double gap_deg{0.0};   ///< on Timeout: largest remaining axis distance to the final target
};

/// Driver statistics for diagnostics: Plc::stats(), state frame object
/// `plc.io` (docs/API.md 4.1). They are what OPEN_ISSUES A8 / A9 need
/// measured on the real PLC.
struct IoStats {
  double status_period_ms{0.0};  ///< measured mean period of the status reads
  double status_rtt_ms{0.0};     ///< mean round trip of the status read
  double max_cycle_ms{0.0};      ///< worst status period since connect
  uint64_t transactions{0};
  uint64_t errors{0};
  uint32_t queue_depth{0};       ///< commands waiting for the I/O thread right now
  uint32_t reconnects{0};
};

}  // namespace rmc::plc
