// robot_mitsu_core/plc/plc_interface.hpp
//
// `Plc` - the abstract PLC facade that motion/, seq/ and app/ program
// against. The one production implementation is PlcDriver (plc_driver.hpp);
// motion/ and seq/ unit tests implement a fake of this interface in their own
// test directory. It is a port of class PlcServo in gui/PLC.py; every method
// names the Python method it ports.
//
// UNITS: joint angles are DEGREES in the MODEL (URDF) frame unless the name
// says "wire". Speeds are % (1..100 of the servo max) or deg/s where named.
//
// ERRORS: nothing throws. Fallible calls return Status / Result<T> with a
// code from common/error_codes.hpp and an operator message (the equivalent of
// PlcServo.last_error). Typical codes: not_connected, monitor_only, plc_lost,
// plc_io, plc_timeout, plc_rejected, estop, alarm, watchdog, stopping,
// pause_latched, target_limit, bad_args, aborted.
//
// BLOCKING CLASSES (stated per method):
//   [N] non-blocking  - reads cached data, no I/O. Any thread, any time.
//   [S] short         - posts 1..3 Modbus transactions to the I/O thread and
//                       waits for them: typically < 5 ms, bounded by
//                       3 x response_timeout_ms. Any thread EXCEPT the I/O
//                       thread (never from a status listener or event sink).
//                       Safe from a server thread.
//   [W] wait          - no Modbus transaction of its own, but BLOCKS until
//                       the I/O thread produced something (readStatus: the
//                       next cyclic read). Any thread EXCEPT the I/O thread
//                       and the core main loop (which must keep calling
//                       notifyAlive()).
//   [L] long          - handshakes / waits of up to seconds or minutes.
//                       ONLY from the motion worker thread; takes an abort
//                       flag (directly or in the hooks).
//   Every [S]/[L] call on a link that is not Online returns not_connected /
//   plc_lost at once.
//
// MONITOR-ONLY: when the ladder does not show D212.E the driver only READS:
// every method that would write returns `monitor_only`, the heartbeat is not
// written and variables are not mirrored. The one exception is
// safeStop()/stop(): a stop request is never refused.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"

namespace rmc::plc {

class Plc {
 public:
  virtual ~Plc() = default;

  // ======================= state (all [N]) ================================
  virtual LinkState linkState() const = 0;
  /// true when the link is Online (PlcServo.connected).
  virtual bool online() const = 0;
  /// Latest status picture; age_ms tells how old it is.
  virtual StatusSnapshot snapshot() const = 0;
  /// Latest X/Y picture.
  virtual IoSnapshot io() const = 0;
  /// Direction mapping (PlcServo.model_to_wire / wire_to_model).
  virtual Joints6 modelToWire(const Joints6& model_deg) const = 0;
  virtual Joints6 wireToModel(const Joints6& wire_deg) const = 0;
  /// 100 % reference speed used for CT pacing (deg/s).
  virtual double servoMaxDps() const = 0;
  /// Model-frame target of the most recent point_move / CT waypoint
  /// (PlcServo.last_target_deg).
  virtual std::optional<Joints6> lastTargetDeg() const = 0;

  /// "" (ok) when a motion start is allowed, else why not: not_connected,
  /// monitor_only, estop, alarm, watchdog, stopping (only when
  /// `check_stopping`), pause_latched - with the operator texts of
  /// PlcServo.start_blocked. Uses the cyclic snapshot; a snapshot older than
  /// lost_after_ms counts as plc_lost.
  /// `stopping` is ALSO reported ("PLC is finishing the CT release - retry")
  /// while fewer than reg::kCtReleaseSettleMs have passed since this driver
  /// released CT ownership (ctOwner(false) / ctStop()): the ladder holds the
  /// axis-stop signals for 20 scans then (section 23) without a status bit,
  /// and a start sent in that window is acknowledged but never runs. Every
  /// start path goes through this check (pointMove, jogBit(on), ctArm,
  /// armPosition, servo(on)), so none of them can hit the window. [N]
  virtual Status startBlocked(bool check_stopping = true) const = 0;

  /// (latched, ready) from D212.8 / D212.9 of the latest snapshot
  /// (PlcServo.pause_state). [N]
  virtual PauseState pauseState() const = 0;

  /// The CT arm gate conditions, from the latest snapshot
  /// (PlcServo.ct_arm_ready: Module Ready, Servo ON, Forced Stop Released,
  /// Manual Mode, NOT JOG Active, no E-stop / stop latch / watchdog / alarm). [N]
  virtual CtGate ctArmReady() const = 0;

  /// true once every axis is within tol of the final target of the armed CT
  /// block, or when no block is pending (PlcServo.ct_done). [N]
  virtual bool ctDone(double tol_deg = 0.1) const = 0;

  // ======================= fresh reads ====================================
  /// Wait for the NEXT cyclic status read (a snapshot with seq greater than
  /// the current one) - the equivalent of PlcServo.read_status() without an
  /// extra Modbus transaction. Error plc_lost (at once when the link is or
  /// becomes Lost / Disconnected) / timeout. Blocks <= timeout_ms. [W]
  virtual Result<StatusSnapshot> readStatus(int timeout_ms = 300) = 0;
  /// Fresh read of X0-15 and Y0-15 (PlcServo.read_inputs / read_outputs). [S]
  virtual Result<IoSnapshot> readIo() = 0;
  /// Raw holding registers, count 1..125 (PlcServo.read_regs). [S]
  virtual Result<std::vector<uint16_t>> readRegisters(int address, int count) = 0;
  /// The blocks of the register-monitor table - CACHED, no I/O in the caller:
  /// D200-D221 from the latest status read; D100-D126 and D150-D185 are
  /// refreshed by the I/O thread in its slow-poll class (lowest priority,
  /// never ahead of a command or the status cycle) every
  /// PlcConfig::monitor_period_ms (monitor_period_busy_ms while commands are
  /// queued), and only while this method was called within the last 2 s - a
  /// table nobody looks at costs no transaction. valid == false until the
  /// first refresh of a connection. [N]
  virtual MonitorRegisters monitor() const = 0;
  /// "Is the peer robot_mitsu_plcsim?" - ONE read of the simulator's magic
  /// register (reg::kSimMagicReg, D9000). true: it answered reg::kSimMagic.
  /// false: the peer answered anything else, INCLUDING a Modbus exception
  /// (the FX5U has no such register). Error plc_io / plc_lost / not_connected
  /// only when no answer came - the caller then does not know. This is the
  /// only simulator register the core ever touches. Allowed in
  /// MONITOR-ONLY (it is a read). [S]
  virtual Result<bool> isSimulator() = 0;
  /// Driver statistics (measured status period / round trip, error and
  /// reconnect counters, queue depth). [N]
  virtual IoStats stats() const = 0;

  // ======================= stop / reset ===================================
  /// THE safe stop (PlcServo.safe_stop): STOP pulse (D124.2) + D126 := 0 +
  /// forget the pending CT target. Executed by the I/O thread AHEAD of every
  /// queued command. ok only when both writes were confirmed. The caller sets
  /// the abort flags of running jobs itself. Allowed in MONITOR-ONLY. [S]
  virtual Status safeStop() = 0;
  /// STOP pulse only (PlcServo.stop); clears the Stop / Pause / Resume / Start
  /// shadow bits. Same queue priority as safeStop. [S]
  virtual Status stop() = 0;
  /// Pulse Reset Alarm (D124.3); the ladder also takes it as the watchdog
  /// trip acknowledge (PlcServo.reset_alarm). [S]
  virtual Status resetAlarm() = 0;
  /// After a stop: wait until the stop latch (D212.B) is released, at least
  /// 50 ms after our last stop (PlcServo.wait_stopped, STOP_SETTLE_S /
  /// STOP_WAIT_S), AND until the CT release hold is over (see
  /// startBlocked()) - i.e. until startBlocked() no longer says `stopping`.
  /// Errors: stopping (timeout), aborted, plc_lost. [L]
  virtual Status waitStopped(const AbortFlag& abort, int timeout_ms = 5000) = 0;

  // ======================= gates ==========================================
  /// Servo ON / OFF request (D124.0). ON is refused while startBlocked(). [S]
  virtual Status servo(bool on) = 0;
  /// Manual Mode request (D124.4). [S]
  virtual Status manualMode(bool on) = 0;
  /// Gate sequence for positioning (PlcServo.arm_position): refused while
  /// startBlocked(); clears D126; D124.5 := 0, Manual Mode := 1, Servo ON := 1
  /// in ONE D124 write. Skipped (ok) when already armed unless `force`. [S]
  virtual Status armPosition(bool force = false) = 0;

  // ======================= joint jog (D126) ===============================
  /// Common_Speed D112 := clamp(pct, 1, 100) - JOG speed and the speed word
  /// kept consistent before a CT block (PlcServo.jog_speed). [S]
  virtual Status jogSpeed(int speed_pct) = 0;
  /// Set / clear ONE hold-to-jog bit. `sign` (+1 / -1) is in the MODEL frame
  /// and is mapped to the wire bit through the direction signs. Setting is
  /// refused while startBlocked(); clearing is always sent
  /// (PlcServo.jog_bit). [S]
  virtual Status jogBit(int joint, int sign, bool on) = 0;
  /// D126 := 0 (PlcServo.jog_stop). [S]
  virtual Status jogStop() = 0;

  // ======================= classic point_move (section 15) ================
  /// Start a discrete joint move (PlcServo.point_move): target check
  /// (JOINT_LIMITS), new Cmd_Seq, D100-D123 in ONE FC16 (incl. a heartbeat
  /// value), then D124.1. Requires armPosition(). Does not wait.
  /// -> the Cmd_Seq to pass to waitCmdAck(). Errors: startBlocked() codes,
  /// target_limit (nothing written), plc_io (target write failed; the Start
  /// bit is withdrawn). An unconfirmed Start write still returns the seq
  /// (only Cmd_Ack can tell). [S]
  virtual Result<int32_t> pointMove(const Joints6& model_deg, int speed_pct = 30, int accel_pct = 80,
                                    int decel_pct = 80, int move_type = 0) = 0;
  /// ok when the last point_move was NOT refused for its target; error
  /// plc_rejected ("PLC refused the move: ... (Last_Reject 7)") when
  /// Last_Reject == 7 AND the ladder consumed D124.1
  /// (PlcServo.point_move_rejected; one read of D124-D185). [S]
  virtual Status pointMoveRejected() = 0;
  /// Wait until Cmd_Ack == seq. While the ack is overdue it asks
  /// pointMoveRejected() every ~100 ms. Port of the ack part of the
  /// sequencer's 'movej_wait' (PROG_MOVEJ_ACK_S = 2.0). [L]
  virtual AckResult waitCmdAck(int32_t seq, const AbortFlag& abort, int timeout_ms = 2000) = 0;

  // ======================= CT engine (section 22) =========================
  /// Claim / release CT ownership (D124.6). Releasing FIRST cleanses slot 2
  /// (PlcServo.ct_owner). Every caller of ctStream()/ctRunTrajectory() MUST
  /// call ctOwner(false) when the call has returned, whatever the result. [L]
  virtual Status ctOwner(bool on) = 0;
  /// Rewrite positioning data No.2 as pattern 0 at the ACTUAL position
  /// (finite check only; skipped with an error when no fresh status).
  /// PlcServo.cleanse_slot2. [L]
  virtual Status cleanseSlot2() = 0;
  /// Load ONE point into slot 1..99 (PlcServo.ct_point): checks, then
  /// D100-D111 (FC16) and D150-D179 (ONE FC16: Ct_Cmd=1, new Ct_Seq, slot,
  /// 6 patterns, 6 speeds), then polls D180-D185 (ONE FC03 per poll, no sleep
  /// longer than 1 ms) until Ct_Ack == Ct_Seq (timeout 1 s) and evaluates
  /// Last_Reject of that same read. `pattern` per axis: 3 continuous / 0
  /// stop. `limits = false` only for cleanseSlot2. [L]
  virtual Status ctPoint(int slot, const std::array<int, kNumJoints>& pattern, const Joints6& target_model_deg,
                         const Joints6& speed_dps, bool limits = true) = 0;
  /// Start the table from No.1 (PlcServo.ct_arm): refused while
  /// startBlocked(); Ct_Cmd=2 handshake; ok only when Ct_Start_OK == 1 and
  /// Last_Reject == 0. No ack -> STOP is sent and plc_timeout returned. [L]
  virtual Status ctArm() = 0;
  /// Load a whole block and start it (PlcServo.ct_run_trajectory); does not
  /// wait for the end. -> the WIRE-frame final target. Nothing starts when
  /// any waypoint fails the target check, a load fails or `abort` is set. [L]
  virtual Result<Joints6> ctRunTrajectory(const std::vector<Joints6>& waypoints_model_deg,
                                          const std::vector<double>& seg_times_s, const Joints6& start_model_deg,
                                          const AbortFlag& abort) = 0;
  /// Quick-start a block and drip-feed the rest while it runs, then wait for
  /// the final target (PlcServo.ct_jog_stream, including the guard slot
  /// n+1, the prefill, the pause stalls with deadline extension, the STOP on
  /// a failed mid-run load and the alarm / E-stop / watchdog exit).
  /// waypoints exclude the start; at most kCtMaxPoints; one segment time
  /// each. [L]
  virtual CtStreamResult ctStream(const std::vector<Joints6>& waypoints_model_deg,
                                  const std::vector<double>& seg_times_s, const Joints6& start_model_deg,
                                  const CtStreamHooks& hooks, const CtStreamOptions& options = {}) = 0;
  /// STOP + forget the CT target + release ownership (PlcServo.ct_stop). [L]
  virtual Status ctStop() = 0;

  // ======================= pause / resume (v3.4 set D) ====================
  /// ONE pause request (D124.7); the ladder consumes it, so the shadow bit
  /// is cleared at once (PlcServo.pause_hold with the marker). Follow the
  /// latch with pauseState(). [S]
  virtual Status pauseRequest() = 0;
  /// ONE resume request (D124.8); shadow bits 7/8 cleared at once
  /// (PlcServo.resume_move). Send only when pauseState().ready. [S]
  virtual Status resumeRequest() = 0;

  // ======================= outputs / variables ============================
  /// Set / clear Y index 0..15 (PlcServo.write_output); anything else is
  /// bad_args. [S]
  virtual Status writeOutput(int index, bool on) = 0;
  /// Mirror program variable 0..15 to D(1000+index), value -32768..32767
  /// (gui/variables.py _mirror -> PlcServo.write_word). Best effort by
  /// design: the caller logs a failure and carries on. [S]
  virtual Status mirrorVariable(int index, int value) = 0;
  /// Mirror ALL 16 variables in ONE FC16 of D1000-D1015 (after a (re)connect
  /// and for "reset all") instead of 16 transactions. Each value is clamped
  /// to -32768..32767. Best effort like mirrorVariable. [S]
  virtual Status mirrorVariables(const std::array<int, 16>& values) = 0;

  // ======================= liveness =======================================
  /// The heartbeat (D122, every heartbeat_period_ms, written by the I/O
  /// thread) keeps beating only while this is called at least every
  /// alive_stale_ms (alive_stale_jog_ms while a jog bit is set). The core's
  /// main loop calls it every tick - a frozen core must trip the ladder
  /// watchdog (port of PlcServo.ui_alive). Any thread. [N]
  virtual void notifyAlive() = 0;
  /// ADDED in the final round (SAF-4, additive; NOT pure, so every existing
  /// fake keeps compiling): true while a HELD jog session (joint hold or
  /// Cartesian hold - the sessions with a deadman) is active. The driver then
  /// uses the short limit alive_stale_jog_ms for notifyAlive() also when no
  /// D126 bit is set (a Cartesian hold runs as a CT block). Called by
  /// motion::JogController::tick() from the core main loop: when that loop
  /// stalls, the last value stays - which is exactly the case the short limit
  /// is for. Any thread. [N]
  virtual void setHoldJogActive(bool /*active*/) {}
};

}  // namespace rmc::plc
