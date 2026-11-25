// robot_mitsu_core/plc/plc_driver.hpp
//
// PlcDriver - the production implementation of `Plc`: Modbus TCP client for
// plc_v3_4.st, port of class PlcServo (gui/PLC.py).
//
// ======================= I/O THREAD DESIGN (binding) =========================
//
//   One thread - the I/O thread, created in the constructor - is the ONLY
//   code that touches the socket (ModbusClient is not thread-safe). All other
//   threads talk to it through two things only:
//
//     (1) the SNAPSHOTS (StatusSnapshot, IoSnapshot): written by the I/O
//         thread, copied out under a mutex by snapshot() / io();
//     (2) the COMMAND QUEUE: every [S] method builds a small transaction list
//         ("write D124 = x", "read D180 x 6", ...), posts it and blocks on
//         its completion. [L] methods run their loops on the CALLING thread
//         and post one such list per step, so the worker never holds the
//         socket and a STOP can always overtake it.
//
//   I/O thread loop, in this priority order:
//     a. PRIORITY commands (safeStop / stop) - always before anything else;
//     b. cyclic status read: D200-D221, ONE FC03 of 22 registers, every
//        status_period_ms (10 ms; status_period_busy_ms while commands are
//        queued). Publishes a new StatusSnapshot (seq+1),
//        applies the shadow corrections of PlcServo.read_status (alarm /
//        E-stop: drop Servo ON, Start, Pause, Resume bits and the armed mode;
//        watchdog trip: drop Start / Pause / Resume and the jog shadow), then
//        calls the status listener;
//     c. heartbeat: D122-D123 := next counter, every heartbeat_period_ms
//        (50 ms), only while notifyAlive() is fresh (see PlcConfig) and not
//        in monitor-only;
//     d. ONE queued normal command (FIFO);
//     e. slow polls: X0-15 (FC02) and Y0-15 (FC01) every io_poll_period_ms;
//        the register-monitor blocks D100-D126 / D150-D185 every
//        monitor_period_ms while Plc::monitor() is being asked for them.
//   Between deadlines the thread sleeps on a condition variable that a new
//   command wakes - no fixed sleeps longer than 1 ms anywhere in a handshake
//   (ARCHITECTURE 2.2).
//
//   A status read that fails does not end the link by itself; no successful
//   status read for lost_after_ms (300 ms) does: link := Lost, every waiting
//   and every later [S]/[L] call returns plc_lost, D124/D126 shadows and the
//   armed mode are forgotten, the listener is called. With auto_reconnect the
//   thread then tries to connect every reconnect_period_ms; a successful
//   re-connect re-seeds the shadows like connect() but NEVER acknowledges a
//   watchdog trip and never re-arms anything (ARCHITECTURE 4: nothing
//   restarts by itself).
//
//   Shadows (D124, D126) are owned by the I/O thread; a read-modify-write of
//   a shadow and its register write are one queue item, so two callers can
//   never interleave a stale word (replaces PlcServo._cmd_lock).
//
// ======================= CONNECT SEQUENCE ====================================
//   connect(): TCP connect -> first status read -> seed the D124 shadow with
//   the Servo ON / Manual Mode bits the PLC already holds -> seed Cmd_Seq
//   from max(D120, D216) -> start the cycle + heartbeat -> (optionally) the
//   connect-time watchdog-trip acknowledge. The CT sequence is seeded from
//   max(D152, D180) before the first CT handshake of a connection
//   (PlcServo._ct_seed).
//
//   Nothing of an earlier session keeps running: a background re-connect
//   always begins with a STOP (D124.2) + D126 := 0, an operator connect does
//   the same when D124 / D126 still hold a JOG bit, CT ownership or a
//   Start / Pause / Resume request. It is written before the first heartbeat
//   of the connection (so it never acknowledges a watchdog trip) and not in
//   MONITOR-ONLY. Event `link_stop`.
//
//   A re-connect after a PLC POWER CYCLE finds Cmd_Seq / Ct_Seq / D124 at
//   their power-on values: the seeds above are taken again on EVERY
//   (re)connect, never carried over from the previous connection.
//
// THREADING SUMMARY: every public method is thread-safe. See plc_interface.hpp
// for the [N]/[S]/[W]/[L] class of each. The status listener and the event
// sink are invoked on the I/O thread: they must return within ~1 ms and must
// not call any [S]/[W]/[L] method (deadlock) - copy the data and return.
// No internal lock is held while a listener, a sink or a CtStreamHooks hook
// is called (common/events.hpp RE-ENTRANCY, plc_types.hpp CtStreamHooks).
// connect() blocks for up to 1.6 s: app/ calls it from its connector thread,
// never from a server thread or the main loop.
#pragma once

#include <functional>
#include <memory>

#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::plc {

class PlcDriver final : public Plc {
 public:
  PlcDriver();
  /// Best-effort safeStop() when online, then stops and joins the I/O thread.
  ~PlcDriver() override;
  PlcDriver(const PlcDriver&) = delete;
  PlcDriver& operator=(const PlcDriver&) = delete;

  // ---- lifecycle ---------------------------------------------------------
  /// Operator-initiated connect (see CONNECT SEQUENCE). Blocks until the
  /// first status read succeeded or failed: at most connect_timeout_ms +
  /// 2 x response_timeout_ms. On success the link is Online (possibly
  /// monitor_only). Calling it while not Disconnected is `busy`.
  /// Any thread except the I/O thread.
  Status connect(const PlcConfig& config);
  /// safeStop() (best effort, when online), stop the cycle, close the socket,
  /// link := Disconnected. Idempotent. Blocks <= 2 x response_timeout_ms.
  void disconnect();
  PlcConfig config() const;
  /// Change the CT pacing reference at run time (set_servo_max_dps), >= 1.0.
  void setServoMaxDps(double dps);

  // ---- hooks (set before connect(); may be replaced any time) ------------
  /// Called on the I/O thread after every status cycle and on every link
  /// state change. See THREADING SUMMARY.
  void setStatusListener(std::function<void(const StatusSnapshot&)> listener);
  /// Receives the driver's events (codes of PlcServo._ev: target_refused,
  /// start_refused, safe_stop, move_rejected, cleanse_skip, ct_point, ct_arm,
  /// ct_block_start, ct_block_refused, ct_stream_start, ct_stream_refused,
  /// ct_stream_pause, ct_stream_resume, ct_stream_result; plus link_online,
  /// link_lost, link_reconnect, link_stop, monitor_only, hb_withheld,
  /// hb_trip_ack).
  /// Called on the thread that produced the event.
  void setEventSink(EventSink sink);

  // ---- Plc ---------------------------------------------------------------
  LinkState linkState() const override;
  bool online() const override;
  StatusSnapshot snapshot() const override;
  IoSnapshot io() const override;
  Joints6 modelToWire(const Joints6& model_deg) const override;
  Joints6 wireToModel(const Joints6& wire_deg) const override;
  double servoMaxDps() const override;
  std::optional<Joints6> lastTargetDeg() const override;
  Status startBlocked(bool check_stopping = true) const override;
  PauseState pauseState() const override;
  CtGate ctArmReady() const override;
  bool ctDone(double tol_deg = 0.1) const override;

  Result<StatusSnapshot> readStatus(int timeout_ms = 300) override;
  Result<IoSnapshot> readIo() override;
  Result<std::vector<uint16_t>> readRegisters(int address, int count) override;
  MonitorRegisters monitor() const override;
  Result<bool> isSimulator() override;
  IoStats stats() const override;

  Status safeStop() override;
  Status stop() override;
  Status resetAlarm() override;
  Status waitStopped(const AbortFlag& abort, int timeout_ms = 5000) override;

  Status servo(bool on) override;
  Status manualMode(bool on) override;
  Status armPosition(bool force = false) override;

  Status jogSpeed(int speed_pct) override;
  Status jogBit(int joint, int sign, bool on) override;
  Status jogStop() override;

  Result<int32_t> pointMove(const Joints6& model_deg, int speed_pct = 30, int accel_pct = 80, int decel_pct = 80,
                            int move_type = 0) override;
  Status pointMoveRejected() override;
  AckResult waitCmdAck(int32_t seq, const AbortFlag& abort, int timeout_ms = 2000) override;

  Status ctOwner(bool on) override;
  Status cleanseSlot2() override;
  Status ctPoint(int slot, const std::array<int, kNumJoints>& pattern, const Joints6& target_model_deg,
                 const Joints6& speed_dps, bool limits = true) override;
  Status ctArm() override;
  Result<Joints6> ctRunTrajectory(const std::vector<Joints6>& waypoints_model_deg,
                                  const std::vector<double>& seg_times_s, const Joints6& start_model_deg,
                                  const AbortFlag& abort) override;
  CtStreamResult ctStream(const std::vector<Joints6>& waypoints_model_deg, const std::vector<double>& seg_times_s,
                          const Joints6& start_model_deg, const CtStreamHooks& hooks,
                          const CtStreamOptions& options = {}) override;
  Status ctStop() override;

  Status pauseRequest() override;
  Status resumeRequest() override;

  Status writeOutput(int index, bool on) override;
  Status mirrorVariable(int index, int value) override;
  Status mirrorVariables(const std::array<int, 16>& values) override;

  void notifyAlive() override;
  void setHoldJogActive(bool active) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// Decode a status word into flags (pause bits only with the marker).
StatusFlags decodeStatusWord(uint32_t status_word);

}  // namespace rmc::plc
