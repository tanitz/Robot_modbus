// robot_mitsu_core/src/plc/driver_impl.hpp  (PRIVATE to src/plc/)
//
// PlcDriver::Impl - the state behind plc/plc_driver.hpp, shared by
//   driver_io.cpp   the I/O thread (the ONLY code that touches the socket):
//                   link handling, status cycle, heartbeat, command queue,
//                   slow polls;
//   plc_driver.cpp  lifecycle, cached getters, gates, jog, point_move;
//   driver_ct.cpp   the CT engine and pause / resume.
//
// LOCKS (never nested, never held across a listener / sink / hook call):
//   cfg_mu   the configuration;
//   hook_mu  the status listener and the event sink;
//   q_mu     the two command queues, the control requests, `quit`, and the
//            transitions of `link` (so that no command can be queued after
//            the queues were drained for a lost link);
//   s_mu     everything other threads read: the snapshots, statistics, the
//            CT / point_move bookkeeping. s_cv is notified after every status
//            read and on every link change.
// Members marked [io] are touched by the I/O thread only (jobs run there).
#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/modbus_client.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

namespace rmc::plc {

// ---- driver constants (PC side; the reference values of gui/PLC.py) ---------
inline constexpr double kStopSettleS = 0.05;        ///< STOP_SETTLE_S: latch bit needs a scan to appear
inline constexpr int kHbAckAfterBeats = 6;          ///< HB_ACK_AFTER_TICKS
inline constexpr int kHbAckMaxTries = 10;           ///< _hb_ack_connect: max STOPs
inline constexpr double kHbAckPeriodS = 0.5;        ///< ... 0.5 s apart
inline constexpr double kHbAckWindowS = 8.0;        ///< the connect-time acknowledge is given up after this
inline constexpr int kCtHandshakeTimeoutMs = 1000;  ///< _ct_handshake(timeout=1.0)
inline constexpr double kGoalTolDeg = 0.1;          ///< goal / ct_active "reached" tolerance
inline constexpr double kRestEpsDeg = 0.002;        ///< two status reads differ less than this = not moving
inline constexpr int kArmRestMs = 30;               ///< CT arm: axes steady for at least this long (P2.1)
inline constexpr int kArmRestWaitMs = 400;          ///< ... waited for at most this long, then refused
inline constexpr int kDoneRestMs = 20;              ///< CT stream: "done" = at the target AND steady this long
inline constexpr double kDoneMinRunS = 0.06;        ///< ... and not before the block can have started (+ its plan time, max 1 s)
inline constexpr int kGateConfirmMs = 250;          ///< armPosition: Servo ON / Manual Mode must show in D212
inline constexpr int kJogReleaseVerifyMs = 150;     ///< jog release: D212.7 must drop within this
inline constexpr double kMonitorWantedS = 2.0;      ///< monitor() keeps the slow poll alive this long
inline constexpr int kRejectPollMs = 100;           ///< waitCmdAck: Last_Reject asked this often while overdue
inline constexpr double kNever = -1.0e12;           ///< "long ago" for steady-clock stamps
/// Most Modbus transactions ONE queue item may contain (the first item of a CT
/// handshake with ct_single_write = false: sequence seed read, target write,
/// three CT writes, first poll). post() sizes its wait with it.
inline constexpr int kMaxTransactionsPerJob = 6;

enum class ArmedMode : int { None = 0, Position = 1, Ct = 2 };

/// Operator texts of start_blocked() (gui/PLC.py), shared by startBlocked()
/// and the `dropped` texts of waitCmdAck().
std::string estopText();
std::string alarmText(int32_t alarm_code);
std::string watchdogText();
std::string stoppingText();
std::string pauseLatchedText();

struct PlcDriver::Impl {
  using JobFn = std::function<Status(Impl&)>;

  struct Job {
    JobFn fn;
    /// != 0: this job STARTS something (jog bit, Servo ON, point_move, CT arm,
    /// resume). It is not executed when a stop was requested after the caller
    /// sampled the stop generation - it ends as `aborted`.
    uint64_t start_gen{0};
    std::mutex mu;
    std::condition_variable cv;
    bool done{false};
    bool abandoned{false};  ///< the caller gave up waiting; skip when not started yet
    Status result;
  };

  struct Ctl {
    enum class Kind { Connect, Disconnect } kind{Kind::Connect};
    PlcConfig config;
    std::mutex mu;
    std::condition_variable cv;
    bool done{false};
    Status result;
  };

  /// The ONE status read that first showed Cmd_Ack == seq of a point_move.
  struct AckRecord {
    bool valid{false};
    int32_t seq{0};
    StatusFlags flags{};
    int32_t alarm_code{0};
  };
  struct PendingMove {
    bool active{false};
    /// A STOP of this driver was sent while the request was still
    /// unacknowledged. The ladder's cancel block then acknowledges it
    /// (Cmd_Ack := Cmd_Seq) without starting it: whenever that acknowledge is
    /// read - also after the stop latch has released again - it is a DROP.
    bool stopped{false};
    int32_t seq{0};
    Joints6 target_model_deg{};
  };

  Impl();
  ~Impl();

  // ======================= any thread ========================================
  PlcConfig configCopy() const;
  void emit(Level level, const char* code, const std::string& text) const;
  void callListener(const StatusSnapshot& snapshot) const;
  StatusSnapshot snapshotCopy() const;
  bool onIoThread() const { return std::this_thread::get_id() == io_thread_id.load(); }

  /// not_connected / plc_lost when the link is not Online, monitor_only when
  /// `writes` and the ladder shows no marker, else ok.
  Status linkGate(bool writes) const;
  Status startBlockedImpl(bool check_stopping) const;
  /// startBlocked() + the start_refused event (PlcServo._refuse_start).
  Status refuseStart(const char* where) const;

  /// Run `fn` on the I/O thread and wait for it (bounded).
  Status post(JobFn fn, bool priority = false, uint64_t start_gen = 0);

  /// Wait for a status read that is newer than `seq0` (and, when `pred` is
  /// given, satisfies it). plc_lost / not_connected at once when the link is
  /// not Online, `timeout` otherwise.
  Result<StatusSnapshot> waitStatus(uint64_t seq0, int timeout_ms,
                                    const std::function<bool(const StatusSnapshot&)>& pred = {});
  uint64_t statusSeq() const;
  /// Milliseconds since an axis last moved between two status reads.
  double restMs() const;

  // ---- stop primitives (caller threads) -------------------------------------
  Status stopImpl(bool with_jog_clear, const char* event_code);

  // ---- CT engine (caller threads; driver_ct.cpp) ----------------------------
  struct CtReply {
    int32_t seq{0};
    int32_t start_ok{0};
    int32_t reject{0};
    double ack_ms{0.0};
  };
  /// One CT command: the writes of `write_fn(impl, ct_seq)` (they must include
  /// Ct_Seq) on the I/O thread, then the poll of D180-D185 until Ct_Ack ==
  /// Ct_Seq. plc_timeout when no ack came within timeout_ms.
  Status ctHandshake(const std::function<Status(Impl&, int32_t)>& write_fn, uint64_t start_gen, CtReply& reply,
                     const char* what, int timeout_ms = kCtHandshakeTimeoutMs);
  Status ctPointImpl(int slot, const std::array<int, kNumJoints>& pattern, const Joints6& target_model_deg,
                     const Joints6& speed_dps, bool limits);
  Status ctArmImpl(uint64_t start_gen);
  Status ctOwnerImpl(bool on);
  Status cleanseSlot2Impl();
  void setCtFinal(const std::optional<Joints6>& wire_deg, const std::optional<Joints6>& goal_model_deg);
  void setLastTarget(const Joints6& model_deg);

  // ======================= I/O thread only ===================================
  void run();
  void handleCtl(Ctl& ctl);
  Status openLink(bool operator_connect);
  void goLost(const std::string& reason);
  void closeLink(LinkState final_state, const char* job_code, const char* job_text);
  void takeQueuedLocked(std::vector<std::shared_ptr<Job>>& out);
  void stepOnline();
  void runJob(const std::shared_ptr<Job>& job);
  bool doStatus();
  void processStatus(const std::vector<uint16_t>& regs, double t_start_s, double rtt_ms);
  void doHeartbeat();
  void tripAckOnConnect();
  void doIoPoll();
  void doMonitorPoll();
  void syncBook();  ///< copy the [io] shadows into the snapshot

  // Modbus helpers for jobs: count the transaction, map the error.
  Status ioRead(int address, int count, std::vector<uint16_t>& out, const char* what);
  Status ioWrite(int address, const uint16_t* values, int count, const char* what);
  Status ioWriteOne(int address, uint16_t value, const char* what);
  Status mapError(const ModbusError& e, const char* what);
  /// D124 := shadow (after the caller changed it).
  Status ioWriteD124(const char* what) { return ioWriteOne(reg::kCmdBits, d124, what); }
  /// STOP pulse; clears the Stop / Pause / Resume / Start shadow bits.
  Status ioStop();
  int32_t nextHb() {
    hb = (hb + 1) & 0x7FFFFFFF;
    return hb;
  }

  // ======================= data ==============================================
  mutable std::mutex cfg_mu;
  PlcConfig cfg;
  std::atomic<double> servo_max_dps{reg::kServoMaxDpsDefault};

  mutable std::mutex hook_mu;
  std::shared_ptr<const std::function<void(const StatusSnapshot&)>> listener;
  std::shared_ptr<const EventSink> sink;

  std::mutex q_mu;
  std::condition_variable q_cv;
  std::deque<std::shared_ptr<Job>> prio_q;
  std::deque<std::shared_ptr<Job>> normal_q;
  std::deque<std::shared_ptr<Ctl>> ctl_q;
  bool quit{false};

  mutable std::mutex s_mu;
  mutable std::condition_variable s_cv;
  StatusSnapshot snap;           ///< age_ms is filled in when a copy is taken
  IoSnapshot io_snap;
  double io_stamp_s{kNever};
  MonitorRegisters mon;
  double mon_stamp_s{kNever};
  IoStats stats;
  std::optional<Joints6> ct_final_wire;
  double ct_max_dist_deg{0.0};    ///< farthest any axis was seen from ct_final_wire since it was set
  AckRecord ack;
  PendingMove pending;
  double stop_t_s{kNever};        ///< our last STOP write
  double ct_release_t_s{kNever};  ///< our last CT release (D124.6 falling)
  double last_motion_t_s{kNever}; ///< an axis moved between two status reads
  int lost_after_ms{300};

  std::atomic<LinkState> link{LinkState::Disconnected};
  std::atomic<double> alive_t_s{kNever};
  /// Plc::setHoldJogActive(): a held jog session is active (SAF-4).
  std::atomic<bool> hold_jog{false};
  std::atomic<double> monitor_wanted_until_s{kNever};
  std::atomic<uint64_t> stop_gen{1};
  std::atomic<int> mode{static_cast<int>(ArmedMode::None)};
  std::atomic<bool> abort_connect{false};
  /// Incremented whenever a connection ends (closeLink). A long call that
  /// started on one connection must not carry on on the next one.
  std::atomic<uint64_t> link_epoch{0};
  std::atomic<std::thread::id> io_thread_id{};

  // ---- [io] -------------------------------------------------------------------
  ModbusClient client;
  PlcConfig io_cfg;          ///< the configuration of the current connection
  uint16_t d124{0};
  uint16_t d126{0};
  int32_t cmd_seq{0};
  int32_t ct_seq{0};
  bool ct_seeded{false};
  int32_t hb{0};
  bool hb_ok{false};
  bool hb_withheld{false};
  bool monitor_only_io{false};
  bool have_prev_actual{false};
  Joints6 prev_actual_wire{};
  StatusFlags last_flags{};
  int32_t last_alarm{0};
  bool status_last{false};   ///< the previous step of the cycle was a status read (fairness, stepOnline)
  double next_status_s{0.0};
  double next_hb_s{0.0};
  double next_io_s{0.0};
  double next_mon_s{0.0};
  double next_reconnect_s{0.0};
  double last_cmd_s{kNever};
  double last_good_status_s{kNever};
  double last_status_start_s{kNever};
  double connect_t_s{kNever};
  bool ack_pending{false};
  int ack_tries{0};
  double ack_t_s{kNever};
  int beats{0};
  std::string lost_reason;   ///< set by a helper that decided the link is gone
  bool want_lost{false};
  // PLC scan freeze (SAF-3, PlcConfig::scan_frozen_ms)
  bool have_scan{false};       ///< last_scan holds D220 of a read of this connection
  int32_t last_scan{0};
  double scan_change_s{kNever};///< when D220 last differed from the read before
  bool frozen_latched{false};  ///< the link was closed for a frozen scan; cleared when it is Online again / disconnected
  int32_t frozen_scan{0};      ///< D220 at that moment: a re-connect waits until it has moved on
  bool prev_stopping{false};   ///< D212.B of the previous status read (stop_count edges)

  std::thread thread;
};

}  // namespace rmc::plc
