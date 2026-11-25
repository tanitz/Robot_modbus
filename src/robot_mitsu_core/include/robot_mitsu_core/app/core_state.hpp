// robot_mitsu_core/app/core_state.hpp
//
// The core state machine of ARCHITECTURE section 4 - pure logic, no I/O, so
// it is fully unit-testable. CoreApp feeds it the PLC view every main-loop
// tick and asks it before starting anything.
//
//   DISCONNECTED -> CONNECTING -> MONITOR_ONLY (no D212.E)
//                              -> IDLE <-> JOG
//                                 IDLE <-> MOVING   (go-to, bend, single step)
//                                 IDLE <-> RUNNING <-> PAUSED
//                              any -> FAULT (alarm, E-stop, watchdog trip, PLC lost)
//                              FAULT -> IDLE only by reset()
//
// RULES (binding)
//   R1 link Disconnected            -> DISCONNECTED; a latched fault is cleared
//                                      (the operator disconnected on purpose).
//   R2 link Connecting, or Online without a valid status -> CONNECTING.
//   R3 link Lost                    -> FAULT, reason PlcLost (latched). The
//                                      driver reconnects in the background;
//                                      the state stays FAULT until reset().
//   R4 Online + valid, not monitor-only: E-stop, alarm != 0 or watchdog trip
//                                   -> FAULT with those reasons (latched; more
//                                      reasons can add up while in FAULT).
//      Exception - connect grace: after an operator connect
//      (noteConnectRequested) the watchdog-trip bit alone keeps the state in
//      CONNECTING (the driver is acknowledging the trip latched while no PC
//      was there) for kConnectGraceMs, counted from the FIRST update() that
//      sees the link Online - not from the request: the connect itself may
//      take 1.6 s, and the acknowledge (6 heartbeats + STOP) needs its time
//      after that. A link that goes Lost / Disconnected ends the grace.
//   R5 Online + valid + monitor_only -> MONITOR_ONLY (alarm / E-stop are
//                                      shown as flags; there is nothing to stop
//                                      or reset from the core).
//   R6 otherwise: PAUSED / RUNNING / MOVING / JOG when that activity is
//      active, else IDLE.
//   R7 begin(activity) succeeds only in IDLE. Nothing is queued.
//   R8 entering FAULT ends every activity: update() reports it
//      (Transition::entered_fault) and the caller aborts the job, stops the
//      jog and sends Plc::safeStop() - once.
//   R9 reset(view) leaves FAULT only when every cause is gone NOW: link
//      Online and valid, no E-stop, alarm == 0, no watchdog trip. Otherwise it
//      stays FAULT and returns the cause still present (estop / alarm /
//      watchdog / plc_lost). The reasons that have cleared are dropped.
//
// CLOCK: every `now_s` is rmc::steadyNowS() (monotonic) - never the wall
// clock, which NTP may step.
//
// THREADING: thread-safe (one mutex); every method is non-blocking.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"

namespace rmc::app {

enum class CoreState { Disconnected = 0, Connecting, MonitorOnly, Idle, Jog, Moving, Running, Paused, Fault };

/// Names used in the state frame (`core.state`).
constexpr const char* coreStateName(CoreState s) {
  switch (s) {
    case CoreState::Disconnected: return "DISCONNECTED";
    case CoreState::Connecting: return "CONNECTING";
    case CoreState::MonitorOnly: return "MONITOR_ONLY";
    case CoreState::Idle: return "IDLE";
    case CoreState::Jog: return "JOG";
    case CoreState::Moving: return "MOVING";
    case CoreState::Running: return "RUNNING";
    case CoreState::Paused: return "PAUSED";
    case CoreState::Fault: return "FAULT";
  }
  return "?";
}
/// Bit of a state in a "allowed states" mask (app/command_table.hpp).
constexpr uint32_t stateBit(CoreState s) { return 1u << static_cast<int>(s); }

namespace fault {
inline constexpr uint32_t kAlarm = 1u << 0;     ///< "alarm"
inline constexpr uint32_t kEstop = 1u << 1;     ///< "estop"
inline constexpr uint32_t kWatchdog = 1u << 2;  ///< "watchdog"
inline constexpr uint32_t kPlcLost = 1u << 3;   ///< "plc_lost"
inline constexpr uint32_t kInternal = 1u << 4;  ///< "internal" (uncaught error in a job)
/// Final round (SAF-3, additive): the link was lost BECAUSE the PLC scan
/// counter D220 stood still while the PLC answered. Always together with
/// kPlcLost (R3); the fault text names the frozen scan instead of the link.
inline constexpr uint32_t kPlcFrozen = 1u << 5;  ///< "plc_frozen"
}  // namespace fault

inline constexpr int kConnectGraceMs = 2000;

enum class Activity { None, Jog, Moving, Running };

/// The part of the PLC picture the state machine needs.
struct PlcView {
  plc::LinkState link{plc::LinkState::Disconnected};
  bool valid{false};
  bool monitor_only{false};
  bool estop{false};
  int32_t alarm_code{0};
  bool hb_trip{false};
  bool scan_frozen{false};  ///< StatusSnapshot::scan_frozen (final round, additive)
};
PlcView plcViewOf(const plc::StatusSnapshot& snapshot);

struct Transition {
  bool changed{false};
  CoreState from{CoreState::Disconnected};
  CoreState to{CoreState::Disconnected};
  bool entered_fault{false};  ///< this update moved INTO FAULT: abort + safeStop now
  uint32_t new_reasons{0};    ///< fault reasons that appeared with this update
};

class CoreStateMachine {
 public:
  CoreStateMachine();
  ~CoreStateMachine();
  CoreStateMachine(const CoreStateMachine&) = delete;
  CoreStateMachine& operator=(const CoreStateMachine&) = delete;

  CoreState state() const;
  Activity activity() const;
  uint32_t faultReasons() const;
  /// Operator text of the latched fault: "E-STOP active", "PLC alarm 1234",
  /// "PLC watchdog tripped (heartbeat lost)", "PLC link lost", joined by "; ".
  std::string faultText() const;
  int32_t faultAlarmCode() const;

  /// Tell the machine an operator-initiated connect starts now: arms the
  /// connect grace of R4 (it starts running at the first Online update).
  void noteConnectRequested(double now_s);
  /// Evaluate R1..R6 with the newest PLC view. Call every main-loop tick.
  Transition update(const PlcView& view, double now_s);

  /// R7. Errors: bad_state ("not possible in state <S>"), fault,
  /// monitor_only, not_connected.
  Status begin(Activity activity);
  /// The activity ended (job done / jog released). No-op when it is not the
  /// active one.
  void end(Activity activity);
  /// Added by the app review (additive). begin() that also returns the
  /// GENERATION of the activity it started (a number that grows with every
  /// successful begin). A job ends ITS activity with end(activity,
  /// generation): after FAULT + reset a newer activity of the same kind may
  /// already be running, and the late on_done of the old job must not end it.
  Status begin(Activity activity, uint64_t& generation);
  /// end() only when `generation` is the generation of the current activity.
  void end(Activity activity, uint64_t generation);

  /// RUNNING <-> PAUSED. No-op in any other state.
  void setPaused(bool paused);
  /// Latch an internal fault (R8 applies at the next update()).
  void raiseInternalFault(const std::string& text);

  /// R9.
  Status reset(const PlcView& view);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::app
