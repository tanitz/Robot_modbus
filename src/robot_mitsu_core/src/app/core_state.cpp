// app/core_state.hpp - the core state machine (ARCHITECTURE 4). Pure logic.
#include <mutex>

#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

PlcView plcViewOf(const plc::StatusSnapshot& snapshot) {
  PlcView view;
  view.link = snapshot.link;
  view.valid = snapshot.valid;
  view.monitor_only = snapshot.monitor_only;
  view.estop = snapshot.flags.estop;
  view.alarm_code = snapshot.alarm_code;
  view.hb_trip = snapshot.flags.hb_trip;
  view.scan_frozen = snapshot.scan_frozen;
  return view;
}

struct CoreStateMachine::Impl {
  mutable std::mutex mu;
  CoreState state{CoreState::Disconnected};
  Activity activity{Activity::None};
  bool paused{false};
  uint64_t generation{0};  ///< of the current activity (begin() increments it)
  uint32_t reasons{0};
  int32_t alarm{0};
  std::string internal_text;
  bool pending_internal{false};

  // connect grace (R4)
  bool grace_armed{false};         ///< noteConnectRequested() seen, link not Online yet
  bool grace_seen_connecting{false};
  bool grace_running{false};       ///< counting since the first Online update
  double grace_start_s{0.0};

  static CoreState activeState(Activity a, bool paused) {
    switch (a) {
      case Activity::Jog: return CoreState::Jog;
      case Activity::Moving: return CoreState::Moving;
      case Activity::Running: return paused ? CoreState::Paused : CoreState::Running;
      case Activity::None: break;
    }
    return CoreState::Idle;
  }

  std::string faultTextLocked() const {
    std::string out;
    const auto add = [&out](const std::string& part) {
      if (!out.empty()) out += "; ";
      out += part;
    };
    if (reasons & fault::kEstop) add("E-STOP active");
    if (reasons & fault::kAlarm) add("PLC alarm " + std::to_string(alarm));
    if (reasons & fault::kWatchdog) add("PLC watchdog tripped (heartbeat lost)");
    if (reasons & fault::kPlcFrozen)
      add("PLC scan frozen (the PLC answers but its program does not run - CPU in STOP?) - treated as link lost");
    else if (reasons & fault::kPlcLost)
      add("PLC link lost");
    if (reasons & fault::kInternal) add(internal_text.empty() ? "internal error" : "internal error: " + internal_text);
    return out;
  }
};

CoreStateMachine::CoreStateMachine() : impl_(new Impl) {}
CoreStateMachine::~CoreStateMachine() = default;

CoreState CoreStateMachine::state() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->state;
}
Activity CoreStateMachine::activity() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->activity;
}
uint32_t CoreStateMachine::faultReasons() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->reasons;
}
std::string CoreStateMachine::faultText() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->faultTextLocked();
}
int32_t CoreStateMachine::faultAlarmCode() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->alarm;
}

void CoreStateMachine::noteConnectRequested(double) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  impl_->grace_armed = true;
  impl_->grace_seen_connecting = false;
  impl_->grace_running = false;
}

Transition CoreStateMachine::update(const PlcView& view, double now_s) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  Transition tr;
  tr.from = m.state;
  const uint32_t before = m.reasons;

  enum class Base { Disconnected, Connecting, MonitorOnly, Ready };
  Base base = Base::Ready;

  if (view.link == plc::LinkState::Disconnected) {
    // R1: the operator disconnected on purpose - nothing stays latched.
    base = Base::Disconnected;
    m.reasons = 0;
    m.alarm = 0;
    m.internal_text.clear();
    m.pending_internal = false;
    m.activity = Activity::None;
    m.paused = false;
    m.grace_running = false;
    if (m.grace_seen_connecting) {  // the connect that armed the grace has failed
      m.grace_armed = false;
      m.grace_seen_connecting = false;
    }
  } else {
    if (m.pending_internal) {
      m.reasons |= fault::kInternal;
      m.pending_internal = false;
    }
    if (view.link == plc::LinkState::Lost) {
      // R3
      m.reasons |= fault::kPlcLost;
      if (view.scan_frozen) m.reasons |= fault::kPlcFrozen;
      m.grace_armed = false;
      m.grace_seen_connecting = false;
      m.grace_running = false;
    } else if (view.link == plc::LinkState::Connecting || !view.valid) {
      // R2
      base = Base::Connecting;
      if (m.grace_armed) m.grace_seen_connecting = true;
    } else if (view.monitor_only) {
      // R5
      base = Base::MonitorOnly;
      m.grace_armed = false;
      m.grace_running = false;
    } else {
      // R4
      uint32_t now_reasons = 0;
      if (view.estop) now_reasons |= fault::kEstop;
      if (view.alarm_code != 0) now_reasons |= fault::kAlarm;
      if (view.hb_trip) now_reasons |= fault::kWatchdog;

      if (m.grace_armed) {  // first Online update after an operator connect
        m.grace_armed = false;
        m.grace_seen_connecting = false;
        m.grace_running = true;
        m.grace_start_s = now_s;
      }
      if (m.grace_running) {
        const bool expired = (now_s - m.grace_start_s) * 1000.0 >= kConnectGraceMs;
        if (expired || !view.hb_trip) m.grace_running = false;  // acknowledged, or out of time
      }
      if (m.grace_running && now_reasons == fault::kWatchdog && m.reasons == 0) {
        base = Base::Connecting;  // the driver is acknowledging the trip latched while no PC was there
      } else {
        m.reasons |= now_reasons;
        if (view.alarm_code != 0) m.alarm = view.alarm_code;
      }
    }
  }

  if (m.reasons != 0) {
    if (m.state != CoreState::Fault) {
      tr.entered_fault = true;  // R8
      m.activity = Activity::None;
      m.paused = false;
    }
    m.state = CoreState::Fault;
  } else {
    switch (base) {
      case Base::Disconnected: m.state = CoreState::Disconnected; break;
      case Base::Connecting: m.state = CoreState::Connecting; break;
      case Base::MonitorOnly: m.state = CoreState::MonitorOnly; break;
      case Base::Ready: m.state = Impl::activeState(m.activity, m.paused); break;  // R6
    }
  }
  tr.to = m.state;
  tr.changed = tr.from != tr.to;
  tr.new_reasons = m.reasons & ~before;
  return tr;
}

Status CoreStateMachine::begin(Activity activity) {
  uint64_t generation = 0;
  return begin(activity, generation);
}

Status CoreStateMachine::begin(Activity activity, uint64_t& generation) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  if (activity == Activity::None) return Status::Error(err::kBadArgs, "no activity given");
  switch (m.state) {
    case CoreState::Idle: break;
    case CoreState::Fault:
      return Status::Error(err::kFault, "the core is in FAULT (" + m.faultTextLocked() + ") - reset first");
    case CoreState::MonitorOnly:
      return Status::Error(err::kMonitorOnly,
                           "monitor only: the PLC program lacks the protocol marker D212.E - motion is refused");
    case CoreState::Disconnected: return Status::Error(err::kNotConnected, "not connected to the PLC");
    case CoreState::Connecting: return Status::Error(err::kNotConnected, "the PLC connection is still being set up");
    default: return Status::Error(err::kBadState, std::string("not possible in state ") + coreStateName(m.state));
  }
  m.activity = activity;
  m.paused = false;
  m.state = Impl::activeState(activity, false);
  generation = ++m.generation;
  return Status::Ok();
}

void CoreStateMachine::end(Activity activity) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  if (activity == Activity::None || m.activity != activity) return;
  m.activity = Activity::None;
  m.paused = false;
  if (m.state == CoreState::Jog || m.state == CoreState::Moving || m.state == CoreState::Running ||
      m.state == CoreState::Paused)
    m.state = CoreState::Idle;
}

void CoreStateMachine::end(Activity activity, uint64_t generation) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  // a newer activity began meanwhile (FAULT + reset in between): not ours to end
  if (m.generation != generation || activity == Activity::None || m.activity != activity) return;
  m.activity = Activity::None;
  m.paused = false;
  if (m.state == CoreState::Jog || m.state == CoreState::Moving || m.state == CoreState::Running ||
      m.state == CoreState::Paused)
    m.state = CoreState::Idle;
}

void CoreStateMachine::setPaused(bool paused) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  if (m.activity != Activity::Running) return;
  if (m.state != CoreState::Running && m.state != CoreState::Paused) return;
  m.paused = paused;
  m.state = paused ? CoreState::Paused : CoreState::Running;
}

void CoreStateMachine::raiseInternalFault(const std::string& text) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  impl_->pending_internal = true;
  impl_->internal_text = text;
}

Status CoreStateMachine::reset(const PlcView& view) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  Impl& m = *impl_;
  if (m.state != CoreState::Fault) return Status::Ok();

  if (view.link != plc::LinkState::Online || !view.valid) {
    // The PLC cannot be asked: what was latched stays, the internal fault is acknowledged.
    m.reasons = (m.reasons & (fault::kEstop | fault::kAlarm | fault::kWatchdog)) | fault::kPlcLost;
    if (view.scan_frozen) m.reasons |= fault::kPlcFrozen;
    m.pending_internal = false;
    if (view.scan_frozen)
      return Status::Error(err::kPlcLost, "the PLC scan is still frozen (D220 does not advance) - check the PLC");
    return Status::Error(err::kPlcLost, "PLC link is down - reconnecting");
  }
  uint32_t present = 0;
  if (!view.monitor_only) {
    if (view.estop) present |= fault::kEstop;
    if (view.alarm_code != 0) present |= fault::kAlarm;
    if (view.hb_trip) present |= fault::kWatchdog;
  }
  if (present != 0) {
    m.reasons = present;  // the causes that have cleared are dropped
    m.alarm = view.alarm_code;
    m.pending_internal = false;
    if (present & fault::kEstop) return Status::Error(err::kEstop, "E-STOP active - release it first");
    if (present & fault::kAlarm)
      return Status::Error(err::kAlarm, "PLC alarm " + std::to_string(view.alarm_code) + " is still present");
    return Status::Error(err::kWatchdog,
                         "PLC watchdog trip is still present (the heartbeat was not accepted yet) - reset again");
  }
  m.reasons = 0;
  m.alarm = 0;
  m.internal_text.clear();
  m.pending_internal = false;
  m.grace_armed = false;
  m.grace_seen_connecting = false;
  m.grace_running = false;
  m.activity = Activity::None;
  m.paused = false;
  m.state = view.monitor_only ? CoreState::MonitorOnly : CoreState::Idle;
  return Status::Ok();
}

}  // namespace rmc::app
