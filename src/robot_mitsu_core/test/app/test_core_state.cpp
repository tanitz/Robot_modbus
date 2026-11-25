// CoreStateMachine (ARCHITECTURE 4, rules R1..R9 of app/core_state.hpp) and
// ControlToken (app/control_token.hpp). Pure logic, no fakes needed.
#include <gtest/gtest.h>

#include "robot_mitsu_core/app/control_token.hpp"
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

using namespace rmc;
using namespace rmc::app;
using plc::LinkState;

namespace {

PlcView online() {
  PlcView v;
  v.link = LinkState::Online;
  v.valid = true;
  return v;
}
PlcView link(LinkState l) {
  PlcView v;
  v.link = l;
  return v;
}

/// A machine that is in IDLE.
void toIdle(CoreStateMachine& m) {
  m.update(online(), 0.0);
  ASSERT_EQ(m.state(), CoreState::Idle);
}

}  // namespace

TEST(CoreState, StartsDisconnected) {
  CoreStateMachine m;
  EXPECT_EQ(m.state(), CoreState::Disconnected);
  EXPECT_EQ(m.activity(), Activity::None);
  EXPECT_EQ(m.faultReasons(), 0u);
  EXPECT_EQ(m.faultText(), "");
}

// The transition table of the link side: (view) -> state, from every state the
// view can be met in.
TEST(CoreState, LinkTransitionTable) {
  struct Row {
    const char* what;
    PlcView view;
    CoreState expect;
  };
  PlcView no_status = online();
  no_status.valid = false;
  PlcView monitor = online();
  monitor.monitor_only = true;
  const Row rows[] = {
      {"R1 disconnected", link(LinkState::Disconnected), CoreState::Disconnected},
      {"R2 connecting", link(LinkState::Connecting), CoreState::Connecting},
      {"R2 online without a status", no_status, CoreState::Connecting},
      {"R5 monitor only", monitor, CoreState::MonitorOnly},
      {"R6 online", online(), CoreState::Idle},
      {"R3 lost", link(LinkState::Lost), CoreState::Fault},
  };
  for (const Row& from : rows) {
    for (const Row& to : rows) {
      CoreStateMachine m;
      m.update(from.view, 0.0);
      ASSERT_EQ(m.state(), from.expect) << from.what;
      const Transition tr = m.update(to.view, 0.01);
      // a latched fault only goes away through R1 (disconnect) or reset()
      const CoreState expect = (from.expect == CoreState::Fault && to.expect != CoreState::Disconnected)
                                   ? CoreState::Fault
                                   : to.expect;
      EXPECT_EQ(m.state(), expect) << from.what << " -> " << to.what;
      EXPECT_EQ(tr.changed, from.expect != expect) << from.what << " -> " << to.what;
      EXPECT_EQ(tr.from, from.expect);
      EXPECT_EQ(tr.to, expect);
      EXPECT_EQ(tr.entered_fault, expect == CoreState::Fault && from.expect != CoreState::Fault)
          << from.what << " -> " << to.what;
    }
  }
}

TEST(CoreState, ActivitiesOnlyFromIdleAndBack) {
  const std::pair<Activity, CoreState> acts[] = {
      {Activity::Jog, CoreState::Jog}, {Activity::Moving, CoreState::Moving}, {Activity::Running, CoreState::Running}};
  for (const auto& [activity, state] : acts) {
    CoreStateMachine m;
    toIdle(m);
    ASSERT_TRUE(m.begin(activity).ok());
    EXPECT_EQ(m.state(), state);
    EXPECT_EQ(m.activity(), activity);
    // R7: nothing else starts on top, nothing is queued
    for (const auto& [other, unused] : acts) {
      (void)unused;
      const Status st = m.begin(other);
      EXPECT_EQ(st.code, err::kBadState);
      EXPECT_NE(st.message.find(coreStateName(state)), std::string::npos) << st.message;
    }
    EXPECT_EQ(m.update(online(), 1.0).to, state);  // R6 keeps it
    // ending ANOTHER activity is a no-op
    m.end(activity == Activity::Jog ? Activity::Moving : Activity::Jog);
    EXPECT_EQ(m.state(), state);
    m.end(activity);
    EXPECT_EQ(m.state(), CoreState::Idle);
    EXPECT_EQ(m.activity(), Activity::None);
  }
}

TEST(CoreState, BeginIsRefusedOutsideIdleWithTheReason) {
  {
    CoreStateMachine m;
    EXPECT_EQ(m.begin(Activity::Jog).code, err::kNotConnected);
    m.update(link(LinkState::Connecting), 0.0);
    EXPECT_EQ(m.begin(Activity::Jog).code, err::kNotConnected);
  }
  {
    CoreStateMachine m;
    PlcView v = online();
    v.monitor_only = true;
    m.update(v, 0.0);
    EXPECT_EQ(m.begin(Activity::Moving).code, err::kMonitorOnly);
  }
  {
    CoreStateMachine m;
    PlcView v = online();
    v.estop = true;
    m.update(v, 0.0);
    const Status st = m.begin(Activity::Running);
    EXPECT_EQ(st.code, err::kFault);
    EXPECT_NE(st.message.find("E-STOP"), std::string::npos);
  }
  CoreStateMachine m;
  toIdle(m);
  EXPECT_EQ(m.begin(Activity::None).code, err::kBadArgs);
}

TEST(CoreState, PauseOnlyWhileRunning) {
  CoreStateMachine m;
  toIdle(m);
  m.setPaused(true);
  EXPECT_EQ(m.state(), CoreState::Idle);  // no-op
  ASSERT_TRUE(m.begin(Activity::Moving).ok());
  m.setPaused(true);
  EXPECT_EQ(m.state(), CoreState::Moving);  // no-op
  m.end(Activity::Moving);
  ASSERT_TRUE(m.begin(Activity::Running).ok());
  m.setPaused(true);
  EXPECT_EQ(m.state(), CoreState::Paused);
  EXPECT_EQ(m.update(online(), 1.0).to, CoreState::Paused);
  EXPECT_EQ(m.begin(Activity::Jog).code, err::kBadState);
  m.setPaused(false);
  EXPECT_EQ(m.state(), CoreState::Running);
  m.setPaused(true);
  m.end(Activity::Running);  // a run that ends while paused
  EXPECT_EQ(m.state(), CoreState::Idle);
  ASSERT_TRUE(m.begin(Activity::Running).ok());
  EXPECT_EQ(m.state(), CoreState::Running);  // the pause did not survive
}

TEST(CoreState, FaultFromEveryStateEndsTheActivityOnce) {
  struct Cause {
    const char* name;
    uint32_t bit;
    PlcView view;
    const char* text;
  };
  PlcView estop = online();
  estop.estop = true;
  PlcView alarm = online();
  alarm.alarm_code = 1234;
  PlcView trip = online();
  trip.hb_trip = true;
  const Cause causes[] = {{"estop", fault::kEstop, estop, "E-STOP active"},
                          {"alarm", fault::kAlarm, alarm, "PLC alarm 1234"},
                          {"watchdog", fault::kWatchdog, trip, "PLC watchdog tripped (heartbeat lost)"},
                          {"plc_lost", fault::kPlcLost, link(LinkState::Lost), "PLC link lost"}};
  const Activity acts[] = {Activity::None, Activity::Jog, Activity::Moving, Activity::Running};
  for (const Cause& cause : causes) {
    for (Activity activity : acts) {
      for (bool paused : {false, true}) {
        if (paused && activity != Activity::Running) continue;
        CoreStateMachine m;
        toIdle(m);
        if (activity != Activity::None) {
          ASSERT_TRUE(m.begin(activity).ok());
        }
        if (paused) m.setPaused(true);
        const Transition tr = m.update(cause.view, 1.0);
        EXPECT_TRUE(tr.entered_fault) << cause.name;
        EXPECT_EQ(tr.new_reasons, cause.bit) << cause.name;
        EXPECT_EQ(m.state(), CoreState::Fault);
        EXPECT_EQ(m.activity(), Activity::None) << "R8: the activity ended";
        EXPECT_EQ(m.faultText(), cause.text);
        // only once
        const Transition again = m.update(cause.view, 1.01);
        EXPECT_FALSE(again.entered_fault);
        EXPECT_FALSE(again.changed);
        EXPECT_EQ(again.new_reasons, 0u);
        // the job's late end() does not disturb the fault
        m.end(activity);
        EXPECT_EQ(m.state(), CoreState::Fault);
        // the cause going away does NOT leave FAULT (nothing restarts by itself)
        EXPECT_EQ(m.update(online(), 2.0).to, CoreState::Fault);
        EXPECT_EQ(m.begin(Activity::Jog).code, err::kFault);
      }
    }
  }
}

TEST(CoreState, ReasonsAddUpWhileInFault) {
  CoreStateMachine m;
  toIdle(m);
  PlcView v = online();
  v.estop = true;
  EXPECT_TRUE(m.update(v, 1.0).entered_fault);
  v.alarm_code = 77;
  const Transition tr = m.update(v, 1.1);
  EXPECT_FALSE(tr.entered_fault);
  EXPECT_EQ(tr.new_reasons, fault::kAlarm);
  EXPECT_EQ(m.faultReasons(), fault::kEstop | fault::kAlarm);
  EXPECT_EQ(m.faultText(), "E-STOP active; PLC alarm 77");
  EXPECT_EQ(m.faultAlarmCode(), 77);
}

TEST(CoreState, ResetLeavesFaultOnlyWhenEveryCauseIsGone) {
  CoreStateMachine m;
  toIdle(m);
  PlcView v = online();
  v.estop = true;
  v.alarm_code = 5;
  v.hb_trip = true;
  m.update(v, 1.0);
  ASSERT_EQ(m.state(), CoreState::Fault);

  Status st = m.reset(v);
  EXPECT_EQ(st.code, err::kEstop);
  EXPECT_NE(st.message.find("release it first"), std::string::npos);
  v.estop = false;
  st = m.reset(v);
  EXPECT_EQ(st.code, err::kAlarm);
  EXPECT_NE(st.message.find("PLC alarm 5 is still present"), std::string::npos);
  EXPECT_EQ(m.faultReasons(), fault::kAlarm | fault::kWatchdog) << "the cleared cause was dropped";
  v.alarm_code = 0;
  EXPECT_EQ(m.reset(v).code, err::kWatchdog);
  EXPECT_EQ(m.reset(link(LinkState::Lost)).code, err::kPlcLost);
  EXPECT_EQ(m.state(), CoreState::Fault);
  v.hb_trip = false;
  EXPECT_TRUE(m.reset(v).ok());
  EXPECT_EQ(m.state(), CoreState::Idle);
  EXPECT_EQ(m.faultReasons(), 0u);
  EXPECT_EQ(m.faultAlarmCode(), 0);
  EXPECT_TRUE(m.begin(Activity::Jog).ok());
  // reset outside FAULT is ok and changes nothing
  EXPECT_TRUE(m.reset(v).ok());
  EXPECT_EQ(m.state(), CoreState::Jog);
}

TEST(CoreState, LostLinkStaysFaultThroughTheBackgroundReconnect) {
  CoreStateMachine m;
  toIdle(m);
  ASSERT_TRUE(m.begin(Activity::Running).ok());
  EXPECT_TRUE(m.update(link(LinkState::Lost), 1.0).entered_fault);
  // the driver reconnects by itself: Connecting -> Online; still FAULT (R3)
  EXPECT_EQ(m.update(link(LinkState::Connecting), 2.0).to, CoreState::Fault);
  EXPECT_EQ(m.update(online(), 3.0).to, CoreState::Fault);
  EXPECT_EQ(m.reset(link(LinkState::Lost)).code, err::kPlcLost);
  EXPECT_TRUE(m.reset(online()).ok());
  EXPECT_EQ(m.state(), CoreState::Idle);
}

TEST(CoreState, DisconnectClearsALatchedFault) {
  CoreStateMachine m;
  toIdle(m);
  PlcView v = online();
  v.alarm_code = 9;
  m.update(v, 1.0);
  ASSERT_EQ(m.state(), CoreState::Fault);
  const Transition tr = m.update(link(LinkState::Disconnected), 2.0);
  EXPECT_EQ(tr.to, CoreState::Disconnected);
  EXPECT_EQ(m.faultReasons(), 0u);
  EXPECT_EQ(m.update(online(), 3.0).to, CoreState::Idle);
}

TEST(CoreState, MonitorOnlyShowsNoFault) {
  CoreStateMachine m;
  PlcView v = online();
  v.monitor_only = true;
  v.estop = true;
  v.alarm_code = 3;
  const Transition tr = m.update(v, 0.0);
  EXPECT_EQ(tr.to, CoreState::MonitorOnly);  // R5
  EXPECT_FALSE(tr.entered_fault);
}

TEST(CoreState, ConnectGraceCoversTheWatchdogTripOfAFreshConnect) {
  PlcView trip = online();
  trip.hb_trip = true;
  {
    // without a connect request the trip is a fault at once
    CoreStateMachine m;
    EXPECT_EQ(m.update(trip, 0.0).to, CoreState::Fault);
  }
  CoreStateMachine m;
  m.noteConnectRequested(10.0);
  // the connect itself may take long: the grace does not run yet
  EXPECT_EQ(m.update(link(LinkState::Connecting), 10.5).to, CoreState::Connecting);
  EXPECT_EQ(m.update(link(LinkState::Connecting), 13.0).to, CoreState::Connecting);
  // first Online update: the grace starts HERE
  EXPECT_EQ(m.update(trip, 13.1).to, CoreState::Connecting);
  EXPECT_EQ(m.update(trip, 14.9).to, CoreState::Connecting);
  // acknowledged within the grace
  EXPECT_EQ(m.update(online(), 15.0).to, CoreState::Idle);
  // a LATER trip is a real one
  EXPECT_TRUE(m.update(trip, 15.2).entered_fault);
}

TEST(CoreState, ConnectGraceExpiresAndDoesNotHideOtherCauses) {
  PlcView trip = online();
  trip.hb_trip = true;
  {
    CoreStateMachine m;
    m.noteConnectRequested(0.0);
    EXPECT_EQ(m.update(trip, 1.0).to, CoreState::Connecting);
    EXPECT_EQ(m.update(trip, 1.0 + kConnectGraceMs / 1000.0 - 0.01).to, CoreState::Connecting);
    const Transition tr = m.update(trip, 1.0 + kConnectGraceMs / 1000.0 + 0.01);
    EXPECT_TRUE(tr.entered_fault);
    EXPECT_EQ(m.faultReasons(), fault::kWatchdog);
  }
  {
    CoreStateMachine m;
    m.noteConnectRequested(0.0);
    PlcView both = trip;
    both.estop = true;
    EXPECT_TRUE(m.update(both, 1.0).entered_fault);  // the E-stop is not covered
    EXPECT_EQ(m.faultReasons(), fault::kEstop | fault::kWatchdog);
  }
  {
    // a link that goes Lost ends the grace
    CoreStateMachine m;
    m.noteConnectRequested(0.0);
    EXPECT_EQ(m.update(trip, 1.0).to, CoreState::Connecting);
    EXPECT_TRUE(m.update(link(LinkState::Lost), 1.1).entered_fault);
    EXPECT_EQ(m.update(trip, 1.2).to, CoreState::Fault);
    EXPECT_NE(m.faultReasons() & fault::kWatchdog, 0u);
  }
  {
    // a connect that failed (Connecting -> Disconnected) disarms it
    CoreStateMachine m;
    m.noteConnectRequested(0.0);
    m.update(link(LinkState::Connecting), 0.1);
    m.update(link(LinkState::Disconnected), 1.0);
    EXPECT_TRUE(m.update(trip, 5.0).entered_fault);
  }
}

TEST(CoreState, InternalFaultLatchesAtTheNextUpdate) {
  CoreStateMachine m;
  toIdle(m);
  ASSERT_TRUE(m.begin(Activity::Moving).ok());
  m.raiseInternalFault("job threw");
  EXPECT_EQ(m.state(), CoreState::Moving);
  const Transition tr = m.update(online(), 1.0);
  EXPECT_TRUE(tr.entered_fault);
  EXPECT_EQ(tr.new_reasons, fault::kInternal);
  EXPECT_NE(m.faultText().find("job threw"), std::string::npos);
  EXPECT_TRUE(m.reset(online()).ok());
  EXPECT_EQ(m.state(), CoreState::Idle);
}

TEST(CoreState, PlcViewOfSnapshot) {
  plc::StatusSnapshot s;
  s.link = LinkState::Online;
  s.valid = true;
  s.monitor_only = true;
  s.flags.estop = true;
  s.flags.hb_trip = true;
  s.alarm_code = -5;
  const PlcView v = plcViewOf(s);
  EXPECT_EQ(v.link, LinkState::Online);
  EXPECT_TRUE(v.valid);
  EXPECT_TRUE(v.monitor_only);
  EXPECT_TRUE(v.estop);
  EXPECT_TRUE(v.hb_trip);
  EXPECT_EQ(v.alarm_code, -5);
}

// ---------------------------------------------------------------------------
namespace {
server::ClientInfo who(uint64_t conn, const char* user, server::Role role) {
  server::ClientInfo c;
  c.conn_id = conn;
  c.user = user;
  c.role = role;
  c.remote_addr = "10.0.0.1:1";
  return c;
}
}  // namespace

TEST(ControlToken, TakeReleaseAndWhoHoldsIt) {
  ControlToken t;
  const auto op1 = who(1, "op1", server::Role::Operator);
  const auto op2 = who(2, "op2", server::Role::Operator);
  EXPECT_FALSE(t.holder().has_value());
  EXPECT_FALSE(t.heldBy(1));

  TakeResult r = t.take(op1, false);
  EXPECT_TRUE(r.status.ok());
  EXPECT_FALSE(r.previous.has_value());
  EXPECT_TRUE(t.heldBy(1));
  ASSERT_TRUE(t.holder().has_value());
  EXPECT_EQ(t.holder()->user, "op1");
  EXPECT_EQ(t.holder()->role, server::Role::Operator);
  EXPECT_GT(t.holder()->since_s, 1.0e9);

  // again by the holder: ok, nothing changes
  const double since = t.holder()->since_s;
  r = t.take(op1, false);
  EXPECT_TRUE(r.status.ok());
  EXPECT_FALSE(r.previous.has_value());
  EXPECT_EQ(t.holder()->since_s, since);

  // another operator: refused, also with force
  r = t.take(op2, false);
  EXPECT_EQ(r.status.code, err::kControlHeld);
  EXPECT_NE(r.status.message.find("op1"), std::string::npos);
  EXPECT_EQ(t.take(op2, true).status.code, err::kControlHeld);
  EXPECT_TRUE(t.heldBy(1));

  EXPECT_EQ(t.release(op2).code, err::kNoControl);
  EXPECT_TRUE(t.release(op1).ok());
  EXPECT_FALSE(t.holder().has_value());
  EXPECT_EQ(t.release(op1).code, err::kNoControl);
  EXPECT_TRUE(t.take(op2, false).status.ok());  // free again; never handed over automatically
  EXPECT_TRUE(t.heldBy(2));
}

TEST(ControlToken, EngineerTakesOverOnlyWithForce) {
  ControlToken t;
  const auto op = who(1, "op1", server::Role::Operator);
  const auto eng = who(2, "eng1", server::Role::Engineer);
  ASSERT_TRUE(t.take(op, false).status.ok());
  EXPECT_EQ(t.take(eng, false).status.code, err::kControlHeld);
  const TakeResult r = t.take(eng, true);
  EXPECT_TRUE(r.status.ok());
  ASSERT_TRUE(r.previous.has_value());
  EXPECT_EQ(r.previous->conn_id, 1u);
  EXPECT_EQ(r.previous->user, "op1");
  EXPECT_TRUE(t.heldBy(2));
  EXPECT_FALSE(t.heldBy(1));
  // force on a free token is a plain take
  ControlToken free_token;
  const TakeResult plain = free_token.take(eng, true);
  EXPECT_TRUE(plain.status.ok());
  EXPECT_FALSE(plain.previous.has_value());
}

TEST(ControlToken, RolesAndPlainHttpRequests) {
  ControlToken t;
  EXPECT_EQ(t.take(who(1, "v", server::Role::Viewer), false).status.code, err::kForbidden);
  EXPECT_EQ(t.take(who(1, "", server::Role::None), true).status.code, err::kUnauthenticated);
  EXPECT_EQ(t.take(who(0, "op", server::Role::Operator), false).status.code, err::kForbidden);  // POST /api/stop identity
  EXPECT_FALSE(t.holder().has_value());
  EXPECT_FALSE(t.heldBy(0));
}

TEST(ControlToken, DropOnDisconnect) {
  ControlToken t;
  ASSERT_TRUE(t.take(who(7, "op1", server::Role::Operator), false).status.ok());
  EXPECT_FALSE(t.drop(8));
  EXPECT_FALSE(t.drop(0));
  EXPECT_TRUE(t.heldBy(7));
  EXPECT_TRUE(t.drop(7));
  EXPECT_FALSE(t.drop(7));
  EXPECT_FALSE(t.holder().has_value());
}
