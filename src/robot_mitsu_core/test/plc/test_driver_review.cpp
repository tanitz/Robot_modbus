// Regression tests of the independent plc review (2026-11-19), against the
// in-process fake Modbus server (fake_plc.hpp). One test per defect:
//   * a PLC that answers as slowly as the status period starved the heartbeat
//     and the command queue (back-to-back status reads);
//   * a link that came back before the ladder watchdog tripped left a held JOG
//     bit / a CT block running with nobody watching; an operator connect did
//     not notice such leftovers of an earlier session either;
//   * a point_move stopped before its acknowledge was read as "started" once
//     the stop latch had released;
//   * a CT stream whose stall hook blocked across a link loss + re-connect
//     carried on feeding the dead block on the new connection;
//   * the zero-travel shaping stopped an axis up to n x 1e-4 deg short of the
//     final target.
//   * D212.D (any axis BUSY) decoded and used by the CT arm rest gate;
//   * a re-connect published `Online` before the seeded D124 shadow (2026-11-20).
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <map>
#include <memory>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/modbus_client.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "test_rig.hpp"

using namespace rmc;
using namespace rmc::plc;
using namespace rmc::test;

namespace {

class ReviewDriver : public ::testing::Test {
 protected:
  void SetUp() override {
    drv = std::make_unique<PlcDriver>();
    drv->setEventSink(events.sink());
    pump = std::make_unique<AlivePump>(*drv);
  }
  void TearDown() override {
    // hooks of the test body capture its locals by reference: take them away
    // before the driver / the fake make their last calls (found by ASan)
    if (drv) drv->setStatusListener({});
    {
      auto lk = fake.lock();
      fake.fault = {};
    }
    pump.reset();
    drv.reset();
  }
  PlcConfig cfg() const {
    PlcConfig c;
    c.ip = "127.0.0.1";
    c.port = fake.port();
    c.reconnect_period_ms = 100;  // back long before the fake's 500 ms watchdog
    return c;
  }
  void connectReady() {
    const Status st = drv->connect(cfg());
    ASSERT_TRUE(st.ok()) << st.message;
    ASSERT_TRUE(waitFor([this] { return drv->startBlocked().ok(); }, 3000)) << drv->startBlocked().message;
  }
  void armed() {
    connectReady();
    const Status st = drv->armPosition();
    ASSERT_TRUE(st.ok()) << st.message;
  }
  template <class F>
  void withFake(F f) {
    auto lk = fake.lock();
    f(fake);
  }
  int stopTrigs() {
    auto lk = fake.lock();
    return fake.stop_trigs;
  }

  FakePlc fake;
  EventLog events;
  std::unique_ptr<PlcDriver> drv;
  std::unique_ptr<AlivePump> pump;
};

std::vector<Joints6> line(const Joints6& from, const Joints6& to, int n) {
  std::vector<Joints6> pts;
  for (int k = 1; k <= n; ++k) {
    Joints6 p{};
    for (size_t j = 0; j < 6; ++j) p[j] = from[j] + (to[j] - from[j]) * k / n;
    pts.push_back(p);
  }
  return pts;
}

}  // namespace

// The FX5U answers one transaction per END scan: a round trip can take as
// long as the 10 ms status period. The status read was then due again the
// moment it returned and nothing else ever ran: no heartbeat (the ladder
// watchdog trips on a healthy link), no command.
TEST_F(ReviewDriver, SlowPlcDoesNotStarveHeartbeatAndCommands) {
  withFake([](FakePlc& f) {
    f.fault = [](const FakeRequest&) {
      std::this_thread::sleep_for(std::chrono::milliseconds(12));  // every answer takes longer than the status period
      return Fault::None;
    };
  });
  ASSERT_TRUE(drv->connect(cfg()).ok());
  // the connect-time trip acknowledge needs 6 heartbeats to get through
  ASSERT_TRUE(waitFor([this] { return drv->startBlocked().ok(); }, 4000)) << drv->startBlocked().message;
  const size_t beats0 = fake.countWrites(122);
  const double t0 = steadyNowS();
  const Status st = drv->jogSpeed(25);
  EXPECT_TRUE(st.ok()) << st.message;
  EXPECT_LT(steadyNowS() - t0, 0.5) << "a queued command gets its turn between two status reads";
  sleepMs(1000);
  EXPECT_GE(fake.countWrites(122) - beats0, 8u) << "the heartbeat keeps beating";
  EXPECT_FALSE(drv->snapshot().flags.hb_trip) << "no watchdog trip on a slow but healthy link";
  EXPECT_TRUE(drv->snapshot().heartbeat_ok);
  EXPECT_TRUE(drv->online());
  EXPECT_TRUE(drv->io().valid) << "the slow polls get their turn too";
  // STOP still goes first
  const double t1 = steadyNowS();
  EXPECT_TRUE(drv->safeStop().ok());
  EXPECT_LT(steadyNowS() - t1, 0.2);
  withFake([](FakePlc& f) { f.fault = {}; });
}

// The link drops and is back after 100 ms - long before the ladder watchdog
// (500 ms) would have stopped anything. The driver has forgotten its shadows
// and the motion job ended with the link, but the PLC still holds the JOG bit.
TEST_F(ReviewDriver, ReconnectStopsWhatThePlcStillRuns) {
  armed();
  ASSERT_TRUE(drv->jogSpeed(10).ok());
  ASSERT_TRUE(drv->jogBit(0, 1, true).ok());
  ASSERT_NE(fake.reg(126), 0);
  const int trigs = stopTrigs();
  fake.closeClients();
  ASSERT_TRUE(waitFor([&] { return events.count("link_lost") >= 1; }, 1000));
  ASSERT_TRUE(waitFor([&] { return drv->online(); }, 2000));
  EXPECT_EQ(events.count("link_reconnect"), 1);
  EXPECT_FALSE(drv->snapshot().flags.hb_trip) << "premise: back before the watchdog tripped";
  EXPECT_EQ(fake.reg(126), 0) << "the held JOG bit is cleared on the re-connect";
  EXPECT_GT(stopTrigs(), trigs) << "a re-connect begins with a STOP";
  EXPECT_GE(events.count("link_stop"), 1);
  EXPECT_EQ(drv->snapshot().d126_shadow, 0);
  const std::array<double, 6> p0 = [&] {
    auto lk = fake.lock();
    return fake.pos;
  }();
  sleepMs(150);
  withFake([&](FakePlc& f) { EXPECT_DOUBLE_EQ(f.pos[0], p0[0]) << "the axis no longer jogs"; });
}

// Same for a CT block in flight, and the stream that fed it: its stall hook
// blocks across the loss AND the re-connect. It must end as a link loss - not
// carry on feeding on the new connection, not idle to its Timeout.
TEST_F(ReviewDriver, CtStreamDoesNotSurviveAReconnect) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const auto pts = line(s0, {20, 0, 0, 0, 0, 0}, 40);
  const auto times = ctSegTimes(pts, s0, 20.0, drv->servoMaxDps());
  CtStreamHooks hooks;
  bool dropped = false;
  size_t log_at_reconnect = 0;
  hooks.pause_stall = [&](CtPhase phase, bool armed_now) -> double {
    if (phase == CtPhase::Drip && armed_now && !dropped) {
      dropped = true;
      fake.closeClients();
      waitFor([&] { return events.count("link_lost") >= 1; }, 1000);
      waitFor([&] { return drv->online(); }, 2000);
      log_at_reconnect = fake.logSize();
    }
    return 0.0;
  };
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  ASSERT_TRUE(dropped);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Stopped) << r.code << " " << r.message;
  EXPECT_EQ(r.code, err::kPlcLost);
  EXPECT_LT(r.elapsed_s, 3.0);
  size_t slot_writes = 0;
  {
    auto lk = fake.lock();
    for (size_t i = log_at_reconnect; i < fake.log.size(); ++i)
      if (fake.log[i].function == 16 && fake.log[i].address == 150 && fake.log[i].count == 30) ++slot_writes;
    EXPECT_FALSE(fake.ct_running) << "the block was stopped by the re-connect";
  }
  EXPECT_EQ(slot_writes, 0u) << "no point is fed to the dead block on the new connection";
  EXPECT_EQ(fake.reg(124) & 0x0040, 0) << "CT ownership of the old connection is gone from D124";
  (void)drv->ctOwner(false);
}

// Field 2026-11-23 (ladder v3.4): a pause the ladder did not latch stops the
// axes mid-line, BUSY drops and no status bit says so. While slots are still
// being drip-fed (about 65 ms each in the field) the stream must notice the
// dead block within ~0.5 s, stop feeding it and report a "stopped short"
// timeout - not feed the rest and idle out the whole budget.
TEST_F(ReviewDriver, ABlockThatDiesDuringTheDripEndsWithinHalfASecond) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const auto pts = line(s0, {30, 0, 0, 0, 0, 0}, 60);
  const auto times = ctSegTimes(pts, s0, 10.0, drv->servoMaxDps());
  double plan_s = 0.0;
  for (double t : times) plan_s += t;
  ASSERT_GT(plan_s, 5.0) << "premise: a slow block";
  CtStreamHooks hooks;
  int drips = 0;
  hooks.pause_stall = [&](CtPhase phase, bool) -> double {
    if (phase != CtPhase::Drip) return 0.0;
    ++drips;
    if (drips == 5) withFake([](FakePlc& f) { f.ct_die = true; });
    sleepMs(60);   // a field Modbus round trip per slot
    return 0.0;
  };
  const size_t from = fake.logSize();
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Timeout) << r.code << " " << r.message;
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_NE(r.message.find("stopped short"), std::string::npos) << r.message;
  EXPECT_LT(r.elapsed_s, 0.6 + 0.06 * 5 + 1.0) << "no wait for the " << plan_s << " s budget";
  size_t slot_writes = 0;
  {
    auto lk = fake.lock();
    for (size_t i = from; i < fake.log.size(); ++i)
      if (fake.log[i].function == 16 && fake.log[i].address == 150 && fake.log[i].count == 30) ++slot_writes;
  }
  EXPECT_LT(slot_writes, pts.size()) << "feeding stopped once the block was dead";
  EXPECT_LT(drips, 30);
  (void)drv->ctOwner(false);
}

// An earlier session left a JOG bit and CT ownership in the PLC and its
// heartbeat stopped less than the watchdog limit ago (a core that restarts
// quickly): an operator connect finds no trip - and must not leave it running.
TEST_F(ReviewDriver, OperatorConnectStopsLeftoversOfAnEarlierSession) {
  {
    // the "earlier session": a raw client that beats, arms and holds a jog bit
    ModbusConfig mc;
    mc.host = "127.0.0.1";
    mc.port = static_cast<uint16_t>(fake.port());
    ModbusClient raw(mc);
    ASSERT_TRUE(raw.connect().ok());
    for (int i = 1; i <= 3; ++i) {
      const auto hb = encDint(1000 + i);
      ASSERT_TRUE(raw.writeMultipleRegisters(122, hb.data(), 2).ok());
      ASSERT_TRUE(raw.writeSingleRegister(124, 0x0004).ok());  // STOP with the heartbeat alive: trip acknowledged
      sleepMs(20);
    }
    sleepMs(60);                                               // stop latch over
    ASSERT_TRUE(raw.writeSingleRegister(124, 0x0051).ok());    // Servo ON + Manual + CT owner
    ASSERT_TRUE(raw.writeSingleRegister(126, 0x0004).ok());    // J2+ held
    const auto hb = encDint(2000);
    ASSERT_TRUE(raw.writeMultipleRegisters(122, hb.data(), 2).ok());
    withFake([](FakePlc& f) {
      ASSERT_FALSE(f.hb_trip);
      ASSERT_NE(f.R(126), 0);
    });
  }  // the session dies here; the heartbeat is still fresh
  const int trigs = stopTrigs();
  ASSERT_TRUE(drv->connect(cfg()).ok());
  EXPECT_EQ(fake.reg(126), 0) << "leftover JOG bit cleared";
  EXPECT_EQ(fake.reg(124) & 0x0040, 0) << "leftover CT ownership released";
  EXPECT_EQ(fake.reg(124) & 0x0011, 0x0011) << "Servo ON / Manual Mode are kept (seeded)";
  EXPECT_GT(stopTrigs(), trigs);
  EXPECT_GE(events.count("link_stop"), 1);
  EXPECT_EQ(events.count("hb_trip_ack"), 0) << "there was no trip to acknowledge";
}

// ... and a clean PLC gets no STOP from an operator connect (old behaviour).
TEST_F(ReviewDriver, OperatorConnectWithoutLeftoversSendsNoExtraStop) {
  fake.pokeReg(124, 0x0011);
  PlcConfig c = cfg();
  c.ack_trip_on_connect = false;
  ASSERT_TRUE(drv->connect(c).ok());
  sleepMs(100);
  EXPECT_EQ(events.count("link_stop"), 0);
  EXPECT_EQ(fake.countWrites(124), 0u) << "no D124 write at all (Servo ON / Manual Mode stay as they are)";
  EXPECT_EQ(fake.countWrites(126), 0u);
  EXPECT_EQ(fake.reg(124) & 0x0011, 0x0011);
}

// A re-connect after a real outage (watchdog tripped): the STOP of the
// re-connect is written before the first heartbeat and must not acknowledge
// the trip - nothing restarts by itself (ARCHITECTURE 4).
TEST_F(ReviewDriver, ReconnectStopNeverAcknowledgesTheTrip) {
  armed();
  fake.setAccepting(false);
  fake.closeClients();
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 1000));
  sleepMs(700);  // longer than the fake's 500 ms watchdog
  fake.setAccepting(true);
  ASSERT_TRUE(waitFor([&] { return drv->online(); }, 3000));
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().heartbeat_ok; }, 1000));
  sleepMs(400);
  EXPECT_TRUE(drv->snapshot().flags.hb_trip) << "the trip stays until the operator's Reset";
  EXPECT_EQ(drv->startBlocked().code, err::kWatchdog);
  ASSERT_TRUE(drv->resetAlarm().ok());
  EXPECT_TRUE(waitFor([&] { return !drv->snapshot().flags.hb_trip; }, 1000));
}

// point_move, then STOP before the ladder acknowledged it: the cancel block
// acknowledges the request (Cmd_Ack := Cmd_Seq) without starting it. A caller
// that looks at the acknowledge only after the stop latch (40 ms) has released
// must still get a DROP, not a clean "started".
TEST_F(ReviewDriver, StopBeforeTheAckIsADropEvenAfterTheLatchReleased) {
  armed();
  withFake([](FakePlc& f) { f.ack_moves = false; });  // the request waits unacknowledged
  const auto seq = drv->pointMove({5, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq.ok()) << seq.message();
  sleepMs(30);
  ASSERT_NE(fake.regDint(216), seq.value());
  ASSERT_TRUE(drv->stop().ok());
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  sleepMs(100);
  ASSERT_FALSE(drv->snapshot().flags.stopping) << "premise: the latch is gone";
  ASSERT_EQ(drv->snapshot().cmd_ack, seq.value()) << "premise: the cancel block acknowledged it";
  const AckResult ack = drv->waitCmdAck(seq.value(), abort, 300);
  EXPECT_EQ(ack.outcome, AckOutcome::Acked);
  EXPECT_TRUE(ack.dropped) << "acknowledged by the cancel block, never started";
  EXPECT_EQ(ack.code, err::kStopping);
  EXPECT_TRUE(ack.flags_at_ack.stopping);
  EXPECT_FALSE(drv->snapshot().goal_model_deg.has_value());
  withFake([](FakePlc& f) {
    EXPECT_EQ(f.move_starts, 0);
    f.ack_moves = true;
  });
  // the next move is a normal one again
  ASSERT_TRUE(drv->armPosition().ok());
  const auto seq2 = drv->pointMove({1, 0, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq2.ok()) << seq2.message();
  const AckResult ack2 = drv->waitCmdAck(seq2.value(), abort);
  EXPECT_EQ(ack2.outcome, AckOutcome::Acked);
  EXPECT_FALSE(ack2.dropped);
}

// Zero-travel shaping: the point an axis STOPS at is its true final target,
// also when the points after its last "moving" point still creep by less than
// the zero-travel threshold each (the axis used to end up to n x 1e-4 deg
// short); a dither never leaves the joint range and never accumulates.
TEST_F(ReviewDriver, ShapedAxesEndExactlyOnTheFinalTarget) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const double creep = 8.0e-5;  // below the 1e-4 deg threshold per segment
  // J1 moves all the way; J2 moves for 4 points, then creeps; J3 only creeps;
  // J4 moves, dwells for 3 points, moves again; J5 / J6 never move
  std::vector<Joints6> pts;
  const int n = 12;
  for (int k = 1; k <= n; ++k) {
    Joints6 p = s0;
    p[0] = s0[0] + k;
    p[1] = s0[1] + std::min(k, 4) + (k > 4 ? (k - 4) * creep : 0.0);
    p[2] = s0[2] + k * creep;
    p[3] = s0[3] + (k <= 3 ? k : (k <= 6 ? 3 : k - 3));
    pts.push_back(p);
  }
  const auto times = ctSegTimes(pts, s0, 50.0, drv->servoMaxDps());
  const size_t from = fake.logSize();
  CtStreamHooks hooks;
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.message;
  std::map<int, std::vector<uint16_t>> slot_ct;
  std::map<int, std::vector<uint16_t>> slot_target;
  {
    auto lk = fake.lock();
    std::vector<uint16_t> last_target;
    for (size_t i = from; i < fake.log.size(); ++i) {
      const auto& q = fake.log[i];
      if (q.function == 16 && q.address == 100 && q.count == 12) last_target = q.values;
      if (q.function == 16 && q.address == 150 && q.count == 30) {
        const int slot = decDint(q.values[4], q.values[5]);
        slot_ct[slot] = q.values;
        slot_target[slot] = last_target;
      }
    }
  }
  ASSERT_EQ(slot_ct.size(), static_cast<size_t>(n + 1));
  auto pattern = [&](int slot, int j) { return decDint(slot_ct[slot][6 + 2 * j], slot_ct[slot][7 + 2 * j]); };
  // wire value -> model (J2, J4, J5, J6 are inverted)
  const std::array<double, 6> dir{1, -1, 1, -1, -1, -1};
  auto target = [&](int slot, int j) {
    return dir[static_cast<size_t>(j)] *
           static_cast<double>(decFloat32(slot_target[slot][2 * j], slot_target[slot][2 * j + 1]));
  };
  const Joints6& fin = pts.back();
  // J2: stops at point 4 - on the FINAL target, not on point 4's own value
  EXPECT_EQ(pattern(3, 1), 3);
  EXPECT_EQ(pattern(4, 1), 0);
  EXPECT_NEAR(target(4, 1), fin[1], 2e-6) << "stop point = final target (creep of " << (n - 4) * creep << " deg kept)";
  EXPECT_GT(std::fabs(fin[1] - pts[3][1]), 5e-4) << "premise: the creep is visible in float32";
  // J3: dither out in point 1, stop in point 2 on the final target
  EXPECT_EQ(pattern(1, 2), 3);
  EXPECT_EQ(pattern(2, 2), 0);
  EXPECT_NEAR(target(2, 2), fin[2], 2e-6);
  // J4: the dwell (points 4..6) is dithered - no two consecutive slots hold
  // the same value - by at most 0.01 deg, and never accumulates
  for (int slot = 1; slot <= n; ++slot) {
    EXPECT_EQ(pattern(slot, 3), slot == n ? 0 : 3) << "slot " << slot;
    EXPECT_NEAR(target(slot, 3), pts[static_cast<size_t>(slot - 1)][3], 0.0101) << "slot " << slot;
    if (slot > 1) {
      EXPECT_GT(std::fabs(target(slot, 3) - target(slot - 1, 3)), 5e-4) << "slot " << slot;
    }
  }
  EXPECT_NEAR(target(n, 3), fin[3], 2e-6);
  // every axis: the guard slot and the last slot hold the final target
  for (int j = 0; j < 6; ++j) {
    EXPECT_NEAR(target(n + 1, j), fin[static_cast<size_t>(j)], 2e-6) << "guard J" << j + 1;
    EXPECT_EQ(pattern(n + 1, j), 0);
    EXPECT_NEAR(target(n, j), fin[static_cast<size_t>(j)], 2e-6) << "last J" << j + 1;
  }
  // and the arm really ends there
  const Joints6 end = drv->snapshot().actual_model_deg;
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(end[j], fin[j], 1e-5) << "J" << j + 1;
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

// A dither at a joint limit turns inward: every shaped target still passes
// the target check and the ladder's range.
TEST_F(ReviewDriver, DitherAtAJointLimitStaysInsideTheRange) {
  armed();
  AbortFlag abort;
  // J2 (model range -76.0 .. 60.0 deg) to its upper limit with a classic move
  const double j2_hi = 60.0;
  const auto seq = drv->pointMove({0, j2_hi, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq.ok()) << seq.message();
  ASSERT_EQ(drv->waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  ASSERT_TRUE(waitFor([&] { return std::fabs(drv->snapshot().actual_model_deg[1] - j2_hi) < 1e-3; }, 8000));
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  std::vector<Joints6> pts;
  for (int k = 1; k <= 6; ++k) {
    Joints6 p = s0;
    p[0] = s0[0] + 0.5 * k;  // J1 moves; J2 rests ON its limit (never moves: dither)
    pts.push_back(p);
  }
  const auto times = ctSegTimes(pts, s0, 50.0, drv->servoMaxDps());
  const size_t from = fake.logSize();
  CtStreamHooks hooks;
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.code << " " << r.message;
  double j2_max = -1e9;
  double j2_min = 1e9;
  {
    auto lk = fake.lock();
    for (size_t i = from; i < fake.log.size(); ++i) {
      const auto& q = fake.log[i];
      if (q.function == 16 && q.address == 100 && q.count == 12) {
        const double model = -static_cast<double>(decFloat32(q.values[2], q.values[3]));  // J2 inverted
        j2_max = std::max(j2_max, model);
        j2_min = std::min(j2_min, model);
      }
    }
  }
  EXPECT_LE(j2_max, j2_hi + 1e-5) << "no dither beyond the limit";
  EXPECT_LT(j2_min, j2_hi - 5e-4) << "the dither went inward";
  EXPECT_GT(j2_min, j2_hi - 0.0101);
  EXPECT_NEAR(drv->snapshot().actual_model_deg[1], j2_hi, 1e-5);
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

// An axis that rests just OUTSIDE its lower limit (inside the 0.05 deg
// tolerance of the target check): the dither used to step further out
// (the "flip" only knew the upper end) and the point failed the target check -
// the whole block was refused, or stopped mid-run for a dwell.
TEST_F(ReviewDriver, DitherBelowTheLowerLimitTurnsInward) {
  armed();
  AbortFlag abort;
  const double lo = jointLimitDeg(1).lo;        // J2, about -76.003 deg
  const double rest = lo - 0.0495;              // accepted: within kTargetTolDeg
  const auto seq = drv->pointMove({0, rest, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq.ok()) << seq.message();
  ASSERT_EQ(drv->waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  ASSERT_TRUE(waitFor([&] { return std::fabs(drv->snapshot().actual_model_deg[1] - rest) < 1e-4; }, 8000));
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  ASSERT_LT(s0[1], lo - 0.049);
  std::vector<Joints6> pts;
  for (int k = 1; k <= 6; ++k) {
    Joints6 p = s0;
    p[0] = s0[0] + 0.5 * k;  // J1 moves, J2 never moves
    pts.push_back(p);
  }
  const auto times = ctSegTimes(pts, s0, 50.0, drv->servoMaxDps());
  const size_t from = fake.logSize();
  CtStreamHooks hooks;
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.code << " " << r.message;
  double j2_min = 1e9;
  double j2_max = -1e9;
  {
    auto lk = fake.lock();
    for (size_t i = from; i < fake.log.size(); ++i) {
      const auto& q = fake.log[i];
      if (q.function == 16 && q.address == 100 && q.count == 12) {
        const double model = -static_cast<double>(decFloat32(q.values[2], q.values[3]));  // J2 inverted
        j2_min = std::min(j2_min, model);
        j2_max = std::max(j2_max, model);
      }
    }
  }
  EXPECT_GE(j2_min, s0[1] - 1e-5) << "no dither further out";
  EXPECT_GT(j2_max, s0[1] + 5e-4) << "the dither went inward";
  EXPECT_NEAR(drv->snapshot().actual_model_deg[1], s0[1], 1e-5) << "and the axis ends where it was told to rest";
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

// The I/O thread is stalled (here: a status listener that breaks its 1 ms
// contract). Every call that needs it must come back within its bound, a
// start must be refused on the stale status, and a command the caller gave up
// on must NOT be executed later, when the thread is free again.
TEST_F(ReviewDriver, StalledIoThreadBoundsTheCallAndAbandonedCommandsNeverRun) {
  connectReady();
  fake.pokeDint(112, 77);
  std::atomic<bool> block{false};
  std::atomic<bool> blocked{false};
  drv->setStatusListener([&](const StatusSnapshot&) {
    if (block.exchange(false)) {
      blocked.store(true);
      sleepMs(3000);
    }
  });
  block.store(true);
  ASSERT_TRUE(waitFor([&] { return blocked.load(); }, 1000));
  const double t0 = steadyNowS();
  const Status st = drv->jogSpeed(33);
  const double dt = steadyNowS() - t0;
  EXPECT_EQ(st.code, err::kPlcTimeout) << st.message;
  EXPECT_GT(dt, 1.0);
  EXPECT_LT(dt, 2.7) << "bounded: kMaxTransactionsPerJob x response time-out + 0.5 s";
  EXPECT_EQ(drv->startBlocked().code, err::kPlcLost) << "a stale status picture refuses every start";
  drv->setStatusListener({});
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().age_ms < 100.0 && drv->online(); }, 3000)) << "the cycle resumes";
  sleepMs(200);
  EXPECT_EQ(fake.regDint(112), 77) << "the abandoned command was dropped, not executed late";
  EXPECT_TRUE(drv->jogSpeed(44).ok());
  EXPECT_EQ(fake.regDint(112), 44);
}

// D212.D (bit 13) = ANY AXIS BUSY (OPEN_ISSUES "integrator" I1): decoded into
// StatusFlags::any_busy, believed only with the protocol marker, and the CT
// arm ("only from rest", P2.1) waits for it / refuses while it stays set.
TEST_F(ReviewDriver, AnyBusyBitIsDecodedAndGatesTheCtArm) {
  armed();
  EXPECT_FALSE(drv->snapshot().flags.any_busy);
  AbortFlag abort;
  const auto seq = drv->pointMove({20, 0, 0, 0, 0, 0}, 30);
  ASSERT_TRUE(seq.ok()) << seq.message();
  ASSERT_EQ(drv->waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().flags.any_busy; }, 500)) << "BUSY while the move runs";
  EXPECT_NE(drv->snapshot().status_word & (1u << 13), 0u);
  ASSERT_TRUE(drv->safeStop().ok());
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  ASSERT_TRUE(waitFor([&] { return !drv->snapshot().flags.any_busy; }, 500)) << "and not at rest";

  // BUSY stuck ON although every position is steady: the arm is refused with
  // `busy` instead of being acknowledged and lost by section 24
  ASSERT_TRUE(drv->ctOwner(true).ok());
  ASSERT_TRUE(drv->ctPoint(1, {0, 0, 0, 0, 0, 0}, drv->snapshot().actual_model_deg, {1, 1, 1, 1, 1, 1}).ok());
  withFake([](FakePlc& f) { f.busy_stuck = true; });
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().flags.any_busy; }, 500));
  int arms = 0;
  withFake([&](FakePlc& f) { arms = f.ct_arms; });
  const double t0 = steadyNowS();
  const Status st = drv->ctArm();
  EXPECT_EQ(st.code, err::kBusy) << st.message;
  EXPECT_GT(steadyNowS() - t0, 0.3) << "it waited for rest first";
  withFake([&](FakePlc& f) { EXPECT_EQ(f.ct_arms, arms) << "no arm command was sent"; });
  withFake([](FakePlc& f) { f.busy_stuck = false; });
  ASSERT_TRUE(waitFor([&] { return !drv->snapshot().flags.any_busy; }, 500));
  EXPECT_TRUE(drv->ctArm().ok());
  ASSERT_TRUE(drv->ctStop().ok());

  // a ladder revision with the marker but without the bit: position-based rest only
  withFake([](FakePlc& f) { f.busy_bit = false; });
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  ASSERT_TRUE(drv->armPosition().ok());
  const auto seq2 = drv->pointMove({0, 0, 0, 0, 0, 0}, 30);
  ASSERT_TRUE(seq2.ok()) << seq2.message();
  ASSERT_EQ(drv->waitCmdAck(seq2.value(), abort).outcome, AckOutcome::Acked);
  sleepMs(100);
  EXPECT_FALSE(drv->snapshot().flags.any_busy);
  ASSERT_TRUE(drv->safeStop().ok());

  // without the protocol marker the bit means nothing
  withFake([](FakePlc& f) {
    f.busy_stuck = true;
    f.marker = false;
  });
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().monitor_only; }, 500));
  EXPECT_NE(drv->snapshot().status_word & (1u << 13), 0u) << "premise: the raw bit is there";
  EXPECT_FALSE(drv->snapshot().flags.any_busy);
  // and the pure decoder
  EXPECT_TRUE(decodeStatusWord((1u << 14) | (1u << 13)).any_busy);
  EXPECT_FALSE(decodeStatusWord(1u << 13).any_busy);
  EXPECT_FALSE(decodeStatusWord(1u << 14).any_busy);
}

// Review 2026-11-20 (found by a TSan run of
// SimDriver.ClosedConnectionIsLostAtOnceAndPendingCallsReturn): openLink()
// published `link = Online` before the seeded D124 shadow, so a reader could
// see an Online snapshot whose d124_shadow still held the 0 of the closed
// link (Servo ON / Manual Mode flickering off). A reader polls hard across
// several re-connects and must never see Online with the level bits missing.
TEST_F(ReviewDriver, ReconnectNeverShowsOnlineWithEmptyShadows) {
  armed();
  const uint16_t levels = reg::bit(reg::cmd::kServoOn) | reg::bit(reg::cmd::kManualMode);
  ASSERT_EQ(drv->snapshot().d124_shadow & levels, levels) << "premise: Servo ON + Manual Mode held";
  std::atomic<bool> run{true};
  std::atomic<int> bad{0};
  std::atomic<long> online_reads{0};
  std::thread reader([&] {
    while (run.load()) {
      const StatusSnapshot s = drv->snapshot();
      // Online but no status read yet = the window inside openLink(); later
      // the driver may drop Servo ON legitimately (a slow run can trip the
      // fake's watchdog), so only that window is judged.
      if (s.link == LinkState::Online && !s.valid) {
        ++online_reads;
        if ((s.d124_shadow & levels) != levels) ++bad;
      }
    }
  });
  for (int i = 0; i < 8; ++i) {
    const auto before = events.count("link_reconnect");
    fake.closeClients();
    ASSERT_TRUE(waitFor([&] { return events.count("link_reconnect") > before; }, 3000)) << "cycle " << i;
    ASSERT_TRUE(waitFor([&] { return drv->snapshot().valid; }, 1000));
  }
  run.store(false);
  reader.join();
  EXPECT_GT(online_reads.load(), 0);
  EXPECT_EQ(bad.load(), 0) << "an Online snapshot without the seeded level bits";
}
