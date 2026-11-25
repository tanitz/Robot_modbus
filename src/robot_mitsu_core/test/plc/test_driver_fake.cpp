// PlcDriver against the in-process fake Modbus server (fake_plc.hpp): every
// public operation and its failure paths - time-outs, exception replies,
// lost link mid-stream, refused commands, stale acknowledges - without the
// simulator executable.
#include <gtest/gtest.h>

#include <atomic>
#include <map>
#include <cmath>
#include <memory>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "test_rig.hpp"

using namespace rmc;
using namespace rmc::plc;
using namespace rmc::test;

namespace {

class FakeDriver : public ::testing::Test {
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
    c.reconnect_period_ms = 100;
    return c;
  }
  void connectReady(PlcConfig c) {
    const Status st = drv->connect(c);
    ASSERT_TRUE(st.ok()) << st.message;
    ASSERT_TRUE(waitFor([this] { return drv->startBlocked().ok(); }, 3000)) << drv->startBlocked().message;
  }
  void connectReady() { connectReady(cfg()); }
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
  void setFault(std::function<Fault(const FakeRequest&)> f) {
    auto lk = fake.lock();
    fake.fault = std::move(f);
  }
  /// The write requests to `address` after log index `from`.
  std::vector<FakeRequest> writes(int address, size_t from) { return fake.writesTo(address, from); }

  FakePlc fake;
  EventLog events;
  std::unique_ptr<PlcDriver> drv;
  std::unique_ptr<AlivePump> pump;
};

const std::array<int, 6> kCont{3, 3, 3, 3, 3, 3};
const Joints6 kSlow{1, 1, 1, 1, 1, 1};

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

// ---------------------------------------------------------------- lifecycle
TEST_F(FakeDriver, ConnectSeedsShadowsAndSequences) {
  fake.pokeReg(124, 0x0011 | 0x0004 | 0x0040);  // Servo ON + Manual held; STOP / CT bits must NOT be seeded
  fake.pokeDint(120, 41);
  fake.pokeDint(216, 40);
  fake.pokeDint(152, 500);
  fake.pokeDint(180, 499);
  connectReady();
  EXPECT_EQ(drv->linkState(), LinkState::Online);
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x00FF & ~0x0004, 0x0011);
  EXPECT_GE(events.count("link_online"), 1);
  EXPECT_GE(events.count("hb_trip_ack"), 1) << "the power-up trip is acknowledged on an operator connect";
  ASSERT_TRUE(drv->armPosition().ok());
  // Cmd_Seq continues where the PLC stands (a stale number would be acked without running)
  const auto seq = drv->pointMove({1, 0, 0, 0, 0, 0}, 100);
  ASSERT_TRUE(seq.ok()) << seq.message();
  EXPECT_EQ(seq.value(), 42);
  AbortFlag abort;
  EXPECT_EQ(drv->waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  // Ct_Seq continues from max(D152, D180)
  const size_t from = fake.logSize();
  ASSERT_TRUE(waitFor([&] { return drv->startBlocked().ok(); }, 3000));
  ASSERT_TRUE(drv->ctPoint(5, kCont, {0, 0, 0, 0, 0, 0}, kSlow).ok());
  EXPECT_EQ(fake.regDint(152), 501);
  // ONE FC16 of D100-D111, then ONE FC16 of D150-D179 (ARCHITECTURE 2.2)
  const auto w = writes(150, from);
  ASSERT_EQ(w.size(), 1u);
  EXPECT_EQ(w[0].address, 150);
  EXPECT_EQ(w[0].count, 30);
  const auto t = writes(100, from);
  ASSERT_EQ(t.size(), 1u);
  EXPECT_EQ(t[0].count, 12);
  EXPECT_EQ(drv->connect(cfg()).code, err::kBusy) << "connect while online";
}

TEST_F(FakeDriver, ConnectFailuresAndArguments) {
  PlcConfig c = cfg();
  c.ip = "";
  EXPECT_EQ(drv->connect(c).code, err::kBadArgs);
  c = cfg();
  c.port = 0;
  EXPECT_EQ(drv->connect(c).code, err::kBadArgs);
  c = cfg();
  c.offset_deg[2] = std::nan("");
  EXPECT_EQ(drv->connect(c).code, err::kBadArgs);
  int dead_port = 0;
  {
    FakePlc gone;
    dead_port = gone.port();
  }
  c = cfg();
  c.port = dead_port;
  const Status st = drv->connect(c);
  EXPECT_EQ(st.code, err::kNotConnected) << st.message;
  EXPECT_EQ(drv->linkState(), LinkState::Disconnected);
  // the status read is answered with an exception: not online
  setFault([](const FakeRequest& rq) { return rq.function == 3 && rq.address == 200 ? Fault::Exception4 : Fault::None; });
  EXPECT_EQ(drv->connect(cfg()).code, err::kPlcIo);
  EXPECT_EQ(drv->linkState(), LinkState::Disconnected);
  setFault({});
  // every [S] call while disconnected is refused at once
  EXPECT_EQ(drv->servo(true).code, err::kNotConnected);
  EXPECT_EQ(drv->safeStop().code, err::kNotConnected);
  EXPECT_EQ(drv->readStatus(50).code(), err::kNotConnected);
  EXPECT_EQ(drv->startBlocked().code, err::kNotConnected);
  drv->disconnect();  // idempotent
  EXPECT_EQ(drv->linkState(), LinkState::Disconnected);
}

TEST_F(FakeDriver, ConnectWithoutAckLeavesTheTrip) {
  PlcConfig c = cfg();
  c.ack_trip_on_connect = false;
  ASSERT_TRUE(drv->connect(c).ok());
  sleepMs(600);
  EXPECT_TRUE(drv->snapshot().flags.hb_trip);
  EXPECT_EQ(drv->startBlocked().code, err::kWatchdog);
  ASSERT_TRUE(drv->resetAlarm().ok());
  EXPECT_TRUE(waitFor([&] { return !drv->snapshot().flags.hb_trip; }, 500));
}

TEST_F(FakeDriver, DisconnectSendsSafeStopAndDestructorToo) {
  armed();
  const size_t from = fake.logSize();
  drv->disconnect();
  EXPECT_EQ(drv->linkState(), LinkState::Disconnected);
  bool stop_seen = false;
  for (const auto& w : writes(124, from))
    if (!w.values.empty() && (w.values[0] & 0x0004)) stop_seen = true;
  EXPECT_TRUE(stop_seen) << "disconnect() stops first";
  connectReady();
  const size_t from2 = fake.logSize();
  pump.reset();  // the "main loop" must not call notifyAlive() on a destroyed driver (use after free, found by TSan)
  drv.reset();
  bool stop2 = false;
  for (const auto& w : writes(124, from2))
    if (!w.values.empty() && (w.values[0] & 0x0004)) stop2 = true;
  EXPECT_TRUE(stop2) << "the destructor stops too";
}

// ---------------------------------------------------------------- link loss
TEST_F(FakeDriver, ExceptionRepliesToTheStatusReadEndTheLinkAfterLostAfterMs) {
  connectReady();
  std::atomic<int> lost{0};
  drv->setStatusListener([&](const StatusSnapshot& s) {
    if (s.link == LinkState::Lost) ++lost;
  });
  const double t0 = steadyNowS();
  setFault([](const FakeRequest& rq) { return rq.function == 3 && rq.address == 200 ? Fault::Exception4 : Fault::None; });
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 1500));
  const double t_lost = steadyNowS() - t0;
  EXPECT_GT(t_lost, 0.25);
  EXPECT_LT(t_lost, 0.6);
  EXPECT_GE(lost.load(), 1);
  EXPECT_GE(events.count("link_lost"), 1);
  EXPECT_EQ(drv->startBlocked().code, err::kPlcLost);
  EXPECT_EQ(drv->servo(true).code, err::kPlcLost);
  EXPECT_GT(drv->stats().errors, 0u);
  // background re-connect once the PLC answers again; nothing acknowledged or armed
  const int acks = events.count("hb_trip_ack");
  setFault({});
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Online; }, 2000));
  EXPECT_EQ(events.count("link_reconnect"), 1);
  EXPECT_EQ(drv->stats().reconnects, 1u);
  sleepMs(500);
  EXPECT_EQ(events.count("hb_trip_ack"), acks) << "a background re-connect never acknowledges";
}

TEST_F(FakeDriver, LostReplyClosesTheSocketAndReleasesWaiters) {
  armed();
  // the next CT handshake poll gets no reply: socket closed -> Lost at once
  std::atomic<bool> drop{false};
  setFault([&](const FakeRequest& rq) {
    return drop.load() && rq.function == 3 && rq.address == 180 ? Fault::NoReplyDropped : Fault::None;
  });
  fake.setAccepting(false);  // and no re-connect while we look
  drop.store(true);
  const Status st = drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, kSlow);
  EXPECT_EQ(st.code, err::kPlcLost) << st.message;
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 500));
  EXPECT_EQ(drv->readStatus(100).code(), err::kPlcLost);
  AbortFlag abort;
  EXPECT_EQ(drv->waitCmdAck(1, abort, 500).outcome, AckOutcome::Lost);
  EXPECT_EQ(drv->waitStopped(abort, 200).code, err::kPlcLost);
  EXPECT_FALSE(drv->snapshot().valid);
  EXPECT_EQ(drv->snapshot().d124_shadow, 0) << "shadows are forgotten with the link";
  drop.store(false);
  fake.setAccepting(true);
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Online; }, 2000));
}

TEST_F(FakeDriver, FramingErrorsEndTheLinkAnExceptionDoesNot) {
  connectReady();
  setFault([](const FakeRequest& rq) { return rq.function == 3 && rq.address == 9500 ? Fault::Exception2 : Fault::None; });
  EXPECT_EQ(drv->readRegisters(9500, 1).code(), err::kPlcIo);
  EXPECT_TRUE(drv->online());
  for (Fault f : {Fault::WrongTid, Fault::WrongFunction, Fault::BadLength, Fault::Close}) {
    ASSERT_TRUE(waitFor([&] { return drv->online(); }, 2000));
    setFault([f](const FakeRequest& rq) { return rq.function == 3 && rq.address == 1000 ? f : Fault::None; });
    EXPECT_EQ(drv->readRegisters(1000, 2).code(), err::kPlcLost) << static_cast<int>(f);
    EXPECT_TRUE(waitFor([&] { return !drv->online(); }, 500));
    setFault({});
  }
  EXPECT_TRUE(waitFor([&] { return drv->online(); }, 2000));
  EXPECT_EQ(drv->readRegisters(100, 0).code(), err::kBadArgs);
}

// ---------------------------------------------------------------- stop / gates
TEST_F(FakeDriver, SafeStopAndStopShadowsAndMonitorOnlyStop) {
  armed();
  ASSERT_TRUE(drv->jogSpeed(10).ok());
  ASSERT_TRUE(drv->jogBit(0, 1, true).ok());
  const size_t from = fake.logSize();
  ASSERT_TRUE(drv->safeStop().ok());
  EXPECT_EQ(events.count("safe_stop"), 1);
  const auto w124 = writes(124, from);
  ASSERT_GE(w124.size(), 1u);
  EXPECT_NE(w124[0].values[0] & 0x0004, 0);
  EXPECT_EQ(fake.reg(126), 0);
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0186, 0) << "Stop / Start / Pause / Resume never stay in the shadow";
  EXPECT_EQ(drv->snapshot().d126_shadow, 0);
  EXPECT_EQ(drv->startBlocked().code, err::kStopping) << "50 ms settle after our own STOP";
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  EXPECT_TRUE(drv->startBlocked().ok());
  // the next D124 write must not re-assert STOP
  const size_t from2 = fake.logSize();
  ASSERT_TRUE(drv->manualMode(true).ok());
  const auto w2 = writes(124, from2);
  ASSERT_EQ(w2.size(), 1u);
  EXPECT_EQ(w2[0].values[0] & 0x0004, 0);
  // waitStopped honours abort and its time-out
  ASSERT_TRUE(drv->stop().ok());
  AbortFlag set;
  set.set();
  EXPECT_EQ(drv->waitStopped(set).code, err::kAborted);
  withFake([](FakePlc& f) { f.stop_hold_s = 5.0; });
  ASSERT_TRUE(drv->stop().ok());
  EXPECT_EQ(drv->waitStopped(abort, 300).code, err::kStopping);
}

TEST_F(FakeDriver, MonitorOnlyRefusesWritesButNeverAStop) {
  withFake([](FakePlc& f) { f.marker = false; });
  ASSERT_TRUE(drv->connect(cfg()).ok());
  EXPECT_TRUE(drv->snapshot().monitor_only);
  EXPECT_EQ(drv->armPosition().code, err::kMonitorOnly);
  EXPECT_EQ(drv->writeOutput(0, true).code, err::kMonitorOnly);
  EXPECT_EQ(drv->mirrorVariable(0, 1).code, err::kMonitorOnly);
  EXPECT_EQ(drv->pointMoveRejected().code, "") << "no Last_Reject on the old ladder";
  sleepMs(300);
  EXPECT_EQ(fake.countWrites(122), 0u) << "no heartbeat in MONITOR-ONLY";
  EXPECT_TRUE(drv->safeStop().ok());
  EXPECT_GE(fake.countWrites(124), 1u);
  // the marker appears: commands are accepted again
  withFake([](FakePlc& f) { f.marker = true; });
  EXPECT_TRUE(waitFor([&] { return !drv->snapshot().monitor_only; }, 500));
  EXPECT_TRUE(waitFor([&] { return fake.countWrites(122) > 0; }, 500));
}

TEST_F(FakeDriver, StartRefusalReasons) {
  armed();
  withFake([](FakePlc& f) { f.estop = true; });
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().flags.estop; }, 500));
  EXPECT_EQ(drv->startBlocked().code, err::kEstop);
  EXPECT_EQ(drv->servo(true).code, err::kEstop);
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0001, 0);
  EXPECT_FALSE(drv->ctArmReady().ok);
  withFake([](FakePlc& f) {
    f.estop = false;
    f.alarm = 0x9001;
  });
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().alarm_code != 0; }, 500));
  EXPECT_EQ(drv->startBlocked().code, err::kAlarm);
  ASSERT_TRUE(drv->resetAlarm().ok());
  EXPECT_EQ(fake.reg(124) & 0x0008, 0) << "reset is consumed by the ladder";
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0008, 0);
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().alarm_code == 0; }, 500));
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  // armPosition re-sends the gate (the shadow lost Servo ON) in ONE D124 write
  const size_t from = fake.logSize();
  ASSERT_TRUE(drv->armPosition().ok());
  const auto w = writes(124, from);
  ASSERT_EQ(w.size(), 1u);
  EXPECT_EQ(w[0].values[0] & 0x0031, 0x0011);
  EXPECT_EQ(writes(126, from).size(), 1u) << "D126 cleared first";
  // a gate the module does not take: plc_rejected, with the missing bits
  ASSERT_TRUE(drv->servo(false).ok());
  withFake([](FakePlc& f) { f.module_ready = false; });
  const Status st = drv->armPosition();
  EXPECT_EQ(st.code, err::kPlcRejected) << st.message;
  EXPECT_NE(st.message.find("Module Ready"), std::string::npos) << st.message;
}

// ---------------------------------------------------------------- jog
TEST_F(FakeDriver, JogBitsReleaseVerifiedAndFailedReleaseSendsStop) {
  armed();
  ASSERT_TRUE(drv->jogSpeed(150).ok());
  EXPECT_EQ(fake.regDint(112), 100) << "clamped";
  ASSERT_TRUE(drv->jogBit(4, +1, true).ok());  // J5 inverted: model + = wire - (bit 9)
  EXPECT_EQ(fake.reg(126), 1u << 9);
  ASSERT_TRUE(drv->jogBit(0, -1, true).ok());
  EXPECT_EQ(fake.reg(126), (1u << 9) | (1u << 1));
  ASSERT_TRUE(drv->jogBit(4, +1, false).ok());
  EXPECT_EQ(fake.reg(126), 1u << 1);
  EXPECT_EQ(drv->jogBit(6, 1, true).code, err::kBadArgs);
  EXPECT_EQ(drv->jogBit(0, 0, true).code, err::kBadArgs);
  // the release write fails twice: STOP instead
  const int trigs = [&] {
    auto lk = fake.lock();
    return fake.stop_trigs;
  }();
  setFault([](const FakeRequest& rq) { return rq.function == 6 && rq.address == 126 ? Fault::Exception4 : Fault::None; });
  const Status st = drv->jogBit(0, -1, false);
  EXPECT_EQ(st.code, err::kPlcIo) << st.message;
  EXPECT_NE(st.message.find("STOP sent"), std::string::npos) << st.message;
  EXPECT_TRUE(waitFor([&] {
    auto lk = fake.lock();
    return fake.stop_trigs > trigs;
  }, 200));
  setFault({});
}

TEST_F(FakeDriver, HeartbeatWithheldWhileTheMainLoopIsFrozen) {
  armed();
  ASSERT_TRUE(drv->jogBit(0, 1, true).ok());
  const int withheld_before = events.count("hb_withheld");  // a starved test host may have caused one already
  pump->set(false);
  ASSERT_TRUE(waitFor([&] { return events.count("hb_withheld") > withheld_before; }, 1000));
  const int32_t hb = fake.regDint(122);
  sleepMs(200);
  EXPECT_EQ(fake.regDint(122), hb) << "no beat while withheld; events=" << events.count("hb_withheld") << " (before the freeze: "
                                   << withheld_before << ") last: " << events.lastText("hb_withheld");
  EXPECT_FALSE(drv->snapshot().heartbeat_ok);
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().flags.hb_trip; }, 1500));
  EXPECT_EQ(drv->snapshot().d126_shadow, 0);
  pump->set(true);
  EXPECT_TRUE(waitFor([&] { return drv->snapshot().heartbeat_ok; }, 500));
  sleepMs(300);
  EXPECT_EQ(drv->startBlocked().code, err::kWatchdog) << "nothing acknowledges by itself";
}

// ---------------------------------------------------------------- point_move
TEST_F(FakeDriver, PointMoveWritesOneBlockThenTheStartBit) {
  armed();
  const size_t from = fake.logSize();
  const auto seq = drv->pointMove({10, -5, 3, 0, 0, 0}, 150, 0, 50, 0);
  ASSERT_TRUE(seq.ok()) << seq.message();
  const auto blk = writes(100, from);
  ASSERT_EQ(blk.size(), 1u);
  EXPECT_EQ(blk[0].count, 24) << "D100-D123 in ONE write";
  EXPECT_EQ(decDint(blk[0].values[12], blk[0].values[13]), 100) << "speed clamped";
  EXPECT_EQ(decDint(blk[0].values[14], blk[0].values[15]), 1) << "accel clamped";
  EXPECT_EQ(decDint(blk[0].values[20], blk[0].values[21]), seq.value());
  EXPECT_FLOAT_EQ(decFloat32(blk[0].values[2], blk[0].values[3]), 5.0f) << "J2 inverted on the wire";
  const auto start = writes(124, from);
  ASSERT_EQ(start.size(), 1u);
  EXPECT_NE(start[0].values[0] & 0x0002, 0);
  AbortFlag abort;
  const AckResult ack = drv->waitCmdAck(seq.value(), abort);
  EXPECT_EQ(ack.outcome, AckOutcome::Acked);
  EXPECT_FALSE(ack.dropped);
  EXPECT_TRUE(drv->snapshot().goal_model_deg.has_value());
  ASSERT_TRUE(drv->lastTargetDeg().has_value());
  EXPECT_DOUBLE_EQ((*drv->lastTargetDeg())[1], -5.0);
  EXPECT_TRUE(waitFor([&] { return !drv->snapshot().goal_model_deg.has_value(); }, 5000)) << "reached";

  // target check: nothing written
  const size_t from2 = fake.logSize();
  EXPECT_EQ(drv->pointMove({0, 80, 0, 0, 0, 0}).code(), err::kTargetLimit);
  EXPECT_EQ(drv->pointMove({0, 0, std::nan(""), 0, 0, 0}).code(), err::kTargetLimit);
  EXPECT_EQ(writes(100, from2).size(), 0u);
  EXPECT_GE(events.count("target_refused"), 2);
}

TEST_F(FakeDriver, PointMoveWriteFailuresWithdrawTheStart) {
  armed();
  // the target block is refused: plc_io, the Start bit is withdrawn
  setFault([](const FakeRequest& rq) { return rq.function == 16 && rq.address == 100 ? Fault::Exception4 : Fault::None; });
  const auto r = drv->pointMove({1, 0, 0, 0, 0, 0});
  EXPECT_EQ(r.code(), err::kPlcIo) << r.message();
  EXPECT_EQ(fake.reg(124) & 0x0002, 0);
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0002, 0);
  // the Start write is not confirmed: the seq is still returned, the shadow does not keep it
  setFault([](const FakeRequest& rq) { return rq.function == 6 && rq.address == 124 ? Fault::Exception4 : Fault::None; });
  const auto r2 = drv->pointMove({1, 0, 0, 0, 0, 0});
  ASSERT_TRUE(r2.ok()) << r2.message();
  EXPECT_GE(events.count("start_unconfirmed"), 1);
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0002, 0);
  setFault({});
  AbortFlag abort;
  EXPECT_EQ(drv->waitCmdAck(r2.value(), abort, 300).outcome, AckOutcome::Timeout);
}

TEST_F(FakeDriver, AckTimeoutWithdrawsTheQueuedRequest) {
  armed();
  withFake([](FakePlc& f) { f.ack_moves = false; });
  const auto seq = drv->pointMove({3, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq.ok());
  AbortFlag abort;
  const double t0 = steadyNowS();
  const AckResult ack = drv->waitCmdAck(seq.value(), abort, 500);
  EXPECT_EQ(ack.outcome, AckOutcome::Timeout);
  EXPECT_EQ(ack.code, err::kPlcTimeout);
  EXPECT_NEAR(steadyNowS() - t0, 0.5, 0.15);
  EXPECT_EQ(fake.reg(124) & 0x0002, 0) << "the ladder would start it later by itself (P2.5)";
  // abort
  const auto seq2 = drv->pointMove({3, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq2.ok());
  AbortFlag set;
  set.set();
  EXPECT_EQ(drv->waitCmdAck(seq2.value(), set).outcome, AckOutcome::Aborted);
}

TEST_F(FakeDriver, RejectedByGateOrTargetAndStaleCodes) {
  connectReady();  // servo OFF: the gate is closed -> code 8
  AbortFlag abort;
  const auto seq = drv->pointMove({2, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq.ok());
  AckResult ack = drv->waitCmdAck(seq.value(), abort);
  EXPECT_EQ(ack.outcome, AckOutcome::Rejected) << ack.message;
  EXPECT_NE(ack.message.find("Last_Reject 8"), std::string::npos);
  EXPECT_EQ(drv->snapshot().last_reject, 8);
  EXPECT_GE(events.count("move_rejected"), 1);
  // a stale code 8 with the Start bit still SET (request waiting) is not believed
  ASSERT_TRUE(drv->armPosition().ok());
  fake.pokeDint(184, 8);
  withFake([](FakePlc& f) { f.ack_moves = false; });  // the request stays queued with D124.1 = 1
  const auto seq2 = drv->pointMove({2, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq2.ok());
  EXPECT_TRUE(drv->pointMoveRejected().ok()) << "D124.1 still set: an old code is no answer";
  ack = drv->waitCmdAck(seq2.value(), abort, 300);
  EXPECT_EQ(ack.outcome, AckOutcome::Timeout);
  withFake([](FakePlc& f) { f.ack_moves = true; });
  // target the ladder refuses (offset pushes J1 past its wire range) -> code 7
  drv->disconnect();
  PlcConfig c = cfg();
  c.offset_deg[0] = 10.0;
  connectReady(c);
  ASSERT_TRUE(drv->armPosition().ok());
  const auto seq3 = drv->pointMove({180, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq3.ok());
  ack = drv->waitCmdAck(seq3.value(), abort);
  EXPECT_EQ(ack.outcome, AckOutcome::Rejected) << ack.message;
  EXPECT_NE(ack.message.find("Last_Reject 7"), std::string::npos);
}

TEST_F(FakeDriver, AckOfADroppedRequestCarriesTheStopFlags) {
  armed();
  // the E-stop is pressed in the very scan that sees the Start bit: the
  // cancel block acknowledges the request - dropped, never "started"
  setFault([this](const FakeRequest& rq) {
    if (rq.function == 6 && rq.address == 124 && !rq.values.empty() && (rq.values[0] & 0x0002)) fake.estop = true;
    return Fault::None;
  });
  const auto seq = drv->pointMove({5, 0, 0, 0, 0, 0});
  ASSERT_TRUE(seq.ok()) << seq.message();
  AbortFlag abort;
  const AckResult ack = drv->waitCmdAck(seq.value(), abort);
  EXPECT_EQ(ack.outcome, AckOutcome::Acked);
  EXPECT_TRUE(ack.dropped);
  EXPECT_EQ(ack.code, err::kEstop);
  EXPECT_TRUE(ack.flags_at_ack.estop);
  EXPECT_FALSE(drv->snapshot().goal_model_deg.has_value());
}

// ---------------------------------------------------------------- CT engine
TEST_F(FakeDriver, CtPointChecksRejectsAndTimesOut) {
  armed();
  const size_t from = fake.logSize();
  EXPECT_EQ(drv->ctPoint(0, kCont, {0, 0, 0, 0, 0, 0}, kSlow).code, err::kBadArgs);
  EXPECT_EQ(drv->ctPoint(100, kCont, {0, 0, 0, 0, 0, 0}, kSlow).code, err::kBadArgs);
  EXPECT_EQ(drv->ctPoint(3, kCont, {0, 90, 0, 0, 0, 0}, kSlow).code, err::kTargetLimit);
  EXPECT_EQ(drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, {1, 1, std::nan(""), 1, 1, 1}).code, err::kBadArgs);
  EXPECT_EQ(writes(150, from).size(), 0u) << "nothing sent";
  // a ladder rejection
  withFake([](FakePlc& f) { f.ct_force_reject = 3; });
  Status st = drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, kSlow);
  EXPECT_EQ(st.code, err::kPlcRejected);
  EXPECT_NE(st.message.find("Last_Reject 3"), std::string::npos) << st.message;
  // no Ct_Ack: plc_timeout after 1 s
  withFake([](FakePlc& f) { f.ct_ack_suppress = 1; });
  const double t0 = steadyNowS();
  st = drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, kSlow);
  EXPECT_EQ(st.code, err::kPlcTimeout);
  EXPECT_NEAR(steadyNowS() - t0, 1.0, 0.2);
  // the write of D150-D179 fails: no handshake poll
  setFault([](const FakeRequest& rq) { return rq.function == 16 && rq.address == 150 ? Fault::Exception4 : Fault::None; });
  const size_t from2 = fake.logSize();
  st = drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, kSlow);
  EXPECT_EQ(st.code, err::kPlcIo);
  EXPECT_NE(st.message.find("register write failed"), std::string::npos) << st.message;
  size_t polls = 0;
  {
    auto lk = fake.lock();
    for (size_t i = from2; i < fake.log.size(); ++i)
      if (fake.log[i].function == 3 && fake.log[i].address == 180) ++polls;
  }
  EXPECT_EQ(polls, 0u);
  setFault({});
  EXPECT_TRUE(drv->ctPoint(3, kCont, {0, 0, 0, 0, 0, 0}, kSlow).ok());
}

TEST_F(FakeDriver, CtSplitWriteOrderWhenSingleWriteIsOff) {
  PlcConfig c = cfg();
  c.ct_single_write = false;
  connectReady(c);
  ASSERT_TRUE(drv->armPosition().ok());
  const size_t from = fake.logSize();
  ASSERT_TRUE(drv->ctPoint(4, kCont, {1, 0, 0, 0, 0, 0}, kSlow).ok());
  std::vector<std::pair<int, int>> ct;
  {
    auto lk = fake.lock();
    for (size_t i = from; i < fake.log.size(); ++i)
      if (fake.log[i].isWrite() && fake.log[i].address >= 150 && fake.log[i].address < 180)
        ct.emplace_back(fake.log[i].address, fake.log[i].count);
  }
  ASSERT_EQ(ct.size(), 3u);
  EXPECT_EQ(ct[0], std::make_pair(150, 2));
  EXPECT_EQ(ct[1], std::make_pair(154, 26));
  EXPECT_EQ(ct[2], std::make_pair(152, 2)) << "Ct_Seq last, as the reference";
}

TEST_F(FakeDriver, CtArmGateTimeoutAndOwnerRelease) {
  armed();
  ASSERT_TRUE(drv->ctPoint(1, {0, 0, 0, 0, 0, 0}, {1, 0, 0, 0, 0, 0}, kSlow).ok());
  // without CT ownership the gate refuses: code 5
  Status st = drv->ctArm();
  EXPECT_EQ(st.code, err::kPlcRejected) << st.message;
  EXPECT_NE(st.message.find("Last_Reject 5"), std::string::npos);
  ASSERT_TRUE(drv->ctOwner(true).ok());
  EXPECT_TRUE(drv->snapshot().ct_owner);
  // no ack for the arm: STOP is sent
  int trigs = 0;
  withFake([&](FakePlc& f) {
    f.ct_ack_suppress = 1;
    trigs = f.stop_trigs;
  });
  st = drv->ctArm();
  EXPECT_EQ(st.code, err::kPlcTimeout);
  EXPECT_NE(st.message.find("STOP sent"), std::string::npos);
  EXPECT_TRUE(waitFor([&] {
    auto lk = fake.lock();
    return fake.stop_trigs > trigs;
  }, 200));
  // release: slot 2 is cleansed at the actual position (pattern 0) BEFORE D124.6 falls
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  const size_t from = fake.logSize();
  ASSERT_TRUE(drv->ctOwner(false).ok());
  size_t i_slot2 = 0, i_release = 0;
  {
    auto lk = fake.lock();
    for (size_t i = from; i < fake.log.size(); ++i) {
      const auto& r = fake.log[i];
      if (r.function == 16 && r.address == 150 && r.values.size() == 30 && r.values[4] == 2 && r.values[6] == 0)
        i_slot2 = i;
      if (r.function == 6 && r.address == 124 && (r.values[0] & 0x0040) == 0) i_release = i;
    }
  }
  EXPECT_GT(i_slot2, 0u);
  EXPECT_GT(i_release, i_slot2);
  EXPECT_EQ(drv->startBlocked().code, err::kStopping) << "CT release hold (section 23)";
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  EXPECT_TRUE(drv->startBlocked().ok());
  // the public cleanse: slot 2 at the actual position
  EXPECT_TRUE(drv->cleanseSlot2().ok());
}

TEST_F(FakeDriver, CtStreamDoneAndRefusals) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const Joints6 goal{8, 4, -3, 2, 1, -2};
  const auto pts = line(s0, goal, 20);
  const auto times = ctSegTimes(pts, s0, 100.0, drv->servoMaxDps());
  CtStreamHooks hooks;
  int started = 0;
  hooks.on_started = [&] { ++started; };
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.code << " " << r.message;
  EXPECT_EQ(started, 1);
  EXPECT_LT(maxJointDelta(drv->snapshot().actual_model_deg, goal), 0.11);
  ASSERT_TRUE(drv->ctOwner(false).ok());
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());

  const size_t from = fake.logSize();
  EXPECT_EQ(drv->ctStream({}, {}, s0, hooks).outcome, CtStreamOutcome::Refused);
  std::vector<Joints6> many(99, goal);
  EXPECT_EQ(drv->ctStream(many, std::vector<double>(99, 0.1), goal, hooks).code, err::kBadArgs);
  EXPECT_EQ(drv->ctStream(pts, std::vector<double>(5, 0.1), goal, hooks).code, err::kBadArgs);
  auto bad = pts;
  bad[10][1] = 85.0;
  const CtStreamResult rb = drv->ctStream(bad, times, goal, hooks);
  EXPECT_EQ(rb.code, err::kTargetLimit);
  EXPECT_NE(rb.message.find("11/20"), std::string::npos) << rb.message;
  EXPECT_EQ(writes(150, from).size(), 0u) << "every refusal before the first write";
  EXPECT_EQ(started, 1);
}

TEST_F(FakeDriver, CtStreamFailedMidRunLoadStopsTheAxes) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const Joints6 goal{30, 0, 0, 0, 0, 0};
  const auto pts = line(s0, goal, 40);
  const auto times = ctSegTimes(pts, s0, 30.0, drv->servoMaxDps());
  CtStreamHooks hooks;
  hooks.on_started = [&] {
    auto lk = fake.lock();
    fake.ct_force_reject = 4;  // the first drip-fed point is rejected
  };
  int trigs = 0;
  withFake([&](FakePlc& f) { trigs = f.stop_trigs; });
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Stopped) << r.message;
  EXPECT_EQ(r.code, err::kPlcRejected);
  EXPECT_TRUE(waitFor([&] {
    auto lk = fake.lock();
    return fake.stop_trigs > trigs;
  }, 300));
  EXPECT_TRUE(drv->ctDone());
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

TEST_F(FakeDriver, CtStreamLinkLostAfterTheArmIsStoppedPlcLost) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const auto pts = line(s0, {20, 0, 0, 0, 0, 0}, 40);
  const auto times = ctSegTimes(pts, s0, 20.0, drv->servoMaxDps());
  CtStreamHooks hooks;
  hooks.on_started = [&] {
    fake.setAccepting(false);
    fake.closeClients();
  };
  const double t0 = steadyNowS();
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Stopped) << r.message;
  EXPECT_EQ(r.code, err::kPlcLost);
  EXPECT_LT(steadyNowS() - t0, 1.5) << "noticed at once, not at the done-wait deadline";
  // lost BEFORE the arm: Refused, plc_lost
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 1000));
  fake.setAccepting(true);
  ASSERT_TRUE(waitFor([&] { return drv->online(); }, 2000));
  CtStreamHooks h2;
  h2.pause_stall = [&](CtPhase phase, bool) -> double {
    if (phase == CtPhase::PreArm) {
      fake.setAccepting(false);
      fake.closeClients();
      waitFor([&] { return !drv->online(); }, 1000);
    }
    return 0.0;
  };
  // the block of the first part may still flow (nobody could stop it): stop it,
  // and acknowledge a trip of the gap with Reset
  {
    const Status ss = drv->safeStop();
    ASSERT_TRUE(ss.ok()) << ss.code << " " << ss.message << " link=" << linkStateName(drv->linkState());
  }
  (void)drv->ctOwner(false);
  {
    AbortFlag none;
    (void)drv->waitStopped(none);
  }
  if (!drv->startBlocked().ok()) {
    (void)drv->resetAlarm();
    waitFor([&] { return drv->startBlocked().ok(); }, 2000);
  }
  const Joints6 s1 = drv->snapshot().actual_model_deg;
  const auto pts2 = line(s1, {0, 0, 0, 0, 0, 0}, 10);
  const CtStreamResult r2 = drv->ctStream(pts2, ctSegTimes(pts2, s1, 50.0, drv->servoMaxDps()), s1, h2);
  EXPECT_EQ(r2.outcome, CtStreamOutcome::Refused) << r2.code << " " << r2.message;
  EXPECT_EQ(r2.code, err::kPlcLost);
  fake.setAccepting(true);
}

TEST_F(FakeDriver, CtStreamStartLostIsATimeoutAndPauseExtendsTheBudget) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const auto pts = line(s0, {3, 0, 0, 0, 0, 0}, 6);
  const auto times = ctSegTimes(pts, s0, 100.0, drv->servoMaxDps());
  withFake([](FakePlc& f) { f.ct_start_lost = 1; });
  CtStreamHooks hooks;
  CtStreamOptions opt;
  opt.timeout_extra_s = 0.3;
  CtStreamResult r = drv->ctStream(pts, times, s0, hooks, opt);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Timeout) << r.message;
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_NEAR(r.gap_deg, 3.0, 0.01);
  ASSERT_TRUE(drv->ctOwner(false).ok());
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());

  // a local stall before the arm (nothing moves) and its seconds extend nothing
  // but the start; the hook is called on this thread and may call [S] methods
  int calls = 0;
  bool prearm_seen = false;
  hooks.pause_stall = [&](CtPhase phase, bool armed_now) -> double {
    ++calls;
    if (phase == CtPhase::PreArm && !prearm_seen) {
      prearm_seen = true;
      EXPECT_FALSE(armed_now);
      EXPECT_TRUE(drv->readStatus().ok());  // re-entrant [W] call
      sleepMs(400);
      return 0.4;
    }
    return 0.0;
  };
  r = drv->ctStream(pts, times, s0, hooks, opt);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.message;
  EXPECT_TRUE(prearm_seen);
  EXPECT_GT(calls, 3);
  EXPECT_GE(events.count("ct_stream_pause"), 1);
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

TEST_F(FakeDriver, CtRunTrajectoryAndCtStop) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  const Joints6 goal{-5, 3, 0, 0, 2, 0};
  const auto pts = line(s0, goal, 10);
  const auto times = ctSegTimes(pts, s0, 50.0, drv->servoMaxDps());
  AbortFlag abort;
  const auto fin = drv->ctRunTrajectory(pts, times, s0, abort);
  ASSERT_TRUE(fin.ok()) << fin.message();
  EXPECT_DOUBLE_EQ(fin.value()[1], -3.0);
  EXPECT_FALSE(drv->ctDone());
  ASSERT_TRUE(drv->ctStop().ok());
  EXPECT_TRUE(drv->ctDone()) << "ct_stop forgets the target";
  EXPECT_FALSE(drv->snapshot().ct_owner);
  // abort set before the start: nothing is armed
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  int arms = 0;
  withFake([&](FakePlc& f) { arms = f.ct_arms; });
  AbortFlag set;
  set.set();
  const Joints6 s1 = drv->snapshot().actual_model_deg;
  const auto pts2 = line(s1, goal, 5);
  EXPECT_EQ(drv->ctRunTrajectory(pts2, ctSegTimes(pts2, s1, 50.0, drv->servoMaxDps()), s1, set).code(),
            err::kAborted);
  withFake([&](FakePlc& f) { EXPECT_EQ(f.ct_arms, arms); });
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

TEST_F(FakeDriver, ZeroTravelAxesAreShapedFinalTargetUnchanged) {
  armed();
  const Joints6 s0 = drv->snapshot().actual_model_deg;
  // J1 moves, J2 moves then rests (early stop), J3-J6 never move (dither + stop)
  std::vector<Joints6> pts;
  for (int k = 1; k <= 10; ++k) pts.push_back({s0[0] + k, s0[1] + std::min(k, 4), s0[2], s0[3], s0[4], s0[5]});
  const auto times = ctSegTimes(pts, s0, 50.0, drv->servoMaxDps());
  const size_t from = fake.logSize();
  CtStreamHooks hooks;
  const CtStreamResult r = drv->ctStream(pts, times, s0, hooks);
  EXPECT_EQ(r.outcome, CtStreamOutcome::Done) << r.message;
  // inspect what went into slots 1, 2, 4, 10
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
  auto pattern = [&](int slot, int j) { return decDint(slot_ct[slot][6 + 2 * j], slot_ct[slot][7 + 2 * j]); };
  auto target = [&](int slot, int j) {
    return static_cast<double>(decFloat32(slot_target[slot][2 * j], slot_target[slot][2 * j + 1]));
  };
  ASSERT_EQ(slot_ct.size(), 11u);
  EXPECT_EQ(pattern(1, 0), 3);
  EXPECT_EQ(pattern(9, 0), 3);
  EXPECT_EQ(pattern(10, 0), 0);
  EXPECT_EQ(pattern(3, 1), 3);
  EXPECT_EQ(pattern(4, 1), 0) << "J2 stops at its own last moving point";
  EXPECT_EQ(pattern(1, 2), 3) << "J3 dithers out in point 1 ...";
  EXPECT_EQ(pattern(2, 2), 0) << "... and stops back in point 2";
  EXPECT_GT(std::fabs(target(1, 2) - s0[2]), 0.0005);
  EXPECT_LT(std::fabs(target(1, 2) - s0[2]), 0.0105);
  EXPECT_NEAR(target(2, 2), s0[2], 1e-5);
  EXPECT_NEAR(target(10, 0), s0[0] + 10, 1e-4) << "final targets unchanged";
  EXPECT_NEAR(target(11, 0), s0[0] + 10, 1e-4) << "guard";
  EXPECT_TRUE(drv->ctOwner(false).ok());
}

// ---------------------------------------------------------------- pause / io / vars
TEST_F(FakeDriver, PauseResumeShadowsAndJogRefusal) {
  armed();
  const auto seq = drv->pointMove({40, 0, 0, 0, 0, 0}, 20);
  ASSERT_TRUE(seq.ok());
  AbortFlag abort;
  ASSERT_EQ(drv->waitCmdAck(seq.value(), abort).outcome, AckOutcome::Acked);
  ASSERT_TRUE(drv->pauseRequest().ok());
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0080, 0);
  ASSERT_TRUE(waitFor([&] { return drv->pauseState().latched; }, 500));
  EXPECT_EQ(drv->startBlocked().code, err::kPauseLatched);
  ASSERT_TRUE(waitFor([&] { return drv->pauseState().ready; }, 500));
  ASSERT_TRUE(drv->resumeRequest().ok());
  EXPECT_EQ(drv->snapshot().d124_shadow & 0x0180, 0);
  ASSERT_TRUE(waitFor([&] { return !drv->pauseState().latched; }, 500));
  withFake([](FakePlc& f) { EXPECT_EQ(f.restarts, 1); });
  ASSERT_TRUE(drv->safeStop().ok());
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  ASSERT_TRUE(drv->jogBit(0, 1, true).ok());
  EXPECT_EQ(drv->pauseRequest().code, err::kBadState);
  EXPECT_TRUE(drv->jogStop().ok());
}

TEST_F(FakeDriver, DigitalIoVariablesMonitorAndSimulatorCheck) {
  connectReady();
  withFake([](FakePlc& f) { f.inputs = 0x0103; });
  auto io = drv->readIo();
  ASSERT_TRUE(io.ok());
  EXPECT_TRUE(io.value().input(8));
  ASSERT_TRUE(drv->writeOutput(7, true).ok());
  withFake([](FakePlc& f) { EXPECT_EQ(f.coils, 1u << 7); });
  EXPECT_TRUE(drv->io().output(7));
  EXPECT_EQ(drv->writeOutput(16, true).code, err::kBadArgs);
  setFault([](const FakeRequest& rq) { return rq.function == 5 ? Fault::Exception4 : Fault::None; });
  EXPECT_EQ(drv->writeOutput(1, true).code, err::kPlcIo);
  setFault({});
  ASSERT_TRUE(drv->mirrorVariable(15, -32768).ok());
  EXPECT_EQ(fake.reg(1015), 0x8000);
  std::array<int, 16> v{};
  v[0] = -70000;
  v[1] = 12;
  ASSERT_TRUE(drv->mirrorVariables(v).ok());
  EXPECT_EQ(fake.reg(1000), 0x8000);
  EXPECT_EQ(fake.reg(1001), 12);
  const auto sim = drv->isSimulator();
  ASSERT_TRUE(sim.ok());
  EXPECT_TRUE(sim.value());
  withFake([](FakePlc& f) { f.magic = false; });
  const auto real = drv->isSimulator();
  ASSERT_TRUE(real.ok()) << "an exception is an answer: not the simulator";
  EXPECT_FALSE(real.value());
  // monitor: polled only while asked for
  EXPECT_FALSE(drv->monitor().valid);
  ASSERT_TRUE(waitFor([&] { return drv->monitor().valid; }, 1000));
  const IoStats s = drv->stats();
  EXPECT_GT(s.status_period_ms, 5.0);
  EXPECT_LT(s.status_period_ms, 30.0);
  EXPECT_GT(s.transactions, 10u);
  // a listener that calls a blocking method gets `internal`, no deadlock
  std::atomic<int> internal{0};
  drv->setStatusListener([&](const StatusSnapshot&) {
    if (drv->readIo().code() == err::kInternal) ++internal;
  });
  EXPECT_TRUE(waitFor([&] { return internal.load() > 0; }, 500));
  drv->setStatusListener({});
}
