// Final round (2026-11-20), against the in-process fake Modbus server:
//   SAF-3  a PLC that answers Modbus but no longer scans (D220 stands still)
//          is a LOST link with StatusSnapshot::scan_frozen - a STOP is left
//          behind, and the re-connect waits until the scan runs again;
//   SAF-4  the short alive limit also applies while a held jog session is
//          announced with Plc::setHoldJogActive() (a Cartesian hold sets no
//          D126 bit);
//   LAD-2  the stop bookkeeping the BUSY recovery of motion/ needs
//          (stop_count, last_stop_s, last_motion_s).
// The simulator-backed counterparts are in test_driver_sim.cpp.
#include <gtest/gtest.h>

#include <memory>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "test_rig.hpp"

using namespace rmc;
using namespace rmc::plc;
using namespace rmc::test;

namespace {

class FinalRoundDriver : public ::testing::Test {
 protected:
  void SetUp() override {
    drv = std::make_unique<PlcDriver>();
    drv->setEventSink(events.sink());
    pump = std::make_unique<AlivePump>(*drv);
  }
  void TearDown() override {
    if (drv) drv->setStatusListener({});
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
  void connectReady(const PlcConfig& c) {
    const Status st = drv->connect(c);
    ASSERT_TRUE(st.ok()) << st.message;
    ASSERT_TRUE(waitFor([this] { return drv->startBlocked().ok(); }, 3000)) << drv->startBlocked().message;
  }
  void freeze(bool on) {
    auto lk = fake.lock();
    fake.scan_frozen = on;
  }

  FakePlc fake;
  EventLog events;
  std::unique_ptr<PlcDriver> drv;
  std::unique_ptr<AlivePump> pump;
};

}  // namespace

TEST_F(FinalRoundDriver, FrozenScanIsALostLinkUntilTheScanRunsAgain) {
  connectReady(cfg());
  ASSERT_TRUE(drv->armPosition().ok());
  ASSERT_TRUE(drv->jogBit(0, +1, true).ok());
  ASSERT_TRUE(waitFor([&] { return fake.reg(126) != 0; }, 500));
  EXPECT_FALSE(drv->snapshot().scan_frozen);
  EXPECT_EQ(events.count("plc_frozen"), 0) << "a scanning PLC is never called frozen";

  freeze(true);
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 1500))
      << "D220 standing still for scan_frozen_ms must end the link";
  const double took_s = steadyNowS() - t0;
  EXPECT_GT(took_s, 0.25) << "not before scan_frozen_ms (300)";
  EXPECT_LT(took_s, 0.9);
  const StatusSnapshot lost = drv->snapshot();
  EXPECT_TRUE(lost.scan_frozen);
  EXPECT_FALSE(lost.valid);
  EXPECT_EQ(events.count("plc_frozen"), 1) << events.lastText("plc_frozen");
  EXPECT_NE(events.lastText("link_lost").find("scan frozen"), std::string::npos) << events.lastText("link_lost");
  EXPECT_EQ(drv->startBlocked().code, err::kPlcLost) << "every start is refused";
  EXPECT_EQ(drv->jogBit(0, +1, true).code, err::kPlcLost);
  // what the ladder finds in its first scan: the STOP request and no jog bit
  EXPECT_EQ(fake.reg(126), 0) << "D126 := 0 was written";
  EXPECT_NE(fake.reg(124) & 0x0004, 0) << "the STOP pulse D124.2 waits for the first scan";

  // the PLC still answers: the background re-connect must NOT call that "online"
  sleepMs(500);
  EXPECT_EQ(drv->linkState(), LinkState::Lost);
  EXPECT_TRUE(drv->snapshot().scan_frozen);
  EXPECT_EQ(events.count("link_reconnect"), 0);
  EXPECT_EQ(events.count("plc_frozen"), 1) << "reported once, not once per attempt";

  freeze(false);
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Online && drv->snapshot().valid; }, 2000));
  EXPECT_FALSE(drv->snapshot().scan_frozen);
  EXPECT_EQ(events.count("link_reconnect"), 1);
  EXPECT_EQ(fake.reg(126), 0) << "nothing restarts by itself";
  EXPECT_EQ(drv->snapshot().d126_shadow, 0);
}

TEST_F(FinalRoundDriver, FrozenScanCheckCanBeSwitchedOff) {
  PlcConfig c = cfg();
  c.scan_frozen_ms = 0;
  connectReady(c);
  freeze(true);
  sleepMs(700);
  EXPECT_EQ(drv->linkState(), LinkState::Online);
  EXPECT_EQ(events.count("plc_frozen"), 0);
  freeze(false);
}

TEST_F(FinalRoundDriver, OperatorConnectToAFrozenPlcEndsLostToo) {
  connectReady(cfg());  // the registers now hold a live picture (marker, Servo ...)
  drv->disconnect();
  freeze(true);         // ... which a stopped CPU keeps serving
  const Status st = drv->connect(cfg());
  ASSERT_TRUE(st.ok()) << st.message;
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Lost; }, 1500))
      << "a connect to a PLC that does not scan must not stay online";
  EXPECT_TRUE(drv->snapshot().scan_frozen);
  EXPECT_EQ(events.count("plc_frozen"), 1);
  freeze(false);
  ASSERT_TRUE(waitFor([&] { return drv->linkState() == LinkState::Online; }, 2000));
}

TEST_F(FinalRoundDriver, HeldJogSessionUsesTheShortAliveLimit) {
  connectReady(cfg());
  // control: no held session, no D126 bit -> the long limit (1500 ms)
  const int before = events.count("hb_withheld");
  pump->set(false);
  sleepMs(800);
  EXPECT_EQ(events.count("hb_withheld"), before) << "800 ms of main-loop silence is inside the long limit";
  pump->set(true);
  ASSERT_TRUE(waitFor([&] { return drv->snapshot().heartbeat_ok; }, 500));
  sleepMs(100);

  // a Cartesian hold: no D126 bit, announced by the jog controller
  drv->setHoldJogActive(true);
  EXPECT_EQ(fake.reg(126), 0);
  const int before_hold = events.count("hb_withheld");
  pump->set(false);
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return events.count("hb_withheld") > before_hold; }, 1200))
      << "the beat must be withheld after alive_stale_jog_ms (400)";
  const double took_s = steadyNowS() - t0;
  EXPECT_GT(took_s, 0.3);
  EXPECT_LT(took_s, 0.9);
  EXPECT_NE(events.lastText("hb_withheld").find("limit 400"), std::string::npos) << events.lastText("hb_withheld");
  EXPECT_FALSE(drv->snapshot().heartbeat_ok);
  pump->set(true);
  drv->setHoldJogActive(false);
}

TEST_F(FinalRoundDriver, StopBookkeepingForTheBusyRecovery) {
  connectReady(cfg());
  const StatusSnapshot s0 = drv->snapshot();
  EXPECT_GT(s0.last_motion_s, 0.0) << "the first read counts as 'just moved'";
  const uint32_t stops0 = s0.stop_count;  // the connect-time trip acknowledge is a STOP too
  sleepMs(120);
  EXPECT_EQ(drv->snapshot().stop_count, stops0) << "no stop, no count";

  const double before_s = steadyNowS();
  ASSERT_TRUE(drv->safeStop().ok());
  AbortFlag abort;
  ASSERT_TRUE(drv->waitStopped(abort).ok());
  const StatusSnapshot s1 = drv->snapshot();
  EXPECT_GT(s1.stop_count, stops0);
  EXPECT_GE(s1.last_stop_s, before_s);
  EXPECT_LE(s1.last_stop_s, steadyNowS());
  // at rest the motion stamp stays where it was
  sleepMs(150);
  EXPECT_DOUBLE_EQ(drv->snapshot().last_motion_s, s1.last_motion_s);

  // a new connection counts from 0
  drv->disconnect();
  connectReady(cfg());
  EXPECT_LE(drv->snapshot().stop_count, stops0 + 1u);
}
