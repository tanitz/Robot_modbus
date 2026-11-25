// In-process tests: power-up, heartbeat watchdog, servo ON gate, JOG,
// --old-ladder. Scan numbers quoted in the comments are derived from
// plc_v3_4.st (sections 3.5, 6, 8-12, 17, 20).
#include <gtest/gtest.h>

#include "rig.hpp"

using plcsim::PlcConfig;
using plcsim_test::Rig;

namespace {
constexpr uint16_t kBitE = 1u << 14;
}

TEST(PowerUp, WatchdogTrippedStartInhibitMarkerSet) {
  Rig rig;
  rig.heartbeat = false;  // no PC yet
  rig.scan();
  // Scan 1: M_HB_Alive is FALSE -> M_HB_Trig -> trip + stop latch.
  EXPECT_TRUE(rig.st(14)) << "D212.E protocol marker";
  EXPECT_TRUE(rig.st(12)) << "D212.C heartbeat lost";
  EXPECT_TRUE(rig.st(11)) << "D212.B stop latch (power-up trigger)";
  EXPECT_FALSE(rig.st(10)) << "D212.A E-stop";
  EXPECT_FALSE(rig.st(1)) << "servo";
  EXPECT_TRUE(rig.tb(2)) << "M_Start_Inhibit";
  EXPECT_TRUE(rig.tb(4)) << "M_HB_Trip";
  EXPECT_FALSE(rig.tb(3)) << "M_HB_Alive";
  EXPECT_EQ(1, rig.r(9009)) << "one stop trigger at power-up";
  EXPECT_TRUE(rig.saw("hb_trip"));
  EXPECT_TRUE(rig.saw("stop_latch on trig=hb"));

  // Module READY and forced-stop status arrive after the first module cycle.
  rig.scan();
  EXPECT_TRUE(rig.st(0)) << "module ready";
  EXPECT_TRUE(rig.st(2)) << "forced stop released";

  // The latch holds Stop_MinHold_Scans = 10 scans, then releases (at rest).
  rig.scan(8);
  EXPECT_TRUE(rig.st(11));
  rig.scan();
  EXPECT_FALSE(rig.st(11));
  // Without a heartbeat the inhibit and D212.C stay.
  rig.scan(300);
  EXPECT_TRUE(rig.st(12));
  EXPECT_TRUE(rig.tb(2));
  EXPECT_EQ(1, rig.r(9009)) << "a PC that stays away must not re-trigger the latch";
  EXPECT_EQ(rig.r32(112), 10) << "Common_Speed default 10 % is written back to D112";
}

TEST(PowerUp, ScanCounterAndHeartbeatEcho) {
  Rig rig;
  rig.scan(5);
  EXPECT_EQ(5, rig.r32(220));
  EXPECT_EQ(rig.hb, rig.r32(218));
  rig.plc.d().setD32(220, 32000);
  rig.scan();
  EXPECT_EQ(0, rig.r32(220)) << "PLC_Scan_Counter wraps above 32000";
}

TEST(Heartbeat, AliveThenAckByStopReleasesInhibit) {
  Rig rig;
  rig.scan(2);
  EXPECT_TRUE(rig.tb(3)) << "alive after the first changed Heartbeat";
  rig.scan(20);
  // Alive, latch released - but the trip is latched until acknowledged.
  EXPECT_FALSE(rig.st(11));
  EXPECT_TRUE(rig.st(12));
  EXPECT_TRUE(rig.tb(2));

  rig.cmdBit(2, true);  // STOP
  rig.scan();
  EXPECT_FALSE(rig.cmd(2)) << "D124.2 cleared by the PLC";
  EXPECT_FALSE(rig.st(12)) << "trip acknowledged";
  EXPECT_TRUE(rig.st(11)) << "the STOP itself latches";
  EXPECT_TRUE(rig.st(5)) << "D212.5 shows the request for this scan";
  EXPECT_TRUE(rig.tb(2));
  rig.scan(9);
  EXPECT_TRUE(rig.st(11));
  rig.scan();
  EXPECT_FALSE(rig.st(11));
  EXPECT_FALSE(rig.tb(2)) << "inhibit released";
  EXPECT_TRUE(rig.saw("hb_ack"));
}

TEST(Heartbeat, AckByResetAlarmDoesNotLatch) {
  Rig rig;
  rig.scan(20);
  const uint16_t trigs = rig.r(9009);
  rig.cmdBit(3, true);  // Reset Alarm
  rig.scan();
  EXPECT_FALSE(rig.cmd(3));
  EXPECT_FALSE(rig.st(12));
  EXPECT_FALSE(rig.st(11));
  EXPECT_FALSE(rig.tb(2));
  EXPECT_EQ(trigs, rig.r(9009));
}

TEST(Heartbeat, AckIsRefusedWhileStale) {
  Rig rig;
  rig.heartbeat = false;
  rig.scan(20);
  rig.cmdBit(2, true);
  rig.scan(15);
  EXPECT_TRUE(rig.st(12));
  EXPECT_TRUE(rig.tb(4)) << "trip must stay: heartbeat is not back";
}

TEST(Heartbeat, StaleLimitIs126ScansThenTripOnTheNext) {
  Rig rig;
  rig.bringUp();
  rig.heartbeat = false;
  // Last change was the previous scan. HB_Stale_Count exceeds 125 on the
  // 126th stale scan (section 20, end of scan); section 3.5 turns that into
  // the trip one scan later.
  rig.scan(125);
  EXPECT_TRUE(rig.tb(3));
  rig.scan();
  EXPECT_FALSE(rig.tb(3)) << "M_HB_Alive falls on stale scan 126";
  EXPECT_FALSE(rig.st(12)) << "section 17 ran before section 20";
  rig.scan();
  EXPECT_TRUE(rig.st(12));
  EXPECT_TRUE(rig.st(11));
  EXPECT_TRUE(rig.tb(4));
  EXPECT_TRUE(rig.st(1)) << "servo stays ON on a heartbeat trip";
}

TEST(Servo, OnGateSequence) {
  Rig rig;
  rig.scan(3);
  // Servo ON is not a motion start: allowed while the heartbeat trip is pending.
  rig.cmdBit(0, true);
  rig.scan();
  EXPECT_TRUE(rig.st(1));
  EXPECT_TRUE(rig.cmd(0));
  rig.scan();
  EXPECT_TRUE(rig.tb(13)) << "module servo really on";
  EXPECT_TRUE(rig.saw("servo on"));

  // PC request removed: immediate servo OFF.
  rig.cmdBit(0, false);
  rig.scan();
  EXPECT_FALSE(rig.st(1));
  rig.scan();
  EXPECT_FALSE(rig.tb(13));

  // E-stop pressed: request cleared every scan, no servo.
  rig.w(9100, 1);
  rig.cmdBit(0, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_FALSE(rig.st(1));
  EXPECT_TRUE(rig.st(10));
  rig.w(9100, 0);
  rig.scan(20);
  EXPECT_FALSE(rig.st(1)) << "nothing restarts when X0 returns";

  // Alarm present: request cleared, no servo.
  rig.w32(9101, 77);
  rig.scan(2);
  EXPECT_EQ(77, rig.r32(214));
  rig.cmdBit(0, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_FALSE(rig.st(1));
  rig.cmdBit(3, true);  // reset
  rig.scan(2);
  EXPECT_EQ(0, rig.r32(214));
  rig.cmdBit(0, true);
  rig.scan(2);
  EXPECT_TRUE(rig.st(1));
}

TEST(Servo, StatusBitsManualAndReady) {
  Rig rig;
  rig.bringUp();
  const uint16_t d212 = rig.r(212);
  EXPECT_EQ(0x400F, d212) << "ready | servo | forced stop released | manual | marker";
  EXPECT_EQ(0, rig.r(213));
}

TEST(Jog, StartRunStop) {
  Rig rig;
  rig.bringUp();
  rig.w32(112, 50);  // 50 % = 16.67 deg/s
  rig.w(126, 0x0001);  // J1+
  rig.scan(2);
  EXPECT_TRUE(rig.st(7)) << "D212.7 JOG active";
  EXPECT_EQ(0x01, rig.busy());
  rig.scan(100);
  const float p1 = rig.actual(0);
  EXPECT_GT(p1, 3.0f);
  EXPECT_EQ(1000000, rig.plc.module().g32(plcsim::bm::feedrate(0))) << "cruise at 50 % of 2,000,000";
  for (int n = 1; n < 6; ++n) EXPECT_FLOAT_EQ(0.0f, rig.actual(n));

  rig.w(126, 0);
  rig.scan();
  EXPECT_FALSE(rig.st(7));
  ASSERT_TRUE(rig.until([&] { return rig.atRest() && rig.busy() == 0; }, 200));
  const float p2 = rig.actual(0);
  EXPECT_GT(p2, p1) << "decelerates, does not stop dead";
  rig.scan(50);
  EXPECT_FLOAT_EQ(p2, rig.actual(0));

  // Reverse direction on another axis.
  rig.w(126, 0x0008);  // J2-
  rig.scan(60);
  EXPECT_LT(rig.actual(1), -0.5f);
  rig.w(126, 0);
  ASSERT_TRUE(rig.until([&] { return rig.atRest() && rig.busy() == 0; }, 200));
}

TEST(Jog, SameAxisInterlockClearsBoth) {
  Rig rig;
  rig.bringUp();
  rig.w(126, 0x0003 | 0x0010);  // J1+ and J1- together, J3+
  rig.scan(30);
  EXPECT_EQ(0x0010, rig.r(126)) << "section 10 clears the J1 pair in D126";
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_GT(rig.actual(2), 0.0f);
}

TEST(Jog, RefusedDuringStartInhibit) {
  Rig rig;
  rig.scan(20);
  rig.cmdBit(4, true);
  rig.cmdBit(0, true);
  rig.scan(3);
  ASSERT_TRUE(rig.st(1));
  ASSERT_TRUE(rig.tb(2)) << "heartbeat trip not acknowledged";
  rig.w(126, 0x0001);
  rig.scan();
  EXPECT_EQ(0, rig.r(126)) << "D126 is zeroed while starts are inhibited";
  EXPECT_FALSE(rig.st(7));
  rig.scan(50);
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
}

TEST(Jog, RefusedWithoutManualModeOrServo) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(4, false);
  rig.w(126, 0x0001);
  rig.scan(20);
  EXPECT_EQ(0, rig.r(126));
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  rig.cmdBit(4, true);
  rig.cmdBit(0, false);
  rig.scan();
  rig.w(126, 0x0001);
  rig.scan(20);
  EXPECT_EQ(0, rig.r(126));
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
}

TEST(Jog, StopsAtTheStrokeLimit) {
  PlcConfig cfg;
  cfg.start_deg = {{0, 76.5, 0, 0, 0, 0}};
  Rig rig(cfg);
  rig.bringUp();
  rig.w32(112, 100);
  rig.w(126, 0x0004);  // J2+ towards +77
  rig.scan(200);
  EXPECT_FLOAT_EQ(77.0f, rig.actual(1));
  EXPECT_EQ(0, rig.busy());
  EXPECT_TRUE(rig.saw("stroke_limit axis=2"));
}

TEST(OldLadder, NeverSetsTheProtocolMarker) {
  PlcConfig cfg;
  cfg.old_ladder = true;
  Rig rig(cfg);
  rig.scan();
  EXPECT_EQ(0, rig.r(212) & kBitE);
  rig.bringUp();
  EXPECT_EQ(0, rig.r(212) & kBitE);
  rig.pointMove(Rig::j(5), 100);
  for (int i = 0; i < 300; ++i) {
    rig.scan();
    ASSERT_EQ(0, rig.r(212) & kBitE) << "scan " << i;
  }
  EXPECT_NEAR(5.0f, rig.actual(0), 1e-4f);
  rig.w(9100, 1);
  rig.scan(30);
  EXPECT_EQ(0, rig.r(212) & kBitE);
}

// Integrator I1: section 17 sets D212.D (bit 13) while any axis is BUSY
// (M_Any_Busy of section 3.5, the same scan), for JOG and for a point_move.
TEST(StatusWord, AnyBusyBitFollowsTheModuleBusyBits) {
  Rig rig;
  rig.bringUp();
  EXPECT_FALSE(rig.st(13)) << "at rest after the bring-up";
  rig.w32(112, 50);
  rig.w(126, 0x0001);  // J1+
  rig.scan(3);
  ASSERT_NE(0, rig.busy());
  EXPECT_TRUE(rig.st(13)) << "D212.D while the JOG axis is BUSY";
  rig.w(126, 0);
  // Every scan: the bit is "any of the six BUSY bits" as section 3.5 of THIS
  // scan read them - i.e. before this scan's module cycle, which is the mask
  // D9004 showed after the previous scan.
  for (int i = 0; i < 300; ++i) {
    const uint16_t busy_seen_by_the_ladder = rig.busy();
    rig.scan();
    ASSERT_EQ(busy_seen_by_the_ladder != 0, rig.st(13)) << "scan " << i;
  }
  EXPECT_EQ(0, rig.busy());
  EXPECT_FALSE(rig.st(13));

  rig.pointMove(Rig::j(3), 100);
  bool seen = false;
  for (int i = 0; i < 1000 && !(seen && rig.busy() == 0 && rig.atRest() && !rig.st(13)); ++i) {
    const uint16_t busy_seen_by_the_ladder = rig.busy();
    rig.scan();
    ASSERT_EQ(busy_seen_by_the_ladder != 0, rig.st(13)) << "scan " << i;
    seen = seen || rig.st(13);
  }
  EXPECT_TRUE(seen) << "D212.D seen during the point_move";
  EXPECT_FALSE(rig.st(13));
}

TEST(OldLadder, NeverSetsTheAnyBusyBit) {
  PlcConfig cfg;
  cfg.old_ladder = true;
  Rig rig(cfg);
  rig.bringUp();
  rig.w(126, 0x0001);
  rig.scan(5);
  ASSERT_NE(0, rig.busy());
  EXPECT_FALSE(rig.st(13)) << "a pre-v3.4 ladder has no D212.D";
}
