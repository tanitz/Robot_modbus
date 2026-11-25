// In-process tests of the contract additions of README "Test registers" /
// "Power cycle": `reboot` + D9113, the teleport registers D9114-D9126, and
// D9000 answering from the first scan on (also --old-ladder, also frozen).
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include "rig.hpp"

using plcsim::AxState;
using plcsim::Plc;
using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

namespace {

constexpr int32_t kV20 = 1200000;  // 20 deg/s

bool contains(const std::string& s, const std::string& what) { return s.find(what) != std::string::npos; }

/// The state JSON without the two clocks at its front ("t_ms", "scan").
std::string jsonBody(const Plc& plc) {
  const std::string j = plc.stateJson();
  const size_t p = j.find("\"clients\"");
  return p == std::string::npos ? j : j.substr(p);
}

/// D9114-D9125 (+ optionally D9126) as one write, like one FC16.
int writeTeleport(Rig& rig, const Joints& t, bool trigger) {
  uint16_t regs[13];
  for (int n = 0; n < 6; ++n) {
    uint32_t u;
    std::memcpy(&u, &t[static_cast<size_t>(n)], sizeof(u));
    regs[2 * n] = static_cast<uint16_t>(u & 0xFFFF);
    regs[2 * n + 1] = static_cast<uint16_t>(u >> 16);
  }
  regs[12] = 1;
  return rig.plc.writeHolding(9114, trigger ? 13 : 12, regs);
}

void startCtBlock(Rig& rig) {
  rig.cmdBit(6, true);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10, -10), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(20, -20), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(3, Rig::j(30, -30), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
}

}  // namespace

// ---------------------------------------------------------------------------
// D9000
// ---------------------------------------------------------------------------

TEST(Magic, AnswersBeforeTheFirstScanWithOldLadderAndWhileFrozen) {
  {
    Plc plc;  // not one scan yet
    uint16_t v = 0;
    ASSERT_EQ(0, plc.readHolding(9000, 1, &v));
    EXPECT_EQ(0x5349, v);
  }
  {
    PlcConfig cfg;
    cfg.old_ladder = true;
    Rig rig(cfg);
    EXPECT_EQ(0x5349, rig.r(9000));
    rig.scan(5);
    EXPECT_EQ(0x5349, rig.r(9000));
    EXPECT_FALSE(rig.st(14)) << "--old-ladder: no marker, but the magic is there";
  }
  {
    // Frozen before the ladder ever ran: D212 stays 0, D9000 answers.
    Rig rig;
    rig.w(9106, 1);
    rig.scan(5);
    EXPECT_EQ(0, rig.r(212));
    EXPECT_EQ(0, rig.r32(220));
    EXPECT_EQ(0x5349, rig.r(9000));
    EXPECT_EQ(4000, rig.r(9002));
    rig.w(9106, 0);
    rig.scan();
    EXPECT_TRUE(rig.st(14));
    EXPECT_EQ(0x5349, rig.r(9000));
  }
}

// ---------------------------------------------------------------------------
// Power cycle
// ---------------------------------------------------------------------------

TEST(Reboot, LeavesExactlyWhatAFreshStartAtTheSamePositionShows) {
  Rig rig;
  rig.bringUp();
  // Leave traces everywhere a power cycle must wipe.
  rig.pointMove(Rig::j(12, -7, 3, 0, 0, 0), 100);
  ASSERT_TRUE(rig.motionDone());
  rig.w(1000, 0x1234);  // a program variable
  rig.w(8999, 0xFFFF);  // the last plain register
  rig.w(50, 77);
  bool on = true;
  ASSERT_EQ(0, rig.plc.writeCoils(3, 1, &on));
  ASSERT_EQ(0, rig.plc.writeCoils(15, 1, &on));
  startCtBlock(rig);
  rig.scan(60);
  ASSERT_NE(0, rig.busy());
  rig.cmdBit(7, true);  // pause it
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 200));
  ASSERT_GT(rig.r(9007), 0);
  ASSERT_GT(rig.r(9008), 0);
  ASSERT_GT(rig.r(9009), 0);

  const size_t log_before = rig.log.size();
  const uint64_t cycles_before = rig.plc.cycles();
  ASSERT_EQ("OK", rig.plc.command("reboot"));
  for (std::string& e : rig.plc.takeEvents()) rig.log.push_back(std::move(e));
  EXPECT_TRUE(rig.plc.takeDisconnectRequest()) << "every client connection is to be closed";
  EXPECT_FALSE(rig.plc.takeDisconnectRequest());
  EXPECT_EQ(cycles_before + 1, rig.plc.cycles()) << "the restarted ladder's first scan ran";

  // The event log: reboot first, then the first scan's own events.
  const int i_reboot = rig.eventIndex("reboot", static_cast<int>(log_before));
  ASSERT_GE(i_reboot, 0);
  EXPECT_NE(std::string::npos, rig.log[static_cast<size_t>(i_reboot)].find("EVT "));
  EXPECT_GT(rig.eventIndex("stop_latch on trig=hb", i_reboot), i_reboot);
  EXPECT_GT(rig.eventIndex("hb_trip", i_reboot), i_reboot);

  // A second PLC that was just switched on with the axes at the same place.
  PlcConfig cfg;
  for (int n = 0; n < 6; ++n) cfg.start_deg[static_cast<size_t>(n)] = rig.plc.module().axis(n).pos_deg;
  Plc fresh(cfg);
  fresh.scan();

  int diff_d = 0;
  for (int a = 0; a < 9000; ++a) {
    if (rig.plc.d().w[static_cast<size_t>(a)] != fresh.d().w[static_cast<size_t>(a)]) {
      if (++diff_d < 10) ADD_FAILURE() << "D" << a << " = " << rig.plc.d().w[static_cast<size_t>(a)] << ", fresh " << fresh.d().w[static_cast<size_t>(a)];
    }
  }
  EXPECT_EQ(0, diff_d);
  int diff_g = 0;
  for (int a = 0; a < 32768; ++a) {
    if (rig.plc.module().g(a) != fresh.module().g(a)) {
      if (++diff_g < 10) ADD_FAILURE() << "U1\\G" << a << " = " << rig.plc.module().g(a) << ", fresh " << fresh.module().g(a);
    }
  }
  EXPECT_EQ(0, diff_g);
  EXPECT_EQ(fresh.x(), rig.plc.x());
  EXPECT_EQ(0, rig.plc.y()) << "coils Y0-Y15 off";
  EXPECT_EQ(jsonBody(fresh), jsonBody(rig.plc));
  for (int a : {9003, 9004, 9005, 9006, 9007, 9008, 9009, 9023}) {
    EXPECT_EQ(fresh.d().w[static_cast<size_t>(a)], rig.r(a)) << "D" << a;
  }

  // Spelled out (README "Power cycle").
  EXPECT_EQ(0, rig.r(124));
  EXPECT_EQ(0, rig.r(126));
  EXPECT_EQ(0, rig.r32(120));
  EXPECT_EQ(0, rig.r32(216));
  EXPECT_EQ(0, rig.r32(152));
  EXPECT_EQ(0, rig.r32(180));
  EXPECT_EQ(0, rig.r32(184));
  EXPECT_EQ(0, rig.r(1000));
  EXPECT_EQ(0, rig.r(8999));
  EXPECT_TRUE(rig.st(14)) << "the marker is there for the first read after the re-connect";
  EXPECT_TRUE(rig.st(12)) << "heartbeat trip, as on a fresh start";
  EXPECT_TRUE(rig.tb(4));
  EXPECT_FALSE(rig.st(8)) << "no pause latch";
  EXPECT_FALSE(rig.st(9));
  EXPECT_FALSE(rig.st(1)) << "servo off";
  EXPECT_FALSE(rig.tb(13));
  EXPECT_FALSE(rig.tb(7)) << "M_Pause_Allow";
  EXPECT_EQ(0, rig.busy());
  EXPECT_EQ(0, rig.r(9007));
  EXPECT_EQ(0, rig.r(9008));
  EXPECT_EQ(0, rig.r(9023));
  EXPECT_EQ(1, rig.r(9009)) << "restarted at 0; the power-up heartbeat trigger is the 1 (as on every fresh start)";
  EXPECT_EQ(1, rig.r32(220)) << "PLC_Scan_Counter";
  for (int a = 6000; a < 12000; ++a) ASSERT_EQ(0, rig.plc.module().g(a)) << "positioning data must be empty, U1\\G" << a;
}

TEST(Reboot, StopsMovingAxesWhereTheyAreAndKeepsThePositions) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60, -30), 100);
  rig.scan(120);
  ASSERT_EQ(0x03, rig.busy());
  const double p0 = rig.plc.module().axis(0).pos_deg;
  const double p1 = rig.plc.module().axis(1).pos_deg;
  ASSERT_GT(p0, 5.0);
  ASSERT_NE(0.0, rig.plc.module().axis(0).vel_dps);
  rig.w(9113, 1);
  for (int n = 0; n < 6; ++n) {
    EXPECT_EQ(AxState::Idle, rig.plc.module().axis(n).st);
    EXPECT_EQ(0.0, rig.plc.module().axis(n).vel_dps);
    EXPECT_EQ(0, rig.plc.module().g32(bm::feedrate(n)));
  }
  EXPECT_DOUBLE_EQ(p0, rig.plc.module().axis(0).pos_deg) << "absolute encoders: the position survives";
  EXPECT_DOUBLE_EQ(p1, rig.plc.module().axis(1).pos_deg);
  EXPECT_FLOAT_EQ(static_cast<float>(p0), rig.actual(0)) << "D200 is valid at once";
  EXPECT_FLOAT_EQ(static_cast<float>(p0), rig.rreal(9010));
  rig.scan(300);
  EXPECT_DOUBLE_EQ(p0, rig.plc.module().axis(0).pos_deg) << "nothing goes on by itself";
  EXPECT_EQ(0, rig.busy());
}

TEST(Reboot, PausedMoveIsForgottenAndResumeDoesNothing) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(60);
  rig.cmdBit(7, true);
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 200));
  ASSERT_EQ(AxState::Stopped, rig.plc.module().axis(0).st);
  ASSERT_EQ("OK", rig.plc.command("reboot"));
  const double p = rig.plc.module().axis(0).pos_deg;
  ASSERT_NO_FATAL_FAILURE(rig.bringUp());
  rig.cmdBit(8, true);  // Resume
  rig.scan(5);
  EXPECT_FALSE(rig.cmd(8)) << "consumed: no pause latched";
  EXPECT_EQ(0, rig.r(9023)) << "no [Cd.6] written";
  // Even a restart command written straight into the module moves nothing.
  for (int n = 0; n < 6; ++n) rig.plc.module().setG(bm::restart(n), 1);
  rig.scan(100);
  EXPECT_DOUBLE_EQ(p, rig.plc.module().axis(0).pos_deg);
  EXPECT_EQ(0, rig.busy());
}

// What the core needs the hook for: after the power cycle the watchdog trip
// is latched and stays latched while the heartbeat runs - it takes a STOP or
// a Reset to acknowledge it - and the sequence counters start at 0 again.
TEST(Reboot, TripStaysLatchedUntilAcknowledgedAndTheSequencesStartAgain) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(3), 100);
  ASSERT_TRUE(rig.motionDone());
  ASSERT_EQ(rig.cmd_seq, rig.cmdAck());
  rig.w(9113, 1);
  // As on every fresh start of this ladder: the stale heartbeat of scan 1
  // triggers the stop latch, which holds for its minimum time.
  EXPECT_TRUE(rig.st(11));
  int latch_scans = 1;  // the first scan ran inside the reboot
  while (rig.st(11) && latch_scans < 100) {
    rig.scan();
    if (rig.st(11)) ++latch_scans;
  }
  EXPECT_EQ(10, latch_scans) << "D212.B for the first ten scans, then off";
  rig.scan(300);  // the heartbeat is beating all the time
  EXPECT_TRUE(rig.tb(3)) << "heartbeat alive";
  EXPECT_TRUE(rig.st(12)) << "... but the trip is not acknowledged by itself";
  EXPECT_TRUE(rig.tb(2)) << "start inhibit";
  EXPECT_FALSE(rig.st(11)) << "the power-up stop latch itself has released";
  EXPECT_EQ(0, rig.r32(216));

  // A PC that kept its old shadows: the level bits are gone, and an old
  // Cmd_Seq is simply acknowledged by the cancel block (nothing starts).
  EXPECT_EQ(0, rig.r(124)) << "servo / manual requests were wiped";
  rig.w32(120, rig.cmd_seq);
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(0, rig.r(9007));

  ASSERT_NO_FATAL_FAILURE(rig.bringUp());
  rig.pointMove(Rig::j(-4), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(-4.0f, rig.actual(0), 1e-4f);
  EXPECT_EQ(1, rig.r(9007)) << "counts from 0 again";
}

TEST(Reboot, KeepsTheHooksTheEstopAndTheXInputs) {
  Rig rig;
  rig.bringUp();
  rig.w(9100, 1);            // E-stop
  rig.w32(9101, 4660);       // injected alarm
  rig.w(9103, 1);            // sticky
  rig.w(9104, 3);            // drop counters
  rig.w(9105, 4);
  rig.w(9107, 0x8004);       // X2, X15
  rig.w(9108, 5);
  rig.w(9109, 6);
  rig.w(9110, 250);          // speed scale
  rig.w(9111, 7);            // response delay
  ASSERT_EQ(0, writeTeleport(rig, Rig::j(1, 2, 3, 4, 5, 6), false));
  rig.scan(3);
  ASSERT_EQ(4660, rig.r32(214));
  ASSERT_TRUE(rig.st(10));

  rig.w(9113, 1);
  EXPECT_EQ(0, rig.r(9113)) << "reads back 0 after it";
  EXPECT_EQ(1, rig.r(9100));
  EXPECT_EQ(4660, rig.r32(9101));
  EXPECT_EQ(1, rig.r(9103));
  EXPECT_EQ(3, rig.r(9104));
  EXPECT_EQ(4, rig.r(9105));
  EXPECT_EQ(0x8004, rig.r(9107));
  EXPECT_EQ(5, rig.r(9108));
  EXPECT_EQ(6, rig.r(9109));
  EXPECT_EQ(250, rig.r(9110));
  EXPECT_EQ(7, rig.plc.responseDelayMs());
  EXPECT_FLOAT_EQ(6.0f, rig.rreal(9124));
  EXPECT_EQ(0x8004, rig.plc.x()) << "X0 OFF (E-stop pressed), X2 and X15 ON";
  EXPECT_TRUE(rig.st(10)) << "E-stop is still pressed";
  rig.scan(2);
  EXPECT_EQ(4660, rig.r32(214)) << "the injected alarm is there again after the reboot";
  // Sticky: a reset does not clear it, exactly as before the power cycle.
  rig.cmdBit(3, true);
  rig.scan(3);
  EXPECT_EQ(4660, rig.r32(214));
  // The stdin E-stop flag survives as well.
  rig.w(9100, 0);
  ASSERT_EQ("OK", rig.plc.command("estop on"));
  ASSERT_EQ("OK", rig.plc.command("reboot"));
  EXPECT_TRUE(rig.st(10));
  ASSERT_EQ("OK", rig.plc.command("estop off"));
  rig.scan();
  EXPECT_FALSE(rig.st(10));
}

TEST(Reboot, WhileFrozenTheLadderStaysStoppedAndTheMagicAnswers) {
  Rig rig;
  rig.bringUp();
  rig.w(9106, 1);
  rig.scan(3);
  ASSERT_EQ("OK", rig.plc.command("reboot"));
  EXPECT_EQ(1, rig.r(9106)) << "the freeze hook is kept";
  EXPECT_EQ(0x5349, rig.r(9000));
  EXPECT_EQ(0, rig.r(212)) << "the frozen ladder has not scanned yet";
  EXPECT_EQ(0, rig.r32(220));
  rig.scan(10);
  EXPECT_EQ(0, rig.r(212));
  EXPECT_EQ(0x5349, rig.r(9000));
  rig.w(9106, 0);
  rig.scan();
  EXPECT_TRUE(rig.st(14));
  EXPECT_TRUE(rig.st(12));
  EXPECT_EQ(1, rig.r32(220));
}

// The ST header declares PLC_Scan_Counter VAR_GLOBAL_RETAIN: on the real
// PLC D220 may go on counting over a power cycle. The README clears
// D0-D8999 (the default); the other reading can be selected.
TEST(Reboot, ScanCounterIsClearedUnlessTheRetainReadingIsSelected) {
  for (const bool retain : {false, true}) {
    PlcConfig cfg;
    cfg.retain_scan_counter = retain;
    Rig rig(cfg);
    rig.bringUp();
    rig.scan(100);
    const int32_t before = rig.r32(220);
    ASSERT_GT(before, 100);
    rig.w(9113, 1);
    EXPECT_EQ(retain ? before + 1 : 1, rig.r32(220)) << "retain=" << retain;
    EXPECT_EQ(0, rig.r32(216)) << "everything else is cleared in both readings";
    EXPECT_EQ(0, rig.r32(218));
    rig.scan(5);
    EXPECT_EQ(retain ? before + 6 : 6, rig.r32(220));
  }
}

TEST(Reboot, RegisterAndCommandForms) {
  Rig rig;
  rig.bringUp();
  rig.w(9113, 0);  // writing 0 does nothing
  EXPECT_FALSE(rig.plc.takeDisconnectRequest());
  EXPECT_TRUE(rig.st(1));
  // One write that sets hooks AND reboots: the hooks written with it are kept.
  uint16_t regs[14] = {0};
  regs[10] = 300;  // D9110
  regs[13] = 1;    // D9113
  ASSERT_EQ(0, rig.plc.writeHolding(9100, 14, regs));
  EXPECT_TRUE(rig.plc.takeDisconnectRequest());
  EXPECT_EQ(300, rig.r(9110));
  EXPECT_EQ(0, rig.r(9113));
  EXPECT_FALSE(rig.st(1));
  EXPECT_TRUE(contains(rig.plc.command("reboot now"), "ERR"));
  EXPECT_FALSE(rig.plc.takeDisconnectRequest());
  // Through the Modbus `set` of stdin as well.
  ASSERT_NO_FATAL_FAILURE(rig.bringUp());
  EXPECT_EQ("OK", rig.plc.command("set 9113 1"));
  EXPECT_TRUE(rig.plc.takeDisconnectRequest());
  EXPECT_FALSE(rig.st(1));
}

// ---------------------------------------------------------------------------
// Teleport registers
// ---------------------------------------------------------------------------

TEST(Teleport, OneWriteOfTargetsAndTriggerMovesTheAxes) {
  Rig rig;
  rig.bringUp();
  const Joints t = Rig::j(10.5f, -20.25f, 30, -40, 50, -60);
  ASSERT_EQ(0, writeTeleport(rig, t, true));
  EXPECT_EQ(0, rig.r(9126)) << "0 = applied";
  for (int n = 0; n < 6; ++n) {
    EXPECT_DOUBLE_EQ(static_cast<double>(t[static_cast<size_t>(n)]), rig.plc.module().axis(n).pos_deg);
    EXPECT_FLOAT_EQ(t[static_cast<size_t>(n)], rig.rreal(9010 + 2 * n)) << "the mirror follows at once";
    EXPECT_FLOAT_EQ(t[static_cast<size_t>(n)], rig.rreal(9114 + 2 * n)) << "plain storage";
  }
  rig.scan();
  for (int n = 0; n < 6; ++n) EXPECT_FLOAT_EQ(t[static_cast<size_t>(n)], rig.actual(n));
  EXPECT_EQ(0, rig.busy());
  EXPECT_TRUE(rig.st(1)) << "the servo stays on, nothing is stopped";

  // Targets first, the trigger in a write of its own; the stored targets
  // stay and can be triggered again.
  ASSERT_EQ(0, writeTeleport(rig, Rig::j(1, 2, 3, 4, 5, 6), false));
  EXPECT_FLOAT_EQ(10.5f, rig.rreal(9010)) << "plain storage until D9126 is written";
  rig.w(9126, 1);
  EXPECT_EQ(0, rig.r(9126));
  EXPECT_DOUBLE_EQ(4.0, rig.plc.module().axis(3).pos_deg);
  ASSERT_EQ("OK", rig.plc.command("pos 0,0,0,0,0,0"));
  rig.w(9126, 1);
  EXPECT_DOUBLE_EQ(6.0, rig.plc.module().axis(5).pos_deg);

  // A move from the teleported position works.
  rig.pointMove(Rig::j(2, 2, 3, 4, 5, 6), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(2.0f, rig.actual(0), 1e-4f);
}

TEST(Teleport, RefusedWhileAnAxisMovesReadsBack2) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(60);
  const double p = rig.plc.module().axis(0).pos_deg;
  ASSERT_EQ(0, writeTeleport(rig, Rig::j(0, 0, 0, 0, 0, 9), true)) << "the write itself is accepted";
  EXPECT_EQ(2, rig.r(9126)) << "2 = refused";
  EXPECT_DOUBLE_EQ(p, rig.plc.module().axis(0).pos_deg);
  EXPECT_DOUBLE_EQ(0.0, rig.plc.module().axis(5).pos_deg) << "no axis is moved, not even one at rest";
  rig.scan(5);
  EXPECT_EQ(2, rig.r(9126)) << "the result stays until it is overwritten";
  rig.w(9126, 0);
  EXPECT_EQ(0, rig.r(9126));
  ASSERT_TRUE(rig.motionDone());
  rig.w(9126, 1);
  EXPECT_EQ(0, rig.r(9126));
  EXPECT_DOUBLE_EQ(9.0, rig.plc.module().axis(5).pos_deg);
}

TEST(Teleport, RefusedForATargetThatIsNotAFiniteNumber) {
  Rig rig;
  rig.bringUp();
  ASSERT_EQ("OK", rig.plc.command("pos 1,1,1,1,1,1"));
  for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity(), 1.0e30f, -3.0e9f}) {
    ASSERT_EQ(0, writeTeleport(rig, Rig::j(5, 5, bad, 5, 5, 5), true));
    EXPECT_EQ(2, rig.r(9126)) << bad;
    for (int n = 0; n < 6; ++n) EXPECT_DOUBLE_EQ(1.0, rig.plc.module().axis(n).pos_deg) << bad;
  }
  // The stdin form refuses the same values.
  EXPECT_EQ("ERR position out of range", rig.plc.command("pos 1,2,3,4,5,1e30"));
  EXPECT_TRUE(contains(rig.plc.command("pos 1,2,3,4,5,nan"), "ERR"));
  EXPECT_TRUE(contains(rig.plc.command("pos 1,2,3,4,5,inf"), "ERR"));
  for (int n = 0; n < 6; ++n) EXPECT_DOUBLE_EQ(1.0, rig.plc.module().axis(n).pos_deg);
  rig.scan(3);
  for (int n = 0; n < 6; ++n) EXPECT_FLOAT_EQ(1.0f, rig.actual(n));
}

TEST(Teleport, WorksWhileFrozenAndDiscardsAPausedMove) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(100);
  rig.cmdBit(7, true);
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 200));
  ASSERT_EQ(AxState::Stopped, rig.plc.module().axis(0).st);
  rig.w(9106, 1);  // freeze
  rig.scan(2);
  ASSERT_EQ(0, writeTeleport(rig, Rig::j(-5), true));
  EXPECT_EQ(0, rig.r(9126)) << "applied between two scans, also while the ladder is frozen";
  EXPECT_FLOAT_EQ(-5.0f, rig.rreal(9010));
  EXPECT_NE(-5.0f, rig.actual(0)) << "D200 is the frozen ladder's last value";
  rig.w(9106, 0);
  rig.scan();
  EXPECT_FLOAT_EQ(-5.0f, rig.actual(0));
  // Like `pos`: the restartable "Stopped" state is gone. The ladder's pause
  // latch is still there; its Resume writes [Cd.6] and nothing moves.
  EXPECT_EQ(AxState::Idle, rig.plc.module().axis(0).st);
  rig.cmdBit(8, true);
  rig.scan(100);
  EXPECT_FLOAT_EQ(-5.0f, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
}
