// Regression tests of the independent review (one per defect found), plus
// the server edge cases the review checked and found in order: writes and
// reads at the block edges, malformed frames, a client that leaves in the
// middle of a frame.
#include <gtest/gtest.h>

#include <signal.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "modbus.hpp"
#include "options.hpp"
#include "proc.hpp"
#include "rig.hpp"

using plcsim::Plc;
using plcsim_test::HeartbeatPump;
using plcsim_test::Mb;
using plcsim_test::nowMs;
using plcsim_test::Rig;
using plcsim_test::SimProcess;
using plcsim_test::sleepMs;
namespace bm = plcsim::bm;

namespace {

using Pdu = std::vector<uint8_t>;

Pdu req(Plc& plc, const Pdu& pdu) { return plcsim::handlePdu(plc, pdu.data(), pdu.size()); }
Pdu readHolding(int addr, int qty) {
  return {0x03, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr), static_cast<uint8_t>(qty >> 8),
          static_cast<uint8_t>(qty)};
}
Pdu writeMulti(int addr, const std::vector<uint16_t>& values) {
  Pdu p{0x10, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr), static_cast<uint8_t>(values.size() >> 8),
        static_cast<uint8_t>(values.size()), static_cast<uint8_t>(values.size() * 2)};
  for (uint16_t v : values) {
    p.push_back(static_cast<uint8_t>(v >> 8));
    p.push_back(static_cast<uint8_t>(v));
  }
  return p;
}
Pdu exc(uint8_t fc, uint8_t code) { return {static_cast<uint8_t>(fc | 0x80), code}; }

bool parse(std::vector<std::string> args, plcsim::Options& opt) {
  std::vector<char*> argv;
  std::string exe = "robot_mitsu_plcsim";
  argv.push_back(&exe[0]);
  for (std::string& a : args) argv.push_back(&a[0]);
  std::string error;
  return plcsim::parseOptions(static_cast<int>(argv.size()), argv.data(), opt, error);
}

}  // namespace

// ---------------------------------------------------------------------------
// Ladder
// ---------------------------------------------------------------------------

// Section 19: PLC_Scan_Counter (D220-D221) is an ordinary device, a client
// can write it. "PLC_Scan_Counter + 1" at 7FFFFFFFH was a signed overflow in
// the simulator (undefined behaviour); the CPU's DINT addition wraps.
TEST(ReviewLadder, ScanCounterAdditionWrapsLikeADint) {
  Rig rig;
  rig.scan(2);
  rig.w32(220, std::numeric_limits<int32_t>::max());
  rig.scan();
  EXPECT_EQ(std::numeric_limits<int32_t>::min(), rig.r32(220));
  rig.scan();
  EXPECT_EQ(std::numeric_limits<int32_t>::min() + 1, rig.r32(220));
  // The ladder's own wrap is untouched.
  rig.w32(220, 32000);
  rig.scan();
  EXPECT_EQ(0, rig.r32(220));
  rig.w32(220, 31999);
  rig.scan();
  EXPECT_EQ(32000, rig.r32(220));
}

// ---------------------------------------------------------------------------
// Module
// ---------------------------------------------------------------------------

// [Md.22] feedrate is a DINT. With a large Max_Speed_Reg and the speed hook
// far above 100 % the axis speed exceeds it; the value used to wrap (negative
// or even 0 while the axis moves - "feedrate = 0" is the ladder's "at rest").
TEST(ReviewModule, FeedrateSaturatesInsteadOfWrapping) {
  plcsim::PlcConfig cfg;
  cfg.module.accel_deg_s2 = 100000.0;
  Rig rig(cfg);
  rig.bringUp();
  EXPECT_EQ("OK", rig.plc.command("pos 0,0,0,-361,0,0"));
  rig.w32(132, 2147483600);  // Max_Speed_Reg: 100 % = 35791 deg/s = the largest DINT feedrate
  rig.w32(112, 100);
  EXPECT_EQ("OK", rig.plc.command("speed 632"));  // speed x 6.32, ramps x 40: 16000 deg/s per cycle
  rig.scan(2);
  rig.w(126, 0x0040);  // J4+ over the whole stroke, 722 deg
  int32_t top = 0;
  int moving = 0;
  int beyond = 0;
  for (int i = 0; i < 200; ++i) {
    rig.scan();
    const double vel = rig.plc.module().axis(3).vel_dps;
    const int32_t fr = rig.plc.module().g32(bm::feedrate(3));
    if (vel != 0.0) {
      ++moving;
      EXPECT_GT(fr, 0) << "cycle " << i << " speed " << vel;
      if (vel * 60000.0 > 2147483647.0) {
        ++beyond;
        EXPECT_EQ(2147483647, fr) << "cycle " << i << " speed " << vel;
      }
    } else {
      EXPECT_EQ(0, fr);
    }
    top = std::max(top, fr);
  }
  EXPECT_GT(moving, 3);
  EXPECT_GT(beyond, 0) << "the test did not reach a speed beyond the DINT range";
  EXPECT_EQ(2147483647, top);
  EXPECT_NEAR(361.0, rig.plc.module().axis(3).pos_deg, 1e-9) << "ended on the stroke limit";
}

// ---------------------------------------------------------------------------
// stdin commands and options
// ---------------------------------------------------------------------------

// `get <address> <count>`: address + count overflowed a long for a huge
// count, passed the range check and read far outside the device memory.
TEST(ReviewHooks, GetWithAHugeCountIsRefused) {
  Plc plc;
  plc.scan();
  EXPECT_EQ("ERR illegal address", plc.command("get 1 9223372036854775807"));
  EXPECT_EQ("ERR illegal address", plc.command("get 9199 9223372036854775807"));
  EXPECT_EQ("ERR illegal address", plc.command("get 9199 2"));
  EXPECT_EQ("ERR illegal address", plc.command("get 9200 1"));
  EXPECT_EQ("ERR illegal address", plc.command("get 0 9201"));
  EXPECT_EQ("ERR illegal address", plc.command("get -1 1"));
  EXPECT_EQ("ERR illegal address", plc.command("get 0 0"));
  EXPECT_EQ("OK 0", plc.command("get 9199 1"));
  EXPECT_EQ("OK 21321 1", plc.command("get 9000 2"));
}

// An integer option beyond the int range wrapped into a "valid" value:
// --port 4294968798 was accepted as port 1502.
TEST(ReviewOptions, IntegerOptionsBeyondIntAreUsageErrors) {
  plcsim::Options opt;
  EXPECT_FALSE(parse({"--port", "4294968798"}, opt));
  EXPECT_FALSE(parse({"--unit", "4294967297"}, opt));
  EXPECT_FALSE(parse({"--state-ms", "4294967396"}, opt));
  EXPECT_FALSE(parse({"--port", "-4294965794"}, opt));
  EXPECT_FALSE(parse({"--port", "99999999999999999999999999"}, opt));
  plcsim::Options ok;
  EXPECT_TRUE(parse({"--port", "65535", "--unit", "255", "--state-ms", "2147483647"}, ok));
  EXPECT_EQ(65535, ok.port);
  EXPECT_EQ(255, ok.unit_id);
  EXPECT_EQ(2147483647, ok.state_ms);
}

// A stdin "line" without an end was collected for ever.
TEST(ReviewProcess, EndlessStdinLineIsDiscarded) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  sim.send(std::string(70000, 'x'));
  EXPECT_TRUE(sim.waitLine("ERR line too long"));
  sim.send("\n");  // ends what was left of the garbage
  EXPECT_TRUE(sim.waitLine("ERR unknown command"));
  EXPECT_EQ("OK 21321", sim.command("get 9000"));
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
  sim.drain();
  EXPECT_EQ("PLCSIM EXIT", sim.lines.back());
}

// ---------------------------------------------------------------------------
// Shutdown
// ---------------------------------------------------------------------------

// The output thread blocks in write() when nobody reads stdout. The exit
// path joined it without a bound: SIGTERM (and `quit`) never ended the
// process once the pipe was full.
TEST(ReviewProcess, SigtermEndsTheProcessWhenStdoutIsNotRead) {
  SimProcess sim({"--port", "0", "--time-scale", "50"});
  ASSERT_TRUE(sim.waitReady());
  {
    Mb mb(sim.port);
    // Far more event lines than the pipe (64 KiB) holds; nothing is read.
    const double give_up = nowMs() + 20000;
    int toggles = 0;
    while (mb.r(9009) < 4000 && nowMs() < give_up) {
      ASSERT_TRUE(mb.w(9100, static_cast<uint16_t>(toggles & 1 ? 0 : 1)));
      ++toggles;
    }
    ASSERT_GE(mb.r(9009), 4000) << "could not produce enough events";
    sim.signal(SIGTERM);
    // The server closes the connection, the process ends within the drain bound.
    Pdu none;
    EXPECT_EQ(0, mb.readResponse(none, 3000));
  }
  EXPECT_EQ(0, sim.wait(6000)) << "the process hangs behind its stdout";
}

// The usual case keeps its last line, also with events still queued.
TEST(ReviewProcess, ExitLineIsStillTheLastLineAfterManyEvents) {
  SimProcess sim({"--port", "0", "--time-scale", "20"});
  ASSERT_TRUE(sim.waitReady());
  {
    Mb mb(sim.port);
    for (int i = 0; i < 200; ++i) ASSERT_TRUE(mb.w(9100, static_cast<uint16_t>(i & 1 ? 0 : 1)));
  }
  sim.signal(SIGTERM);
  // Reading while it exits: the reader is slow, not absent.
  std::string line;
  while (sim.readLine(line, 3000)) {
  }
  EXPECT_EQ(0, sim.wait());
  ASSERT_FALSE(sim.lines.empty());
  EXPECT_EQ("PLCSIM EXIT", sim.lines.back());
  long long last_t = -1;
  for (const std::string& l : sim.lines) {
    long long t = -1;
    if (std::sscanf(l.c_str(), "EVT %lld", &t) == 1) {
      EXPECT_GE(t, last_t) << l;
      last_t = t;
    }
  }
}

// ---------------------------------------------------------------------------
// Time scaling
// ---------------------------------------------------------------------------

// After a host stall the scan thread catches up with scans run back to back.
// The catch-up was bounded in time only (250 ms): at --time-scale 3 that is
// up to 187 scans in which no heartbeat write of the PC can fall at its real
// rate - more than HB_Stale_Limit (125). A stall of the simulator alone
// tripped the watchdog of a PC that never stopped beating.
TEST(ReviewTimeScale, HostStallDoesNotTripTheHeartbeatWatchdog) {
  SimProcess sim({"--port", "0", "--time-scale", "3"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port, 10);
  Mb mb(sim.port);
  ASSERT_TRUE(mb.connected());
  ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(9003) & 0x0008) != 0; })) << "heartbeat not alive";
  ASSERT_TRUE(mb.w(124, 0x0004));  // STOP acknowledges the power-up trip
  ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x1C00) == 0; })) << "D212=" << mb.r(212);
  const uint16_t trigs = mb.r(9009);
  for (int round = 0; round < 6; ++round) {
    sim.signal(SIGSTOP);
    sleepMs(180);  // below the 250 ms after which nothing is caught up at all
    sim.signal(SIGCONT);
    sleepMs(120);
    ASSERT_EQ(0, mb.r(9003) & 0x0010) << "round " << round << ": heartbeat trip after a stall of the simulator";
  }
  EXPECT_EQ(0, mb.r(212) & 0x1000);
  EXPECT_EQ(trigs, mb.r(9009)) << "no stop trigger";
}

// ---------------------------------------------------------------------------
// Modbus server: block edges, malformed frames, a client that leaves mid-frame
// (checked by the review; no defect found - pinned here)
// ---------------------------------------------------------------------------

TEST(ReviewModbus, WritesAcrossABlockEdgeStoreNothing) {
  Plc plc;
  plc.scan();
  // D8999 | D9000 (read-only mirror)
  EXPECT_EQ(exc(0x10, 2), req(plc, writeMulti(8998, {11, 12, 13})));
  EXPECT_EQ(0, plc.d().w[8998]);
  EXPECT_EQ(0, plc.d().w[8999]);
  EXPECT_EQ(0x5349, plc.d().w[9000]);
  // read-only D9099 | hook D9100
  EXPECT_EQ(exc(0x10, 2), req(plc, writeMulti(9099, {1, 1})));
  EXPECT_EQ(0, plc.d().w[9100]) << "the E-stop hook was not written";
  // hook D9126 | D9127: no teleport, no half write
  EXPECT_EQ(exc(0x10, 2), req(plc, writeMulti(9125, {0x4000, 1, 1})));
  EXPECT_EQ(0, plc.d().w[9125]);
  EXPECT_EQ(0, plc.d().w[9126]);
  // A refused write that names the action registers does nothing.
  EXPECT_EQ(exc(0x10, 2), req(plc, writeMulti(9112, std::vector<uint16_t>(16, 1))));
  EXPECT_FALSE(plc.takeDisconnectRequest());
  EXPECT_EQ(1u, plc.cycles()) << "no reboot scan";
  // The largest writes that are legal at the edges.
  EXPECT_EQ(5u, req(plc, writeMulti(8877, std::vector<uint16_t>(123, 5))).size());
  EXPECT_EQ(5, plc.d().w[8999]);
  EXPECT_EQ(5u, req(plc, writeMulti(9100, {0, 0, 0, 0})).size());
}

TEST(ReviewModbus, ReadsAcrossTheBlockEdges) {
  Plc plc;
  plc.scan();
  plc.d().w[8999] = 0x1234;
  // D8999 | D9000: one read may span the PLC devices and the test registers.
  EXPECT_EQ((Pdu{0x03, 0x04, 0x12, 0x34, 0x53, 0x49}), req(plc, readHolding(8999, 2)));
  // The last registers.
  EXPECT_EQ(2u + 250u, req(plc, readHolding(9075, 125)).size());
  EXPECT_EQ(exc(0x03, 2), req(plc, readHolding(9076, 125)));
  EXPECT_EQ(exc(0x03, 2), req(plc, readHolding(9199, 2)));
  EXPECT_EQ(4u, req(plc, readHolding(9199, 1)).size());
  // Coils / inputs: the last bit and one beyond.
  EXPECT_EQ(3u, req(plc, Pdu{0x01, 0x00, 0x0F, 0x00, 0x01}).size());
  EXPECT_EQ(exc(0x01, 2), req(plc, Pdu{0x01, 0x00, 0x0F, 0x00, 0x02}));
  EXPECT_EQ(exc(0x02, 2), req(plc, Pdu{0x02, 0xFF, 0xFF, 0x00, 0x02}));
  EXPECT_EQ(exc(0x0F, 2), req(plc, Pdu{0x0F, 0x00, 0x0F, 0x00, 0x02, 0x01, 0x03}));
  EXPECT_EQ(0, plc.y());
}

TEST(ReviewModbus, EveryTruncatedOrOverlongRequestIsAnException) {
  Plc plc;
  plc.scan();
  const std::vector<Pdu> good = {
      {0x01, 0x00, 0x00, 0x00, 0x01}, {0x02, 0x00, 0x00, 0x00, 0x01}, {0x03, 0x00, 0x64, 0x00, 0x02},
      {0x05, 0x00, 0x01, 0xFF, 0x00}, {0x06, 0x03, 0xE8, 0x00, 0x07}, {0x0F, 0x00, 0x00, 0x00, 0x08, 0x01, 0xFF},
      writeMulti(1001, {1, 2, 3})};
  for (const Pdu& g : good) {
    for (size_t n = 1; n < g.size(); ++n) {  // every proper prefix
      const Pdu r = plcsim::handlePdu(plc, g.data(), n);
      ASSERT_EQ(2u, r.size()) << "fc " << static_cast<int>(g[0]) << " len " << n;
      EXPECT_EQ(g[0] | 0x80, r[0]);
      EXPECT_EQ(3, r[1]);
    }
    Pdu longer = g;
    longer.push_back(0);
    EXPECT_EQ(exc(g[0], 3), req(plc, longer)) << "fc " << static_cast<int>(g[0]);
  }
  EXPECT_EQ(0, plc.y()) << "nothing was written";
  EXPECT_EQ(0, plc.d().w[1000]);
  EXPECT_EQ(0, plc.d().w[1001]);
  EXPECT_EQ((Pdu{0x80, 0x01}), plcsim::handlePdu(plc, nullptr, 0));
}

TEST(ReviewServer, MalformedFramesAndAClientThatLeavesMidFrame) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb probe(sim.port);
  ASSERT_EQ(0x5349, probe.r(9000));
  Pdu none;
  {
    // Half an MBAP header, then gone.
    Mb a(sim.port);
    ASSERT_TRUE(a.sendRaw({0x00, 0x01, 0x00}));
  }
  {
    // A complete header that announces 12 bytes, 3 of them sent, then gone.
    Mb b(sim.port);
    ASSERT_TRUE(b.sendRaw({0x00, 0x02, 0x00, 0x00, 0x00, 0x0C, 0x01, 0x10, 0x03}));
  }
  {
    // A write whose data never comes: nothing is stored, the others are served.
    Mb c(sim.port);
    ASSERT_TRUE(c.sendRaw({0x00, 0x03, 0x00, 0x00, 0x00, 0x0B, 0x01, 0x10, 0x03, 0xE8, 0x00, 0x02, 0x04, 0x11}));
    EXPECT_EQ(-1, c.readResponse(none, 150)) << "no answer to half a request";
    EXPECT_EQ(0, probe.r(1000));
    EXPECT_EQ(0x5349, probe.r(9000));
  }
  {
    // Length field 1 (no PDU) and 255 (beyond a Modbus frame): the connection is closed.
    Mb d(sim.port);
    ASSERT_TRUE(d.sendRaw({0x00, 0x04, 0x00, 0x00, 0x00, 0x01, 0x01}));
    EXPECT_EQ(0, d.readResponse(none, 2000));
    Mb e(sim.port);
    ASSERT_TRUE(e.sendRaw({0x00, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x01, 0x03}));
    EXPECT_EQ(0, e.readResponse(none, 2000));
  }
  {
    // The longest frame (length 254 = unit + 253 PDU bytes) is read whole and
    // answered (here: an exception, the byte count does not fit a FC16).
    Mb f(sim.port);
    std::vector<uint8_t> big{0x00, 0x06, 0x00, 0x00, 0x00, 0xFE, 0x01};
    big.resize(7 + 253, 0x10);
    ASSERT_TRUE(f.sendRaw(big));
    ASSERT_EQ(1, f.readResponse(none, 2000));
    EXPECT_EQ((Pdu{0x90, 0x03}), none);
    EXPECT_EQ(0x5349, f.r(9000)) << "in step for the next request";
  }
  // Every one of them is gone again; the server never stopped.
  ASSERT_TRUE(Mb::waitFor([&] { return probe.r(9022) == 1; })) << "clients=" << probe.r(9022);
  EXPECT_EQ(0, probe.r(1000));
  EXPECT_EQ(0, probe.r(1001));
  const int32_t s0 = probe.r32(220);
  ASSERT_TRUE(Mb::waitFor([&] { return probe.r32(220) != s0; }));
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
}

// Many clients coming and going while the simulator is told to stop: no
// hang, exit code 0 (run under TSan / ASan by the review).
TEST(ReviewServer, ShutdownWithClientsConnectingAndInTheMiddleOfRequests) {
  for (int round = 0; round < 3; ++round) {
    SimProcess sim({"--port", "0", "--time-scale", "20"});
    ASSERT_TRUE(sim.waitReady());
    std::atomic<bool> stop{false};
    std::vector<std::thread> clients;
    for (int k = 0; k < 6; ++k) {
      clients.emplace_back([&, k] {
        while (!stop.load()) {
          Mb mb(sim.port);
          if (!mb.connected()) break;
          for (int i = 0; i < 20 + k && !stop.load(); ++i) {
            if (!mb.write(1000 + 40 * k, std::vector<uint16_t>(30, static_cast<uint16_t>(i)))) break;
            std::vector<uint16_t> v;
            if (!mb.read(200, 22, v)) break;
          }
          if (k == 0) mb.sendRaw({0x00, 0x01, 0x00, 0x00});  // leaves in the middle of a header
        }
      });
    }
    Mb slow(sim.port);
    ASSERT_TRUE(slow.w(9111, 300));  // every answer is 300 ms late from now on
    sleepMs(50);
    if (round == 0) {
      sim.signal(SIGTERM);
    } else if (round == 1) {
      sim.signal(SIGINT);
    } else {
      sim.send("quit\n");
    }
    EXPECT_EQ(0, sim.wait(5000)) << "round " << round;
    stop.store(true);
    for (std::thread& t : clients) t.join();
    sim.drain();
    ASSERT_FALSE(sim.lines.empty());
    EXPECT_EQ("PLCSIM EXIT", sim.lines.back()) << "round " << round;
  }
}

// D9022 / "client ... n=": the count was read outside the PLC lock and stored
// inside it, so clients leaving at the same moment could store their counts
// in the wrong order - D9022 then stayed too high until the next connect.
// (Found by reading; the window is a few instructions wide and this test did
// not hit it in the old code. It pins the property, it does not prove the fix.)
TEST(ReviewServer, ClientCountIsRightAfterClientsLeaveTogether) {
  SimProcess sim({"--port", "0", "--quiet"});
  ASSERT_TRUE(sim.waitReady());
  Mb probe(sim.port);
  ASSERT_EQ(0x5349, probe.r(9000));
  const int kGroup = 40;
  for (int round = 0; round < 15; ++round) {
    {
      std::vector<std::unique_ptr<Mb>> group;
      for (int k = 0; k < kGroup; ++k) {
        group.push_back(std::make_unique<Mb>(sim.port));
        ASSERT_EQ(0x5349, group.back()->r(9000));
      }
      ASSERT_TRUE(Mb::waitFor([&] { return probe.r(9022) == kGroup + 1; }, 2000)) << "round " << round;
      for (auto& m : group) ::shutdown(m->fd(), SHUT_RDWR);  // all of them at once
    }
    // Every client thread has reported once it is gone; the last report must be the truth.
    sleepMs(20);
    ASSERT_TRUE(Mb::waitFor([&] { return probe.r(9022) == 1; }, 500))
        << "round " << round << ": D9022=" << probe.r(9022) << " with one client connected";
  }
}
