// Socket-level tests: the real executable on --port 0, driven through
// Modbus TCP, stdin / stdout, signals and files (README contract).
#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "proc.hpp"

using plcsim_test::HeartbeatPump;
using plcsim_test::Mb;
using plcsim_test::nowMs;
using plcsim_test::SimProcess;
using plcsim_test::sleepMs;

namespace {

using Pdu = std::vector<uint8_t>;

/// Scratch files go to $TMPDIR, else next to the test's executable (the
/// build directory) - never into the source tree.
std::string tmpPath(const std::string& name) {
  const char* dir = std::getenv("TMPDIR");
  std::string base = (dir != nullptr && *dir != '\0') ? dir : "";
  if (base.empty()) {
    base = PLCSIM_EXECUTABLE;
    const size_t slash = base.rfind('/');
    base = (slash == std::string::npos) ? "." : base.substr(0, slash);
  }
  return base + "/plcsim_test_" + std::to_string(::getpid()) + "_" + name;
}

std::string readFile(const std::string& path) {
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

/// The PC side over Modbus: D124 is written from a shadow of the level bits
/// (servo 0, manual 4, CT owner 6); pulse bits are OR-ed in for one write.
struct Pc {
  Mb mb;
  uint16_t level{0};
  int32_t cmd_seq{100};
  int32_t ct_seq{700};

  explicit Pc(int port) : mb(port) {}
  bool st(int bit) { return ((mb.r(212) >> bit) & 1u) != 0; }
  bool tb(int bit) { return ((mb.r(9003) >> bit) & 1u) != 0; }
  void setLevel(int bit, bool on) {
    level = static_cast<uint16_t>(on ? (level | (1u << bit)) : (level & ~(1u << bit)));
    ASSERT_TRUE(mb.w(124, level));
  }
  /// Write a request bit and wait until the PLC has consumed (cleared) it.
  void pulse(int bit) {
    ASSERT_TRUE(mb.w(124, static_cast<uint16_t>(level | (1u << bit))));
    ASSERT_TRUE(Mb::waitFor([&] { return ((mb.r(124) >> bit) & 1u) == 0; })) << "D124." << bit << " not consumed";
  }
  void bringUp() {
    ASSERT_TRUE(mb.connected());
    ASSERT_TRUE(Mb::waitFor([&] { return tb(3); })) << "heartbeat not alive";
    pulse(2);
    ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x1C00) == 0; })) << "D212=" << mb.r(212);
    setLevel(4, true);
    setLevel(0, true);
    ASSERT_TRUE(Mb::waitFor([&] { return st(1) && !tb(2); })) << "D212=" << mb.r(212);
  }
  void pointMove(const std::vector<float>& target, int speed_pct) {
    ASSERT_TRUE(mb.wreals(100, target));
    ASSERT_TRUE(mb.w32(112, speed_pct));
    ASSERT_TRUE(mb.w32(120, ++cmd_seq));
    ASSERT_TRUE(mb.w(124, static_cast<uint16_t>(level | 0x0002)));
  }
  /// One CT command in ONE FC16 (D150-D179); waits for Ct_Ack.
  bool ct(int32_t cmd, int32_t slot, int32_t pattern, int32_t speed) {
    std::vector<uint16_t> regs(30, 0);
    auto put = [&regs](int idx, int32_t v) {
      regs[static_cast<size_t>(idx)] = static_cast<uint16_t>(static_cast<uint32_t>(v) & 0xFFFF);
      regs[static_cast<size_t>(idx + 1)] = static_cast<uint16_t>(static_cast<uint32_t>(v) >> 16);
    };
    put(0, cmd);
    put(2, ++ct_seq);
    put(4, slot);
    for (int n = 0; n < 6; ++n) {
      put(6 + 2 * n, pattern);
      put(18 + 2 * n, speed);
    }
    if (!mb.write(150, regs)) return false;
    return Mb::waitFor([&] { return mb.r32(180) == ct_seq; }, 2000);
  }
};

}  // namespace

// ---------------------------------------------------------------------------
// Process life cycle and stdout protocol
// ---------------------------------------------------------------------------

TEST(Process, ReadyLineQuitAndExitLine) {
  SimProcess sim({"--port", "0", "--scan-ms", "2", "--unit", "3"});
  ASSERT_TRUE(sim.waitReady());
  char expect[128];
  std::snprintf(expect, sizeof(expect), "PLCSIM READY bind=127.0.0.1 port=%d unit=3 scan_ms=2", sim.port);
  EXPECT_EQ(expect, sim.ready_line);
  EXPECT_EQ(sim.ready_line, sim.lines.front()) << "READY is the first line";
  EXPECT_EQ("OK 21321 1 2000", sim.command("get 9000 3"));
  EXPECT_EQ("ERR unknown command: frobnicate", sim.command("frobnicate"));
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
  sim.drain();
  EXPECT_EQ("PLCSIM EXIT", sim.lines.back());
}

TEST(Process, SigtermAndSigintExitCleanly) {
  for (int sig : {SIGTERM, SIGINT}) {
    SimProcess sim({"--port", "0", "--no-stdin"});
    ASSERT_TRUE(sim.waitReady());
    Mb mb(sim.port);
    ASSERT_EQ(0x5349, mb.r(9000));
    sim.signal(sig);
    EXPECT_EQ(0, sim.wait()) << "signal " << sig;
    sim.drain();
    EXPECT_EQ("PLCSIM EXIT", sim.lines.back());
  }
}

TEST(Process, EndOfFileOnStdinDoesNotStopIt) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  sim.closeStdin();
  sleepMs(300);
  EXPECT_EQ(-1, sim.wait(100)) << "still running";
  Mb mb(sim.port);
  EXPECT_EQ(0x5349, mb.r(9000));
  sim.signal(SIGTERM);
  EXPECT_EQ(0, sim.wait());
}

TEST(Process, NoStdinIgnoresCommands) {
  SimProcess sim({"--port", "0", "--no-stdin"});
  ASSERT_TRUE(sim.waitReady());
  sim.send("quit\n");
  EXPECT_EQ(-1, sim.wait(300));
  Mb mb(sim.port);
  EXPECT_EQ(0x5349, mb.r(9000));
}

TEST(Process, ExitCodes) {
  {
    SimProcess sim({"--bogus"});
    EXPECT_EQ(2, sim.wait()) << "usage error";
  }
  {
    SimProcess sim({"--port", "0", "--bind", "not-an-address"});
    EXPECT_EQ(2, sim.wait());
  }
  {
    SimProcess first({"--port", "0"});
    ASSERT_TRUE(first.waitReady());
    SimProcess second({"--port", std::to_string(first.port)});
    EXPECT_EQ(1, second.wait()) << "cannot listen";
    second.drain();
    EXPECT_FALSE(second.hasLine("PLCSIM READY"));
  }
  {
    SimProcess sim({"--version"});
    EXPECT_EQ(0, sim.wait());
    sim.drain();
    ASSERT_FALSE(sim.lines.empty());
    EXPECT_EQ(0u, sim.lines.front().find("robot_mitsu_plcsim 0.1.0"));
  }
  {
    SimProcess sim({"--help"});
    EXPECT_EQ(0, sim.wait());
  }
}

TEST(Process, QuietPrintsNoEventLines) {
  SimProcess sim({"--port", "0", "--quiet", "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  {
    Mb mb(sim.port);
    ASSERT_TRUE(mb.w(9100, 1));
    ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x0400) != 0; }));
  }
  EXPECT_EQ("OK", sim.command("estop off"));
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
  sim.drain();
  for (const std::string& l : sim.lines) EXPECT_NE(0u, l.find("EVT")) << l;
  EXPECT_EQ("PLCSIM EXIT", sim.lines.back());
}

TEST(Process, EventLinesAreWrittenForInternalEvents) {
  SimProcess sim({"--port", "0", "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  EXPECT_TRUE(sim.waitLine("stop_latch on trig=hb"));
  EXPECT_TRUE(sim.waitLine("hb_trip"));
  EXPECT_TRUE(sim.waitLine("stop_latch off"));
  EXPECT_EQ("OK", sim.command("estop on"));
  std::string line;
  ASSERT_TRUE(sim.waitLine("stop_latch on trig=estop", 5000, &line));
  // "EVT <ms since start> <name> key=value ..."
  unsigned long ms = 0;
  char name[32] = {0};
  ASSERT_EQ(2, std::sscanf(line.c_str(), "EVT %lu %31s", &ms, name)) << line;
  EXPECT_STREQ("stop_latch", name);
  EXPECT_GT(ms, 40u);
  {
    Mb a(sim.port);
    ASSERT_EQ(0x5349, a.r(9000));
    EXPECT_TRUE(sim.waitLine("client connect n=1"));
    Mb b(sim.port);
    ASSERT_EQ(0x5349, b.r(9000));
    EXPECT_TRUE(sim.waitLine("client connect n=2"));
    EXPECT_EQ(2, a.r(9022));
  }
  EXPECT_TRUE(sim.waitLine("client disconnect n=0"));
}

// ---------------------------------------------------------------------------
// Modbus TCP server
// ---------------------------------------------------------------------------

TEST(Server, FunctionCodesAndExceptionsOverTcp) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  ASSERT_TRUE(mb.connected());
  // FC06 / FC16 / FC03 on D
  EXPECT_EQ((Pdu{0x06, 0x03, 0xE8, 0xAB, 0xCD}), mb.request({0x06, 0x03, 0xE8, 0xAB, 0xCD}));
  ASSERT_TRUE(mb.write(1001, {1, 2, 3}));
  std::vector<uint16_t> v;
  ASSERT_TRUE(mb.read(1000, 4, v));
  EXPECT_EQ((std::vector<uint16_t>{0xABCD, 1, 2, 3}), v);
  // FC05 / FC15 / FC01 on Y, FC02 on X
  EXPECT_EQ((Pdu{0x05, 0x00, 0x02, 0xFF, 0x00}), mb.request({0x05, 0x00, 0x02, 0xFF, 0x00}));
  EXPECT_EQ((Pdu{0x0F, 0x00, 0x08, 0x00, 0x02}), mb.request({0x0F, 0x00, 0x08, 0x00, 0x02, 0x01, 0x03}));
  EXPECT_EQ((Pdu{0x01, 0x02, 0x04, 0x03}), mb.request({0x01, 0x00, 0x00, 0x00, 0x10}));
  EXPECT_EQ((Pdu{0x02, 0x01, 0x01}), mb.request({0x02, 0x00, 0x00, 0x00, 0x01}));
  EXPECT_EQ("OK", sim.command("x 5 1"));
  EXPECT_EQ((Pdu{0x02, 0x01, 0x21}), mb.request({0x02, 0x00, 0x00, 0x00, 0x08}));
  EXPECT_EQ("OK 43981 1", sim.command("get 1000 2")) << "stdin sees the same memory";
  // Exceptions
  EXPECT_EQ((Pdu{0x84, 0x01}), mb.request({0x04, 0x00, 0x00, 0x00, 0x01}));
  EXPECT_EQ((Pdu{0x83, 0x02}), mb.request({0x03, 0x23, 0xF0, 0x00, 0x01}));
  EXPECT_EQ((Pdu{0x83, 0x03}), mb.request({0x03, 0x00, 0x00, 0x00, 0x7E}));
  EXPECT_EQ((Pdu{0x86, 0x02}), mb.request({0x06, 0x23, 0x28, 0x00, 0x01})) << "D9000 is read-only";
  EXPECT_EQ((Pdu{0x82, 0x02}), mb.request({0x02, 0x00, 0x10, 0x00, 0x01}));
  EXPECT_EQ((Pdu{0x85, 0x03}), mb.request({0x05, 0x00, 0x00, 0x00, 0x01}));
  // The connection survives exceptions.
  EXPECT_EQ(0x5349, mb.r(9000));
}

TEST(Server, TransactionIdUnitIdAndPipelining) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  const Pdu read_magic{0x03, 0x23, 0x28, 0x00, 0x01};
  // Transaction id and unit id are echoed; 0 and 255 are answered too.
  for (uint8_t unit : {1, 0, 255}) {
    ASSERT_TRUE(mb.sendRaw(Mb::frame(0xBEEF, unit, read_magic)));
    Pdu resp;
    uint16_t tid = 0;
    uint8_t got_unit = 99;
    ASSERT_EQ(1, mb.readResponse(resp, 2000, &tid, &got_unit)) << "unit " << static_cast<int>(unit);
    EXPECT_EQ(0xBEEF, tid);
    EXPECT_EQ(unit, got_unit);
    EXPECT_EQ((Pdu{0x03, 0x02, 0x53, 0x49}), resp);
  }
  // Another unit id: no answer, the connection stays usable.
  ASSERT_TRUE(mb.sendRaw(Mb::frame(7, 9, read_magic)));
  Pdu none;
  EXPECT_EQ(-1, mb.readResponse(none, 300));
  EXPECT_EQ(0x5349, mb.r(9000));
  // Two requests in one TCP segment: two answers, in order.
  std::vector<uint8_t> two = Mb::frame(0x0101, 1, {0x06, 0x03, 0xE8, 0x00, 0x2A});
  const std::vector<uint8_t> second = Mb::frame(0x0102, 1, {0x03, 0x03, 0xE8, 0x00, 0x01});
  two.insert(two.end(), second.begin(), second.end());
  ASSERT_TRUE(mb.sendRaw(two));
  Pdu r1, r2;
  uint16_t t1 = 0, t2 = 0;
  ASSERT_EQ(1, mb.readResponse(r1, 2000, &t1));
  ASSERT_EQ(1, mb.readResponse(r2, 2000, &t2));
  EXPECT_EQ(0x0101, t1);
  EXPECT_EQ(0x0102, t2);
  EXPECT_EQ((Pdu{0x03, 0x02, 0x00, 0x2A}), r2);
  // A request split over two segments.
  const std::vector<uint8_t> f = Mb::frame(0x0200, 1, read_magic);
  ASSERT_TRUE(mb.sendRaw(std::vector<uint8_t>(f.begin(), f.begin() + 4)));
  sleepMs(30);
  ASSERT_TRUE(mb.sendRaw(std::vector<uint8_t>(f.begin() + 4, f.end())));
  ASSERT_EQ(1, mb.readResponse(r1));
  EXPECT_EQ((Pdu{0x03, 0x02, 0x53, 0x49}), r1);
  // A frame that is not Modbus (protocol id <> 0): the server closes the connection.
  ASSERT_TRUE(mb.sendRaw({0x00, 0x01, 0x12, 0x34, 0x00, 0x06, 0x01, 0x03, 0x00, 0x00, 0x00, 0x01}));
  EXPECT_EQ(0, mb.readResponse(none, 2000));
  Mb again(sim.port);
  EXPECT_EQ(0x5349, again.r(9000)) << "the server keeps listening";
}

TEST(Server, ConfiguredUnitId) {
  SimProcess sim({"--port", "0", "--unit", "7"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  const Pdu read_magic{0x03, 0x23, 0x28, 0x00, 0x01};
  EXPECT_EQ((Pdu{0x03, 0x02, 0x53, 0x49}), mb.request(read_magic, 7));
  EXPECT_TRUE(mb.request(read_magic, 1, 300).empty());
}

TEST(Server, SeveralClientsShareOneDeviceMemoryAndDisconnectHook) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb a(sim.port), b(sim.port), c(sim.port);
  ASSERT_TRUE(a.w(1005, 4242));
  EXPECT_EQ(4242, b.r(1005));
  EXPECT_EQ(4242, c.r(1005));
  ASSERT_TRUE(Mb::waitFor([&] { return a.r(9022) == 3; }));

  // D9112 = 1: every connection is closed, the server keeps listening.
  ASSERT_TRUE(b.w(9112, 1)) << "the writer still gets its answer";
  Pdu none;
  EXPECT_EQ(0, a.readResponse(none, 2000));
  EXPECT_EQ(0, b.readResponse(none, 2000));
  EXPECT_EQ(0, c.readResponse(none, 2000));
  Mb d(sim.port);
  ASSERT_TRUE(d.connected());
  EXPECT_EQ(4242, d.r(1005));
  EXPECT_EQ(0, d.r(9112)) << "reads back 0";
  ASSERT_TRUE(Mb::waitFor([&] { return d.r(9022) == 1; }));
  // The same from stdin.
  EXPECT_EQ("OK", sim.command("disconnect"));
  EXPECT_EQ(0, d.readResponse(none, 2000));
  Mb e(sim.port);
  EXPECT_EQ(0x5349, e.r(9000));
}

TEST(Server, RequestsAreAtomic) {
  // One client rewrites 30 registers with one value per request, another
  // reads the block: it must never see a mixture (requests are served under
  // the same lock as the scan, i.e. "between scans").
  SimProcess sim({"--port", "0", "--time-scale", "50"});
  ASSERT_TRUE(sim.waitReady());
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    Mb w(sim.port);
    uint16_t k = 0;
    while (!stop.load()) {
      ++k;
      if (!w.write(1000, std::vector<uint16_t>(30, k))) break;
    }
  });
  Mb r(sim.port);
  int mixed = 0, reads = 0;
  std::vector<uint16_t> v;
  const double end = nowMs() + 300;
  while (nowMs() < end) {
    ASSERT_TRUE(r.read(1000, 30, v));
    ++reads;
    for (uint16_t x : v) {
      if (x != v[0]) ++mixed;
    }
  }
  stop.store(true);
  writer.join();
  EXPECT_EQ(0, mixed);
  EXPECT_GT(reads, 50);
  EXPECT_GT(r.r32(220), 100) << "the PLC kept scanning under the load";
}

TEST(Server, ResponseDelayHook) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  double t0 = nowMs();
  ASSERT_EQ(0x5349, mb.r(9000));
  const double fast = nowMs() - t0;
  ASSERT_TRUE(mb.w(9111, 60));
  t0 = nowMs();
  ASSERT_EQ(0x5349, mb.r(9000));
  const double slow = nowMs() - t0;
  EXPECT_GE(slow, 55.0);
  EXPECT_LT(fast, 50.0);
  EXPECT_EQ("OK", sim.command("delay 0"));
  t0 = nowMs();
  ASSERT_EQ(0x5349, mb.r(9000));
  EXPECT_LT(nowMs() - t0, 50.0);
}

// The scan thread does no I/O (runtime.cpp): a parent that does not read the
// simulator's stdout must not stop the simulated PLC. Before, the scan
// thread itself wrote the event lines and stood still as soon as the pipe
// was full - every axis in SIM mode with it.
TEST(Process, UnreadStdoutDoesNotStallTheScan) {
  SimProcess sim({"--port", "0", "--time-scale", "50"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  // Flood: every E-stop edge prints lines. Far more than a pipe (64 KiB)
  // plus the simulator's own queue (4096 lines) can hold; nothing is read.
  const double give_up = nowMs() + 20000;
  int toggles = 0;
  while (mb.r(9009) < 6000 && nowMs() < give_up) {
    ASSERT_TRUE(mb.w(9100, static_cast<uint16_t>(toggles & 1 ? 0 : 1)));
    ++toggles;
  }
  ASSERT_GE(mb.r(9009), 6000) << "could not produce enough events";
  ASSERT_TRUE(mb.w(9100, 0));
  // The pipe is full and nobody reads: the PLC still scans at full speed.
  const int32_t s0 = mb.r32(220);
  const double t0 = nowMs();
  sleepMs(200);
  int32_t scans = mb.r32(220) - s0;
  if (scans < 0) scans += 32001;  // PLC_Scan_Counter wraps at 32000
  const double expected = (nowMs() - t0) * 50.0 / 4.0;
  EXPECT_GT(scans, expected * 0.5) << "the scan stalled behind stdout";
  EXPECT_EQ(0x5349, mb.r(9000));
  // Now read: the lines come in order, the loss is announced, and a command
  // reply (never dropped) still arrives.
  sim.send("get 9000\n");
  EXPECT_TRUE(sim.waitLine("events_lost n=", 10000));
  EXPECT_TRUE(sim.hasLine("OK 21321") || sim.waitLine("OK 21321", 10000));
  long long last_t = -1;
  for (const std::string& l : sim.lines) {
    long long t = -1;
    if (std::sscanf(l.c_str(), "EVT %lld", &t) == 1) {
      EXPECT_GE(t, last_t) << l;
      last_t = t;
    }
  }
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
}

// stdout keeps the PLC's order: when a command is answered, the event lines
// of everything that happened before it are already out.
TEST(Process, ReplyComesAfterTheEventsOfEarlierScans) {
  SimProcess sim({"--port", "0", "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  for (int i = 0; i < 40; ++i) {
    const bool on = (i % 2) == 0;
    ASSERT_TRUE(mb.w(9100, on ? 1 : 0));
    ASSERT_TRUE(Mb::waitFor([&] { return ((mb.r(212) & 0x0400) != 0) == on; }));
    const size_t before = sim.lines.size();
    ASSERT_EQ("OK 21321", sim.command("get 9000"));
    bool seen = false;
    for (size_t k = before; k < sim.lines.size(); ++k) {
      if (sim.lines[k].find(on ? "estop on" : "estop off") != std::string::npos) seen = true;
    }
    ASSERT_TRUE(seen) << "round " << i << ": the reply overtook the event line";
  }
}

TEST(Process, UnwritableStateFileIsReportedAndTheSimulatorRuns) {
  SimProcess sim({"--port", "0", "--state-file", "/nonexistent-dir-plcsim/state.json", "--state-ms", "5"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  const int32_t s0 = mb.r32(220);
  ASSERT_TRUE(Mb::waitFor([&] { return mb.r32(220) > s0 + 20; }));
  EXPECT_EQ("OK 21321", sim.command("get 9000"));
}

// ---------------------------------------------------------------------------
// Options
// ---------------------------------------------------------------------------

TEST(Options, StartPositionEstopFlagAndOldLadder) {
  SimProcess sim({"--port", "0", "--start", "10,-20,30,-40,50,-60", "--estop", "--old-ladder"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  EXPECT_FLOAT_EQ(10.0f, mb.rreal(200)) << "valid from the first read after READY";
  EXPECT_FLOAT_EQ(-60.0f, mb.rreal(210));
  EXPECT_FLOAT_EQ(-40.0f, mb.rreal(9016));
  const uint16_t d212 = mb.r(212);
  EXPECT_NE(0, d212 & 0x0400) << "--estop: D212.A";
  EXPECT_EQ(0, d212 & 0x4000) << "--old-ladder: no D212.E";
  EXPECT_EQ((Pdu{0x02, 0x01, 0x00}), mb.request({0x02, 0x00, 0x00, 0x00, 0x01})) << "X0 OFF";
  EXPECT_EQ("OK", sim.command("estop off"));
  ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x0400) == 0; }));
  EXPECT_EQ(0, mb.r(212) & 0x4000);
}

TEST(Options, DefaultLadderSetsTheMarkerAtOnce) {
  SimProcess sim({"--port", "0"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  EXPECT_NE(0, mb.r(212) & 0x4000);
  EXPECT_NE(0, mb.r(212) & 0x1000) << "no heartbeat yet: D212.C";
}

TEST(Options, EstopFile) {
  const std::string path = tmpPath("estop");
  std::remove(path.c_str());
  SimProcess sim({"--port", "0", "--estop-file", path, "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  EXPECT_EQ(0, mb.r(212) & 0x0400);
  {
    std::ofstream f(path);
    f << "pressed\n";
  }
  EXPECT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x0400) != 0; }));
  EXPECT_TRUE(sim.waitLine("estop on"));
  std::remove(path.c_str());
  EXPECT_TRUE(Mb::waitFor([&] { return (mb.r(212) & 0x0400) == 0; }));
  EXPECT_TRUE(sim.waitLine("estop off"));
}

TEST(Options, StateFileIsWrittenAtomically) {
  const std::string path = tmpPath("state.json");
  std::remove(path.c_str());
  SimProcess sim({"--port", "0", "--state-file", path, "--state-ms", "2", "--time-scale", "20"});
  ASSERT_TRUE(sim.waitReady());
  ASSERT_TRUE(Mb::waitFor([&] { return !readFile(path).empty(); }));
  long long last_t = -1;
  int changes = 0;
  const double end = nowMs() + 300;
  while (nowMs() < end) {
    const std::string s = readFile(path);
    ASSERT_FALSE(s.empty());
    ASSERT_EQ('{', s.front()) << s;
    ASSERT_EQ("}}\n", s.substr(s.size() - 3)) << "never a partial object";
    long long t = -1;
    ASSERT_EQ(1, std::sscanf(s.c_str(), "{\"t_ms\": %lld", &t)) << s;
    ASSERT_GE(t, last_t);
    if (t != last_t) ++changes;
    last_t = t;
  }
  EXPECT_GT(changes, 10);
  // `dump` gives the same object.
  const std::string dump = sim.command("dump");
  ASSERT_EQ(0u, dump.find("OK {\"t_ms\": "));
  EXPECT_NE(std::string::npos, dump.find("\"counters\": {\"move_starts\": 0"));
  EXPECT_EQ("OK", sim.command("quit"));
  EXPECT_EQ(0, sim.wait());
  std::remove(path.c_str());
  std::remove((path + ".tmp").c_str());
}

TEST(Options, TimeScaleSpeedsUpTheScan) {
  SimProcess sim({"--port", "0", "--time-scale", "20", "--scan-ms", "4"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  const int32_t s0 = mb.r32(220);
  const double t0 = nowMs();
  sleepMs(400);
  const int32_t s1 = mb.r32(220);
  const double elapsed = nowMs() - t0;
  const double expected = elapsed * 20.0 / 4.0;  // scans
  EXPECT_GT(s1 - s0, expected * 0.6);
  EXPECT_LT(s1 - s0, expected * 1.1 + 5);
}

TEST(Options, FreezeStallsTheScanCounter) {
  SimProcess sim({"--port", "0", "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  EXPECT_EQ("OK", sim.command("freeze on"));
  const int32_t s0 = mb.r32(220);
  sleepMs(100);
  EXPECT_EQ(s0, mb.r32(220));
  EXPECT_EQ(0x5349, mb.r(9000)) << "Modbus still answers";
  ASSERT_TRUE(mb.w(9106, 0));
  ASSERT_TRUE(Mb::waitFor([&] { return mb.r32(220) > s0 + 5; }));
}

TEST(Options, MagicAnswersAtOnceWithOldLadderAndWhileFrozen) {
  SimProcess sim({"--port", "0", "--old-ladder", "--time-scale", "10"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  EXPECT_EQ(0x5349, mb.r(9000)) << "the very first read after READY";
  EXPECT_EQ(0, mb.r(212) & 0x4000);
  EXPECT_EQ("OK", sim.command("freeze on"));
  const int32_t s0 = mb.r32(220);
  sleepMs(50);
  EXPECT_EQ(s0, mb.r32(220));
  EXPECT_EQ(0x5349, mb.r(9000));
  // A client that connects while the scan is frozen sees it too.
  Mb late(sim.port);
  EXPECT_EQ(0x5349, late.r(9000));
}

TEST(Options, AccelOptionSetsTheRampsAndWinsOverTheEnvironment) {
  // The same short move as in EndToEnd.EnvironmentSelectsTheModuleReading.
  auto moveMs = [](const std::vector<std::string>& args, const std::vector<std::string>& env) -> int {
    std::vector<std::string> a{"--port", "0", "--time-scale", "5"};
    a.insert(a.end(), args.begin(), args.end());
    SimProcess sim(a, env);
    if (!sim.waitReady()) return -1;
    HeartbeatPump pump(sim.port);
    Pc pc(sim.port);
    pc.bringUp();
    pc.pointMove({5.0f, 0, 0, 0, 0, 0}, 100);
    if (!Mb::waitFor([&] { return pc.mb.r32(216) == pc.cmd_seq; })) return -1;
    if (!Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) - 5.0f) < 1e-4f && pc.mb.r(9004) == 0; })) return -1;
    sim.command("get 0");
    unsigned long t_start = 0, t_done = 0;
    for (const std::string& l : sim.lines) {
      unsigned long t = 0;
      if (l.find("move_start") != std::string::npos && std::sscanf(l.c_str(), "EVT %lu", &t) == 1) t_start = t;
      if (l.find("motion_done") != std::string::npos && std::sscanf(l.c_str(), "EVT %lu", &t) == 1) t_done = t;
    }
    return static_cast<int>(t_done - t_start);
  };
  // 5 deg: 400 deg/s^2 -> 0.15 + 0.083 s; 50 deg/s^2 -> triangular, 2 * sqrt(5 / 50) = 0.63 s.
  EXPECT_NEAR(636.0, moveMs({"--accel", "50"}, {}), 40.0);
  EXPECT_NEAR(236.0, moveMs({"--accel", "400"}, {"PLCSIM_ACCEL_DEG_S2=50"}), 30.0) << "the option wins";
  for (const char* bad : {"0", "-5", "abc", "nan", "inf", "1e9"}) {
    SimProcess sim({"--port", "0", "--accel", bad});
    EXPECT_EQ(2, sim.wait()) << "--accel " << bad;
  }
  {
    SimProcess sim({"--port", "0", "--start", "1,2,3,4,5,nan"});
    EXPECT_EQ(2, sim.wait()) << "a NaN start position is a usage error";
  }
}

// ---------------------------------------------------------------------------
// Power cycle and teleport over the wire (README "Power cycle", D9113-D9126)
// ---------------------------------------------------------------------------

TEST(PowerCycle, StdinRebootClosesEveryConnectionAndTheServerKeepsListening) {
  SimProcess sim({"--port", "0", "--time-scale", "3"});
  ASSERT_TRUE(sim.waitReady());
  {
    HeartbeatPump pump(sim.port);
    Pc pc(sim.port);
    ASSERT_NO_FATAL_FAILURE(pc.bringUp());
    ASSERT_NO_FATAL_FAILURE(pc.pointMove({4.0f, 0, 0, 0, 0, 0}, 100));
    ASSERT_TRUE(Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) - 4.0f) < 1e-4f && pc.mb.r(9004) == 0; }));
    ASSERT_TRUE(pc.mb.w(1000, 4711));
    ASSERT_EQ(pc.cmd_seq, pc.mb.r32(216));
    Mb other(sim.port);
    ASSERT_EQ(0x5349, other.r(9000));

    EXPECT_EQ("OK", sim.command("reboot"));
    // Both connections (and the heartbeat's) are closed by the simulator.
    uint8_t byte = 0;
    EXPECT_EQ(0, pc.mb.recvExact(&byte, 1, 2000)) << "connection closed by the peer";
    EXPECT_EQ(0, other.recvExact(&byte, 1, 2000));
    // The event line comes from the scan thread, the reply from the stdin
    // thread: either may be first.
    EXPECT_TRUE(sim.hasLine(" reboot") || sim.waitLine(" reboot"));
  }
  // The server keeps listening: connect again and find a PLC that has just
  // been switched on, with the axes where they were.
  Mb mb(sim.port);
  ASSERT_TRUE(mb.connected());
  EXPECT_EQ(0x5349, mb.r(9000));
  const uint16_t d212 = mb.r(212);
  EXPECT_NE(0, d212 & 0x4000) << "marker on the first read";
  EXPECT_NE(0, d212 & 0x1000) << "heartbeat trip latched";
  EXPECT_EQ(0, d212 & 0x0002) << "servo off";
  EXPECT_EQ(0, mb.r32(216)) << "Cmd_Ack starts at 0";
  EXPECT_EQ(0, mb.r32(120));
  EXPECT_EQ(0, mb.r(124));
  EXPECT_EQ(0, mb.r(1000));
  EXPECT_EQ(0, mb.r(9007));
  EXPECT_FLOAT_EQ(4.0f, mb.rreal(200));
  EXPECT_FLOAT_EQ(4.0f, mb.rreal(9010));
  // The trip is not acknowledged by a re-connect and a beating heart alone.
  HeartbeatPump pump(sim.port);
  ASSERT_TRUE(Mb::waitFor([&] { return (mb.r(9003) & 0x0008) != 0; })) << "heartbeat alive";
  sleepMs(60);
  EXPECT_NE(0, mb.r(212) & 0x1000);
  // A fresh bring-up works and the sequence counter starts over.
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  pc.cmd_seq = 0;
  ASSERT_NO_FATAL_FAILURE(pc.pointMove({-2.0f, 0, 0, 0, 0, 0}, 100));
  ASSERT_TRUE(Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) + 2.0f) < 1e-4f && pc.mb.r(9004) == 0; }));
  EXPECT_EQ(1, pc.mb.r32(216));
  EXPECT_EQ(1, pc.mb.r(9007));
}

TEST(PowerCycle, RegisterD9113IsAnsweredThenTheConnectionsAreClosed) {
  SimProcess sim({"--port", "0", "--time-scale", "3"});
  ASSERT_TRUE(sim.waitReady());
  Mb mb(sim.port);
  Mb other(sim.port);
  ASSERT_EQ(0x5349, other.r(9000));
  ASSERT_TRUE(mb.w32(120, 55));
  ASSERT_TRUE(mb.w(9110, 150)) << "a hook that must survive";
  EXPECT_TRUE(mb.w(9113, 1)) << "the write itself gets its normal response";
  uint8_t byte = 0;
  EXPECT_EQ(0, mb.recvExact(&byte, 1, 2000)) << "then the connection is closed";
  EXPECT_EQ(0, other.recvExact(&byte, 1, 2000));
  EXPECT_TRUE(sim.waitLine(" reboot"));
  Mb again(sim.port);
  ASSERT_TRUE(again.connected());
  EXPECT_EQ(0, again.r(9113)) << "reads back 0";
  EXPECT_EQ(0, again.r32(120));
  EXPECT_EQ(150, again.r(9110));
  EXPECT_NE(0, again.r(212) & 0x4000);
  // The simulator itself is still the same process.
  EXPECT_EQ("OK 21321", sim.command("get 9000"));
}

TEST(Server, TeleportRegistersOverTheWire) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port);
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  // D9114-D9125 and D9126 in ONE FC16.
  std::vector<uint16_t> regs;
  for (float f : {10.0f, -20.0f, 30.0f, -40.0f, 50.0f, -60.0f}) {
    uint32_t u;
    std::memcpy(&u, &f, sizeof(u));
    regs.push_back(static_cast<uint16_t>(u & 0xFFFF));
    regs.push_back(static_cast<uint16_t>(u >> 16));
  }
  regs.push_back(1);
  ASSERT_TRUE(pc.mb.write(9114, regs));
  EXPECT_EQ(0, pc.mb.r(9126));
  EXPECT_FLOAT_EQ(-40.0f, pc.mb.rreal(9016));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(210) == -60.0f; }));
  EXPECT_FLOAT_EQ(10.0f, pc.mb.rreal(200));
  // Refused while an axis moves.
  ASSERT_NO_FATAL_FAILURE(pc.pointMove({150.0f, -20.0f, 30.0f, -40.0f, 50.0f, -60.0f}, 20));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(200) > 12.0f; }));
  ASSERT_TRUE(pc.mb.w(9126, 1));
  EXPECT_EQ(2, pc.mb.r(9126));
  EXPECT_GT(pc.mb.rreal(200), 12.0f);
  ASSERT_NO_FATAL_FAILURE(pc.pulse(2));
  ASSERT_TRUE(Mb::waitFor([&] { return (pc.mb.r(9003) & 0x4001) == 0 && pc.mb.r(9004) == 0; }));
  ASSERT_TRUE(pc.mb.w(9126, 1));
  EXPECT_EQ(0, pc.mb.r(9126));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(200) == 10.0f; }));
  // D9127 is not a hook register.
  EXPECT_EQ((Pdu{0x86, 0x02}), pc.mb.request({0x06, 0x23, 0xA7, 0x00, 0x01}));
}

// ---------------------------------------------------------------------------
// The whole thing over the wire
// ---------------------------------------------------------------------------

TEST(EndToEnd, BringUpPointMoveStopAndStateFile) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port);
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  EXPECT_EQ(0x400F, pc.mb.r(212));
  EXPECT_TRUE(sim.waitLine("hb_ack"));
  EXPECT_TRUE(sim.waitLine("servo on"));

  ASSERT_NO_FATAL_FAILURE(pc.pointMove({10.0f, -5.0f, 0, 0, 0, 0}, 100));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.r32(216) == pc.cmd_seq; })) << "Cmd_Ack";
  ASSERT_TRUE(Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) - 10.0f) < 1e-4f && pc.mb.r(9004) == 0; }));
  EXPECT_NEAR(-5.0f, pc.mb.rreal(202), 1e-4f);
  EXPECT_EQ(0, pc.mb.r32(184));
  EXPECT_EQ(1, pc.mb.r(9007));
  EXPECT_TRUE(sim.waitLine("move_start seq=" + std::to_string(pc.cmd_seq)));
  EXPECT_TRUE(sim.waitLine("motion_done"));

  // A long move, stopped half way.
  ASSERT_NO_FATAL_FAILURE(pc.pointMove({150.0f, -5.0f, 0, 0, 0, 0}, 20));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(200) > 12.0f; }));
  ASSERT_NO_FATAL_FAILURE(pc.pulse(2));
  ASSERT_TRUE(Mb::waitFor([&] { return (pc.mb.r(9003) & 0x4001) == 0 && pc.mb.r(9004) == 0; }));
  const float stopped = pc.mb.rreal(200);
  EXPECT_LT(stopped, 150.0f);
  sleepMs(50);
  EXPECT_FLOAT_EQ(stopped, pc.mb.rreal(200));
  EXPECT_TRUE(sim.waitLine("stop_latch on trig=pc_stop"));

  const std::string dump = sim.command("dump");
  EXPECT_NE(std::string::npos, dump.find("\"servo_on\": true")) << dump;
  EXPECT_NE(std::string::npos, dump.find("\"move_starts\": 2")) << dump;
  EXPECT_NE(std::string::npos, dump.find("\"hb_alive\": true")) << dump;
  EXPECT_NE(std::string::npos, dump.find("\"clients\": 2")) << dump;
}

TEST(EndToEnd, RefusedPointMoveReportsCode7) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port);
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  const int32_t ack = pc.mb.r32(216);
  ASSERT_NO_FATAL_FAILURE(pc.pointMove({0, 0, std::nanf(""), 0, 0, 0}, 100));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.r32(184) == 7; }));
  EXPECT_EQ(ack, pc.mb.r32(216));
  EXPECT_EQ(0, pc.mb.r(124) & 0x0002);
  EXPECT_TRUE(sim.waitLine("reject code=7"));
}

TEST(EndToEnd, PointMoveWithServoOffReportsCode8AndNeverStarts) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port);
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  ASSERT_NO_FATAL_FAILURE(pc.setLevel(0, false));
  ASSERT_TRUE(Mb::waitFor([&] { return !pc.st(1); }));
  const int32_t ack = pc.mb.r32(216);
  ASSERT_NO_FATAL_FAILURE(pc.pointMove({12.0f, 0, 0, 0, 0, 0}, 100));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.r32(184) == 8; }));
  EXPECT_EQ(ack, pc.mb.r32(216));
  EXPECT_EQ(0, pc.mb.r(124) & 0x0002);
  EXPECT_TRUE(sim.waitLine("reject code=8"));
  ASSERT_NO_FATAL_FAILURE(pc.setLevel(0, true));
  ASSERT_TRUE(Mb::waitFor([&] { return pc.st(1); }));
  sleepMs(100);  // 125 scans at scale 5
  EXPECT_EQ(0, pc.mb.r(9007)) << "nothing started on Servo ON";
  EXPECT_FLOAT_EQ(0.0f, pc.mb.rreal(200));
}

TEST(EndToEnd, CtBlockPauseResumeOverTheWire) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  HeartbeatPump pump(sim.port);
  Pc pc(sim.port);
  ASSERT_NO_FATAL_FAILURE(pc.bringUp());
  ASSERT_NO_FATAL_FAILURE(pc.setLevel(6, true));
  const int32_t v = 1800000;  // 30 deg/s
  const float pts[4] = {15.0f, 30.0f, 45.0f, 60.0f};
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(pc.mb.wreals(100, {pts[i], -pts[i] / 2, 0, 0, 0, 0}));
    ASSERT_TRUE(pc.ct(1, i + 1, i == 3 ? 0 : 3, v)) << "point " << i + 1;
    ASSERT_EQ(0, pc.mb.r32(184));
  }
  // A bad point is acknowledged with its code and nothing happens (not running).
  ASSERT_TRUE(pc.ct(1, 0, 3, v));
  EXPECT_EQ(1, pc.mb.r32(184));
  ASSERT_TRUE(pc.ct(2, 0, 0, 1));
  ASSERT_EQ(1, pc.mb.r32(182)) << "Ct_Start_OK";
  EXPECT_EQ(0, pc.mb.r32(184));
  EXPECT_TRUE(sim.waitLine("ct_arm ok=1 slots=4"));

  ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(200) > 20.0f; }));
  ASSERT_TRUE(pc.mb.w(124, static_cast<uint16_t>(pc.level | 0x0080)));  // pause
  ASSERT_TRUE(Mb::waitFor([&] { return pc.st(9); })) << "D212.9";
  EXPECT_TRUE(pc.st(8));
  EXPECT_EQ(0, pc.mb.r(124) & 0x0080) << "consumed by the PLC";
  const float paused = pc.mb.rreal(200);
  EXPECT_LT(paused, 60.0f);
  sleepMs(60);
  EXPECT_FLOAT_EQ(paused, pc.mb.rreal(200));
  ASSERT_TRUE(pc.mb.w(124, static_cast<uint16_t>(pc.level | 0x0100)));  // resume
  ASSERT_TRUE(Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) - 60.0f) < 1e-4f && pc.mb.r(9004) == 0; }));
  EXPECT_NEAR(-30.0f, pc.mb.rreal(202), 1e-4f);
  EXPECT_EQ(1, pc.mb.r(9023));
  EXPECT_EQ(0, pc.mb.r(212) & 0x0300);
  EXPECT_TRUE(sim.waitLine("pause latched"));
  EXPECT_TRUE(sim.waitLine("pause ready"));
  EXPECT_TRUE(sim.waitLine("resume"));
}

TEST(EndToEnd, HeartbeatLossStopsAJog) {
  SimProcess sim({"--port", "0", "--time-scale", "5"});
  ASSERT_TRUE(sim.waitReady());
  Pc pc(sim.port);
  {
    HeartbeatPump pump(sim.port);
    ASSERT_NO_FATAL_FAILURE(pc.bringUp());
    ASSERT_TRUE(pc.mb.w(126, 0x0001));
    ASSERT_TRUE(Mb::waitFor([&] { return pc.mb.rreal(200) > 0.2f; }));
  }  // the pump stops: no more heartbeats
  ASSERT_TRUE(Mb::waitFor([&] { return pc.st(12) && !pc.st(11) && pc.mb.r(9004) == 0; }));
  EXPECT_EQ(0, pc.mb.r(126));
  const float stopped = pc.mb.rreal(200);
  sleepMs(50);
  EXPECT_FLOAT_EQ(stopped, pc.mb.rreal(200));
  EXPECT_TRUE(sim.waitLine("stop_latch on trig=hb"));
  // Heartbeat back + STOP: released.
  HeartbeatPump again(sim.port);
  ASSERT_TRUE(Mb::waitFor([&] { return pc.tb(3); }));
  EXPECT_TRUE(pc.st(12)) << "trip latched until acknowledged";
  ASSERT_NO_FATAL_FAILURE(pc.pulse(2));
  ASSERT_TRUE(Mb::waitFor([&] { return (pc.mb.r(212) & 0x1C00) == 0; }));
}

TEST(EndToEnd, EnvironmentSelectsTheModuleReading) {
  // PLCSIM_ACCEL_DEG_S2: a slower ramp makes the same short move take longer.
  auto moveMs = [](const std::vector<std::string>& env) -> int {
    SimProcess sim({"--port", "0", "--time-scale", "5"}, env);
    if (!sim.waitReady()) return -1;
    HeartbeatPump pump(sim.port);
    Pc pc(sim.port);
    pc.bringUp();
    pc.pointMove({5.0f, 0, 0, 0, 0, 0}, 100);
    if (!Mb::waitFor([&] { return pc.mb.r32(216) == pc.cmd_seq; })) return -1;
    if (!Mb::waitFor([&] { return std::fabs(pc.mb.rreal(200) - 5.0f) < 1e-4f && pc.mb.r(9004) == 0; })) return -1;
    // Motion time (simulated ms) from the event log: move_start .. motion_done.
    sim.command("get 0");
    unsigned long t_start = 0, t_done = 0;
    for (const std::string& l : sim.lines) {
      unsigned long t = 0;
      if (l.find("move_start") != std::string::npos && std::sscanf(l.c_str(), "EVT %lu", &t) == 1) t_start = t;
      if (l.find("motion_done") != std::string::npos && std::sscanf(l.c_str(), "EVT %lu", &t) == 1) t_done = t;
    }
    return static_cast<int>(t_done - t_start);
  };
  const int normal = moveMs({});
  const int soft = moveMs({"PLCSIM_ACCEL_DEG_S2=50"});
  ASSERT_GT(normal, 0);
  ASSERT_GT(soft, 0);
  // 5 deg: 400 deg/s^2 -> 0.15 + 0.083 s; 50 deg/s^2 -> triangular, 2 * sqrt(5 / 50) = 0.63 s.
  EXPECT_NEAR(236.0, normal, 30.0);
  EXPECT_NEAR(636.0, soft, 40.0);
}
