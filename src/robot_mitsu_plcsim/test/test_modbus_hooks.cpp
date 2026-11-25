// In-process tests: Modbus request handling (function codes, exceptions,
// device mapping), the D9000+ test registers, the stdin command
// interpreter and the state JSON.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "modbus.hpp"
#include "rig.hpp"

using plcsim::Plc;
using plcsim::PlcConfig;
using plcsim_test::Rig;

namespace {

using Pdu = std::vector<uint8_t>;

Pdu req(Plc& plc, const Pdu& pdu) { return plcsim::handlePdu(plc, pdu.data(), pdu.size()); }

Pdu readHolding(int addr, int qty) {
  return {0x03, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr), static_cast<uint8_t>(qty >> 8),
          static_cast<uint8_t>(qty)};
}
Pdu writeSingle(int addr, int value) {
  return {0x06, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr), static_cast<uint8_t>(value >> 8),
          static_cast<uint8_t>(value)};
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

bool contains(const std::string& s, const std::string& what) { return s.find(what) != std::string::npos; }

}  // namespace

TEST(Modbus, HoldingRegistersAreDDevices) {
  Plc plc;
  EXPECT_EQ((Pdu{0x06, 0x00, 0x64, 0x12, 0x34}), req(plc, writeSingle(100, 0x1234)));
  EXPECT_EQ(0x1234, plc.d().w[100]);
  EXPECT_EQ((Pdu{0x10, 0x03, 0xE8, 0x00, 0x03}), req(plc, writeMulti(1000, {1, 0xFFFF, 0xABCD})));
  EXPECT_EQ((Pdu{0x03, 0x06, 0x00, 0x01, 0xFF, 0xFF, 0xAB, 0xCD}), req(plc, readHolding(1000, 3)));
  // 32-bit values are low word first: D120 = low word of Cmd_Seq.
  req(plc, writeMulti(120, {0x5678, 0x1234}));
  EXPECT_EQ(0x12345678, plc.d().d32(120));
  // Largest legal requests.
  EXPECT_EQ(2u + 250u, req(plc, readHolding(0, 125)).size());
  EXPECT_EQ(5u, req(plc, writeMulti(2000, std::vector<uint16_t>(123, 7))).size());
  EXPECT_EQ(7, plc.d().w[2122]);
}

TEST(Modbus, HoldingRegisterExceptions) {
  Plc plc;
  EXPECT_EQ(exc(0x03, 3), req(plc, readHolding(0, 0)));
  EXPECT_EQ(exc(0x03, 3), req(plc, readHolding(0, 126)));
  EXPECT_EQ(exc(0x03, 2), req(plc, readHolding(9200, 1)));
  EXPECT_EQ(exc(0x03, 2), req(plc, readHolding(9199, 2)));
  EXPECT_EQ(exc(0x03, 2), req(plc, readHolding(65535, 1)));
  EXPECT_EQ(exc(0x03, 3), req(plc, Pdu{0x03, 0x00, 0x00, 0x00}));  // truncated
  EXPECT_EQ(exc(0x06, 2), req(plc, writeSingle(9200, 1)));
  EXPECT_EQ(exc(0x06, 3), req(plc, Pdu{0x06, 0x00, 0x00}));
  EXPECT_EQ(exc(0x10, 2), req(plc, writeMulti(9199, {1, 2})));
  Pdu bad = writeMulti(10, {1, 2});
  bad[5] = 3;  // byte count does not match
  EXPECT_EQ(exc(0x10, 3), req(plc, bad));
  Pdu none = writeMulti(10, {});
  EXPECT_EQ(exc(0x10, 3), req(plc, none));
  Pdu shortened = writeMulti(10, {1, 2});
  shortened.pop_back();
  EXPECT_EQ(exc(0x10, 3), req(plc, shortened));
  EXPECT_EQ(0, plc.d().w[10]) << "a refused write stores nothing";
}

TEST(Modbus, UnsupportedFunctionCodesAreException1) {
  Plc plc;
  for (uint8_t fc : {0x04, 0x07, 0x08, 0x11, 0x16, 0x17, 0x2B, 0x00, 0x7F}) {
    EXPECT_EQ(exc(fc, 1), req(plc, Pdu{fc, 0, 0, 0, 1})) << "fc " << static_cast<int>(fc);
  }
}

TEST(Modbus, CoilsAreYAndDiscreteInputsAreX) {
  Plc plc;
  plc.scan();
  // FC05 / FC01 on Y
  EXPECT_EQ((Pdu{0x05, 0x00, 0x03, 0xFF, 0x00}), req(plc, Pdu{0x05, 0x00, 0x03, 0xFF, 0x00}));
  EXPECT_EQ((Pdu{0x05, 0x00, 0x0F, 0xFF, 0x00}), req(plc, Pdu{0x05, 0x00, 0x0F, 0xFF, 0x00}));
  EXPECT_EQ(0x8008, plc.y());
  EXPECT_EQ((Pdu{0x01, 0x02, 0x08, 0x80}), req(plc, Pdu{0x01, 0x00, 0x00, 0x00, 0x10}));
  EXPECT_EQ((Pdu{0x01, 0x01, 0x01}), req(plc, Pdu{0x01, 0x00, 0x03, 0x00, 0x01}));
  EXPECT_EQ((Pdu{0x05, 0x00, 0x03, 0x00, 0x00}), req(plc, Pdu{0x05, 0x00, 0x03, 0x00, 0x00}));
  EXPECT_EQ(0x8000, plc.y());
  EXPECT_EQ(exc(0x05, 3), req(plc, Pdu{0x05, 0x00, 0x03, 0x12, 0x34}));
  EXPECT_EQ(exc(0x05, 2), req(plc, Pdu{0x05, 0x00, 0x10, 0xFF, 0x00}));
  EXPECT_EQ(exc(0x01, 2), req(plc, Pdu{0x01, 0x00, 0x08, 0x00, 0x09}));
  EXPECT_EQ(exc(0x01, 3), req(plc, Pdu{0x01, 0x00, 0x00, 0x00, 0x00}));
  EXPECT_EQ(exc(0x01, 3), req(plc, Pdu{0x01, 0x00, 0x00, 0x07, 0xD1}));
  // FC15
  EXPECT_EQ((Pdu{0x0F, 0x00, 0x04, 0x00, 0x05}), req(plc, Pdu{0x0F, 0x00, 0x04, 0x00, 0x05, 0x01, 0x15}));
  EXPECT_EQ(0x8150, plc.y());
  EXPECT_EQ(exc(0x0F, 3), req(plc, Pdu{0x0F, 0x00, 0x04, 0x00, 0x05, 0x02, 0x15, 0x00}));
  EXPECT_EQ(exc(0x0F, 2), req(plc, Pdu{0x0F, 0x00, 0x0C, 0x00, 0x05, 0x01, 0x15}));
  // FC02 on X: X0 = E-stop input (NC, ON = normal), X1..15 from D9107.
  EXPECT_EQ((Pdu{0x02, 0x02, 0x01, 0x00}), req(plc, Pdu{0x02, 0x00, 0x00, 0x00, 0x10}));
  req(plc, writeSingle(9107, 0x8005));  // bit 0 is ignored
  req(plc, writeSingle(9100, 1));
  EXPECT_EQ((Pdu{0x02, 0x02, 0x04, 0x80}), req(plc, Pdu{0x02, 0x00, 0x00, 0x00, 0x10}));
  EXPECT_EQ(exc(0x02, 2), req(plc, Pdu{0x02, 0x00, 0x10, 0x00, 0x01}));
  // Y is plain storage: the ladder does not touch it.
  plc.scan();
  EXPECT_EQ(0x8150, plc.y());
}

TEST(TestRegisters, MirrorAndWriteProtection) {
  Rig rig;
  EXPECT_EQ(0x5349, rig.r(9000));
  EXPECT_EQ(1, rig.r(9001)) << "version 0.1 -> major * 100 + minor";
  EXPECT_EQ(4000, rig.r(9002));
  PlcConfig cfg;
  cfg.scan_ms = 2.5;
  cfg.start_deg = {{1.5, -2.5, 3, 4, 5, 6}};
  Rig other(cfg);
  EXPECT_EQ(2500, other.r(9002));
  EXPECT_FLOAT_EQ(1.5f, other.rreal(9010));
  EXPECT_FLOAT_EQ(-2.5f, other.rreal(9012));
  other.scan();
  EXPECT_FLOAT_EQ(6.0f, other.actual(5));
  EXPECT_DOUBLE_EQ(2.5, other.plc.timeMs());

  // Read-only area and everything above the hooks: exception 2.
  uint16_t v = 1;
  for (int addr : {9000, 9003, 9023, 9024, 9099, 9127, 9150, 9199}) {
    EXPECT_EQ(2, rig.plc.writeHolding(addr, 1, &v)) << "D" << addr;
  }
  uint16_t two[2] = {1, 1};
  EXPECT_EQ(2, rig.plc.writeHolding(9099, 2, two)) << "spans into the read-only area";
  EXPECT_EQ(2, rig.plc.writeHolding(9126, 2, two)) << "D9126 is the last hook register";
  EXPECT_EQ(0, rig.r(9100)) << "nothing of a refused write is stored";
  // A refused write triggers no action either (D9112 disconnect, D9113
  // reboot, D9126 teleport are inside the refused range here).
  rig.scan(3);
  uint16_t many[16];
  for (uint16_t& m : many) m = 1;
  EXPECT_EQ(2, rig.plc.writeHolding(9112, 16, many));
  EXPECT_FALSE(rig.plc.takeDisconnectRequest());
  EXPECT_FALSE(rig.saw("reboot"));
  EXPECT_NE(0, rig.r32(220)) << "no power cycle: the scan counter kept its value";
  EXPECT_EQ(2, rig.plc.writeHolding(8999, 2, two));
  EXPECT_EQ(0, rig.plc.writeHolding(8999, 1, &v));
  // The read-only mirror is rewritten every scan.
  rig.plc.d().w[9000] = 0;
  rig.scan();
  EXPECT_EQ(0x5349, rig.r(9000));
  // D9112: write 1 = disconnect request, reads back 0.
  rig.w(9112, 1);
  EXPECT_EQ(0, rig.r(9112));
  EXPECT_TRUE(rig.plc.takeDisconnectRequest());
  EXPECT_FALSE(rig.plc.takeDisconnectRequest());
}

TEST(TestRegisters, InternalBitsFollowTheLadder) {
  Rig rig;
  rig.scan();
  EXPECT_EQ(0x0015, rig.r(9003) & 0x001F) << "stop latch, inhibit, trip; not alive, no E-stop";
  rig.bringUp();
  EXPECT_EQ(0x2408, rig.r(9003)) << "alive, target OK, servo really on";
  rig.w(9100, 1);
  rig.scan();
  EXPECT_EQ(0x0007, rig.r(9003) & 0x0007);
  rig.plc.setClientCount(3);
  EXPECT_EQ(3, rig.r(9022));
}

TEST(Hooks, FreezeStallsTheScanButNotTheRegisters) {
  Rig rig;
  rig.bringUp();
  const int32_t scans = rig.r32(220);
  const int32_t echo = rig.r32(218);
  rig.w(9106, 1);
  rig.scan(50);
  EXPECT_EQ(scans, rig.r32(220)) << "PLC_Scan_Counter stalls";
  EXPECT_EQ(echo, rig.r32(218)) << "Heartbeat_Echo stalls";
  EXPECT_NE(echo, rig.r32(122));
  rig.w(100, 0xBEEF);
  EXPECT_EQ(0xBEEF, rig.r(100)) << "device memory still answers";
  rig.w(9106, 0);
  rig.scan();
  EXPECT_EQ(scans + 1, rig.r32(220));
  EXPECT_EQ(rig.hb, rig.r32(218));
}

TEST(Hooks, XInputsAndSpeedScale) {
  Rig rig;
  rig.bringUp();
  EXPECT_EQ("OK", rig.plc.command("x 3 1"));
  EXPECT_EQ("OK", rig.plc.command("x 15 1"));
  rig.scan();
  EXPECT_EQ(0x8009, rig.plc.x());
  EXPECT_EQ(0x8008, rig.r(9107));
  EXPECT_EQ("OK", rig.plc.command("x 3 0"));
  rig.scan();
  EXPECT_EQ(0x8001, rig.plc.x());
  EXPECT_TRUE(contains(rig.plc.command("x 0 1"), "ERR"));
  EXPECT_TRUE(contains(rig.plc.command("x 16 1"), "ERR"));

  // speed 400: the same move takes a quarter of the time.
  rig.pointMove(Rig::j(30), 100);
  const uint64_t c0 = rig.plc.cycles();
  ASSERT_TRUE(rig.motionDone());
  const uint64_t normal = rig.plc.cycles() - c0;
  EXPECT_EQ("OK", rig.plc.command("speed 400"));
  EXPECT_EQ(400, rig.r(9110));
  rig.pointMove(Rig::j(0), 100);
  const uint64_t c1 = rig.plc.cycles();
  ASSERT_TRUE(rig.motionDone());
  const uint64_t fast = rig.plc.cycles() - c1;
  EXPECT_NEAR(static_cast<double>(normal) / 4.0, static_cast<double>(fast), 4.0);
  EXPECT_TRUE(contains(rig.plc.command("speed 0"), "ERR"));
}

TEST(Hooks, StdinCommands) {
  Rig rig;
  rig.bringUp();
  Plc& plc = rig.plc;

  // set / get
  EXPECT_EQ("OK", plc.command("set 1000 4660"));
  EXPECT_EQ("OK 4660", plc.command("get 1000"));
  EXPECT_EQ("OK", plc.command("set 1001 -1"));
  EXPECT_EQ("OK 4660 65535 0", plc.command("get 1000 3"));
  EXPECT_EQ("OK 21321", plc.command("get 9000"));
  EXPECT_TRUE(contains(plc.command("set 9000 1"), "ERR"));
  EXPECT_TRUE(contains(plc.command("set 9200 1"), "ERR"));
  EXPECT_TRUE(contains(plc.command("set 10 70000"), "ERR"));
  EXPECT_TRUE(contains(plc.command("get 9199 2"), "ERR"));
  EXPECT_TRUE(contains(plc.command("get"), "ERR"));
  EXPECT_TRUE(contains(plc.command("get abc"), "ERR"));

  // estop
  EXPECT_EQ("OK", plc.command("estop on"));
  rig.scan();
  EXPECT_TRUE(rig.st(10));
  EXPECT_EQ(0, rig.r(9100)) << "the stdin flag is OR-ed with D9100, not stored in it";
  EXPECT_EQ("OK", plc.command("estop off"));
  rig.scan();
  EXPECT_FALSE(rig.st(10));
  rig.w(9100, 1);
  rig.scan();
  EXPECT_TRUE(rig.st(10));
  rig.w(9100, 0);
  plc.setEstopFile(true);
  rig.scan();
  EXPECT_TRUE(rig.st(10));
  plc.setEstopFile(false);
  EXPECT_TRUE(contains(plc.command("estop"), "ERR"));
  EXPECT_TRUE(contains(plc.command("estop maybe"), "ERR"));

  // alarm
  EXPECT_EQ("OK", plc.command("alarm 4660"));
  EXPECT_EQ(4660, rig.r32(9101));
  rig.scan(2);
  EXPECT_EQ(4660, rig.r32(214));
  EXPECT_EQ("OK", plc.command("alarm sticky on"));
  EXPECT_EQ(1, rig.r(9103));
  rig.cmdBit(3, true);
  rig.scan(3);
  EXPECT_EQ(4660, rig.r32(214));
  EXPECT_EQ("OK", plc.command("alarm clear"));
  EXPECT_EQ(0, rig.r32(9101));
  rig.cmdBit(3, true);
  rig.scan(3);
  EXPECT_EQ(0, rig.r32(214));
  EXPECT_EQ("OK", plc.command("alarm sticky off"));
  EXPECT_TRUE(contains(plc.command("alarm"), "ERR"));
  EXPECT_TRUE(contains(plc.command("alarm 0"), "ERR"));

  // drop counters
  EXPECT_EQ("OK", plc.command("drop ct_write 2"));
  EXPECT_EQ("OK", plc.command("drop ct_ack 3"));
  EXPECT_EQ("OK", plc.command("drop ct_start 4"));
  EXPECT_EQ("OK", plc.command("drop move_start 5"));
  EXPECT_EQ(2, rig.r(9104));
  EXPECT_EQ(3, rig.r(9105));
  EXPECT_EQ(4, rig.r(9109));
  EXPECT_EQ(5, rig.r(9108));
  EXPECT_TRUE(contains(plc.command("drop nothing 1"), "ERR"));
  EXPECT_TRUE(contains(plc.command("drop ct_ack"), "ERR"));
  for (int reg : {9104, 9105, 9108, 9109}) rig.w(reg, 0);

  // freeze, delay, disconnect
  EXPECT_EQ("OK", plc.command("freeze on"));
  EXPECT_EQ(1, rig.r(9106));
  EXPECT_EQ("OK", plc.command("freeze off"));
  EXPECT_EQ(0, rig.r(9106));
  EXPECT_EQ("OK", plc.command("delay 25"));
  EXPECT_EQ(25, plc.responseDelayMs());
  EXPECT_EQ("OK", plc.command("delay 0"));
  EXPECT_EQ("OK", plc.command("disconnect"));
  EXPECT_TRUE(plc.takeDisconnectRequest());

  // quit and nonsense
  EXPECT_TRUE(contains(plc.command("launch missiles"), "ERR unknown command"));
  EXPECT_FALSE(plc.quitRequested());
  EXPECT_EQ("OK", plc.command("quit"));
  EXPECT_TRUE(plc.quitRequested());
}

TEST(Hooks, PosTeleportsOnlyAtRest) {
  Rig rig;
  rig.bringUp();
  EXPECT_EQ("OK", rig.plc.command("pos 10,-20,30,-40,50,-60"));
  rig.scan();
  EXPECT_FLOAT_EQ(10.0f, rig.actual(0));
  EXPECT_FLOAT_EQ(-60.0f, rig.actual(5));
  EXPECT_FLOAT_EQ(-40.0f, rig.rreal(9016));
  EXPECT_TRUE(contains(rig.plc.command("pos 1,2,3"), "ERR"));
  EXPECT_TRUE(contains(rig.plc.command("pos 1,2,3,4,5,x"), "ERR"));
  rig.pointMove(Rig::j(0, 0, 0, 0, 0, 0), 100);
  rig.scan(20);
  EXPECT_EQ("ERR axes are moving", rig.plc.command("pos 0,0,0,0,0,0"));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_EQ("OK", rig.plc.command("pos 0,0,0,0,0,1"));
}

TEST(Hooks, StateJsonHasTheContractKeys) {
  Rig rig;
  rig.bringUp();
  rig.plc.setClientCount(2);
  rig.pointMove(Rig::j(3, 0, 0, 0, 0, -1.25f), 100);
  ASSERT_TRUE(rig.motionDone());
  const std::string dump = rig.plc.command("dump");
  ASSERT_EQ(0u, dump.find("OK {"));
  const std::string json = dump.substr(3);
  EXPECT_EQ(json, rig.plc.stateJson());
  EXPECT_EQ('{', json.front());
  EXPECT_EQ('}', json.back());
  EXPECT_EQ(std::string::npos, json.find('\n'));
  for (const char* key :
       {"\"t_ms\": ", "\"scan\": ", "\"clients\": 2", "\"actual_deg\": [3,0,0,0,0,-1.25]",
        "\"command_deg\": [3,0,0,0,0,-1.25]", "\"feedrate\": [0,0,0,0,0,0]",
        "\"busy\": [false,false,false,false,false,false]", "\"status_word\": 16399", "\"alarm_code\": 0",
        "\"cmd_seq\": 11", "\"cmd_ack\": 11", "\"ct_seq\": 0", "\"ct_ack\": 0", "\"ct_start_ok\": 0",
        "\"last_reject\": 0", "\"d124\": 17", "\"d126\": 0", "\"servo_on\": true", "\"manual_mode\": true",
        "\"estop\": false", "\"stop_latch\": false", "\"start_inhibit\": false", "\"hb_alive\": true",
        "\"hb_trip\": false", "\"pause_latch\": false", "\"pause_ready\": false", "\"pause_allow\": true",
        "\"ct_owner\": false", "\"ct_running\": false", "\"ct_slot\": 0", "\"ct_slots_written\": 0", "\"x\": 1",
        "\"y\": 0", "\"counters\": {\"move_starts\": 1, \"ct_arms\": 0, \"stop_trigs\": 2, \"restarts\": 0, "
                   "\"rejects\": 0}}"}) {
    EXPECT_TRUE(contains(json, key)) << key << "\n" << json;
  }
  // t_ms = scans * scan_ms.
  const std::string t = "\"t_ms\": " + std::to_string(rig.plc.cycles() * 4) + ", \"scan\": " +
                        std::to_string(rig.plc.cycles());
  EXPECT_TRUE(contains(json, t)) << json;
}

TEST(Hooks, EventLinesCarryTheSimulatedTime) {
  Rig rig;
  rig.scan();
  ASSERT_FALSE(rig.log.empty());
  EXPECT_EQ(0u, rig.log.front().find("EVT 0 "));
  rig.scan(2);
  rig.cmdBit(2, true);
  rig.scan();
  const int i = rig.eventIndex("stop_latch retrig trig=pc_stop");
  ASSERT_GE(i, 0);
  EXPECT_EQ(0u, rig.log[static_cast<size_t>(i)].find("EVT 12 "));
}

TEST(Modbus, AWriteBetweenTwoScansIsSeenWholeByTheNextScan) {
  // The CT command block D150-D179 written in one request: the scan either
  // sees all of it or none of it (the server holds the PLC lock per request).
  Rig rig;
  rig.bringUp();
  std::vector<uint16_t> regs(30, 0);
  regs[0] = 1;       // Ct_Cmd
  regs[2] = 77;      // Ct_Seq
  regs[4] = 3;       // Ct_Slot
  for (int n = 0; n < 6; ++n) regs[static_cast<size_t>(18 + 2 * n)] = 1000;
  ASSERT_EQ(5u, req(rig.plc, writeMulti(150, regs)).size());
  EXPECT_EQ(0, rig.r32(180)) << "nothing happens before the scan";
  rig.scan();
  EXPECT_EQ(77, rig.r32(180));
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(1000, rig.plc.module().g32(plcsim::bm::posData(0, 3) + 4));
}
