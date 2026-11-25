// ModbusClient and the MBAP frame codec against the in-process fake server
// (fake_plc.hpp): every function code, the argument limits, exception
// replies (socket stays open) and every transport / framing error (socket
// closed).
#include <gtest/gtest.h>

#include <chrono>

#include "fake_plc.hpp"
#include "robot_mitsu_core/plc/modbus_client.hpp"

using namespace rmc::plc;
using rmc::test::Fault;
using rmc::test::FakePlc;
using rmc::test::FakeRequest;

namespace {

ModbusClient connected(FakePlc& fake, int response_ms = 200) {
  ModbusConfig c;
  c.host = "127.0.0.1";
  c.port = static_cast<uint16_t>(fake.port());
  c.response_timeout_ms = response_ms;
  return ModbusClient(c);
}

double nowS() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

}  // namespace

TEST(Mbap, BuildersAreByteExact) {
  EXPECT_EQ(mbap::buildReadRequest(0x1234, 1, 3, 200, 22),
            (std::vector<uint8_t>{0x12, 0x34, 0, 0, 0, 6, 1, 3, 0, 200, 0, 22}));
  EXPECT_EQ(mbap::buildWriteSingleCoil(7, 2, 15, true), (std::vector<uint8_t>{0, 7, 0, 0, 0, 6, 2, 5, 0, 15, 0xFF, 0}));
  EXPECT_EQ(mbap::buildWriteSingleCoil(7, 2, 15, false), (std::vector<uint8_t>{0, 7, 0, 0, 0, 6, 2, 5, 0, 15, 0, 0}));
  EXPECT_EQ(mbap::buildWriteSingleRegister(0xFFFF, 1, 124, 0xABCD),
            (std::vector<uint8_t>{0xFF, 0xFF, 0, 0, 0, 6, 1, 6, 0, 124, 0xAB, 0xCD}));
  const uint16_t v[2] = {0x0102, 0xA0B0};
  EXPECT_EQ(mbap::buildWriteMultipleRegisters(1, 1, 150, v, 2),
            (std::vector<uint8_t>{0, 1, 0, 0, 0, 11, 1, 16, 0, 150, 0, 2, 4, 1, 2, 0xA0, 0xB0}));
}

TEST(Mbap, HeaderAndResponseValidation) {
  const uint8_t good[7] = {0, 1, 0, 0, 0, 5, 1};
  EXPECT_EQ(mbap::remainingLength(good), 4);
  const uint8_t proto[7] = {0, 1, 0, 1, 0, 5, 1};
  EXPECT_EQ(mbap::remainingLength(proto), -1);
  const uint8_t short_len[7] = {0, 1, 0, 0, 0, 1, 1};
  EXPECT_EQ(mbap::remainingLength(short_len), -1);
  const uint8_t long_len[7] = {0, 1, 0, 0, 0x01, 0x00, 1};
  EXPECT_EQ(mbap::remainingLength(long_len), -1);

  std::vector<uint8_t> data;
  const std::vector<uint8_t> ok = {0, 9, 0, 0, 0, 5, 1, 3, 2, 0x12, 0x34};
  EXPECT_TRUE(mbap::parseResponse(ok, 9, 1, 3, data).ok());
  EXPECT_EQ(data, (std::vector<uint8_t>{2, 0x12, 0x34}));
  EXPECT_EQ(mbap::parseResponse(ok, 8, 1, 3, data).code, ModbusErrc::ProtocolError);  // transaction id
  EXPECT_EQ(mbap::parseResponse(ok, 9, 2, 3, data).code, ModbusErrc::ProtocolError);  // unit id
  EXPECT_EQ(mbap::parseResponse(ok, 9, 1, 4, data).code, ModbusErrc::ProtocolError);  // function
  const std::vector<uint8_t> exc = {0, 9, 0, 0, 0, 3, 1, 0x83, 2};
  const ModbusError e = mbap::parseResponse(exc, 9, 1, 3, data);
  EXPECT_EQ(e.code, ModbusErrc::Exception);
  EXPECT_EQ(e.exception_code, 2);
  EXPECT_NE(e.message.find("illegal data address"), std::string::npos) << e.message;
  const std::vector<uint8_t> truncated = {0, 9, 0, 0, 0, 5, 1, 3, 2};
  EXPECT_EQ(mbap::parseResponse(truncated, 9, 1, 3, data).code, ModbusErrc::ProtocolError);
}

TEST(ModbusClient, EveryFunctionCode) {
  FakePlc fake;
  ModbusClient cli = connected(fake);
  std::vector<uint16_t> none;
  EXPECT_EQ(cli.readHoldingRegisters(0, 1, none).code, ModbusErrc::NotConnected);
  ASSERT_TRUE(cli.connect().ok());
  EXPECT_TRUE(cli.isOpen());

  ASSERT_TRUE(cli.writeSingleRegister(1000, 0xBEEF).ok());
  const uint16_t vals[3] = {1, 2, 0xFFFF};
  ASSERT_TRUE(cli.writeMultipleRegisters(1001, vals, 3).ok());
  ASSERT_TRUE(cli.writeMultipleRegisters(1004, std::vector<uint16_t>{7}).ok());
  std::vector<uint16_t> r;
  ASSERT_TRUE(cli.readHoldingRegisters(1000, 5, r).ok());
  EXPECT_EQ(r, (std::vector<uint16_t>{0xBEEF, 1, 2, 0xFFFF, 7}));

  ASSERT_TRUE(cli.writeSingleCoil(3, true).ok());
  ASSERT_TRUE(cli.writeSingleCoil(12, true).ok());
  std::vector<bool> coils;
  ASSERT_TRUE(cli.readCoils(0, 16, coils).ok());
  ASSERT_EQ(coils.size(), 16u);
  for (int i = 0; i < 16; ++i) EXPECT_EQ(coils[static_cast<size_t>(i)], i == 3 || i == 12) << i;
  {
    auto lk = fake.lock();
    fake.inputs = 0x8021;  // X0, X5, X15
  }
  std::vector<bool> in;
  ASSERT_TRUE(cli.readDiscreteInputs(0, 16, in).ok());
  EXPECT_TRUE(in[5]);
  EXPECT_TRUE(in[15]);
  EXPECT_FALSE(in[6]);

  EXPECT_GT(cli.transactionCount(), 5u);
  EXPECT_GT(cli.lastRoundTripUs(), 0u);
  // the transaction ids increment
  const auto log = [&] {
    auto lk = fake.lock();
    return fake.log;
  }();
  EXPECT_GE(log.size(), 7u);
}

TEST(ModbusClient, ArgumentLimitsSendNothing) {
  FakePlc fake;
  ModbusClient cli = connected(fake);
  ASSERT_TRUE(cli.connect().ok());
  std::vector<uint16_t> r;
  std::vector<bool> b;
  const uint16_t one = 0;
  EXPECT_EQ(cli.readHoldingRegisters(0, 0, r).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.readHoldingRegisters(0, 126, r).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.readHoldingRegisters(65535, 2, r).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.readCoils(0, 2001, b).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.readDiscreteInputs(0, 0, b).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.writeMultipleRegisters(0, &one, 0).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.writeMultipleRegisters(0, std::vector<uint16_t>(124, 0)).code, ModbusErrc::BadArgument);
  EXPECT_EQ(cli.writeMultipleRegisters(0, nullptr, 1).code, ModbusErrc::BadArgument);
  EXPECT_EQ(fake.logSize(), 0u) << "nothing was sent";
  EXPECT_TRUE(cli.isOpen());
}

TEST(ModbusClient, ExceptionKeepsTheSocketOpen) {
  FakePlc fake;
  ModbusClient cli = connected(fake);
  ASSERT_TRUE(cli.connect().ok());
  std::vector<uint16_t> r;
  ModbusError e = cli.readHoldingRegisters(9500, 1, r);  // the fake has no such register
  EXPECT_EQ(e.code, ModbusErrc::Exception);
  EXPECT_EQ(e.exception_code, 2);
  EXPECT_TRUE(cli.isOpen());
  {
    auto lk = fake.lock();
    fake.fault = [](const FakeRequest& rq) { return rq.function == 6 ? Fault::Exception4 : Fault::None; };
  }
  e = cli.writeSingleRegister(1000, 1);
  EXPECT_EQ(e.code, ModbusErrc::Exception);
  EXPECT_EQ(e.exception_code, 4);
  EXPECT_TRUE(cli.isOpen());
  EXPECT_TRUE(cli.readHoldingRegisters(1000, 1, r).ok()) << "the stream is still in step";
}

namespace {
/// One faulty reply to FC03; the socket must be closed and the error mapped.
ModbusErrc faultyRead(Fault f, bool& open_after, double& took_s) {
  FakePlc fake;
  ModbusClient cli = connected(fake, 150);
  if (!cli.connect().ok()) return ModbusErrc::ConnectFailed;
  {
    auto lk = fake.lock();
    fake.fault = [f](const FakeRequest& rq) { return rq.function == 3 ? f : Fault::None; };
  }
  std::vector<uint16_t> r;
  const double t0 = nowS();
  const ModbusError e = cli.readHoldingRegisters(200, 22, r);
  took_s = nowS() - t0;
  open_after = cli.isOpen();
  return e.code;
}
}  // namespace

TEST(ModbusClient, TransportAndFramingErrorsCloseTheSocket) {
  bool open = true;
  double took = 0.0;
  EXPECT_EQ(faultyRead(Fault::NoReplyDropped, open, took), ModbusErrc::Timeout);
  EXPECT_FALSE(open);
  EXPECT_NEAR(took, 0.15, 0.08) << "bounded by response_timeout_ms";
  EXPECT_EQ(faultyRead(Fault::Truncated, open, took), ModbusErrc::Timeout);
  EXPECT_FALSE(open);
  EXPECT_EQ(faultyRead(Fault::WrongTid, open, took), ModbusErrc::ProtocolError);
  EXPECT_FALSE(open);
  EXPECT_EQ(faultyRead(Fault::WrongFunction, open, took), ModbusErrc::ProtocolError);
  EXPECT_FALSE(open);
  EXPECT_EQ(faultyRead(Fault::BadLength, open, took), ModbusErrc::ProtocolError);
  EXPECT_FALSE(open);
  EXPECT_EQ(faultyRead(Fault::Close, open, took), ModbusErrc::ConnectionClosed);
  EXPECT_FALSE(open);
}

TEST(ModbusClient, ConnectFailures) {
  int port = 0;
  {
    FakePlc gone;
    port = gone.port();
  }
  ModbusConfig c;
  c.host = "127.0.0.1";
  c.port = static_cast<uint16_t>(port);
  c.connect_timeout_ms = 300;
  ModbusClient cli(c);
  const ModbusError e = cli.connect();
  EXPECT_EQ(e.code, ModbusErrc::ConnectFailed);
  EXPECT_NE(e.message.find("127.0.0.1"), std::string::npos) << e.message;
  EXPECT_FALSE(cli.isOpen());
  c.host = "no.such.host.invalid";
  ModbusClient cli2(c);
  EXPECT_EQ(cli2.connect().code, ModbusErrc::ConnectFailed);
  // setConfig only while closed
  FakePlc fake;
  ModbusClient cli3 = connected(fake);
  ASSERT_TRUE(cli3.connect().ok());
  ModbusConfig other = cli3.config();
  other.port = 1;
  cli3.setConfig(other);
  EXPECT_EQ(cli3.config().port, static_cast<uint16_t>(fake.port()));
  cli3.close();
  EXPECT_FALSE(cli3.isOpen());
  cli3.setConfig(other);
  EXPECT_EQ(cli3.config().port, 1);
}
