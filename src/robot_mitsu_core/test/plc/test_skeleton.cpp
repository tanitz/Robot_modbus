// Skeleton test of the plc module: the contract headers compile together and
// the constants agree with plc_v3_4.st. The plc implementer adds real tests
// next to this file (test/plc/*.cpp are globbed) and may delete it.
#include <gtest/gtest.h>

#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "robot_mitsu_core/plc/modbus_client.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

using namespace rmc::plc;

TEST(PlcSkeleton, RegisterMapMatchesLadder) {
  EXPECT_EQ(reg::kTargetBase + reg::kTargetBlockCount, reg::kCmdBits);
  EXPECT_EQ(reg::kCtWriteBase + reg::kCtWriteCount, reg::kCtAck);
  EXPECT_EQ(reg::kCtReadBase + reg::kCtReadCount, 186);
  EXPECT_EQ(reg::kStatusBase + reg::kStatusCount, 222);
  EXPECT_EQ(reg::jogBit(5, true), 10);
  EXPECT_EQ(reg::jogBit(5, false), 11);
  EXPECT_EQ(reg::bit(reg::st::kProtocol34), 0x4000);
  EXPECT_NEAR(reg::kServoMaxDpsDefault, 33.3333, 1e-3);
  EXPECT_STREQ(reg::rejectText(7), "point_move target is not a valid number or outside the axis range");
  EXPECT_EQ(reg::kCtMaxPoints, 98);
}

TEST(PlcSkeleton, DriverConstructsDisconnected) {
  PlcDriver driver;
  EXPECT_EQ(driver.linkState(), LinkState::Disconnected);
  EXPECT_FALSE(driver.online());
  EXPECT_FALSE(driver.startBlocked().ok());
}
