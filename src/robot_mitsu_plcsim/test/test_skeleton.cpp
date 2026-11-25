// Command line parsing (options.hpp) and how the options and the
// environment become the PLC configuration.
#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <vector>

#include "options.hpp"
#include "runtime.hpp"

namespace {
bool parse(std::vector<std::string> args, plcsim::Options& opt, std::string* error = nullptr) {
  std::vector<char*> argv;
  std::string prog = "robot_mitsu_plcsim";
  argv.push_back(&prog[0]);
  for (std::string& a : args) argv.push_back(&a[0]);
  std::string err;
  const bool ok = plcsim::parseOptions(static_cast<int>(argv.size()), argv.data(), opt, err);
  if (error != nullptr) *error = err;
  return ok;
}
}  // namespace

TEST(PlcsimOptions, AccelIsAModelSwitchWithTheEnvironmentAsFallback) {
  ::unsetenv("PLCSIM_ACCEL_DEG_S2");
  {
    plcsim::Options opt;
    ASSERT_TRUE(parse({}, opt));
    EXPECT_DOUBLE_EQ(0.0, opt.accel_deg_s2) << "not given";
    EXPECT_DOUBLE_EQ(400.0, plcsim::plcConfigFromOptions(opt).module.accel_deg_s2) << "model default";
  }
  {
    plcsim::Options opt;
    ASSERT_TRUE(parse({"--accel", "125.5"}, opt));
    EXPECT_DOUBLE_EQ(125.5, plcsim::plcConfigFromOptions(opt).module.accel_deg_s2);
  }
  ::setenv("PLCSIM_ACCEL_DEG_S2", "90", 1);
  {
    plcsim::Options opt;
    ASSERT_TRUE(parse({}, opt));
    EXPECT_DOUBLE_EQ(90.0, plcsim::plcConfigFromOptions(opt).module.accel_deg_s2) << "environment";
    ASSERT_TRUE(parse({"--accel", "1000"}, opt));
    EXPECT_DOUBLE_EQ(1000.0, plcsim::plcConfigFromOptions(opt).module.accel_deg_s2) << "the option wins";
  }
  ::setenv("PLCSIM_ACCEL_DEG_S2", "garbage", 1);
  {
    plcsim::Options opt;
    ASSERT_TRUE(parse({}, opt));
    EXPECT_DOUBLE_EQ(400.0, plcsim::plcConfigFromOptions(opt).module.accel_deg_s2) << "an unusable value is ignored";
  }
  ::unsetenv("PLCSIM_ACCEL_DEG_S2");
  for (const char* bad : {"0", "0.5", "-1", "100001", "x", "nan", "inf", ""}) {
    plcsim::Options opt;
    std::string error;
    EXPECT_FALSE(parse({"--accel", bad}, opt, &error)) << "--accel '" << bad << "'";
    EXPECT_NE(std::string::npos, error.find("--accel")) << error;
  }
  plcsim::Options opt;
  std::string error;
  EXPECT_FALSE(parse({"--accel"}, opt, &error));
  EXPECT_NE(std::string::npos, plcsim::usage().find("--accel"));
}

TEST(PlcsimOptions, EnvironmentSelectsTheRetainReading) {
  plcsim::Options opt;
  ::unsetenv("PLCSIM_RETAIN_SCAN_COUNTER");
  EXPECT_FALSE(plcsim::plcConfigFromOptions(opt).retain_scan_counter);
  ::setenv("PLCSIM_RETAIN_SCAN_COUNTER", "1", 1);
  EXPECT_TRUE(plcsim::plcConfigFromOptions(opt).retain_scan_counter);
  ::setenv("PLCSIM_RETAIN_SCAN_COUNTER", "0", 1);
  EXPECT_FALSE(plcsim::plcConfigFromOptions(opt).retain_scan_counter);
  ::unsetenv("PLCSIM_RETAIN_SCAN_COUNTER");
}

TEST(PlcsimOptions, NumbersMustBeFinite) {
  plcsim::Options opt;
  EXPECT_FALSE(parse({"--scan-ms", "nan"}, opt));
  EXPECT_FALSE(parse({"--time-scale", "inf"}, opt));
  EXPECT_FALSE(parse({"--start", "1,2,3,4,5,nan"}, opt));
  EXPECT_FALSE(parse({"--start", "1,2,3,4,5,1e30"}, opt)) << "beyond the DINT feed value";
  EXPECT_TRUE(parse({"--start", "1,2,3,4,5,-361"}, opt));
  EXPECT_DOUBLE_EQ(-361.0, opt.start_deg[5]);
}

TEST(PlcsimSkeleton, DefaultOptions) {
  plcsim::Options opt;
  std::string error;
  char prog[] = "robot_mitsu_plcsim";
  char* argv[] = {prog};
  ASSERT_TRUE(plcsim::parseOptions(1, argv, opt, error)) << error;
  EXPECT_EQ(opt.port, 1502);
  EXPECT_EQ(opt.bind, "127.0.0.1");
  EXPECT_DOUBLE_EQ(opt.scan_ms, 4.0);
}

TEST(PlcsimSkeleton, ParsesTheContractOptions) {
  plcsim::Options opt;
  std::string error;
  char a0[] = "robot_mitsu_plcsim", a1[] = "--port", a2[] = "0", a3[] = "--scan-ms", a4[] = "2", a5[] = "--start",
       a6[] = "1,2,3,4,5,6", a7[] = "--estop-file", a8[] = "/tmp/x", a9[] = "--no-stdin";
  char* argv[] = {a0, a1, a2, a3, a4, a5, a6, a7, a8, a9};
  ASSERT_TRUE(plcsim::parseOptions(10, argv, opt, error)) << error;
  EXPECT_EQ(opt.port, 0);
  EXPECT_DOUBLE_EQ(opt.scan_ms, 2.0);
  EXPECT_DOUBLE_EQ(opt.start_deg[5], 6.0);
  EXPECT_EQ(opt.estop_file, "/tmp/x");
  EXPECT_TRUE(opt.no_stdin);
  char b1[] = "--bogus";
  char* bad[] = {a0, b1};
  EXPECT_FALSE(plcsim::parseOptions(2, bad, opt, error));
}
