// app/config.hpp: defaults, parsing + validation, the example file, the
// command line, run-time settings, the config -> module mappings.
#include <gtest/gtest.h>

#include <sys/stat.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include <nlohmann/json.hpp>

#include "fakes.hpp"
#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/config.hpp"

using namespace rmc;
using namespace rmc::app;
using nlohmann::json;
using rmc::apptest::TempDir;

namespace {

std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}
void writeFile(const std::string& path, const std::string& text) {
  std::ofstream out(path, std::ios::binary);
  out << text;
}

/// Every leaf key path of a JSON object ("server.port").
void leafKeys(const json& j, const std::string& prefix, std::vector<std::string>& out) {
  for (auto it = j.begin(); it != j.end(); ++it) {
    const std::string path = prefix.empty() ? it.key() : prefix + "." + it.key();
    if (it.value().is_object()) leafKeys(it.value(), path, out);
    else out.push_back(path);
  }
}

}  // namespace

TEST(Config, DefaultsAreTheDocumentedOnes) {
  const CoreConfig c = defaultConfig();
  EXPECT_EQ(c.plc.ip, "192.168.3.250");
  EXPECT_EQ(c.plc.port, 502);
  EXPECT_FALSE(c.plc.auto_connect);
  EXPECT_FALSE(c.sim.enabled);
  EXPECT_EQ(c.sim.port, 1502);
  EXPECT_EQ(c.server.listen_address, "127.0.0.1");
  EXPECT_EQ(c.server.port, 8080);
  EXPECT_EQ(c.server.local_role, "operator");
  EXPECT_EQ(c.state_rate_hz, 20);
  EXPECT_TRUE(listenIsLoopback(c));
}

TEST(Config, EmptyObjectKeepsEveryDefault) {
  const Result<CoreConfig> parsed = parseConfig("{}");
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  EXPECT_EQ(configToJson(parsed.value()), configToJson(defaultConfig()));
}

// The example file shows EVERY key with its default: it must parse, give
// exactly the defaults, and name exactly the keys configToJson() prints.
TEST(Config, ExampleFileIsCompleteAndEqualsTheDefaults) {
  const std::string path = std::string(RMC_SOURCE_DIR) + "/config/core.example.json";
  const Result<CoreConfig> loaded = loadConfigFile(path);
  ASSERT_TRUE(loaded.ok()) << loaded.message();
  EXPECT_EQ(loaded.value().config_file, path);
  const json from_file = configToJson(loaded.value());
  const json defaults = configToJson(defaultConfig());
  EXPECT_EQ(from_file, defaults) << from_file.diff(from_file, defaults).dump(1);

  const json raw = json::parse(readFile(path), nullptr, true, true);
  std::vector<std::string> in_file, in_code;
  leafKeys(raw, "", in_file);
  leafKeys(defaults, "", in_code);
  std::sort(in_file.begin(), in_file.end());
  std::sort(in_code.begin(), in_code.end());
  EXPECT_EQ(in_file, in_code) << "config/core.example.json and configToJson() name different keys";
}

TEST(Config, RoundTripOfEverySetting) {
  // change EVERY setting away from its default, print, parse again
  json j = configToJson(defaultConfig());
  std::function<void(json&, const std::string&)> mutate = [&](json& node, const std::string& key) {
    if (node.is_object()) {
      for (auto it = node.begin(); it != node.end(); ++it) mutate(it.value(), it.key());
    } else if (node.is_boolean()) {
      node = !node.get<bool>();
    } else if (node.is_number_integer()) {
      node = node.get<int>() + 1;
    } else if (node.is_number_float()) {
      node = node.get<double>() - 0.5;
    } else if (node.is_string()) {
      node = key == "local_role" ? "viewer" : key == "node_name" ? "core2" : key == "ip" || key == "host" ? "10.1.2.3"
                                                                                                          : "x" + node.get<std::string>();
    } else if (node.is_array()) {
      for (auto& e : node) e = !e.get<bool>();
    }
  };
  mutate(j, "");
  j["server"]["listen_address"] = "127.0.0.2";
  j["motion"]["max_speed_pct"] = 99;
  const Result<CoreConfig> parsed = parseConfig(j.dump());
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  EXPECT_EQ(configToJson(parsed.value()), j);
  EXPECT_NE(configToJson(parsed.value()), configToJson(defaultConfig()));
}

TEST(Config, CommentsAreAllowed) {
  const Result<CoreConfig> parsed = parseConfig("// head\n{ /* block */ \"state_rate_hz\": 10 // tail\n}");
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  EXPECT_EQ(parsed.value().state_rate_hz, 10);
}

TEST(Config, ParseErrorsNameTheKey) {
  struct Case {
    const char* text;
    const char* expect;  ///< must appear in the message
  };
  const Case cases[] = {
      {"", "not valid JSON"},
      {"{", "not valid JSON"},
      {"[1,2]", "top level must be an object"},
      {"42", "top level must be an object"},
      {R"({"sever": {}})", "sever: unknown key"},
      {R"({"server": {"prot": 1}})", "server.prot: unknown key"},
      {R"({"server": 5})", "server: must be an object"},
      {R"({"server": {"port": 0}})", "server.port: must be a whole number 1..65535"},
      {R"({"server": {"port": 65536}})", "server.port: must be a whole number 1..65535"},
      {R"({"server": {"port": "8080"}})", "server.port: must be a whole number 1..65535"},
      {R"({"server": {"port": 80.5}})", "server.port: must be a whole number 1..65535"},
      {R"({"server": {"port": true}})", "server.port: must be a whole number 1..65535"},
      {R"({"server": {"port": 99999999999999999999}})", "server.port"},
      {R"({"server": {"tls": 1}})", "server.tls: must be true or false"},
      {R"({"server": {"local_role": "admin"}})", "server.local_role: must be one of none, viewer, operator, engineer"},
      {R"({"server": {"command_threads": 1}})", "server.command_threads: must be a whole number 2..32"},
      {R"({"server": {"listen_address": ""}})", "server.listen_address: must not be empty"},
      {R"({"plc": {"ip": 5}})", "plc.ip: must be a text"},
      {R"({"plc": {"ip": "a b"}})", "plc.ip: must be an IP address or a host name"},
      {R"({"plc": {"invert": [true, false]}})", "plc.invert: must be a list of 6"},
      {R"({"plc": {"invert": [1,0,1,0,1,0]}})", "plc.invert: must be a list of 6"},
      {R"({"plc": {"servo_max_dps": 0}})", "plc.servo_max_dps: must be a number 1..100"},
      {R"({"plc": {"servo_max_dps": "fast"}})", "plc.servo_max_dps: must be a number 1..100"},
      {R"({"plc": {"unit_id": 256}})", "plc.unit_id: must be a whole number 0..255"},
      {R"({"plc": {"unit_id": -1}})", "plc.unit_id: must be a whole number 0..255"},
      {R"({"sim": {"enabled": "yes"}})", "sim.enabled: must be true or false"},
      {R"({"motion": {"max_speed_pct": 101}})", "motion.max_speed_pct: must be a whole number 1..100"},
      {R"({"motion": {"cart_speed_mms_max": 251}})", "motion.cart_speed_mms_max: must be a number 1..250"},
      {R"({"motion": {"jog_keepalive_timeout_ms": 100}})", "motion.jog_keepalive_timeout_ms: must be a whole number 150..2000"},
      {R"({"ros": {"node_name": "9lives"}})", "ros.node_name"},
      {R"({"ros": {"fk_timeout_ms": null}})", "ros.fk_timeout_ms: must be a whole number"},
      {R"({"paths": {"data_dir": ""}})", "paths.data_dir: must not be empty"},
      {R"({"state_rate_hz": 0})", "state_rate_hz: must be a whole number 1..100"},
      {R"({"state_rate_hz": 20, "extra": 1})", "extra: unknown key"},
  };
  for (const Case& c : cases) {
    const Result<CoreConfig> parsed = parseConfig(c.text);
    ASSERT_FALSE(parsed.ok()) << c.text;
    EXPECT_EQ(parsed.code(), err::kInvalidFile) << c.text;
    EXPECT_NE(parsed.message().find(c.expect), std::string::npos) << c.text << "\n -> " << parsed.message();
  }
}

TEST(Config, LoadFileErrors) {
  const Result<CoreConfig> missing = loadConfigFile("/nonexistent/dir/core.json");
  ASSERT_FALSE(missing.ok());
  EXPECT_EQ(missing.code(), err::kIo);
  EXPECT_NE(missing.message().find("/nonexistent/dir/core.json"), std::string::npos);

  TempDir dir;
  const std::string path = dir.path() + "/core.json";
  writeFile(path, R"({"plc": {"port": "x"}})");
  const Result<CoreConfig> bad = loadConfigFile(path);
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.code(), err::kInvalidFile);
  EXPECT_NE(bad.message().find(path), std::string::npos);
  EXPECT_NE(bad.message().find("plc.port"), std::string::npos);
}

TEST(Config, ResolveFillsThePaths) {
  ::setenv("HOME", "/home/tester", 1);
  CoreConfig c = defaultConfig();
  c.server.web_root = "~/web";
  c.paths.urdf_file = "/opt/robot.urdf";
  c.paths.meshes_dir = "/opt/meshes/";
  ASSERT_TRUE(resolveConfig(c).ok());
  EXPECT_EQ(c.paths.data_dir, "/home/tester/Robot_mitsu");
  EXPECT_EQ(c.paths.programs_dir, "/home/tester/Robot_mitsu/programs");
  EXPECT_EQ(c.paths.variable_dir, "/home/tester/Robot_mitsu/variable");
  EXPECT_EQ(c.paths.logs_dir, "/home/tester/Robot_mitsu/logs");
  EXPECT_EQ(c.paths.motion_logs_dir, "/home/tester/Robot_mitsu/motion_logs");
  EXPECT_EQ(c.server.users_file, "/home/tester/.config/robot_mitsu_core/users.json");
  EXPECT_EQ(c.server.web_root, "/home/tester/web");
  EXPECT_EQ(c.paths.meshes_dir, "/opt/meshes");
  // idempotent
  const json once = configToJson(c);
  ASSERT_TRUE(resolveConfig(c).ok());
  EXPECT_EQ(configToJson(c), once);

  CoreConfig d = defaultConfig();
  d.paths.data_dir = "/data/cell/";
  d.paths.programs_dir = "~/progs";
  ASSERT_TRUE(resolveConfig(d).ok());
  EXPECT_EQ(d.paths.data_dir, "/data/cell");
  EXPECT_EQ(d.paths.programs_dir, "/home/tester/progs");
  EXPECT_EQ(d.paths.variable_dir, "/data/cell/variable");
}

TEST(Config, ResolveCrossFieldRules) {
  const auto refused = [](const std::function<void(CoreConfig&)>& change, const char* expect) {
    CoreConfig c = defaultConfig();
    c.paths.data_dir = "/tmp/x";
    change(c);
    const Status st = resolveConfig(c);
    EXPECT_FALSE(st.ok()) << expect;
    EXPECT_EQ(st.code, err::kInvalidFile) << expect;
    EXPECT_NE(st.message.find(expect), std::string::npos) << st.message;
  };
  refused([](CoreConfig& c) { c.server.tls = true; }, "server.tls: needs server.tls_cert and server.tls_key");
  refused([](CoreConfig& c) { c.server.listen_address = "0.0.0.0"; }, "server.listen_address");
  refused([](CoreConfig& c) { c.server.listen_address = "192.168.3.10"; }, "allow_insecure_remote");
  refused([](CoreConfig& c) { c.server.listen_address = "localhost"; }, "not a loopback IP");
  refused([](CoreConfig& c) { c.server.local_role = "root"; }, "server.local_role");
  refused([](CoreConfig& c) { c.server.command_threads = 1; }, "server.command_threads");
  refused([](CoreConfig& c) { c.server.port = 70000; }, "server.port");
  refused([](CoreConfig& c) { c.server.max_clients_per_user = 99; }, "server.max_clients_per_user");
  refused([](CoreConfig& c) { c.motion.default_speed_pct = 80; c.motion.max_speed_pct = 50; },
          "motion.default_speed_pct");
  refused([](CoreConfig& c) { c.motion.cart_speed_mms_max = 20.0; }, "motion.cart_speed_mms_default");
  refused([](CoreConfig& c) { c.plc.status_period_busy_ms = 5; }, "plc.status_period_busy_ms");
  refused([](CoreConfig& c) { c.paths.data_dir = ""; }, "paths.data_dir");

  // the allowed non-loopback set-ups
  CoreConfig tls = defaultConfig();
  tls.paths.data_dir = "/tmp/x";
  tls.server.listen_address = "0.0.0.0";
  tls.server.tls = true;
  tls.server.tls_cert = "/etc/c.pem";
  tls.server.tls_key = "/etc/k.pem";
  EXPECT_TRUE(resolveConfig(tls).ok());
  EXPECT_FALSE(listenIsLoopback(tls));
  CoreConfig plain = defaultConfig();
  plain.paths.data_dir = "/tmp/x";
  plain.server.listen_address = "192.168.3.10";
  plain.server.allow_insecure_remote = true;
  EXPECT_TRUE(resolveConfig(plain).ok());
  for (const char* loop : {"127.0.0.1", "127.8.9.10", "::1"}) {
    CoreConfig c = defaultConfig();
    c.paths.data_dir = "/tmp/x";
    c.server.listen_address = loop;
    EXPECT_TRUE(resolveConfig(c).ok()) << loop;
    EXPECT_TRUE(listenIsLoopback(c)) << loop;
  }
}

TEST(Config, CommandLine) {
  const Result<CliOptions> cli = parseCli({"--config", "/etc/core.json", "--sim", "--sim-port", "1602", "--listen",
                                           "127.0.0.9", "--port=9090", "--data-dir", "/data", "--plc-ip", "10.0.0.5",
                                           "--plc-port", "1502", "--auto-connect"});
  ASSERT_TRUE(cli.ok()) << cli.message();
  EXPECT_EQ(cli.value().config_path, "/etc/core.json");
  EXPECT_FALSE(cli.value().help);
  EXPECT_FALSE(cli.value().print_config);
  CoreConfig c = defaultConfig();
  ASSERT_TRUE(applyCli(c, cli.value()).ok());
  EXPECT_TRUE(c.sim.enabled);
  EXPECT_EQ(c.sim.port, 1602);
  EXPECT_EQ(c.server.listen_address, "127.0.0.9");
  EXPECT_EQ(c.server.port, 9090);
  EXPECT_EQ(c.paths.data_dir, "/data");
  EXPECT_EQ(c.plc.ip, "10.0.0.5");
  EXPECT_EQ(c.plc.port, 1502);
  EXPECT_TRUE(c.plc.auto_connect);

  // later flags win; --no-sim
  const Result<CliOptions> both = parseCli({"--sim", "--no-sim"});
  ASSERT_TRUE(both.ok());
  CoreConfig d = defaultConfig();
  d.sim.enabled = true;
  ASSERT_TRUE(applyCli(d, both.value()).ok());
  EXPECT_FALSE(d.sim.enabled);

  EXPECT_TRUE(parseCli({"--help"}).value().help);
  EXPECT_TRUE(parseCli({"-h"}).value().help);
  EXPECT_TRUE(parseCli({"--print-config"}).value().print_config);
  EXPECT_TRUE(parseCli({}).ok());
}

TEST(Config, CommandLineErrors) {
  for (const std::vector<std::string>& args : std::vector<std::vector<std::string>>{
           {"--bogus"}, {"extra"}, {"--port"}, {"--config"}, {"--sim=1"}, {"--config", ""}}) {
    const Result<CliOptions> cli = parseCli(args);
    EXPECT_FALSE(cli.ok()) << args[0];
    EXPECT_EQ(cli.code(), err::kBadArgs);
  }
  const auto apply_fails = [](const std::vector<std::string>& args, const char* expect) {
    const Result<CliOptions> cli = parseCli(args);
    ASSERT_TRUE(cli.ok());
    CoreConfig c = defaultConfig();
    const json before = configToJson(c);
    const Status st = applyCli(c, cli.value());
    EXPECT_EQ(st.code, err::kBadArgs) << expect;
    EXPECT_NE(st.message.find(expect), std::string::npos) << st.message;
    EXPECT_EQ(configToJson(c), before) << "nothing is applied on an error";
  };
  apply_fails({"--plc-ip", "10.0.0.1", "--port", "abc"}, "--port");
  apply_fails({"--port", "0"}, "--port");
  apply_fails({"--sim-port", "70000"}, "--sim-port");
  apply_fails({"--plc-port", "12x"}, "--plc-port");
  apply_fails({"--plc-ip", "a b"}, "--plc-ip");
}

TEST(Config, DataDirOnTheCommandLineMovesTheDerivedDirectories) {
  ::setenv("HOME", "/home/tester", 1);
  CoreConfig c = defaultConfig();
  ASSERT_TRUE(resolveConfig(c).ok());
  ASSERT_EQ(c.paths.programs_dir, "/home/tester/Robot_mitsu/programs");
  ASSERT_TRUE(applyCli(c, parseCli({"--data-dir", "/srv/cell"}).value()).ok());
  ASSERT_TRUE(resolveConfig(c).ok());
  EXPECT_EQ(c.paths.data_dir, "/srv/cell");
  EXPECT_EQ(c.paths.programs_dir, "/srv/cell/programs");
  EXPECT_EQ(c.paths.motion_logs_dir, "/srv/cell/motion_logs");
}

TEST(Config, RuntimeSettingsPatch) {
  RuntimeSettings s = runtimeSettingsOf(defaultConfig());
  EXPECT_EQ(s.plc_ip, "192.168.3.250");
  ASSERT_TRUE(patchRuntimeSettings(s, json{{"plc_ip", "10.0.0.7"},
                                           {"plc_port", 1502},
                                           {"plc_unit_id", 3},
                                           {"plc_auto_connect", true},
                                           {"servo_max_dps", 40.5},
                                           {"default_speed_pct", 15},
                                           {"cart_speed_mms_default", 80}})
                  .ok());
  CoreConfig c = defaultConfig();
  applyRuntimeSettings(c, s);
  EXPECT_EQ(c.plc.ip, "10.0.0.7");
  EXPECT_EQ(c.plc.port, 1502);
  EXPECT_EQ(c.plc.unit_id, 3);
  EXPECT_TRUE(c.plc.auto_connect);
  EXPECT_DOUBLE_EQ(c.plc.servo_max_dps, 40.5);
  EXPECT_EQ(c.motion.default_speed_pct, 15);
  EXPECT_DOUBLE_EQ(c.motion.cart_speed_mms_default, 80.0);
  EXPECT_EQ(runtimeSettingsToJson(runtimeSettingsOf(c)), runtimeSettingsToJson(s));
  EXPECT_TRUE(patchRuntimeSettings(s, json::object()).ok());

  const json bad[] = {
      json{{"plc_port", 0}},         json{{"plc_port", 65536}},          json{{"plc_port", "502"}},
      json{{"plc_port", 502.0}},     json{{"plc_unit_id", 256}},         json{{"plc_unit_id", -1}},
      json{{"plc_auto_connect", 1}}, json{{"servo_max_dps", 0.5}},       json{{"servo_max_dps", 100.5}},
      json{{"servo_max_dps", "x"}},  json{{"default_speed_pct", 0}},     json{{"default_speed_pct", 101}},
      json{{"default_speed_pct", 30.5}}, json{{"cart_speed_mms_default", 0}}, json{{"cart_speed_mms_default", 251}},
      json{{"plc_ip", ""}},          json{{"plc_ip", 7}},                json{{"plc_ip", "a/b"}},
      json{{"nope", 1}},             json{{"plc_port", 1502}, {"default_speed_pct", 0}},
      json::array(),                 json(5),
  };
  for (const json& patch : bad) {
    RuntimeSettings t = s;
    const Status st = patchRuntimeSettings(t, patch);
    EXPECT_EQ(st.code, err::kBadArgs) << patch.dump();
    EXPECT_EQ(runtimeSettingsToJson(t), runtimeSettingsToJson(s)) << "all-or-nothing: " << patch.dump();
    if (patch.is_object() && patch.size() == 1) {
      EXPECT_NE(st.message.find(patch.begin().key()), std::string::npos) << st.message;
    }
  }
}

TEST(Config, RuntimeSettingsFile) {
  TempDir dir;
  CoreConfig c = defaultConfig();
  c.paths.data_dir = dir.path();
  ASSERT_TRUE(resolveConfig(c).ok());

  // no file: first run
  Status st = loadRuntimeSettings(c);
  EXPECT_TRUE(st.ok());
  EXPECT_TRUE(st.message.empty());
  EXPECT_EQ(c.plc.ip, "192.168.3.250");

  // save, then a fresh config picks it up
  c.plc.ip = "10.9.8.7";
  c.plc.port = 1502;
  c.motion.default_speed_pct = 12;
  ASSERT_TRUE(saveRuntimeSettings(c).ok());
  const std::string path = dir.path() + "/settings.json";
  ASSERT_TRUE(std::filesystem::exists(path));
  CoreConfig fresh = defaultConfig();
  fresh.paths.data_dir = dir.path();
  ASSERT_TRUE(resolveConfig(fresh).ok());
  st = loadRuntimeSettings(fresh);
  EXPECT_TRUE(st.ok());
  EXPECT_TRUE(st.message.empty()) << st.message;
  EXPECT_EQ(fresh.plc.ip, "10.9.8.7");
  EXPECT_EQ(fresh.plc.port, 1502);
  EXPECT_EQ(fresh.motion.default_speed_pct, 12);
  // no temp file is left behind
  int entries = 0;
  for (const auto& e : std::filesystem::directory_iterator(dir.path())) {
    (void)e;
    ++entries;
  }
  EXPECT_EQ(entries, 1);

  // corrupt: ignored with a warning (still ok), the config file's values stay
  for (const char* text : {"{ not json", "[1,2,3]", R"({"plc_port": "x"})", R"({"unknown": 1})", ""}) {
    writeFile(path, text);
    CoreConfig again = defaultConfig();
    again.paths.data_dir = dir.path();
    ASSERT_TRUE(resolveConfig(again).ok());
    st = loadRuntimeSettings(again);
    EXPECT_TRUE(st.ok()) << text;
    EXPECT_FALSE(st.message.empty()) << "a warning for: " << text;
    EXPECT_EQ(again.plc.ip, "192.168.3.250") << text;
    EXPECT_EQ(again.plc.port, 502) << text;
  }
}

TEST(Config, SaveRuntimeSettingsReportsAnIoError) {
  CoreConfig c = defaultConfig();
  c.paths.data_dir = "/proc/rmc_no_such_dir";
  const Status st = saveRuntimeSettings(c);
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("NOT saved"), std::string::npos);
}

TEST(Config, ModuleMappings) {
  CoreConfig c = defaultConfig();
  c.plc.ip = "10.0.0.1";
  c.plc.port = 5020;
  c.plc.unit_id = 9;
  c.plc.invert = {true, true, false, false, true, false};
  c.plc.servo_max_dps = 50.0;
  c.plc.connect_timeout_ms = 1111;
  c.plc.response_timeout_ms = 222;
  c.plc.status_period_ms = 7;
  c.plc.status_period_busy_ms = 33;
  c.plc.heartbeat_period_ms = 44;
  c.plc.lost_after_ms = 555;
  c.plc.ack_trip_on_connect = false;
  c.plc.ct_single_write = false;
  c.plc.ct_shape_zero_travel = false;
  c.sim.host = "127.0.0.5";
  c.sim.port = 1777;
  c.sim.unit_id = 4;

  plc::PlcConfig p = plcConfigOf(c);
  EXPECT_EQ(p.ip, "10.0.0.1");
  EXPECT_EQ(p.port, 5020);
  EXPECT_EQ(p.unit_id, 9);
  EXPECT_EQ(p.invert, c.plc.invert);
  EXPECT_DOUBLE_EQ(p.servo_max_dps, 50.0);
  EXPECT_EQ(p.connect_timeout_ms, 1111);
  EXPECT_EQ(p.response_timeout_ms, 222);
  EXPECT_EQ(p.status_period_ms, 7);
  EXPECT_EQ(p.status_period_busy_ms, 33);
  EXPECT_EQ(p.heartbeat_period_ms, 44);
  EXPECT_EQ(p.lost_after_ms, 555);
  EXPECT_FALSE(p.ack_trip_on_connect);
  EXPECT_FALSE(p.ct_single_write);
  EXPECT_FALSE(p.ct_shape_zero_travel);
  c.sim.enabled = true;
  p = plcConfigOf(c);
  EXPECT_EQ(p.ip, "127.0.0.5");
  EXPECT_EQ(p.port, 1777);
  EXPECT_EQ(p.unit_id, 4);
  EXPECT_EQ(p.lost_after_ms, 555) << "the timing applies to the simulator too";

  c.motion.jog_keepalive_timeout_ms = 450;
  c.motion.cart_jog_prefill = 9;
  c.motion.movel_prefill = 20;
  EXPECT_EQ(jogOptionsOf(c).keepalive_timeout_ms, 450);
  EXPECT_EQ(jogOptionsOf(c).prefill, 9);
  const motion::LadderOptions ladder = ladderOptionsOf(c);
  EXPECT_EQ(ladder.prefill, 20);
  EXPECT_EQ(ladder.ct_retries, motion::kMoveLRetries);
  EXPECT_EQ(ladder.plan_retries, motion::kPlanRetries);

  c.ros.cartesian_timeout_ms = 1234;
  c.ros.ik_timeout_ms = 2345;
  c.ros.fk_timeout_ms = 345;
  const motion::PlannerTimeouts t = plannerTimeoutsOf(c);
  EXPECT_EQ(t.cartesian_ms, 1234);
  EXPECT_EQ(t.ik_ms, 2345);
  EXPECT_EQ(t.fk_ms, 345);

  c.server.session_ttl_s = 7200;
  c.server.session_idle_s = 600;
  EXPECT_EQ(sessionConfigOf(c).ttl_s, 7200);
  EXPECT_EQ(sessionConfigOf(c).idle_s, 600);

  c.server.listen_address = "127.0.0.3";
  c.server.port = 8181;
  c.server.tls = true;
  c.server.tls_cert = "/c.pem";
  c.server.tls_key = "/k.pem";
  c.server.allow_insecure_remote = true;
  c.server.web_root = "/web";
  c.server.local_role = "none";
  c.server.hostnames = "panel.local";
  c.server.extra_origins = "http://x:1";
  c.server.threads = 3;
  c.server.command_threads = 5;
  c.server.max_clients = 20;
  c.server.max_clients_per_user = 6;
  const server::ServerConfig s = serverConfigOf(c);
  EXPECT_EQ(s.bind_address, "127.0.0.3");
  EXPECT_EQ(s.port, 8181);
  EXPECT_TRUE(s.tls.enabled);
  EXPECT_EQ(s.tls.cert_file, "/c.pem");
  EXPECT_EQ(s.tls.key_file, "/k.pem");
  EXPECT_TRUE(s.allow_insecure_remote);
  EXPECT_EQ(s.web_root, "/web");
  EXPECT_EQ(s.local_role, server::Role::None);
  EXPECT_EQ(s.hostnames_csv, "panel.local");
  EXPECT_EQ(s.extra_origins_csv, "http://x:1");
  EXPECT_EQ(s.threads, 3);
  EXPECT_EQ(s.command_threads, 5);
  EXPECT_EQ(s.hub.max_clients, 20u);
  EXPECT_EQ(s.hub.max_per_user, 6u);
  EXPECT_EQ(s.hub.reserved_loopback, 4u);
  EXPECT_TRUE(s.sim);
  ASSERT_EQ(s.urgent_cmds.size(), kUrgentCommands.size());
  for (size_t i = 0; i < kUrgentCommands.size(); ++i) EXPECT_EQ(s.urgent_cmds[i], kUrgentCommands[i]);
  // the reserved loopback slots are always fewer than the total
  for (int n : {2, 3, 4, 5, 8, 16, 256}) {
    c.server.max_clients = n;
    const server::ServerConfig sc = serverConfigOf(c);
    EXPECT_LT(sc.hub.reserved_loopback, sc.hub.max_clients) << n;
  }
  c.server.local_role = "engineer";
  EXPECT_EQ(serverConfigOf(c).local_role, server::Role::Engineer);
}

TEST(Config, UiBuildIdFollowsTheFiles) {
  EXPECT_EQ(uiBuildId(""), "");
  EXPECT_EQ(uiBuildId("/nonexistent/web"), "");
  TempDir dir;
  std::filesystem::create_directories(dir.path() + "/js");
  writeFile(dir.path() + "/index.html", "<html>");
  writeFile(dir.path() + "/js/main.js", "1");
  const std::string a = uiBuildId(dir.path());
  EXPECT_EQ(a.size(), 8u);
  EXPECT_EQ(uiBuildId(dir.path()), a) << "stable";
  writeFile(dir.path() + "/js/main.js", "12");  // another size
  const std::string b = uiBuildId(dir.path());
  EXPECT_NE(b, a);
  writeFile(dir.path() + "/js/new.js", "x");    // another file
  EXPECT_NE(uiBuildId(dir.path()), b);
  // the real web directory has an id
  EXPECT_EQ(uiBuildId(std::string(RMC_SOURCE_DIR) + "/web").size(), 8u);
}
