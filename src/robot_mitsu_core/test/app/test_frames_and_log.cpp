// The state / event frames (shape = docs/API.md 4), the event history, the
// register table and the motion log (CSV format of the old GUI).
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

#include <nlohmann/json.hpp>

#include "fakes.hpp"
#include "robot_mitsu_core/app/event_history.hpp"
#include "robot_mitsu_core/app/motion_log.hpp"
#include "robot_mitsu_core/app/register_table.hpp"
#include "robot_mitsu_core/app/state_frame.hpp"
#include "robot_mitsu_core/plc/codec.hpp"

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

/// The first ```json block after `marker` in docs/API.md.
json apiExample(const std::string& marker) {
  const std::string doc = readFile(std::string(RMC_SOURCE_DIR) + "/docs/API.md");
  const size_t at = doc.find(marker);
  EXPECT_NE(at, std::string::npos) << marker;
  const size_t begin = doc.find("```json", at);
  EXPECT_NE(begin, std::string::npos);
  const size_t end = doc.find("```", begin + 7);
  return json::parse(doc.substr(begin + 7, end - begin - 7));
}

const char* kind(const json& j) {
  if (j.is_null()) return "null";
  if (j.is_boolean()) return "bool";
  if (j.is_number()) return "number";
  if (j.is_string()) return "string";
  if (j.is_array()) return "array";
  return "object";
}

/// The SHAPE of `got` equals the shape of `want`: the same keys at every
/// level, values of the same JSON kind (null in the example is a wildcard for
/// "X | null"; an array is compared by its first element).
void expectSameShape(const json& want, const json& got, const std::string& path) {
  if (want.is_null() || got.is_null()) return;  // nullable field
  ASSERT_STREQ(kind(want), kind(got)) << path;
  if (want.is_object()) {
    for (auto it = want.begin(); it != want.end(); ++it)
      EXPECT_TRUE(got.contains(it.key())) << "missing key " << path << "." << it.key();
    for (auto it = got.begin(); it != got.end(); ++it)
      EXPECT_TRUE(want.contains(it.key())) << "key not in docs/API.md: " << path << "." << it.key();
    for (auto it = want.begin(); it != want.end(); ++it)
      if (got.contains(it.key())) expectSameShape(it.value(), got[it.key()], path + "." + it.key());
  } else if (want.is_array() && !want.empty() && !got.empty()) {
    expectSameShape(want[0], got[0], path + "[0]");
  }
}

/// The golden copy of the key set (kept next to the API.md check: a change
/// of the frame must be made in BOTH places on purpose).
const char* const kGoldenStateKeys[] = {
    "type", "v", "seq", "t", "core", "plc", "joints", "tcp", "control", "clients", "jog", "job", "program",
    "vars", "vars_meta_rev", "points_rev", "path_rev", "calib_rev", "motion_log", "moveit"};

/// An input with every optional part present (a program running in SIM).
StateFrameInput fullInput() {
  StateFrameInput in;
  in.seq = 18234;
  in.time_s = 1763535802.512;
  in.state = CoreState::Running;
  in.sim = true;
  in.plc.link = plc::LinkState::Online;
  in.plc.valid = true;
  in.plc.age_ms = 4.1;
  in.plc.status_word = 24591;  // bits 0-3, 13 (any_busy), 14
  in.plc.flags.servo_on = true;
  in.plc.flags.proto34 = true;
  in.plc.flags.any_busy = true;
  in.plc.cmd_ack = 41;
  in.plc.scan_counter = 88231;
  in.plc.d124_shadow = 81;
  in.plc.ct_owner = true;
  in.plc.actual_model_deg = {0.01, 34.72, 86.63, -0.12, -93.90, 16.36};
  in.plc.last_target_model_deg = Joints6{0.0, 35.0, 87.0, 0.0, -94.0, 16.4};
  in.plc.goal_model_deg = Joints6{0.0, 35.0, 90.0, 0.0, -95.0, 16.4};
  in.io.valid = true;
  in.io.inputs = 1;
  in.io_stats.status_period_ms = 10.4;
  in.plc_ip = "127.0.0.1";
  in.plc_port = 1502;
  in.plc_unit_id = 1;
  in.tcp = makePose({0.90283, -0.01318, 1.36302}, degToRad(Vec3{0.41, 0.14, 16.36}));
  ControlHolder h;
  h.conn_id = 3;
  h.user = "op1";
  h.role = server::Role::Operator;
  h.since_s = 1763535700.0;
  in.control = h;
  in.clients = 2;
  in.program = {"A3", 7, false, 12};
  in.progress.running = true;
  in.progress.state = seq::SeqState::MoveL;
  in.progress.index = 4;
  in.progress.label = "5:L005";
  in.progress.step_type = "MOVEL";
  in.progress.step_name = "L005";
  in.progress.frame_name = "A3";
  in.progress.stack = {{"A3", 4, 0, 0}};
  in.progress.loop = true;
  in.progress.loop_iter = 3;
  in.progress.text = "5: MOVEL L005";
  in.progress.elapsed_s = 42.7;
  in.vars[0] = 9230;
  in.vars[1] = 18463;
  in.vars_meta_rev = 3;
  in.points_rev = 12;
  in.path_rev = 57;
  in.moveit_ready = true;
  return in;
}

}  // namespace

// ---------------------------------------------------------------------------
TEST(StateFrame, ShapeEqualsTheExampleOfApiMd) {
  const json example = apiExample("Full example:");
  ASSERT_TRUE(example.is_object());
  ASSERT_EQ(example.value("type", ""), "state");
  const json frame = buildStateFrame(fullInput());
  expectSameShape(example, frame, "state");
  // the golden key list agrees with both
  std::set<std::string> golden(std::begin(kGoldenStateKeys), std::end(kGoldenStateKeys));
  std::set<std::string> in_frame, in_doc;
  for (auto it = frame.begin(); it != frame.end(); ++it) in_frame.insert(it.key());
  for (auto it = example.begin(); it != example.end(); ++it) in_doc.insert(it.key());
  EXPECT_EQ(in_frame, golden);
  EXPECT_EQ(in_doc, golden);
  EXPECT_EQ(frame["plc"]["flags"].size(), 15u);
  EXPECT_EQ(frame["vars"].size(), 16u);
  EXPECT_EQ(frame["joints"]["deg"].size(), 6u);
  EXPECT_EQ(frame["joints"]["zone"].size(), 6u);
}

TEST(StateFrame, ValuesOfTheExample) {
  const json example = apiExample("Full example:");
  const json f = buildStateFrame(fullInput());
  // every leaf this input was built for carries the documented value
  for (const char* ptr :
       {"/type", "/v", "/seq", "/t", "/core/state", "/core/sim", "/core/fault", "/core/notice", "/plc/link",
        "/plc/ip", "/plc/port", "/plc/unit", "/plc/valid", "/plc/age_ms", "/plc/status_word", "/plc/cmd_ack",
        "/plc/scan", "/plc/d124", "/plc/ct_owner", "/plc/x", "/plc/io_valid", "/joints/valid", "/joints/deg",
        "/joints/zone", "/joints/target_deg", "/joints/goal_deg", "/tcp/valid", "/control", "/clients", "/jog",
        "/program/name", "/program/rev", "/program/dirty", "/program/steps", "/program/running", "/program/single",
        "/program/state", "/program/index", "/program/label", "/program/step_type", "/program/step_name",
        "/program/depth", "/program/frame", "/program/stack", "/program/loop", "/program/retry", "/program/text",
        "/program/pause", "/program/elapsed_s", "/vars", "/vars_meta_rev", "/points_rev", "/path_rev", "/calib_rev", "/motion_log",
        "/moveit"}) {
    const json::json_pointer p(ptr);
    EXPECT_EQ(f.at(p), example.at(p)) << ptr;
  }
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(f["tcp"]["pos_mm"][i].get<double>(), example["tcp"]["pos_mm"][i].get<double>(), 1e-3);
    EXPECT_NEAR(f["tcp"]["rpy_deg"][i].get<double>(), example["tcp"]["rpy_deg"][i].get<double>(), 1e-3);
  }
}

TEST(StateFrame, EmptyInputHasTheSameShape) {
  const json example = apiExample("Full example:");
  const json f = buildStateFrame(StateFrameInput{});
  expectSameShape(example, f, "state");
  EXPECT_EQ(f["core"]["state"], "DISCONNECTED");
  EXPECT_EQ(f["plc"]["link"], "disconnected");
  EXPECT_FALSE(f["joints"]["valid"].get<bool>());
  EXPECT_TRUE(f["joints"]["target_deg"].is_null());
  EXPECT_TRUE(f["joints"]["goal_deg"].is_null());
  EXPECT_FALSE(f["tcp"]["valid"].get<bool>());
  EXPECT_EQ(f["tcp"]["pos_mm"], json::array({0.0, 0.0, 0.0}));
  EXPECT_EQ(f["control"], (json{{"held", false}, {"conn", 0}, {"user", ""}, {"role", ""}, {"since", 0.0}}));
  EXPECT_EQ(f["jog"]["kind"], "");
  EXPECT_EQ(f["jog"]["joint"], -1);
  EXPECT_EQ(f["program"]["index"], -1);
  EXPECT_EQ(f["program"]["state"], "idle");
  EXPECT_EQ(f["program"]["stack"], json::array());
  EXPECT_EQ(f["core"]["notice"], (json{{"id", 0}, {"text", ""}}));
  EXPECT_EQ(f["core"]["fault"], (json{{"active", false}, {"reasons", json::array()}, {"text", ""}, {"alarm", 0}}));
}

TEST(StateFrame, FieldRules) {
  StateFrameInput in = fullInput();
  // target_deg only in JOG / MOVING / RUNNING / PAUSED
  for (CoreState s : {CoreState::Idle, CoreState::Fault, CoreState::MonitorOnly, CoreState::Disconnected,
                      CoreState::Connecting}) {
    in.state = s;
    EXPECT_TRUE(buildStateFrame(in)["joints"]["target_deg"].is_null()) << coreStateName(s);
  }
  for (CoreState s : {CoreState::Jog, CoreState::Moving, CoreState::Running, CoreState::Paused}) {
    in.state = s;
    EXPECT_TRUE(buildStateFrame(in)["joints"]["target_deg"].is_array()) << coreStateName(s);
  }
  // joints.valid needs the link AND a status
  in.plc.link = plc::LinkState::Lost;
  EXPECT_FALSE(buildStateFrame(in)["joints"]["valid"].get<bool>());
  in.plc.link = plc::LinkState::Online;
  in.plc.valid = false;
  EXPECT_FALSE(buildStateFrame(in)["joints"]["valid"].get<bool>());

  // fault
  in = fullInput();
  in.state = CoreState::Fault;
  in.fault_reasons = fault::kEstop | fault::kAlarm;
  in.fault_text = "E-STOP active; PLC alarm 1234";
  in.fault_alarm = 1234;
  json f = buildStateFrame(in);
  EXPECT_EQ(f["core"]["fault"],
            (json{{"active", true}, {"reasons", {"alarm", "estop"}}, {"text", "E-STOP active; PLC alarm 1234"}, {"alarm", 1234}}));

  // limit zones
  in = fullInput();
  in.plc.actual_model_deg = {0.0, 0.0, 146.0, 0.0, 124.5, 0.0};  // J3 within 5 deg of 150, J5 within 1 deg of 125
  f = buildStateFrame(in);
  EXPECT_EQ(f["joints"]["zone"], json::array({0, 0, 1, 0, 2, 0}));

  // jog
  in = fullInput();
  in.jog.active = true;
  in.jog.session = 12;
  in.jog.kind = motion::JogKind::Joint;
  in.jog.joint = 2;
  in.jog.sign = -1;
  in.jog.phase = "moving";
  f = buildStateFrame(in);
  EXPECT_EQ(f["jog"]["kind"], "joint");
  EXPECT_EQ(f["jog"]["session"], 12);
  EXPECT_EQ(f["jog"]["joint"], 2);
  EXPECT_EQ(f["jog"]["dir"], -1);
  EXPECT_EQ(f["jog"]["axis"], "");
  in.jog.kind = motion::JogKind::CartHold;
  in.jog.axis = "rz";
  in.jog.frame = "tool";
  f = buildStateFrame(in);
  EXPECT_EQ(f["jog"]["kind"], "cart_hold");
  EXPECT_EQ(f["jog"]["joint"], -1);
  EXPECT_EQ(f["jog"]["axis"], "rz");
  EXPECT_EQ(f["jog"]["frame"], "tool");

  // notice, motion log, pause
  in = fullInput();
  in.notice_id = 4;
  in.notice = "variables.json is not usable";
  in.motion_log_active = true;
  in.motion_log_rows = 120;
  in.progress.pause.requested = true;
  in.progress.pause.phase = motion::PausePhase::Pausing;
  in.progress.pause.hardware = true;
  in.moveit_conflict = true;
  f = buildStateFrame(in);
  EXPECT_EQ(f["core"]["notice"], (json{{"id", 4}, {"text", "variables.json is not usable"}}));
  EXPECT_EQ(f["motion_log"], (json{{"active", true}, {"saving", false}, {"rows", 120}}));
  EXPECT_EQ(f["program"]["pause"], (json{{"requested", true}, {"phase", "pausing"}, {"hardware", true}, {"note", ""}}));
  EXPECT_TRUE(f["moveit"]["conflict"].get<bool>());
}

TEST(StateFrame, NeverNanOrInfinity) {
  StateFrameInput in = fullInput();
  const double nan = std::nan("");
  in.plc.actual_model_deg = {nan, HUGE_VAL, -HUGE_VAL, 0, 0, 0};
  in.plc.age_ms = nan;
  in.plc.last_ack_ms = HUGE_VAL;
  in.io.age_ms = nan;
  in.io_stats.status_rtt_ms = nan;
  in.tcp = Pose{{nan, 0, 0}, Quat{nan, nan, nan, nan}};
  in.progress.elapsed_s = nan;
  in.time_s = nan;
  const json f = buildStateFrame(in);
  const std::string text = f.dump();  // nlohmann writes NaN as null: there must be none where a number belongs
  EXPECT_EQ(f["joints"]["deg"], json::array({0.0, 0.0, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_EQ(f["joints"]["zone"][0], 2) << "an unknown position counts as on the stop";
  EXPECT_EQ(f["plc"]["age_ms"], 0.0);
  EXPECT_TRUE(f["tcp"]["pos_mm"][0].is_number());
  EXPECT_EQ(f["tcp"]["pos_mm"][0], 0.0);
  for (const auto& v : f["tcp"]["rpy_deg"]) EXPECT_TRUE(v.is_number() && std::isfinite(v.get<double>()));
  EXPECT_EQ(text.find("nan"), std::string::npos);
  EXPECT_EQ(text.find("inf"), std::string::npos);
}

TEST(EventFrame, ShapeEqualsTheExampleOfApiMd) {
  const json example = apiExample("### 4.2 `event`");
  Event e{Level::Info, "seq", "step_dispatch", "MOVEL L005"};
  json f = buildEventFrame(911, 1763535802.6, e);
  EXPECT_EQ(f, example);
  const json data{{"rev", 13}};
  e.level = Level::Error;
  f = buildEventFrame(912, 1.0, e, &data);
  EXPECT_EQ(f["level"], "error");
  EXPECT_EQ(f["data"], data);
  const json not_object = json::array({1});
  EXPECT_TRUE(buildEventFrame(1, 1.0, e, &not_object)["data"].is_null());
  EXPECT_STREQ(levelName(Level::Warn), "warn");
  EXPECT_EQ(faultReasonNames(fault::kAlarm | fault::kEstop | fault::kWatchdog | fault::kPlcLost | fault::kInternal),
            (std::vector<std::string>{"alarm", "estop", "watchdog", "plc_lost", "internal"}));
  EXPECT_TRUE(faultReasonNames(0).empty());
}

// ---------------------------------------------------------------------------
TEST(EventHistory, TwoRingsSoThatALoopCannotPushAStopReasonOut) {
  EventHistory h(500);
  uint64_t seq = 0;
  h.add({++seq, 1.0, Event{Level::Error, "seq", "program_finish", "MOVEL failed"}, nullptr});
  for (int i = 0; i < 5000; ++i) h.add({++seq, 2.0, Event{Level::Info, "seq", "step_dispatch", "x"}, nullptr});
  h.add({++seq, 3.0, Event{Level::Debug, "plc", "ct_point", "dropped"}, nullptr});
  EXPECT_EQ(h.size(), 501u);
  const auto all = h.query(1000, false, true);
  ASSERT_EQ(all.size(), 501u);
  EXPECT_EQ(all.front().event.code, "program_finish") << "the error survived 5000 info events";
  for (size_t i = 1; i < all.size(); ++i) EXPECT_LT(all[i - 1].seq, all[i].seq) << "oldest first, merged by seq";
  const auto warn = h.query(1000, true, true);
  ASSERT_EQ(warn.size(), 1u);
  EXPECT_EQ(warn[0].event.level, Level::Error);
  // the newest `limit`
  const auto last3 = h.query(3, false, true);
  ASSERT_EQ(last3.size(), 3u);
  EXPECT_EQ(last3.back().seq, 5001u);
  EXPECT_EQ(last3.front().seq, 4999u);
}

TEST(EventHistory, AuthEventsOnlyOnRequest) {
  EventHistory h(10);
  h.add({1, 1.0, Event{Level::Info, "auth", "login", "eng1"}, nullptr});
  h.add({2, 1.0, Event{Level::Warn, "auth", "login_failed", "x"}, nullptr});
  h.add({3, 1.0, Event{Level::Info, "core", "control", "y"}, nullptr});
  EXPECT_EQ(h.query(100, false, true).size(), 3u);
  const auto plain = h.query(100, false, false);
  ASSERT_EQ(plain.size(), 1u);
  EXPECT_EQ(plain[0].event.source, "core");
  // the warn ring is bounded too
  for (uint64_t i = 10; i < 40; ++i) h.add({i, 1.0, Event{Level::Warn, "plc", "w", ""}, nullptr});
  EXPECT_EQ(h.query(1000, true, true).size(), 10u);
}

// ---------------------------------------------------------------------------
TEST(RegisterTable, RowsInTheDocumentedOrder) {
  plc::MonitorRegisters m;
  m.valid = true;
  const auto put_f = [](auto& block, int base, int address, float v) {
    const auto w = plc::encFloat32(v);
    block[static_cast<size_t>(address - base)] = w[0];
    block[static_cast<size_t>(address - base + 1)] = w[1];
  };
  const auto put_d = [](auto& block, int base, int address, int32_t v) {
    const auto w = plc::encDint(v);
    block[static_cast<size_t>(address - base)] = w[0];
    block[static_cast<size_t>(address - base + 1)] = w[1];
  };
  put_f(m.d100, 100, 100, 34.72f);
  put_f(m.d100, 100, 102, -12.5f);  // J2 is inverted: model +12.5
  put_d(m.d100, 100, 112, 30);
  m.d100[24] = 0b1010001;           // D124: Servo ON, Manual Mode, CT owner
  m.d100[26] = 0x0004;              // D126: J2+
  put_f(m.d200, 200, 200, 1.5f);
  put_d(m.d200, 200, 212, 16399);
  put_d(m.d150, 150, 152, 77);
  put_d(m.d150, 150, 184, 8);

  const json t = buildRegisterTable(m, true, plc::reg::kDefaultInvert, Joints6{0, 0, 0, 0, 0, 0}, 0);
  const json& rows = t["rows"];
  std::vector<std::string> keys;
  for (const auto& r : rows) {
    keys.push_back(r["key"]);
    for (const char* k : {"key", "name", "dir", "address", "type", "unit", "raw", "value"})
      EXPECT_TRUE(r.contains(k) && r[k].is_string()) << r.dump();
    EXPECT_EQ(r.size(), 8u);
  }
  std::vector<std::string> expect;
  for (int i = 1; i <= 6; ++i) expect.push_back("t.j" + std::to_string(i));
  for (const char* k : {"t.speed", "t.accel", "t.decel", "t.move_type", "t.cmd_seq", "t.heartbeat"}) expect.push_back(k);
  for (int i = 1; i <= 6; ++i) expect.push_back("s.j" + std::to_string(i));
  for (const char* k : {"s.status", "s.alarm", "s.cmd_ack", "s.hb_echo", "s.scan", "j.word"}) expect.push_back(k);
  for (int i = 0; i < 12; ++i) expect.push_back("j." + std::to_string(i));
  for (int i = 0; i < 9; ++i) expect.push_back("b." + std::to_string(i));
  for (const char* k : {"c.cmd", "c.seq", "c.slot", "c.ack", "c.start_ok", "c.last_reject"}) expect.push_back(k);
  EXPECT_EQ(keys, expect);

  const auto row = [&rows](const std::string& key) {
    for (const auto& r : rows)
      if (r["key"] == key) return r;
    return json();
  };
  // the three example rows of docs/API.md 5.12
  EXPECT_EQ(row("t.j1"), (json{{"key", "t.j1"}, {"name", "J1 target"}, {"dir", "W"}, {"address", "D100-101"},
                               {"type", "FLOAT32"}, {"unit", "deg"}, {"raw", "34.7200"}, {"value", "+34.720° (×1)"}}));
  EXPECT_EQ(row("s.status"), (json{{"key", "s.status"}, {"name", "Status word"}, {"dir", "R"}, {"address", "D212-213"},
                                   {"type", "DINT"}, {"unit", "bits"}, {"raw", "16399"}, {"value", "0b100000000001111"}}));
  EXPECT_EQ(row("b.0"), (json{{"key", "b.0"}, {"name", "Servo ON"}, {"dir", "W"}, {"address", "D124.0"},
                              {"type", "BIT"}, {"unit", ""}, {"raw", "1"}, {"value", "ON"}}));
  EXPECT_EQ(row("t.j2")["raw"], "-12.5000");
  EXPECT_EQ(row("t.j2")["value"], "+12.500° (×-1)");
  EXPECT_EQ(row("t.speed")["raw"], "30");
  EXPECT_EQ(row("b.1")["value"], "OFF");
  EXPECT_EQ(row("b.4")["value"], "ON");
  EXPECT_EQ(row("b.6")["name"], "CT owner (M212)");
  EXPECT_EQ(row("j.word")["value"], "0x0004");
  EXPECT_EQ(row("j.2")["name"], "J2+");
  EXPECT_EQ(row("j.2")["value"], "ON");
  EXPECT_EQ(row("j.3")["name"], "J2-");
  EXPECT_EQ(row("j.3")["address"], "D126.3");
  EXPECT_EQ(row("s.j1")["raw"], "1.5000");
  EXPECT_EQ(row("c.seq")["raw"], "77");
  EXPECT_EQ(row("c.last_reject")["raw"], "8");
  // Last_Reject 8 (late change of plc_v3_4.st)
  EXPECT_EQ(t["last_reject"]["code"], 8);
  EXPECT_NE(t["last_reject"]["text"].get<std::string>().find("gate closed"), std::string::npos);
  EXPECT_STREQ(lastRejectText(0), "accepted");
  EXPECT_NE(std::string(lastRejectText(7)).find("point_move"), std::string::npos);
}

TEST(RegisterTable, DashWhenABlockWasNotRead) {
  const plc::MonitorRegisters m;  // nothing read
  const json t = buildRegisterTable(m, false, plc::reg::kDefaultInvert, Joints6{0, 0, 0, 0, 0, 0}, 5);
  for (const auto& r : t["rows"]) {
    EXPECT_EQ(r["raw"], "—") << r["key"];
    EXPECT_EQ(r["value"], "—") << r["key"];
  }
  EXPECT_EQ(t["last_reject"]["code"], 5) << "the driver's last value while the block is unread";
  // status read, monitor blocks not yet
  const json s = buildRegisterTable(m, true, plc::reg::kDefaultInvert, Joints6{0, 0, 0, 0, 0, 0}, 0);
  for (const auto& r : s["rows"]) {
    const std::string key = r["key"];
    EXPECT_EQ(r["raw"] == "—", key.rfind("s.", 0) != 0) << key;
  }
}

// ---------------------------------------------------------------------------
namespace {
std::vector<std::string> lines(const std::string& text) {
  std::vector<std::string> out;
  size_t at = 0;
  while (at < text.size()) {
    const size_t end = text.find("\r\n", at);
    if (end == std::string::npos) {
      out.push_back(text.substr(at));
      break;
    }
    out.push_back(text.substr(at, end - at));
    at = end + 2;
  }
  return out;
}
}  // namespace

TEST(MotionLog, ThreePagesInTheFormatOfTheOldGui) {
  TempDir dir;
  MotionLog log(dir.path() + "/motion_logs");
  EXPECT_FALSE(log.active());
  EXPECT_EQ(log.currentBase(), "");
  EXPECT_EQ(log.stop().code(), err::kBadState);
  // nothing is recorded while idle
  log.addEvent("", "x", "y");
  EXPECT_EQ(log.rows(), 0u);

  ASSERT_TRUE(log.start().ok());
  EXPECT_EQ(log.start().code, err::kBusy);
  EXPECT_TRUE(log.active());
  const std::string base = log.currentBase();
  EXPECT_TRUE(std::regex_match(base, std::regex(R"(motion_\d{8}_\d{6})"))) << base;

  PlannedPath path;
  path.label = "5:L005";
  path.points_deg = {{0, 1, 2, 3, 4, 5}, {10, 11, 12, 13, 14, 15.123456}};
  path.times_s = {0.0, 1.5};
  log.addPath(path);
  log.addSample("5:L005", Joints6{1, 2, 3, 4, 5, 6}, Joints6{0.5, 1.5, 2.5, 3.5, 4.5, -5.55559}, 16399, 0);
  log.addSample("", std::nullopt, Joints6{0, 0, 0, 0, 0, 0}, 7, 1234);
  log.addEvent("5:L005", "step_dispatch", "MOVEL L005");
  log.addEvent("", "note", "a, \"quoted\" detail\nsecond line");
  EXPECT_EQ(log.rows(), 6u);

  const Result<MotionLogSaved> saved = log.stop();
  ASSERT_TRUE(saved.ok()) << saved.message();
  EXPECT_FALSE(log.active());
  EXPECT_EQ(log.rows(), 0u);
  EXPECT_EQ(saved.value().base_name, base);
  EXPECT_EQ(saved.value().files[0], base + "_path.csv");
  EXPECT_EQ(saved.value().files[1], base + "_track.csv");
  EXPECT_EQ(saved.value().files[2], base + "_events.csv");
  EXPECT_EQ(saved.value().rows, (std::array<uint64_t, 3>{2, 2, 2}));

  const std::string d = dir.path() + "/motion_logs/";
  // ---- path page ----
  auto l = lines(readFile(d + base + "_path.csv"));
  ASSERT_EQ(l.size(), 3u);
  EXPECT_EQ(l[0], "step,t_s,j1_path_deg,j2_path_deg,j3_path_deg,j4_path_deg,j5_path_deg,j6_path_deg");
  std::smatch m;
  ASSERT_TRUE(std::regex_match(
      l[1], m, std::regex(R"(5:L005,(\d+\.\d{4}),0\.0000,1\.0000,2\.0000,3\.0000,4\.0000,5\.0000)")))
      << l[1];
  const double t0 = std::stod(m[1]);
  ASSERT_TRUE(std::regex_match(
      l[2], m, std::regex(R"(5:L005,(\d+\.\d{4}),10\.0000,11\.0000,12\.0000,13\.0000,14\.0000,15\.1235)")))
      << l[2];
  EXPECT_NEAR(std::stod(m[1]) - t0, 1.5, 1e-3) << "t = dispatch time + cumulative planned time";
  // ---- track page ----
  l = lines(readFile(d + base + "_track.csv"));
  ASSERT_EQ(l.size(), 3u);
  EXPECT_EQ(l[0], "step,t_s,j1_target_deg,j2_target_deg,j3_target_deg,j4_target_deg,j5_target_deg,j6_target_deg,"
                  "j1_actual_deg,j2_actual_deg,j3_actual_deg,j4_actual_deg,j5_actual_deg,j6_actual_deg,"
                  "status_word,alarm_word");
  EXPECT_TRUE(std::regex_match(
      l[1], std::regex(R"(5:L005,\d+\.\d{4},1\.0000,2\.0000,3\.0000,4\.0000,5\.0000,6\.0000,)"
                       R"(0\.5000,1\.5000,2\.5000,3\.5000,4\.5000,-5\.5556,16399,0)")))
      << l[1];
  EXPECT_TRUE(std::regex_match(
      l[2], std::regex(R"(,\d+\.\d{4},nan,nan,nan,nan,nan,nan,0\.0000,0\.0000,0\.0000,0\.0000,0\.0000,0\.0000,7,1234)")))
      << l[2];
  // ---- events page (standard CSV quoting) ----
  const std::string events = readFile(d + base + "_events.csv");
  EXPECT_EQ(events.rfind("step,t_s,event,detail\r\n", 0), 0u);
  EXPECT_NE(events.find("5:L005,"), std::string::npos);
  EXPECT_NE(events.find(",step_dispatch,MOVEL L005\r\n"), std::string::npos);
  EXPECT_NE(events.find(",note,\"a, \"\"quoted\"\" detail\nsecond line\"\r\n"), std::string::npos);
  // no temp file left
  for (const auto& e : std::filesystem::directory_iterator(d))
    EXPECT_EQ(e.path().extension(), ".csv") << e.path();

  // list: the three files, with sizes
  const auto files = log.list();
  ASSERT_EQ(files.size(), 3u);
  for (const auto& f : files) {
    EXPECT_EQ(f.name.rfind(base, 0), 0u);
    EXPECT_GT(f.size_bytes, 20);
    EXPECT_GT(f.mtime_s, 1700000000);
  }
}

TEST(MotionLog, PagesWithoutRowsAreLeftOutAndAnEmptySessionWritesNothing) {
  TempDir dir;
  MotionLog log(dir.path());
  ASSERT_TRUE(log.start().ok());
  Result<MotionLogSaved> saved = log.stop();
  ASSERT_TRUE(saved.ok());
  EXPECT_EQ(saved.value().files, (std::array<std::string, 3>{"", "", ""}));
  EXPECT_TRUE(log.list().empty());

  ASSERT_TRUE(log.start().ok());
  log.addEvent("", "only", "events");
  saved = log.stop();
  ASSERT_TRUE(saved.ok());
  EXPECT_EQ(saved.value().files[0], "");
  EXPECT_EQ(saved.value().files[1], "");
  EXPECT_FALSE(saved.value().files[2].empty());
  EXPECT_EQ(log.list().size(), 1u);
}

TEST(MotionLog, SessionsInTheSameSecondDoNotOverwriteEachOtherAndRetentionKeepsTheNewest) {
  TempDir dir;
  MotionLog log(dir.path(), 3);
  std::vector<std::string> bases;
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(log.start().ok());
    bases.push_back(log.currentBase());
    log.addEvent("", "n", std::to_string(i));
    log.addSample("", std::nullopt, Joints6{0, 0, 0, 0, 0, 0}, 0, 0);
    ASSERT_TRUE(log.stop().ok());
  }
  std::set<std::string> unique(bases.begin(), bases.end());
  EXPECT_EQ(unique.size(), 5u) << "five sessions, five names";
  // only the newest 3 sessions (2 files each) are kept
  const auto files = log.list();
  ASSERT_EQ(files.size(), 6u);
  for (const auto& f : files) {
    bool newest = false;
    for (int i = 2; i < 5; ++i) newest = newest || f.name.rfind(bases[static_cast<size_t>(i)] + "_", 0) == 0;
    EXPECT_TRUE(newest) << f.name;
  }
  EXPECT_EQ(files.front().name.rfind(bases[4], 0), 0u) << "newest first";
  // foreign files in the directory are neither listed nor deleted
  { std::ofstream(dir.path() + "/notes.txt") << "keep"; }
  ASSERT_TRUE(log.start().ok());
  log.addEvent("", "n", "6");
  ASSERT_TRUE(log.stop().ok());
  EXPECT_TRUE(std::filesystem::exists(dir.path() + "/notes.txt"));
  EXPECT_EQ(log.list().size(), 5u);  // 2 sessions x 2 files + 1 file
}

TEST(MotionLog, SaveFailureIsReported) {
  MotionLog log("/proc/rmc_no_such_dir/motion_logs");
  ASSERT_TRUE(log.start().ok());
  log.addEvent("", "x", "y");
  const Result<MotionLogSaved> saved = log.stop();
  EXPECT_EQ(saved.code(), err::kIo);
  EXPECT_NE(saved.message().find("Log save failed"), std::string::npos);
  EXPECT_FALSE(log.active()) << "recording ended anyway";
  EXPECT_TRUE(log.start().ok()) << "and a new session can start";
}
