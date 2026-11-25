// A full run of every program in <workspace>/programs/ against the fakes,
// checking the exact sequence of motion calls and their targets.
//
// HOW THE FILES ARE LOADED: through the real store (store::ProgramStore,
// PointStore, VariableStore) when it is linked - the integrator's build,
// RMC_LOWER_REAL=ON - and through the seam otherwise (the frozen store stubs
// answer `not_implemented`; then a small reader in this file, a port of
// ProgramStep.from_dict, stands in). Which path ran is printed.
//
// WHAT THE EXPECTATIONS ARE: the table below was produced by an independent
// 40-line interpreter of the reference's step semantics (Python, not part of
// the repository) from the files as they were when the test was written; the
// TARGET of every call is compared with the numbers of the JSON row its
// label points at, read here with nlohmann::json - not with the code under
// test. The files are the operator's LIVE data: a file whose rows changed
// (other types / names than `shape`) is skipped with a message instead of
// failing; RunsWhateverIsInTheDirectory still runs it and checks every call
// against its row.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/store/point_store.hpp"
#include "robot_mitsu_core/store/program_store.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"
#include "seq_fixture.hpp"

using namespace seqtest;
using json = nlohmann::json;
using seq::RunOutcome;

namespace {

const std::string kWorkspace = RMC_WORKSPACE_DIR;
const std::string kProgramsDir = kWorkspace + "/programs";
const std::string kPointsFile = kWorkspace + "/variable/global_points.json";
const std::string kVarsFile = kWorkspace + "/variable/variables.json";

struct Expected {
  const char* name;
  const char* shape;                 ///< "TYPE:name ..." of the file the trace was made from
  std::vector<std::string> trace;    ///< the first motion calls, in order
  bool done;                         ///< true: the program ends by itself after them; false: it loops (stopped at the last one)
  int d0;                            ///< D0 / D1 when the run ended (both start at 0)
  int d1;
  int delay_ms;                      ///< sum of the DELAY rows that ran
};

const std::vector<Expected>& expectations() {
  static const std::vector<Expected> table{
  {"A1-6",
   "LABEL:LBL4 MOVEJ:P003 MOVEL:L004 MOVEL:L005 MOVEL:L006 MOVEL:L007 JUMP:JMP3",
   {"MOVEJ 2:P003 @50", "MOVEL 3:L004 @50", "MOVEL 4:L005 @50", "MOVEL 5:L006 @50", "MOVEL 6:L007 @50", "MOVEJ 2:P003 @50", "MOVEL 3:L004 @50", "MOVEL 4:L005 @50", "MOVEL 5:L006 @50", "MOVEL 6:L007 @50", "MOVEJ 2:P003 @50", "MOVEL 3:L004 @50", "MOVEL 4:L005 @50", "MOVEL 5:L006 @50", "MOVEL 6:L007 @50", "MOVEJ 2:P003 @50", "MOVEL 3:L004 @50", "MOVEL 4:L005 @50", "MOVEL 5:L006 @50", "MOVEL 6:L007 @50", "MOVEJ 2:P003 @50", "MOVEL 3:L004 @50", "MOVEL 4:L005 @50"},
   false, 0, 0, 0},
  {"A3",
   "LABEL:LBL4 MOVEJ:P002 MOVEJ:P002 JUMP:JMP3",
   {"MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100", "MOVEJ 3:P002 @100", "MOVEJ 2:P002 @100"},
   false, 0, 0, 0},
  {"P1-2",
   "MOVEL:L001 MOVEL:L001_1 SET_VAR:SET3",
   {"MOVEL 1:L001 @50", "MOVEL 2:L001_1 @50"},
   true, 0, 1, 0},
  {"Pick2",
   "MOVEL:L002 DELAY:D003 MOVEL:L001 DELAY:D004 MOVEL:L005 DELAY:D006 MOVEL:L012 DELAY:D008 MOVEL:L012 DELAY:D010 MOVEL:L012 DELAY:D012",
   {"MOVEL 1:L002 @50", "MOVEL 3:L001 @10", "MOVEL 5:L005 @50", "MOVEL 7:L012 @50", "MOVEL 9:L012 @10", "MOVEL 11:L012 @50"},
   true, 0, 0, 6000},
  {"Show",
   "LABEL:LBL13 MOVEL:L001 MOVEL:L002 MOVEL:L003 MOVEL:L004 MOVEL:L005 MOVEL:L006 MOVEL:L007 MOVEL:L008 MOVEL:L009 MOVEL:L010 MOVEL:L011 MOVEL:L012 JUMP:JMP14",
   {"MOVEL 2:L001 @50", "MOVEL 3:L002 @50", "MOVEL 4:L003 @50", "MOVEL 5:L004 @50", "MOVEL 6:L005 @50", "MOVEL 7:L006 @50", "MOVEL 8:L007 @50", "MOVEL 9:L008 @50", "MOVEL 10:L009 @50", "MOVEL 11:L010 @50", "MOVEL 12:L011 @50", "MOVEL 13:L012 @50", "MOVEL 2:L001 @50", "MOVEL 3:L002 @50", "MOVEL 4:L003 @50", "MOVEL 5:L004 @50", "MOVEL 6:L005 @50", "MOVEL 7:L006 @50", "MOVEL 8:L007 @50", "MOVEL 9:L008 @50", "MOVEL 10:L009 @50", "MOVEL 11:L010 @50", "MOVEL 12:L011 @50"},
   false, 0, 0, 0},
  {"TestRunB1F3",
   "MOVEJ:P002 LABEL:LBL11 MOVEL:L002 MOVEL:L003 MOVEL:L004 MOVEL:L005 MOVEL:L006 MOVEL:L007 MOVEL:L008 MOVEL:L009 MOVEL:L010 JUMP:JMP12",
   {"MOVEJ 1:P002 @60", "MOVEL 3:L002 @100", "MOVEL 4:L003 @100", "MOVEL 5:L004 @100", "MOVEL 6:L005 @100", "MOVEL 7:L006 @100", "MOVEL 8:L007 @100", "MOVEL 9:L008 @100", "MOVEL 10:L009 @100", "MOVEL 11:L010 @100", "MOVEL 3:L002 @100", "MOVEL 4:L003 @100", "MOVEL 5:L004 @100", "MOVEL 6:L005 @100", "MOVEL 7:L006 @100", "MOVEL 8:L007 @100", "MOVEL 9:L008 @100", "MOVEL 10:L009 @100", "MOVEL 11:L010 @100", "MOVEL 3:L002 @100", "MOVEL 4:L003 @100", "MOVEL 5:L004 @100", "MOVEL 6:L005 @100"},
   false, 0, 0, 0},
  {"Testrun6",
   "MOVEJ:P001 MOVEJ:P002",
   {"MOVEJ 1:P001 @50", "MOVEJ 2:P002 @50"},
   true, 0, 0, 0},
  {"bending",
   "MOVEL:L001",
   {"MOVEL 1:L001 @50"},
   true, 0, 0, 0},
  {"bendtest",
   "LABEL:LBL8 MOVEJ:P005 DELAY:D004 BEND:B002 DELAY:D003 BEND:B005 DELAY:D007 CALL:CALL10 SET_VAR:SET10 JUMP:JMP9",
   {"MOVEJ 2:P005 @50", "BEND 4:B002 @100", "BEND 6:B005 @100", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEJ 2:P005 @50", "BEND 4:B002 @100", "BEND 6:B005 @100", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEJ 2:P005 @50", "BEND 4:B002 @100", "BEND 6:B005 @100", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEL 8:CALL10 > 1:L001 @50", "MOVEL 8:CALL10 > 2:L001_1 @50", "MOVEJ 2:P005 @50", "BEND 4:B002 @100"},
   false, 3, 6, 1000},
  };
  return table;
}

// ---- reading the data files ------------------------------------------------------
bool readJsonFile(const std::string& path, json& out) {
  std::ifstream in(path);
  if (!in) return false;
  std::stringstream text;
  text << in.rdbuf();
  out = json::parse(text.str(), nullptr, false);
  return !out.is_discarded();
}

Vec3 vec3Of(const json& d, const char* key) {
  if (!d.contains(key)) return {0, 0, 0};
  return {d[key][0].get<double>(), d[key][1].get<double>(), d[key][2].get<double>()};
}
Joints6 joints6Of(const json& d, const char* key) {
  Joints6 out{0, 0, 0, 0, 0, 0};
  if (!d.contains(key)) return out;
  for (size_t i = 0; i < 6; ++i) out[i] = d[key][i].get<double>();
  return out;
}

/// The seam: one row of a program file -> store::Step (ProgramStep.from_dict:
/// a missing field keeps the default of the struct).
store::Step stepFromJson(const json& d) {
  store::Step s;
  s.type = store::stepTypeFromName(d.at("type").get<std::string>()).value();
  s.name = d.value("name", std::string());
  s.joints_rad = joints6Of(d, "joints");
  s.pos_m = vec3Of(d, "pos");
  s.euler_rad = vec3Of(d, "euler");
  s.speed_pct = d.value("speed", s.speed_pct);
  s.delay_ms = d.value("delay_ms", s.delay_ms);
  s.target = d.value("target", s.target);
  s.io_index = d.value("io_index", s.io_index);
  s.io_state = d.value("io_state", s.io_state);
  s.timeout_ms = d.value("timeout_ms", s.timeout_ms);
  s.offset_m = vec3Of(d, "offset");
  s.bend_angle_rad = d.value("bend_angle", s.bend_angle_rad);
  s.point_ref = d.value("point_ref", s.point_ref);
  s.off_pos_m = vec3Of(d, "off_pos");
  s.off_rot_rad = vec3Of(d, "off_rot");
  s.off_frame = d.value("off_frame", s.off_frame);
  s.repeat = d.value("repeat", s.repeat);
  s.var_index = d.value("var_index", s.var_index);
  s.var_op = d.value("var_op", s.var_op);
  s.var_value = d.value("var_value", s.var_value);
  s.if_src = d.value("if_src", s.if_src);
  s.cmp_op = d.value("cmp_op", s.cmp_op);
  return s;
}

/// The data directory of the workspace, loaded once per test.
struct DataFiles {
  bool programs_via_store{false};
  bool points_via_store{false};
  bool vars_via_store{false};
  std::map<std::string, store::Point> points;
  store::VarValues vars{};
  std::string problem;  ///< why the points / variables could not be loaded ("" = fine)

  DataFiles() {
    loadPoints();
    loadVars();
  }

  /// A saved program by name: the real store, else the seam.
  Result<store::Program> loadProgram(const std::string& name) {
    const store::ProgramStore real(kProgramsDir);
    Result<store::Program> r = real.load(name);
    if (r.ok()) {
      programs_via_store = true;
      return r;
    }
    if (r.code() != err::kNotImplemented) return r;  // the real store's verdict stands
    json data;
    if (!readJsonFile(kProgramsDir + "/" + name + ".json", data))
      return Status::Error(err::kNotFound, name + ".json: cannot read");
    store::Program p;
    p.name = name;
    p.version = data.value("version", store::kProgramFileVersion);
    for (const json& row : data.at("steps")) p.steps.push_back(stepFromJson(row));
    return p;
  }

  seq::ProgramLoader loader() {
    return [this](const std::string& name) { return loadProgram(name); };
  }

 private:
  void loadPoints() {
    store::PointStore real(kPointsFile);
    const Status st = real.load();
    if (st.ok()) {
      points_via_store = true;
      for (const store::Point& p : real.all()) points[p.name] = p;
      return;
    }
    if (st.code != err::kNotImplemented) {
      problem = "points: " + st.message;
      return;
    }
    json data;
    if (!readJsonFile(kPointsFile, data)) {
      problem = "points: cannot read " + kPointsFile;
      return;
    }
    for (const json& d : data.at("points")) {
      store::Point p;
      p.name = d.at("name").get<std::string>();
      p.joints_rad = joints6Of(d, "joints");
      p.pos_m = vec3Of(d, "pos");
      p.euler_rad = vec3Of(d, "euler");
      p.kind = d.value("kind", std::string());
      points[p.name] = p;
    }
  }
  void loadVars() {
    store::VariableStore real(kVarsFile);
    const Status st = real.load();
    if (st.ok()) {
      vars_via_store = true;
      vars = real.all();  // read only: the run below uses the fake registry
      return;
    }
    if (st.code != err::kNotImplemented) {
      problem = "variables: " + st.message;
      return;
    }
    json data;
    if (!readJsonFile(kVarsFile, data)) {
      problem = "variables: cannot read " + kVarsFile;
      return;
    }
    size_t i = 0;
    for (const json& v : data.at("values"))
      if (i < vars.size()) vars[i++] = v.get<int>();
  }
};

std::string shapeOf(const json& file) {
  std::string out;
  for (const json& s : file.at("steps")) {
    if (!out.empty()) out += " ";
    out += s.at("type").get<std::string>() + ":" + s.value("name", std::string());
  }
  return out;
}

std::vector<std::string> programNames() {
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(kProgramsDir, ec)) {
    const std::filesystem::path p = entry.path();
    if (p.extension() == ".json" && p.filename().string()[0] != '.') names.push_back(p.stem().string());
  }
  std::sort(names.begin(), names.end());
  return names;
}

/// Check ONE recorded motion call against the JSON row its label points at
/// ("8:CALL10 > 1:L001": row 8 of the open program is a CALL, row 1 of its
/// target is the step). The numbers come straight from the files.
void verifyCallAgainstFiles(const MotionCall& call, const std::string& program, const json& points_file) {
  SCOPED_TRACE("call " + traceOf(call) + " of " + program);
  json file;
  ASSERT_TRUE(readJsonFile(kProgramsDir + "/" + program + ".json", file));
  const json* row = nullptr;
  std::string rest = call.label;
  for (;;) {
    const size_t cut = rest.find(" > ");
    const std::string seg = rest.substr(0, cut);
    const size_t colon = seg.find(':');
    ASSERT_NE(colon, std::string::npos);
    const int index = std::stoi(seg.substr(0, colon)) - 1;
    const json& steps = file.at("steps");
    ASSERT_GE(index, 0);
    ASSERT_LT(index, static_cast<int>(steps.size()));
    row = &steps[static_cast<size_t>(index)];
    ASSERT_EQ(row->value("name", std::string()), seg.substr(colon + 1));
    if (cut == std::string::npos) break;
    ASSERT_EQ(row->at("type").get<std::string>(), "CALL");
    const std::string target = seq::callTargetName(row->at("target").get<std::string>());
    json sub;
    ASSERT_TRUE(readJsonFile(kProgramsDir + "/" + target + ".json", sub));
    file = sub;  // `row` is re-pointed in the next round
    rest = rest.substr(cut + 3);
  }
  const json& d = *row;
  const std::string type = d.at("type").get<std::string>();
  EXPECT_EQ(call.kind, type);
  EXPECT_EQ(call.speed, d.value("speed", 50));
  const std::string ref = d.value("point_ref", std::string());
  const json* point = nullptr;
  if (!ref.empty() && ref != store::kLastRef) {
    for (const json& p : points_file.at("points"))
      if (p.at("name").get<std::string>() == ref) point = &p;
    ASSERT_NE(point, nullptr) << "global point '" << ref << "' is not in " << kPointsFile;
  }
  if (type == "MOVEJ" || type == "HOME") {
    const Joints6 want_rad = joints6Of(point != nullptr ? *point : d, "joints");
    for (size_t i = 0; i < 6; ++i) EXPECT_NEAR(call.joints_deg[i], want_rad[i] * 180.0 / 3.14159265358979323846, 1e-9) << "J" << i + 1;
  } else if (type == "MOVEL") {
    if (ref == store::kLastRef) return;  // relative to the fake robot: covered by SeqSteps
    const json& base = point != nullptr ? *point : d;
    const Pose want = applyOffset(makePose(vec3Of(base, "pos"), vec3Of(base, "euler")), vec3Of(d, "off_pos"),
                                  vec3Of(d, "off_rot"),
                                  d.value("off_frame", std::string("world")) == "tool" ? Frame::Tool : Frame::World);
    for (size_t i = 0; i < 3; ++i) EXPECT_NEAR(call.pose.pos_m[i], want.pos_m[i], 1e-12);
    EXPECT_NEAR(call.pose.q.w, want.q.w, 1e-12);
    EXPECT_NEAR(call.pose.q.x, want.q.x, 1e-12);
    EXPECT_NEAR(call.pose.q.y, want.q.y, 1e-12);
    EXPECT_NEAR(call.pose.q.z, want.q.z, 1e-12);
  } else {
    ASSERT_EQ(type, "BEND");
    EXPECT_NEAR(call.bend.angle_rad, d.value("bend_angle", 0.0), 1e-15);
    const Vec3 offset = vec3Of(d, "offset");
    for (size_t i = 0; i < 3; ++i) EXPECT_NEAR(call.bend.offset_tool_m[i], offset[i], 1e-15);
    if (point != nullptr) {
      ASSERT_TRUE(call.bend.pivot_world_m.has_value());
      const Vec3 pivot = vec3Of(*point, "pos");
      for (size_t i = 0; i < 3; ++i) EXPECT_NEAR((*call.bend.pivot_world_m)[i], pivot[i], 1e-15);
    } else {
      EXPECT_FALSE(call.bend.pivot_world_m.has_value());
    }
  }
}

/// Wire the fixture to the data files and stop the run at the `limit`-th
/// motion call (the call is entered and answers "aborted").
void wire(Fixture& f, DataFiles& data, int limit) {
  f.points = data.points;
  f.on_motion = [&f, limit](int n, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
    if (n < limit) return std::nullopt;
    f.abort.set();
    return motion::abortCause(ctx.plc, ctx.pause);
  };
}
seq::SequencerDeps depsWithFiles(Fixture& f, DataFiles& data) {
  seq::SequencerDeps deps = f.deps();
  deps.loader = data.loader();
  return deps;
}

}  // namespace

TEST(SeqPrograms, TheDataFilesLoad) {
  DataFiles data;
  ASSERT_EQ(data.problem, "");
  EXPECT_FALSE(data.points.empty());
  for (const int v : data.vars) {
    EXPECT_GE(v, store::kVarMin);
    EXPECT_LE(v, store::kVarMax);
  }
  const std::vector<std::string> names = programNames();
  ASSERT_FALSE(names.empty()) << "no program in " << kProgramsDir;
  for (const std::string& name : names) {
    const Result<store::Program> p = data.loadProgram(name);
    ASSERT_TRUE(p.ok()) << name << ": " << p.message();
    EXPECT_FALSE(p.value().steps.empty()) << name;
  }
  std::printf("[ loaded   ] %zu programs via %s, %zu points via %s, variables via %s\n", names.size(),
              data.programs_via_store ? "store::ProgramStore" : "the seam (store stub linked)", data.points.size(),
              data.points_via_store ? "store::PointStore" : "the seam", data.vars_via_store ? "store::VariableStore" : "the seam");
}

TEST(SeqPrograms, ExactMotionSequenceOfEveryKnownProgram) {
  DataFiles data;
  ASSERT_EQ(data.problem, "");
  json points_file;
  ASSERT_TRUE(readJsonFile(kPointsFile, points_file));
  int checked = 0;
  for (const Expected& want : expectations()) {
    SCOPED_TRACE(std::string("program ") + want.name);
    json file;
    if (!readJsonFile(kProgramsDir + "/" + want.name + ".json", file) || shapeOf(file) != want.shape) {
      std::printf("[ changed  ] programs/%s.json is gone or was edited since the expectation was written - not compared\n",
                  want.name);
      continue;
    }
    const Result<store::Program> program = data.loadProgram(want.name);
    ASSERT_TRUE(program.ok()) << program.message();

    Fixture f;
    wire(f, data, want.done ? 1000000 : static_cast<int>(want.trace.size()));
    seq::Sequencer sequencer(depsWithFiles(f, data), f.clock.make());
    seq::RunRequest req;
    req.program = program.value();
    const double t0 = f.clock.now();
    const Status prepared = sequencer.prepare(req);
    ASSERT_TRUE(prepared.ok()) << prepared.message;
    const seq::RunResult r = sequencer.run(f.abort);

    if (want.done) {
      EXPECT_EQ(r.outcome, RunOutcome::Done) << r.message;
      EXPECT_EQ(r.message, "done");
    } else {
      EXPECT_EQ(r.outcome, RunOutcome::Stopped) << r.message;
      EXPECT_EQ(r.message, "stopped");
    }
    EXPECT_EQ(f.trace(), want.trace);
    for (const MotionCall& call : f.calls) verifyCallAgainstFiles(call, want.name, points_file);
    EXPECT_EQ(f.vars.get(0), want.d0);
    EXPECT_EQ(f.vars.get(1), want.d1);
    // fake clock: every finished motion takes 0.5 s, every DELAY its time, and
    // none of these programs ever waits for the loop pacing
    const size_t finished = want.done ? want.trace.size() : want.trace.size() - 1;
    EXPECT_NEAR(f.clock.now() - t0, 0.5 * static_cast<double>(finished) + want.delay_ms / 1000.0, 1e-9);
    EXPECT_TRUE(f.plc.outputs.empty());
    EXPECT_EQ(f.plc.io_reads, 0);
    ++checked;
  }
  std::printf("[ compared ] %d of %zu known programs\n", checked, expectations().size());
  EXPECT_GT(checked, 0);
}

TEST(SeqPrograms, RunsWhateverIsInTheDirectory) {
  DataFiles data;
  ASSERT_EQ(data.problem, "");
  json points_file;
  ASSERT_TRUE(readJsonFile(kPointsFile, points_file));
  for (const std::string& name : programNames()) {
    SCOPED_TRACE("program " + name);
    const Result<store::Program> program = data.loadProgram(name);
    ASSERT_TRUE(program.ok()) << program.message();
    Fixture f;
    wire(f, data, 60);
    f.vars.values = data.vars;  // the operator's counters as they are (the fake registry: nothing is written back)
    for (int x = 0; x < 16; ++x) f.plc.setInput(x, true);  // a WAIT_IN / IF on an input does not block the tour
    seq::Sequencer sequencer(depsWithFiles(f, data), f.clock.make());
    seq::RunRequest req;
    req.program = program.value();
    const Status prepared = sequencer.prepare(req);
    ASSERT_TRUE(prepared.ok()) << prepared.message;
    const seq::RunResult r = sequencer.run(f.abort);
    EXPECT_NE(r.outcome, RunOutcome::Error) << r.code << ": " << r.message;
    EXPECT_LE(f.calls.size(), 60u);
    for (const MotionCall& call : f.calls) verifyCallAgainstFiles(call, name, points_file);
    EXPECT_FALSE(sequencer.running());
    std::printf("[ ran      ] %-12s %-8s %2zu motion calls, %3zu rows dispatched, %.2f s on the fake clock\n", name.c_str(),
                r.message.c_str(), f.calls.size(), f.dispatched().size(), f.clock.now() - 1000.0);
  }
}

TEST(SeqPrograms, RunToEveryRowOfEveryProgram) {
  DataFiles data;
  ASSERT_EQ(data.problem, "");
  json points_file;
  ASSERT_TRUE(readJsonFile(kPointsFile, points_file));
  int rows = 0;
  for (const std::string& name : programNames()) {
    const Result<store::Program> program = data.loadProgram(name);
    ASSERT_TRUE(program.ok()) << program.message();
    for (int i = 0; i < static_cast<int>(program.value().steps.size()); ++i) {
      SCOPED_TRACE("program " + name + " row " + std::to_string(i + 1));
      const store::Step& step = program.value().steps[static_cast<size_t>(i)];
      Fixture f;
      wire(f, data, 1000000);
      for (int x = 0; x < 16; ++x) f.plc.setInput(x, step.io_state);
      seq::Sequencer sequencer(depsWithFiles(f, data), f.clock.make());
      seq::RunRequest req;
      req.program = program.value();
      req.start_index = i;
      req.single = true;
      const Status prepared = sequencer.prepare(req);
      ASSERT_TRUE(prepared.ok()) << prepared.message;
      const seq::RunResult r = sequencer.run(f.abort);
      EXPECT_EQ(r.outcome, RunOutcome::Done) << r.message;
      // "run to" a motion row is exactly one motion call - unless the row is a CALL
      const bool motion_row = step.type == store::StepType::MoveJ || step.type == store::StepType::MoveL ||
                              step.type == store::StepType::Home || step.type == store::StepType::Bend;
      if (step.type != store::StepType::Call) {
        EXPECT_EQ(f.calls.size(), motion_row ? 1u : 0u);
        EXPECT_EQ(f.dispatched().size(), 1u);
      }
      for (const MotionCall& call : f.calls) verifyCallAgainstFiles(call, name, points_file);
      ++rows;
    }
  }
  std::printf("[ ran      ] run-to-step on %d rows\n", rows);
}
