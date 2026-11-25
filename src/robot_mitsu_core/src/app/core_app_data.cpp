// CoreApp command layer, part 2: points, die-centre calibration, variables,
// program files, the open program and the run commands (docs/API.md 5.7-5.11).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>

#include "core_app_impl.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"

namespace rmc::app {

using detail::Args;
using detail::errReply;
using detail::fromStatus;
using detail::okReply;
using nlohmann::json;

namespace {

/// The open program is one document every client fetches whole: keep it bounded.
constexpr size_t kMaxProgramSteps = 10000;
constexpr size_t kMaxCalibSamples = 100;

std::string printable(const std::string& text, size_t max_bytes = 64) {
  std::string out = text.substr(0, max_bytes);
  for (char& ch : out)
    if (static_cast<unsigned char>(ch) < 0x20 || ch == 0x7F) ch = '?';
  return out;
}

std::string trimmed(const std::string& text) {
  const char* ws = " \t\r\n";
  const size_t a = text.find_first_not_of(ws);
  if (a == std::string::npos) return "";
  return text.substr(a, text.find_last_not_of(ws) - a + 1);
}

/// Next free "<base>_<n>" (port of ProgramPanel._dup_name): an existing
/// _<digits> tail IS the counter, so a copy of a copy keeps counting up.
std::string dupName(const std::string& name, const std::set<std::string>& taken) {
  std::string base = name;
  const size_t us = base.rfind('_');
  if (us != std::string::npos && us + 1 < base.size() &&
      std::all_of(base.begin() + static_cast<std::ptrdiff_t>(us) + 1, base.end(),
                  [](char ch) { return ch >= '0' && ch <= '9'; }))
    base.erase(us);
  for (int n = 1;; ++n) {
    const std::string candidate = base + "_" + std::to_string(n);
    if (taken.count(candidate) == 0) return candidate;
  }
}

/// OPEN_ISSUES store review SR2: an added / updated MOVEJ / HOME without
/// `joints_deg`, or MOVEL without `pos_mm` / `rpy_deg`, would become a move to
/// the all-zero default pose. Refused unless the step is bound to a point
/// (`point_ref`). With `merge`, a value the row already holds counts - but
/// only when the row held a pose of its own (same family, not point-bound).
Status requirePose(const json& j, const store::Step* merge_base) {
  if (!j.is_object()) return Status::Ok();  // the codec answers bad_args
  std::optional<store::StepType> type;
  const auto type_it = j.find("type");
  if (type_it != j.end()) {
    if (!type_it->is_string()) return Status::Ok();  // the codec names it
    type = store::stepTypeFromName(type_it->get_ref<const std::string&>());
  } else if (merge_base != nullptr) {
    type = merge_base->type;
  }
  if (!type) return Status::Ok();
  std::string ref;
  const auto ref_it = j.find("point_ref");
  if (ref_it != j.end()) {
    if (!ref_it->is_string()) return Status::Ok();
    ref = ref_it->get<std::string>();
  } else if (merge_base != nullptr) {
    ref = merge_base->point_ref;
  }
  if (!ref.empty()) return Status::Ok();
  const bool own = merge_base != nullptr && merge_base->point_ref.empty();
  const store::StepType bt = merge_base != nullptr ? merge_base->type : store::StepType::Comment;
  const bool base_joints =
      own && (bt == store::StepType::MoveJ || bt == store::StepType::Home || bt == store::StepType::MoveL);
  const bool base_pose = own && bt == store::StepType::MoveL;
  const char* name = store::stepTypeName(*type);
  if ((*type == store::StepType::MoveJ || *type == store::StepType::Home) && !j.contains("joints_deg") && !base_joints)
    return Status::Error(err::kBadArgs, std::string("joints_deg: missing - a ") + name +
                                            " step needs its target joints (or a point_ref)");
  if (*type == store::StepType::MoveL) {
    if (!j.contains("pos_mm") && !base_pose)
      return Status::Error(err::kBadArgs, "pos_mm: missing - a MOVEL step needs its target position (or a point_ref)");
    if (!j.contains("rpy_deg") && !base_pose)
      return Status::Error(err::kBadArgs, "rpy_deg: missing - a MOVEL step needs its target orientation (or a point_ref)");
  }
  return Status::Ok();
}

double norm3(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

double fin(double v) { return std::isfinite(v) ? v : 0.0; }
json vec3Json(const Vec3& v) { return json::array({fin(v[0]), fin(v[1]), fin(v[2])}); }

}  // namespace

Result<Joints6> CoreApp::Impl::actualJointsDeg() const {
  const plc::StatusSnapshot s = snapshotNow();
  if (s.link != plc::LinkState::Online || !s.valid)
    return Status::Error(err::kNoPose, "no joint positions from the PLC yet");
  return s.actual_model_deg;
}

void CoreApp::Impl::pointsChanged() {
  emit(Level::Info, "store", "points_changed", "global points changed", json{{"rev", data->pointsRevision()}});
}

// ============================================================================
// 5.7 points
// ============================================================================
server::CommandReply CoreApp::Impl::cmdPointsList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json points = json::array();
  for (const store::Point& p : data->points()) points.push_back(data->pointToApi(p));
  return okReply(json{{"rev", data->pointsRevision()}, {"points", std::move(points)}});
}

server::CommandReply CoreApp::Impl::cmdPointsTeach(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  bool overwrite = false;
  a.text("name", name);
  a.optBoolean("overwrite", overwrite);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  name = trimmed(name);
  if (Status st = data->checkPointName(name); !st.ok()) return fromStatus(st);
  if (!overwrite && data->point(name))
    return errReply(err::kExists, "'" + printable(name) + "' already exists - pass overwrite to update it");
  if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
  if (Result<Joints6> j = actualJointsDeg(); !j.ok()) return fromStatus(j.status());

  // the TF pose, accepted only when it agrees with FK of the PLC joints
  const Result<Pose> tip = motion->verifiedTipPose(nullptr);
  if (!tip.ok()) return fromStatus(tip.status());
  const Result<Joints6> joints = actualJointsDeg();
  if (!joints.ok()) return fromStatus(joints.status());

  store::Point point;
  point.name = name;
  point.joints_rad = degToRad(joints.value());
  point.pos_m = tip.value().pos_m;
  point.euler_rad = quatToEuler(tip.value().q);
  point.kind = "";
  const Status saved = data->pointSet(point, overwrite);
  if (!saved.ok()) {
    if (saved.code == err::kIo) pointsChanged();  // held in memory only - the text says so
    return fromStatus(saved);
  }
  pointsChanged();
  return okReply(json{{"point", data->pointToApi(point)}});
}

server::CommandReply CoreApp::Impl::cmdPointsRename(const CommandContext& c) {
  Args a(c.args);
  std::string name, new_name;
  a.text("name", name);
  a.text("new_name", new_name);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  new_name = trimmed(new_name);
  if (Status st = data->checkPointName(new_name); !st.ok()) return fromStatus(st);
  const Status renamed = data->pointRename(name, new_name);
  if (!renamed.ok() && renamed.code != err::kIo) return fromStatus(renamed);

  // the references of the OPEN program follow (files on disk are not touched)
  int refs = 0;
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    refs = store::renamePointRef(doc, name, new_name);
    if (refs > 0) {
      doc_dirty = true;
      docChangedLocked("points.rename");
    }
  }
  pointsChanged();
  if (!renamed.ok()) return fromStatus(renamed);
  return okReply(json{{"renamed_refs", refs}});
}

server::CommandReply CoreApp::Impl::cmdPointsDelete(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  a.text("name", name);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  int used_by = 0;
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    used_by = store::countPointRef(doc, name);
  }
  const Status removed = data->pointRemove(name);
  if (!removed.ok()) {
    if (removed.code == err::kIo) pointsChanged();
    return fromStatus(removed);
  }
  pointsChanged();
  return okReply(json{{"used_by", used_by}});
}

// ============================================================================
// 5.8 die-centre calibration
// ============================================================================
json CoreApp::Impl::calibJsonLocked() {
  json samples = json::array();
  for (const motion::PivotSample& s : calib_samples)
    samples.push_back({{"pos_mm", vec3Json(mToMm(s.tip.pos_m))}, {"rpy_deg", vec3Json(radToDeg(quatToEuler(s.tip.q)))}});
  const double spread = calib_samples.size() >= 2 ? fin(motion->pairwiseMaxAngleDeg(calib_samples)) : 0.0;
  json solution = nullptr;
  if (calib_samples.size() >= static_cast<size_t>(motion::kCalibMinSamples)) {
    const Result<motion::PivotSolution> solved = motion->solvePivot(calib_samples);
    if (solved.ok()) {
      const motion::PivotSolution& s = solved.value();
      json residuals = json::array();
      for (double r : s.residuals_m) residuals.push_back(fin(mToMm(r)));
      solution = {{"centre_mm", vec3Json(mToMm(s.centre_m))},
                  {"tip_offset_mm", vec3Json(mToMm(s.tip_offset_m))},
                  {"tip_offset_len_mm", fin(mToMm(norm3(s.tip_offset_m)))},
                  {"residuals_mm", std::move(residuals)},
                  {"rms_mm", fin(mToMm(s.rms_m))},
                  {"rank", s.rank},
                  {"degenerate", s.degenerate},
                  {"low_quality", s.low_quality}};
    }
  }
  return json{{"samples", std::move(samples)},
              {"min_samples", motion::kCalibMinSamples},
              {"spread_deg", spread},
              {"spread_ok", spread >= motion::kCalibWarnAngleDeg},
              {"solution", std::move(solution)}};
}

server::CommandReply CoreApp::Impl::cmdCalibGet(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(calib_mu);
  return okReply(calibJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdCalibAddSample(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
  if (Result<Joints6> j = actualJointsDeg(); !j.ok()) return fromStatus(j.status());
  const Result<Pose> tip = motion->verifiedTipPose(nullptr);
  if (!tip.ok()) return fromStatus(tip.status());
  const Result<Joints6> joints = actualJointsDeg();
  if (!joints.ok()) return fromStatus(joints.status());

  std::lock_guard<std::mutex> lock(calib_mu);
  if (calib_samples.size() >= kMaxCalibSamples)
    return errReply(err::kCalibration, "the session already holds " + std::to_string(kMaxCalibSamples) +
                                           " samples - save or clear it");
  calib_samples.push_back(motion::PivotSample{degToRad(joints.value()), tip.value()});
  ++calib_rev;
  return okReply(calibJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdCalibRemoveLast(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(calib_mu);
  if (!calib_samples.empty()) {
    calib_samples.pop_back();
    ++calib_rev;
  }
  return okReply(calibJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdCalibClear(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(calib_mu);
  if (!calib_samples.empty()) {
    calib_samples.clear();
    ++calib_rev;
  }
  return okReply(calibJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdCalibSave(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  bool overwrite = false, accept_low_quality = false;
  a.text("name", name);
  a.optBoolean("overwrite", overwrite);
  a.optBoolean("accept_low_quality", accept_low_quality);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  name = trimmed(name);
  if (Status st = data->checkPointName(name); !st.ok()) return fromStatus(st);

  store::Point point;
  double rms_mm = 0.0;
  {
    std::lock_guard<std::mutex> lock(calib_mu);
    if (calib_samples.size() < static_cast<size_t>(motion::kCalibMinSamples))
      return errReply(err::kCalibration, "need at least " + std::to_string(motion::kCalibMinSamples) +
                                             " samples (have " + std::to_string(calib_samples.size()) + ")");
    const Result<motion::PivotSolution> solved = motion->solvePivot(calib_samples);
    if (!solved.ok())
      return errReply(err::kCalibration, solved.message().empty() ? "the centre cannot be computed" : solved.message());
    const motion::PivotSolution& s = solved.value();
    char text[200];
    if (s.degenerate) {
      if (s.spread_deg < motion::kCalibWarnAngleDeg)
        std::snprintf(text, sizeof(text),
                      "orientation spread is only %.1f\xC2\xB0 (need \xE2\x89\xA5 %.0f\xC2\xB0) - re-orient the tool "
                      "more between the touches (J4 / J5, not just J6)",
                      fin(s.spread_deg), motion::kCalibWarnAngleDeg);
      else
        std::snprintf(text, sizeof(text), "the samples do not determine the centre (rank %d of 6) - add touches "
                                          "with other tool orientations", s.rank);
      return errReply(err::kCalibration, text);
    }
    rms_mm = fin(mToMm(s.rms_m));
    if (s.low_quality && !accept_low_quality) {
      std::snprintf(text, sizeof(text),
                    "the touches scatter by %.2f mm RMS (more than %.1f mm) - repeat them, or pass "
                    "accept_low_quality", rms_mm, mToMm(motion::kCalibWarnRmsM));
      return errReply(err::kCalibration, text);
    }
    if (!overwrite && data->point(name))
      return errReply(err::kExists, "'" + printable(name) + "' already exists - pass overwrite to replace it");
    const motion::PivotSample& last = calib_samples.back();
    point.name = name;
    point.joints_rad = last.joints_rad;        // the LAST touch pose ...
    point.euler_rad = quatToEuler(last.tip.q);
    point.pos_m = s.centre_m;                  // ... but the COMPUTED centre
    point.kind = store::kDieKind;
    const Status saved = data->pointSet(point, overwrite);
    if (!saved.ok()) {
      if (saved.code == err::kIo) pointsChanged();
      return fromStatus(saved);
    }
    calib_samples.clear();  // the session is done
    ++calib_rev;
  }
  pointsChanged();
  return okReply(json{{"point", data->pointToApi(point)}, {"rms_mm", rms_mm}});
}

// ============================================================================
// 5.9 variables
// ============================================================================
server::CommandReply CoreApp::Impl::cmdVarsSet(const CommandContext& c) {
  Args a(c.args);
  int index = 0, value = 0;
  a.integer("index", 0, store::kVarCount - 1, index);
  a.integer("value", store::kVarMin, store::kVarMax, value);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const Result<int> stored = data->varSet(index, value);
  if (!stored.ok()) return fromStatus(stored.status());
  return okReply(json{{"index", index}, {"value", stored.value()}});
}

server::CommandReply CoreApp::Impl::cmdVarsReset(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  return fromStatus(data->varResetAll());
}

namespace {
json varMetaJson(const store::VarMeta& m) {
  return json{{"name", m.name}, {"kind", store::varKindName(m.kind)}, {"target", m.target}, {"show_on_run", m.show_on_run}};
}
}  // namespace

server::CommandReply CoreApp::Impl::cmdVarsMetaList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  // revision first: a change between the two reads makes the client fetch again, never miss one
  const uint64_t rev = data->varMetaRevision();
  json meta = json::array();
  for (const store::VarMeta& m : data->varMeta()) meta.push_back(varMetaJson(m));
  return okReply(json{{"rev", rev}, {"meta", std::move(meta)}});
}

server::CommandReply CoreApp::Impl::cmdVarsMetaSet(const CommandContext& c) {
  Args a(c.args);
  int index = 0;
  a.integer("index", 0, store::kVarCount - 1, index);
  store::VarMetaPatch patch;
  if (a.has("name")) {
    std::string name;
    // bytes: 32 characters of up to 4 bytes; the store counts the characters
    if (a.text("name", name, 4 * store::kVarNameMaxChars + 64)) patch.name = name;
  }
  if (a.has("kind")) {
    int kind = 0;
    if (a.choice("kind", {"value", "counter", "pallet"}, kind))
      patch.kind = kind == 0 ? store::VarKind::Value : kind == 1 ? store::VarKind::Counter : store::VarKind::Pallet;
  }
  if (a.has("target")) {
    int target = 0;
    if (a.integer("target", 0, store::kVarTargetMax, target)) patch.target = target;
  }
  if (a.has("show_on_run")) {
    bool show = false;
    if (a.boolean("show_on_run", show)) patch.show_on_run = show;
  }
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const uint64_t rev_before = data->varMetaRevision();
  const Result<store::VarMeta> stored = data->varMetaUpdate(index, patch);
  const uint64_t rev = data->varMetaRevision();
  if (rev != rev_before)  // also after a failed save: the change is in memory
    emit(Level::Info, "store", "vars_meta_changed", "D" + std::to_string(index) + ": name / kind / target changed",
         json{{"rev", rev}, {"index", index}});
  if (!stored.ok()) return fromStatus(stored.status());
  return okReply(json{{"index", index}, {"meta", varMetaJson(stored.value())}, {"rev", rev}});
}

// ============================================================================
// 5.10 programs
// ============================================================================
json CoreApp::Impl::docJsonLocked() const {
  json j = data->programToApi(doc);
  if (!j.is_object()) j = json::object();
  j["name"] = doc.name;
  j["rev"] = doc_rev;
  j["dirty"] = doc_dirty;
  if (!j.contains("steps") || !j["steps"].is_array()) j["steps"] = json::array();
  if (!j.contains("warnings") || !j["warnings"].is_array()) j["warnings"] = doc.warnings;
  return j;
}

void CoreApp::Impl::docChangedLocked(const std::string& reason) {
  ++doc_rev;
  emit(Level::Info, "store", "program_changed",
       "program " + (doc.name.empty() ? std::string("(unsaved)") : "'" + doc.name + "'") + ": " + reason,
       json{{"rev", doc_rev}, {"name", doc.name}, {"dirty", doc_dirty}, {"reason", reason}});
}

Status CoreApp::Impl::checkRevLocked(uint64_t rev) const {
  if (rev == doc_rev) return Status::Ok();
  return Status::Error(err::kStaleRev, "the open program changed (it is at rev " + std::to_string(doc_rev) +
                                           ", you sent " + std::to_string(rev) + ") - refetch it");
}

server::CommandReply CoreApp::Impl::cmdProgramsList(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  json list = json::array();
  for (const store::ProgramInfo& p : data->programList())
    list.push_back({{"name", p.name}, {"mtime", p.mtime_s}, {"size", p.size_bytes}});
  return okReply(json{{"programs", std::move(list)}});
}

server::CommandReply CoreApp::Impl::cmdProgramsRead(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  a.text("name", name, 65536);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  const Result<store::Program> loaded = data->programLoad(name);
  if (!loaded.ok()) return fromStatus(loaded.status());
  json j = data->programToApi(loaded.value());
  if (!j.is_object()) j = json::object();
  j["name"] = name;
  if (!j.contains("steps") || !j["steps"].is_array()) j["steps"] = json::array();
  if (!j.contains("warnings") || !j["warnings"].is_array()) j["warnings"] = loaded.value().warnings;
  return okReply(std::move(j));
}

server::CommandReply CoreApp::Impl::cmdProgramsDelete(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  a.text("name", name, 65536);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> io(doc_io_mu);
  if (Status st = data->programRemove(name); !st.ok()) return fromStatus(st);
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    if (!doc.name.empty() && doc.name == name) {  // the document stays open, as unsaved
      doc.name.clear();
      doc_dirty = true;
      docChangedLocked("programs.delete");
    }
  }
  emit(Level::Info, "store", "programs_changed", "program '" + printable(name) + "' deleted by " + c.client.user,
       json::object());
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdProgramGet(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(doc_mu);
  return okReply(docJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdProgramOpen(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  bool discard = false;
  a.text("name", name, 65536);
  a.optBoolean("discard", discard);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> io(doc_io_mu);
  const auto unsaved = [this, discard]() -> bool {
    std::lock_guard<std::mutex> lock(doc_mu);
    return doc_dirty && !discard;
  };
  if (unsaved()) return errReply(err::kUnsavedChanges, "the open program has unsaved changes - save it or pass discard");
  // The file is read WITHOUT doc_mu: the main loop takes doc_mu for every
  // state frame, and a big file must not stall the loop that feeds the
  // heartbeat. Validated as a whole: all or nothing.
  Result<store::Program> loaded = data->programLoad(name);
  if (!loaded.ok()) return fromStatus(loaded.status());
  std::lock_guard<std::mutex> lock(doc_mu);
  if (doc_dirty && !discard)  // edited while the file was read
    return errReply(err::kUnsavedChanges, "the open program has unsaved changes - save it or pass discard");
  doc = std::move(loaded.value());
  doc.name = name;
  doc_dirty = false;
  docChangedLocked("open");
  return okReply(docJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdProgramNew(const CommandContext& c) {
  Args a(c.args);
  bool discard = false;
  a.optBoolean("discard", discard);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> io(doc_io_mu);
  std::lock_guard<std::mutex> lock(doc_mu);
  if (doc_dirty && !discard)
    return errReply(err::kUnsavedChanges, "the open program has unsaved changes - save it or pass discard");
  doc = store::Program{};
  doc_dirty = false;
  docChangedLocked("new");
  return okReply(docJsonLocked());
}

server::CommandReply CoreApp::Impl::cmdProgramSave(const CommandContext& c) {
  Args a(c.args);
  std::string name;
  bool overwrite = false;
  const bool has_name = a.has("name");
  a.optText("name", name, 65536);
  a.optBoolean("overwrite", overwrite);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  uint64_t rev = 0;
  {
    std::lock_guard<std::mutex> io(doc_io_mu);
    // a COPY is written WITHOUT doc_mu (see program.open)
    store::Program copy;
    uint64_t copy_rev = 0;
    bool same = false;
    std::string target;
    {
      std::lock_guard<std::mutex> lock(doc_mu);
      target = has_name ? name : doc.name;
      same = target == doc.name;
      copy = doc;
      copy_rev = doc_rev;
    }
    if (target.empty()) return errReply(err::kBadName, "the program has no name yet - give one");
    if (Status st = data->checkProgramName(target); !st.ok()) return fromStatus(st);
    // saving under the current name needs no overwrite; another existing name does
    if (Status st = data->programSave(target, copy, same || overwrite); !st.ok()) return fromStatus(st);
    std::lock_guard<std::mutex> lock(doc_mu);
    doc.name = target;
    doc_dirty = doc_rev != copy_rev;  // edited while it was written: the file holds the older state
    rev = doc_rev;  // a save is not an edit: the revision stays
    emit(Level::Info, "store", "program_changed", "program '" + target + "' saved by " + c.client.user,
         json{{"rev", doc_rev}, {"name", doc.name}, {"dirty", doc_dirty}, {"reason", "save"}});
    name = target;
  }
  emit(Level::Info, "store", "programs_changed", "program list changed", json::object());
  return okReply(json{{"name", name}, {"rev", rev}});
}

server::CommandReply CoreApp::Impl::cmdStepAdd(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  a.id("rev", 0, rev);
  const json* step_json = a.object("step");
  const bool has_index = a.has("index");
  long long index = 0;
  if (has_index) a.integer("index", 0, static_cast<long long>(kMaxProgramSteps), index);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);

  std::lock_guard<std::mutex> lock(doc_mu);
  // stale_rev before anything else of the edit (OPEN_ISSUES WB2R-3)
  if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
  if (Status st = requirePose(*step_json, nullptr); !st.ok()) return fromStatus(st);
  Result<store::Step> step = data->stepFromApi(*step_json);
  if (!step.ok()) return fromStatus(step.status());
  const size_t len = doc.steps.size();
  if (len >= kMaxProgramSteps)
    return errReply(err::kBadArgs, "the program already has " + std::to_string(kMaxProgramSteps) + " steps");
  if (!has_index) index = static_cast<long long>(len);
  if (static_cast<size_t>(index) > len)
    return errReply(err::kBadArgs, "index: must be a whole number 0.." + std::to_string(len));
  doc.steps.insert(doc.steps.begin() + index, std::move(step.value()));
  doc_dirty = true;
  docChangedLocked("step.add");
  return okReply(json{{"rev", doc_rev}, {"index", index}});
}

server::CommandReply CoreApp::Impl::cmdStepRecord(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  int kind_i = 0, speed_pct = 50;
  long long index = 0;
  std::string name;
  a.id("rev", 0, rev);
  a.choice("kind", {"MOVEJ", "MOVEL"}, kind_i);
  const bool has_index = a.has("index");
  if (has_index) a.integer("index", 0, static_cast<long long>(kMaxProgramSteps), index);
  a.optInteger("speed_pct", 1, 100, speed_pct);
  const bool has_name = a.has("name");
  a.optText("name", name, 200);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
    if (has_index && static_cast<size_t>(index) > doc.steps.size())
      return errReply(err::kBadArgs, "index: must be a whole number 0.." + std::to_string(doc.steps.size()));
    if (doc.steps.size() >= kMaxProgramSteps)
      return errReply(err::kBadArgs, "the program already has " + std::to_string(kMaxProgramSteps) + " steps");
  }

  // the current pose (the old "Rec J" / "Rec L")
  store::Step step;
  step.speed_pct = speed_pct;
  if (kind_i == 0) {
    step.type = store::StepType::MoveJ;
    const Result<Joints6> joints = actualJointsDeg();
    if (!joints.ok()) return fromStatus(joints.status());
    const Result<Joints6> clean = checkTargetDeg(joints.value());
    if (!clean.ok()) return errReply(err::kTargetLimit, "MOVEJ not recorded: " + clean.message());
    step.joints_rad = degToRad(clean.value());
  } else {
    step.type = store::StepType::MoveL;
    if (Status st = poseUsable(true); !st.ok()) return fromStatus(st);
    if (Result<Joints6> j = actualJointsDeg(); !j.ok()) return fromStatus(j.status());
    const Result<Pose> tip = motion->verifiedTipPose(nullptr);
    if (!tip.ok()) return fromStatus(tip.status());
    const Result<Joints6> joints = actualJointsDeg();
    if (!joints.ok()) return fromStatus(joints.status());
    step.joints_rad = degToRad(joints.value());
    step.pos_m = tip.value().pos_m;
    step.euler_rad = quatToEuler(tip.value().q);
  }

  std::lock_guard<std::mutex> lock(doc_mu);
  if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);  // it may have changed while the pose was verified
  const size_t len = doc.steps.size();
  if (!has_index) index = static_cast<long long>(len);
  if (static_cast<size_t>(index) > len)
    return errReply(err::kBadArgs, "index: must be a whole number 0.." + std::to_string(len));
  if (has_name) {
    step.name = name;
  } else {
    // PAR-2: as the old GUI's Rec J / Rec L - P / L + (number of steps + 1),
    // wherever the row is inserted - and counted on until the name is free,
    // so that recording never produces a second step of the same name.
    const char letter = kind_i == 0 ? 'P' : 'L';
    for (size_t n = len + 1;; ++n) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%c%03zu", letter, n);
      const bool taken = std::any_of(doc.steps.begin(), doc.steps.end(),
                                     [&buf](const store::Step& s) { return s.name == buf; });
      if (!taken) {
        step.name = buf;
        break;
      }
    }
  }
  doc.steps.insert(doc.steps.begin() + index, step);
  doc_dirty = true;
  docChangedLocked("step.record");
  return okReply(json{{"rev", doc_rev}, {"index", index}, {"step", data->stepToApi(step)}});
}

server::CommandReply CoreApp::Impl::cmdStepUpdate(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  long long index = 0;
  bool merge = false;
  a.id("rev", 0, rev);
  a.integer("index", 0, static_cast<long long>(kMaxProgramSteps), index);
  const json* step_json = a.object("step");
  a.optBoolean("merge", merge);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);

  std::lock_guard<std::mutex> lock(doc_mu);
  if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
  if (static_cast<size_t>(index) >= doc.steps.size())
    return errReply(err::kBadArgs, doc.steps.empty() ? std::string("index: the program has no steps")
                                                     : "index: must be a whole number 0.." +
                                                           std::to_string(doc.steps.size() - 1));
  const store::Step& base = doc.steps[static_cast<size_t>(index)];
  if (Status st = requirePose(*step_json, merge ? &base : nullptr); !st.ok()) return fromStatus(st);
  Result<store::Step> step = data->stepUpdateFromApi(base, *step_json, merge);
  if (!step.ok()) return fromStatus(step.status());
  doc.steps[static_cast<size_t>(index)] = std::move(step.value());
  doc_dirty = true;
  docChangedLocked("step.update");
  return okReply(json{{"rev", doc_rev}});
}

server::CommandReply CoreApp::Impl::cmdStepDelete(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  a.id("rev", 0, rev);
  std::lock_guard<std::mutex> lock(doc_mu);
  // stale_rev FIRST: the row numbers of a stale client refer to another document
  if (a.ok())
    if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
  std::vector<int> rows;
  a.indices("indices", doc.steps.size(), rows);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::sort(rows.begin(), rows.end(), std::greater<int>());
  for (int r : rows) doc.steps.erase(doc.steps.begin() + r);
  doc_dirty = true;
  docChangedLocked("step.delete");
  return okReply(json{{"rev", doc_rev}});
}

server::CommandReply CoreApp::Impl::cmdStepMove(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  long long delta = 0;
  a.id("rev", 0, rev);
  if (a.integer("delta", -1, 1, delta) && delta == 0) a.fail("delta: must be -1 or 1");
  std::lock_guard<std::mutex> lock(doc_mu);
  if (a.ok())  // stale_rev first (see step.delete)
    if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
  std::vector<int> rows;
  a.indices("indices", doc.steps.size(), rows);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::sort(rows.begin(), rows.end());
  // the old "up" / "down": the selected rows move by one, keeping their order
  if (delta < 0) {
    if (rows.front() == 0) return errReply(err::kBadArgs, "indices: the first row is already at the top");
    for (int r : rows) std::swap(doc.steps[static_cast<size_t>(r - 1)], doc.steps[static_cast<size_t>(r)]);
  } else {
    if (static_cast<size_t>(rows.back()) + 1 >= doc.steps.size())
      return errReply(err::kBadArgs, "indices: the last row is already at the bottom");
    for (auto it = rows.rbegin(); it != rows.rend(); ++it)
      std::swap(doc.steps[static_cast<size_t>(*it)], doc.steps[static_cast<size_t>(*it + 1)]);
  }
  for (int& r : rows) r += static_cast<int>(delta);
  doc_dirty = true;
  docChangedLocked("step.move");
  return okReply(json{{"rev", doc_rev}, {"indices", rows}});
}

server::CommandReply CoreApp::Impl::cmdStepDuplicate(const CommandContext& c) {
  Args a(c.args);
  uint64_t rev = 0;
  a.id("rev", 0, rev);
  std::lock_guard<std::mutex> lock(doc_mu);
  if (a.ok())  // stale_rev first (see step.delete)
    if (Status st = checkRevLocked(rev); !st.ok()) return fromStatus(st);
  std::vector<int> rows;
  a.indices("indices", doc.steps.size(), rows);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (doc.steps.size() + rows.size() > kMaxProgramSteps)
    return errReply(err::kBadArgs, "the program would have more than " + std::to_string(kMaxProgramSteps) + " steps");
  std::sort(rows.begin(), rows.end());
  // copies right after the last selected row; names get the next free <base>_<n>
  const size_t insert_at = static_cast<size_t>(rows.back()) + 1;
  std::set<std::string> taken;
  for (const store::Step& s : doc.steps) taken.insert(s.name);
  std::vector<store::Step> copies;
  for (int r : rows) {
    store::Step copy = doc.steps[static_cast<size_t>(r)];
    copy.name = dupName(copy.name, taken);
    taken.insert(copy.name);
    copies.push_back(std::move(copy));
  }
  doc.steps.insert(doc.steps.begin() + static_cast<std::ptrdiff_t>(insert_at), copies.begin(), copies.end());
  std::vector<int> new_rows;
  for (size_t k = 0; k < copies.size(); ++k) new_rows.push_back(static_cast<int>(insert_at + k));
  doc_dirty = true;
  docChangedLocked("step.duplicate");
  return okReply(json{{"rev", doc_rev}, {"indices", new_rows}});
}

// ============================================================================
// 5.11 run
// ============================================================================
server::CommandReply CoreApp::Impl::startRun(const CommandContext& c, int start_index, bool single,
                                             std::optional<bool> loop, std::optional<int> count) {
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    if (doc.steps.empty()) return errReply(err::kProgramError, "the program is empty - nothing to run");
    if (single && (start_index < 0 || static_cast<size_t>(start_index) >= doc.steps.size()))
      return errReply(err::kBadArgs, "index: must be a whole number 0.." + std::to_string(doc.steps.size() - 1));
  }
  // start refusals (E-stop, alarm, watchdog, pause latch); the stop latch is waited out by the first motion
  if (Status blocked = plc->startBlocked(false); !blocked.ok()) return fromStatus(blocked);
  // RUNNING is claimed FIRST (R7, atomic): of two run commands that race
  // (a takeover between them, OPEN_ISSUES seq review SR1) only one gets past
  // here, so a second command can neither replace the staged run of a run
  // that is about to start nor change its loop setting.
  uint64_t gen = 0;
  if (Status st = sm.begin(Activity::Running, gen); !st.ok()) return fromStatus(st);
  seq::RunRequest request;
  {
    std::lock_guard<std::mutex> lock(doc_mu);
    if (doc.steps.empty() ||
        (single && (start_index < 0 || static_cast<size_t>(start_index) >= doc.steps.size()))) {
      sm.end(Activity::Running, gen);  // edited between the two looks (not possible from the token holder)
      return errReply(err::kProgramError, "the open program changed while the run was starting - press Run again");
    }
    if (loop) loop_enabled = *loop;
    if (count) loop_count = *count;
    if (loop || count) seq->setLoop(loop_enabled, loop_count);
    request.program = doc;  // a COPY: edits during the run cannot reach it
    request.loop = single ? false : loop_enabled;
    request.loop_count = loop_count;
  }
  request.start_index = start_index;
  request.single = single;
  // the whole CALL tree is loaded and validated before anything moves
  if (Status st = seq->prepare(std::move(request)); !st.ok()) {
    sm.end(Activity::Running, gen);
    return errReply(st.code == err::kBadArgs ? std::string(err::kProgramError) : st.code, st.message);
  }
  auto result = std::make_shared<seq::RunResult>();
  const StopEpoch ep = epoch;
  const uint64_t e = c.epoch;
  jobBegins();
  const Status started = motion->startJob(
      single ? "program.run_to" : "program.run",
      [this, result](const AbortFlag& abort) {
        try {
          *result = seq->run(abort);
        } catch (const std::exception& ex) {
          *result = seq::RunResult{seq::RunOutcome::Error, err::kInternal, std::string("unexpected error: ") + ex.what()};
        }
      },
      [this, result, gen] {
        sm.end(Activity::Running, gen);  // only the activity THIS run began
        const bool ok = result->outcome == seq::RunOutcome::Done;
        std::string message = result->message;
        if (message.empty()) message = ok ? "done" : (result->outcome == seq::RunOutcome::Stopped ? "stopped" : "failed");
        emit(result->outcome == seq::RunOutcome::Error ? Level::Error : Level::Info, "seq", "program_finish",
             "Program: " + message, json{{"ok", ok}, {"code", result->code}, {"text", message}});
        jobEnded();
      },
      [ep, e] { return ep.current(e); });
  if (!started.ok()) {
    jobEnded();
    seq->discardPrepared();
    sm.end(Activity::Running, gen);
    return fromStatus(started);
  }
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdProgramRun(const CommandContext& c) {
  Args a(c.args);
  bool loop = false;
  int count = 0;
  const bool has_loop = a.has("loop"), has_count = a.has("loop_count");
  a.optBoolean("loop", loop);
  a.optInteger("loop_count", 0, store::kRepeatMax, count);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  return startRun(c, 0, false, has_loop ? std::optional<bool>(loop) : std::nullopt,
                  has_count ? std::optional<int>(count) : std::nullopt);
}

server::CommandReply CoreApp::Impl::cmdProgramRunTo(const CommandContext& c) {
  Args a(c.args);
  int index = 0;
  a.integer("index", 0, static_cast<long long>(kMaxProgramSteps), index);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  return startRun(c, index, true, std::nullopt, std::nullopt);
}

server::CommandReply CoreApp::Impl::cmdProgramPause(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (Status st = seq->pause(); !st.ok()) return fromStatus(st);
  sm.setPaused(true);  // PAUSED at once; the protocol runs on the worker
  return okReply();
}

server::CommandReply CoreApp::Impl::cmdProgramResume(const CommandContext& c) {
  Args a(c.args);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  if (!epoch.current(c.epoch)) return errReply(err::kAborted, "stopped");
  // RUNNING again when the resume has completed (the main loop follows the pause view)
  return fromStatus(seq->resume());
}

server::CommandReply CoreApp::Impl::cmdProgramSetLoop(const CommandContext& c) {
  Args a(c.args);
  bool loop = false;
  int count = 0;
  a.boolean("loop", loop);
  const bool has_count = a.has("loop_count");
  a.optInteger("loop_count", 0, store::kRepeatMax, count);
  if (Status st = a.finish(); !st.ok()) return fromStatus(st);
  std::lock_guard<std::mutex> lock(doc_mu);
  loop_enabled = loop;
  if (has_count) loop_count = count;
  seq->setLoop(loop_enabled, loop_count);  // takes effect at the end of the current pass
  return okReply();
}

}  // namespace rmc::app
