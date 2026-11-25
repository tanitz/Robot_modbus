// seq/call_resolver.cpp - CALL-tree validation before a run.
// Port of gui/program_ui.py ProgramPanel._resolve_calls / _load_sub.
#include "robot_mitsu_core/seq/call_resolver.hpp"

#include <algorithm>
#include <exception>
#include <set>
#include <utility>

#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::seq {

namespace {

constexpr const char* kArrow = " \xE2\x86\x92 ";  // " → " (U+2192), the reference's separator

/// One program on the call path that is being expanded: the name it was
/// called by and the name the store resolved it to (equal unless the CALL
/// target is a second spelling of the same file).
struct PathEntry {
  std::string called;
  std::string resolved;
};

/// The shape of a sub-tree that was walked without a problem.
struct TreeInfo {
  int height{0};                ///< CALL levels below its step list (0 = it calls nothing)
  std::set<std::string> reach;  ///< every name (as called and as resolved) it can reach
};

class Resolver {
 public:
  Resolver(const ProgramLoader& loader, int max_depth) : loader_(loader), max_depth_(max_depth) {}

  /// Walk one step list. `info` (may be nullptr) receives the shape of what
  /// was walked - only meaningful when the result is ok.
  Status walk(const std::vector<store::Step>& steps, int depth, TreeInfo* info = nullptr) {
    for (const store::Step& s : steps) {
      if (s.type != store::StepType::Call) continue;
      const std::string name = callTargetName(s.target);
      if (name.empty()) return fail("CALL '" + s.name + "': no program selected");
      if (onPath(name)) return fail("CALL '" + name + "': recursive call (" + pathText() + kArrow + name + ")");
      if (depth + 1 > max_depth_)
        return fail("CALL '" + name + "': nested deeper than " + std::to_string(max_depth_) + " levels");
      if (cache_.find(name) == cache_.end()) {
        Status loaded = load(name);
        if (!loaded.ok()) return loaded;
      }
      // alias: the store resolved `name` to a program that is already being
      // expanded under another spelling
      const std::string& resolved = resolved_[name];
      if (resolved != name && onPath(resolved))
        return fail("CALL '" + name + "': recursive call (" + pathText() + kArrow + name + " = " + resolved + ")");
      // A sub-tree that was already walked without a problem is not walked
      // again when it is sound HERE too (deep enough, none of its programs on
      // the current path). Without this the work is rows^depth: five files of
      // 200 CALL rows each would keep prepare() busy for hours. When the
      // remembered shape does not fit, the walk is repeated and reports the
      // first problem exactly as before.
      auto known = info_.find(name);
      if (known == info_.end() || !fitsHere(known->second, depth + 1)) {
        path_.push_back({name, resolved});
        // the map node is stable: nothing is erased, and insertion does not
        // move the elements of a std::map
        TreeInfo sub_info;
        const Status sub = walk(cache_.at(name), depth + 1, &sub_info);
        path_.pop_back();
        if (!sub.ok()) return sub;
        known = info_.insert_or_assign(name, std::move(sub_info)).first;
      }
      if (info != nullptr) {
        info->height = std::max(info->height, 1 + known->second.height);
        info->reach.insert(name);
        info->reach.insert(resolved);
        info->reach.insert(known->second.reach.begin(), known->second.reach.end());
      }
    }
    return Status::Ok();
  }

  void pushRoot(const std::string& name) { path_.push_back({name, name}); }
  SubPrograms take() { return std::move(cache_); }

 private:
  static Status fail(std::string text) { return Status::Error(err::kProgramError, std::move(text)); }

  bool onPath(const std::string& name) const {
    for (const PathEntry& e : path_)
      if (e.called == name || e.resolved == name) return true;
    return false;
  }

  /// true when a sub-tree of the shape `t`, whose step list would be walked
  /// at `depth`, has no problem on the current path either.
  bool fitsHere(const TreeInfo& t, int depth) const {
    if (depth + t.height > max_depth_) return false;
    for (const PathEntry& e : path_)
      if (t.reach.count(e.called) != 0 || t.reach.count(e.resolved) != 0) return false;
    return true;
  }

  std::string pathText() const {
    std::string out;
    for (const PathEntry& e : path_) {
      if (!out.empty()) out += kArrow;
      out += e.called;
    }
    return out;
  }

  Status load(const std::string& name) {
    if (!loader_) return fail("CALL '" + name + "': cannot load (no program loader)");
    try {
      Result<store::Program> r = loader_(name);
      if (!r.ok()) return fail("CALL '" + name + "': cannot load (" + r.message() + ")");
      store::Program program = std::move(r).value();
      std::string resolved = callTargetName(program.name);
      resolved_[name] = resolved.empty() ? name : std::move(resolved);
      cache_[name] = std::move(program.steps);
    } catch (const std::exception& ex) {
      return fail("CALL '" + name + "': cannot load (" + ex.what() + ")");
    } catch (...) {
      return fail("CALL '" + name + "': cannot load (unknown error)");
    }
    return Status::Ok();
  }

  const ProgramLoader& loader_;
  int max_depth_;
  SubPrograms cache_;
  std::map<std::string, std::string> resolved_;  ///< called name -> name the store resolved it to
  std::map<std::string, TreeInfo> info_;         ///< sub-trees that were walked without a problem
  std::vector<PathEntry> path_;
};

}  // namespace

Result<SubPrograms> resolveCalls(const std::vector<store::Step>& roots, const std::string& root_name,
                                 const ProgramLoader& loader, int max_depth) {
  Resolver resolver(loader, max_depth);
  // `chain` of the reference: the program being run is the first name on the
  // path ("" = unsaved: it has no name a CALL could reach)
  if (!root_name.empty()) resolver.pushRoot(root_name);
  const Status st = resolver.walk(roots, 0);
  if (!st.ok()) return st;
  return resolver.take();
}

}  // namespace rmc::seq
