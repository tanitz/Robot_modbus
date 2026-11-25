// store/variable_meta_store.hpp - operator metadata of D0..D15
// (variables_meta.json). One mutex: a load / update holds it for the whole
// operation including the file write, so the file is always written from the
// state that operation produced and two updates never interleave.
#include "robot_mitsu_core/store/variable_meta_store.hpp"

#include <cerrno>
#include <mutex>
#include <optional>
#include <utility>

#include <sys/stat.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/store/fs_util.hpp"

namespace rmc::store {

namespace {

nlohmann::ordered_json toFileJson(const VarMetaList& list) {
  nlohmann::ordered_json meta = nlohmann::ordered_json::array();
  for (const VarMeta& m : list) {
    nlohmann::ordered_json e = nlohmann::ordered_json::object();
    e["name"] = m.name;
    e["kind"] = varKindName(m.kind);
    e["target"] = m.target;
    e["show_on_run"] = m.show_on_run;
    meta.push_back(std::move(e));
  }
  nlohmann::ordered_json doc = nlohmann::ordered_json::object();
  doc["version"] = kVarMetaFileVersion;
  doc["meta"] = std::move(meta);
  return doc;
}

/// Strict parse of the whole file. -> the list, or invalid_file naming the entry and field.
Result<VarMetaList> parseFile(const nlohmann::json& doc) {
  const auto bad = [](const std::string& what) { return Status::Error(err::kInvalidFile, what); };
  if (!doc.is_object()) return bad("the file must hold an object {\"version\", \"meta\"}");
  for (auto it = doc.begin(); it != doc.end(); ++it)
    if (it.key() != "version" && it.key() != "meta") return bad("unknown key '" + it.key().substr(0, 40) + "'");
  const auto version = doc.find("version");
  if (version == doc.end() || !version->is_number_integer() || version->get<long long>() != kVarMetaFileVersion)
    return bad("version: must be " + std::to_string(kVarMetaFileVersion));
  const auto meta = doc.find("meta");
  if (meta == doc.end() || !meta->is_array() || meta->size() != static_cast<size_t>(kVarCount))
    return bad("meta: must be a list of " + std::to_string(kVarCount) + " entries");
  VarMetaList list{};
  int shown = 0;
  for (int i = 0; i < kVarCount; ++i) {
    const nlohmann::json& e = (*meta)[static_cast<size_t>(i)];
    const std::string at = "meta[" + std::to_string(i) + "] (D" + std::to_string(i) + ")";
    if (!e.is_object() || e.size() != 4) return bad(at + ": must be an object {name, kind, target, show_on_run}");
    const auto name = e.find("name");
    const auto kind = e.find("kind");
    const auto target = e.find("target");
    const auto show = e.find("show_on_run");
    if (name == e.end() || kind == e.end() || target == e.end() || show == e.end())
      return bad(at + ": must be an object {name, kind, target, show_on_run}");
    if (!name->is_string()) return bad(at + ".name: must be a text");
    const Result<std::string> norm = normalizeVarName(name->get<std::string>());
    if (!norm.ok()) return bad(at + "." + norm.message());
    if (norm.value() != name->get<std::string>()) return bad(at + ".name: has surrounding white space");
    if (!kind->is_string() || !varKindFromName(kind->get<std::string>()))
      return bad(at + ".kind: must be \"value\", \"counter\" or \"pallet\"");
    if (!target->is_number_integer() || target->get<long long>() < 0 || target->get<long long>() > kVarTargetMax)
      return bad(at + ".target: must be a whole number 0.." + std::to_string(kVarTargetMax));
    if (!show->is_boolean()) return bad(at + ".show_on_run: must be true or false");
    VarMeta& m = list[static_cast<size_t>(i)];
    m.name = norm.value();
    m.kind = *varKindFromName(kind->get<std::string>());
    m.target = static_cast<int>(target->get<long long>());
    m.show_on_run = show->get<bool>();
    if (m.show_on_run && ++shown > 1) return bad(at + ".show_on_run: more than one variable has show_on_run");
  }
  return list;
}

}  // namespace

struct VariableMetaStore::Impl {
  explicit Impl(std::string p) : path(std::move(p)) {}

  const std::string path;
  mutable std::mutex mutex;
  VarMetaList meta{};
  std::string load_warning;
  uint64_t revision{1};
  /// What the file is known to hold: an update that leaves it as it is does not write again.
  std::optional<VarMetaList> on_disk;

  /// Write `meta` unless the file already holds it (mutex held).
  Status save() {
    if (on_disk && *on_disk == meta) return Status::Ok();
    Status st;
    try {
      st = atomicWriteJsonOrdered(path, toFileJson(meta));
    } catch (const std::exception& ex) {
      st = Status::Error(err::kIo, ex.what());
    }
    if (st.ok()) {
      on_disk = meta;
      return st;
    }
    on_disk.reset();
    return Status::Error(err::kIo, "Variable names were NOT saved (" + st.message + "). File: " + path +
                                       " - the change is only in memory and will be lost on restart.");
  }
};

VariableMetaStore::VariableMetaStore(std::string path) : impl_(new Impl(std::move(path))) {}
VariableMetaStore::~VariableMetaStore() = default;

const std::string& VariableMetaStore::path() const { return impl_->path; }

Status VariableMetaStore::load() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  VarMetaList meta{};
  std::string warning;
  std::optional<VarMetaList> on_disk;
  struct stat st {};
  // no file at all = first run: defaults, no warning. Anything else that
  // keeps us from the file is reported.
  if (::stat(impl_->path.c_str(), &st) == 0 || (errno != ENOENT && errno != ENOTDIR)) {
    std::string why;
    Result<nlohmann::json> data = loadJsonStrict(impl_->path);
    if (!data.ok()) {
      why = data.message();
    } else {
      Result<VarMetaList> parsed = parseFile(data.value());
      if (!parsed.ok()) {
        why = parsed.message();
      } else {
        meta = parsed.value();
        on_disk = meta;
      }
    }
    if (!why.empty()) {
      // all-or-nothing, like the values: a half-applied file would show
      // names on the wrong variables
      meta = VarMetaList{};
      warning = corruptFileWarning(impl_->path, why,
                                   "The names, kinds and targets of ALL variables D0-D" +
                                       std::to_string(kVarCount - 1) +
                                       " were reset to the defaults (the values are not affected) - set them again "
                                       "on the Vars tab.");
    }
  }
  impl_->meta = meta;
  impl_->on_disk = on_disk;
  impl_->load_warning = std::move(warning);
  return Status::Ok();
}

std::string VariableMetaStore::loadWarning() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->load_warning;
}

VarMetaList VariableMetaStore::all() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->meta;
}

VarMeta VariableMetaStore::get(int index) const {
  if (index < 0 || index >= kVarCount) return VarMeta{};
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->meta[static_cast<size_t>(index)];
}

uint64_t VariableMetaStore::revision() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->revision;
}

Result<VarMeta> VariableMetaStore::update(int index, const VarMetaPatch& patch) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  VarMetaList next = impl_->meta;
  if (Status st = applyVarMetaPatch(next, index, patch); !st.ok()) return st;
  if (next != impl_->meta) {
    impl_->meta = next;
    ++impl_->revision;
  }
  const Status saved = impl_->save();
  if (!saved.ok()) return saved;
  return impl_->meta[static_cast<size_t>(index)];
}

}  // namespace rmc::store
