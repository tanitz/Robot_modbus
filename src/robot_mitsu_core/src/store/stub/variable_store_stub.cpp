// FROZEN SKELETON STUB of store/variable_store.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

struct VariableStore::Impl {
  std::string path;
};
VariableStore::VariableStore(std::string path) : impl_(new Impl{std::move(path)}) {}
VariableStore::~VariableStore() = default;
const std::string& VariableStore::path() const { return impl_->path; }
Status VariableStore::load() { return ni("VariableStore::load"); }
std::string VariableStore::loadWarning() const { return ""; }
int VariableStore::get(int) const { return 0; }
VarValues VariableStore::all() const { return {}; }
uint64_t VariableStore::revision() const { return 0; }
Result<int> VariableStore::set(int, long long) { return ni("VariableStore::set"); }
Result<int> VariableStore::apply(int, const std::string&, long long) { return ni("VariableStore::apply"); }
Status VariableStore::resetAll() { return ni("VariableStore::resetAll"); }
void VariableStore::mirrorAll() {}
void VariableStore::setMirror(std::function<bool(int, int)>) {}
void VariableStore::setMirrorAll(std::function<bool(const VarValues&)>) {}
void VariableStore::setEventSink(EventSink) {}
void VariableStore::setChangeListener(std::function<void()>) {}

}  // namespace rmc::store
