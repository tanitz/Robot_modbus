// FROZEN SKELETON STUB of store/program_store.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/program_store.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

struct ProgramStore::Impl {
  std::string dir;
};
ProgramStore::ProgramStore(std::string dir) : impl_(new Impl{std::move(dir)}) {}
ProgramStore::~ProgramStore() = default;
const std::string& ProgramStore::dir() const { return impl_->dir; }
Result<std::string> ProgramStore::pathFor(const std::string&) const { return ni("ProgramStore::pathFor"); }
std::vector<ProgramInfo> ProgramStore::list() const { return {}; }
bool ProgramStore::exists(const std::string&) const { return false; }
Result<Program> ProgramStore::load(const std::string&) const { return ni("ProgramStore::load"); }
Status ProgramStore::save(const std::string&, const Program&, bool) { return ni("ProgramStore::save"); }
Status ProgramStore::remove(const std::string&) { return ni("ProgramStore::remove"); }

}  // namespace rmc::store
