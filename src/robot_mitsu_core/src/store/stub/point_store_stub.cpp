// FROZEN SKELETON STUB of store/point_store.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/point_store.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

struct PointStore::Impl {
  std::string path;
};
PointStore::PointStore(std::string path) : impl_(new Impl{std::move(path)}) {}
PointStore::~PointStore() = default;
const std::string& PointStore::path() const { return impl_->path; }
Status PointStore::load() { return ni("PointStore::load"); }
std::string PointStore::loadWarning() const { return ""; }
std::vector<std::string> PointStore::names() const { return {}; }
std::vector<Point> PointStore::all() const { return {}; }
std::optional<Point> PointStore::get(const std::string&) const { return std::nullopt; }
bool PointStore::has(const std::string&) const { return false; }
size_t PointStore::size() const { return 0; }
uint64_t PointStore::revision() const { return 0; }
Status PointStore::set(const Point&, bool) { return ni("PointStore::set"); }
Status PointStore::rename(const std::string&, const std::string&) { return ni("PointStore::rename"); }
Status PointStore::remove(const std::string&) { return ni("PointStore::remove"); }
void PointStore::setChangeListener(std::function<void()>) {}

}  // namespace rmc::store
