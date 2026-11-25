// FROZEN SKELETON STUB of app/motion_log.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/app/motion_log.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("app::") + what + ": not implemented"); }
}  // namespace

struct MotionLog::Impl {
  std::string dir;
  int keep_sessions;
};
MotionLog::MotionLog(std::string dir, int keep_sessions) : impl_(new Impl{std::move(dir), keep_sessions}) {}
MotionLog::~MotionLog() = default;
Status MotionLog::start() { return ni("MotionLog::start"); }
Result<MotionLogSaved> MotionLog::stop() { return ni("MotionLog::stop"); }
std::string MotionLog::currentBase() const { return ""; }
bool MotionLog::active() const { return false; }
uint64_t MotionLog::rows() const { return 0; }
void MotionLog::addPath(const PlannedPath&) {}
void MotionLog::addSample(const std::string&, const std::optional<Joints6>&, const Joints6&, uint32_t, int32_t) {}
void MotionLog::addEvent(const std::string&, const std::string&, const std::string&) {}
std::vector<MotionLogFile> MotionLog::list() const { return {}; }
const std::string& MotionLog::dir() const { return impl_->dir; }

}  // namespace rmc::app
