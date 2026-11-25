// FROZEN SKELETON STUB of seq/call_resolver.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_seq_stub, which is linked AFTER the
// real library rmc_seq: the linker takes this file only while NOTHING in
// src/seq/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/seq/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/seq/call_resolver.hpp"

namespace rmc::seq {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("seq::") + what + ": not implemented"); }
}  // namespace

Result<SubPrograms> resolveCalls(const std::vector<store::Step>&, const std::string&, const ProgramLoader&, int) {
  return ni("resolveCalls");
}

}  // namespace rmc::seq
