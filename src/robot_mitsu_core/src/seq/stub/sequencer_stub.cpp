// FROZEN SKELETON STUB of seq/sequencer.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_seq_stub, which is linked AFTER the
// real library rmc_seq: the linker takes this file only while NOTHING in
// src/seq/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/seq/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/seq/sequencer.hpp"

namespace rmc::seq {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("seq::") + what + ": not implemented"); }
}  // namespace

struct Sequencer::Impl {};
Sequencer::Sequencer(SequencerDeps) : impl_(new Impl) {}
Sequencer::~Sequencer() = default;
Status Sequencer::prepare(RunRequest) { return ni("Sequencer::prepare"); }
void Sequencer::discardPrepared() {}
RunResult Sequencer::run(const AbortFlag&) {
  return {RunOutcome::Error, err::kNotImplemented, "seq::Sequencer::run: not implemented"};
}
Status Sequencer::pause() { return ni("Sequencer::pause"); }
Status Sequencer::resume() { return ni("Sequencer::resume"); }
void Sequencer::setLoop(bool, int) {}
bool Sequencer::running() const { return false; }
Progress Sequencer::progress() const { return {}; }
std::string Sequencer::currentStepLabel() const { return ""; }

}  // namespace rmc::seq
