// FROZEN SKELETON STUB of plc/plc_driver.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_plc_stub, which is linked AFTER the
// real library rmc_plc: the linker takes this file only while NOTHING in
// src/plc/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/plc/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
// Every call reports "not_implemented" / a safe default; nothing touches a
// socket.
#include "robot_mitsu_core/plc/plc_driver.hpp"

#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::plc {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("PlcDriver::") + what + ": not implemented"); }
}  // namespace

struct PlcDriver::Impl {
  PlcConfig config;
};

PlcDriver::PlcDriver() : impl_(new Impl) {}
PlcDriver::~PlcDriver() = default;

Status PlcDriver::connect(const PlcConfig& config) {
  impl_->config = config;
  return ni("connect");
}
void PlcDriver::disconnect() {}
PlcConfig PlcDriver::config() const { return impl_->config; }
void PlcDriver::setServoMaxDps(double dps) { impl_->config.servo_max_dps = dps < 1.0 ? 1.0 : dps; }
void PlcDriver::setStatusListener(std::function<void(const StatusSnapshot&)>) {}
void PlcDriver::setEventSink(EventSink) {}

LinkState PlcDriver::linkState() const { return LinkState::Disconnected; }
bool PlcDriver::online() const { return false; }
StatusSnapshot PlcDriver::snapshot() const { return {}; }
IoSnapshot PlcDriver::io() const { return {}; }
Joints6 PlcDriver::modelToWire(const Joints6& model_deg) const { return model_deg; }
Joints6 PlcDriver::wireToModel(const Joints6& wire_deg) const { return wire_deg; }
double PlcDriver::servoMaxDps() const { return impl_->config.servo_max_dps; }
std::optional<Joints6> PlcDriver::lastTargetDeg() const { return std::nullopt; }
Status PlcDriver::startBlocked(bool) const { return Status::Error(err::kNotConnected, "PLC not connected"); }
PauseState PlcDriver::pauseState() const { return {}; }
CtGate PlcDriver::ctArmReady() const { return {false, {"cannot read PLC status"}}; }
bool PlcDriver::ctDone(double) const { return true; }

Result<StatusSnapshot> PlcDriver::readStatus(int) { return ni("readStatus"); }
Result<IoSnapshot> PlcDriver::readIo() { return ni("readIo"); }
Result<std::vector<uint16_t>> PlcDriver::readRegisters(int, int) { return ni("readRegisters"); }
MonitorRegisters PlcDriver::monitor() const { return {}; }
Result<bool> PlcDriver::isSimulator() { return ni("isSimulator"); }
IoStats PlcDriver::stats() const { return {}; }

Status PlcDriver::safeStop() { return ni("safeStop"); }
Status PlcDriver::stop() { return ni("stop"); }
Status PlcDriver::resetAlarm() { return ni("resetAlarm"); }
Status PlcDriver::waitStopped(const AbortFlag&, int) { return ni("waitStopped"); }

Status PlcDriver::servo(bool) { return ni("servo"); }
Status PlcDriver::manualMode(bool) { return ni("manualMode"); }
Status PlcDriver::armPosition(bool) { return ni("armPosition"); }

Status PlcDriver::jogSpeed(int) { return ni("jogSpeed"); }
Status PlcDriver::jogBit(int, int, bool) { return ni("jogBit"); }
Status PlcDriver::jogStop() { return ni("jogStop"); }

Result<int32_t> PlcDriver::pointMove(const Joints6&, int, int, int, int) { return ni("pointMove"); }
Status PlcDriver::pointMoveRejected() { return Status::Ok(); }
AckResult PlcDriver::waitCmdAck(int32_t, const AbortFlag&, int) {
  AckResult r;
  r.outcome = AckOutcome::Lost;
  r.code = err::kNotImplemented;
  r.message = "PlcDriver::waitCmdAck: not implemented";
  return r;
}

Status PlcDriver::ctOwner(bool) { return ni("ctOwner"); }
Status PlcDriver::cleanseSlot2() { return ni("cleanseSlot2"); }
Status PlcDriver::ctPoint(int, const std::array<int, kNumJoints>&, const Joints6&, const Joints6&, bool) {
  return ni("ctPoint");
}
Status PlcDriver::ctArm() { return ni("ctArm"); }
Result<Joints6> PlcDriver::ctRunTrajectory(const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
                                           const AbortFlag&) {
  return ni("ctRunTrajectory");
}
CtStreamResult PlcDriver::ctStream(const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
                                   const CtStreamHooks&, const CtStreamOptions&) {
  CtStreamResult r;
  r.outcome = CtStreamOutcome::Refused;
  r.code = err::kNotImplemented;
  r.message = "PlcDriver::ctStream: not implemented";
  return r;
}
Status PlcDriver::ctStop() { return ni("ctStop"); }

Status PlcDriver::pauseRequest() { return ni("pauseRequest"); }
Status PlcDriver::resumeRequest() { return ni("resumeRequest"); }

Status PlcDriver::writeOutput(int, bool) { return ni("writeOutput"); }
Status PlcDriver::mirrorVariable(int, int) { return ni("mirrorVariable"); }
Status PlcDriver::mirrorVariables(const std::array<int, 16>&) { return ni("mirrorVariables"); }

void PlcDriver::notifyAlive() {}

StatusFlags decodeStatusWord(uint32_t) { return {}; }

}  // namespace rmc::plc
