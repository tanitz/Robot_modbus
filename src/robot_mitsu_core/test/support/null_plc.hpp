// test/support/null_plc.hpp - SHARED TEST HELPER (architect-owned, header-only).
//
// NullPlc: a plc::Plc on which every method does nothing and reports a
// harmless default. The fakes of the motion / seq / app unit tests derive
// from it and override only what a test needs, instead of each test directory
// re-typing the forty pure virtuals (and breaking when the interface grows).
//
// Defaults: the link is ONLINE with a valid, fault-free status (so
// motion::abortCause() reports "stopped", not "PLC lost"); every write
// succeeds; nothing ever moves - `snap` is returned as it is. Tests set the
// public members directly (single-threaded tests) or override snapshot().
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::test {

class NullPlc : public plc::Plc {
 public:
  plc::StatusSnapshot snap;   ///< what snapshot() / readStatus() return
  plc::IoSnapshot io_snap;    ///< what io() / readIo() return
  double servo_max_dps{plc::reg::kServoMaxDpsDefault};

  NullPlc() {
    snap.link = plc::LinkState::Online;
    snap.valid = true;
    snap.flags.module_ready = true;
    snap.flags.forced_stop_released = true;
    snap.flags.proto34 = true;
    io_snap.valid = true;
  }

  plc::LinkState linkState() const override { return snapshot().link; }
  bool online() const override { return snapshot().link == plc::LinkState::Online; }
  plc::StatusSnapshot snapshot() const override { return snap; }
  plc::IoSnapshot io() const override { return io_snap; }
  Joints6 modelToWire(const Joints6& model_deg) const override { return model_deg; }
  Joints6 wireToModel(const Joints6& wire_deg) const override { return wire_deg; }
  double servoMaxDps() const override { return servo_max_dps; }
  std::optional<Joints6> lastTargetDeg() const override { return snapshot().last_target_model_deg; }
  Status startBlocked(bool = true) const override { return Status::Ok(); }
  plc::PauseState pauseState() const override {
    const auto s = snapshot();
    return {s.flags.pause_latched, s.flags.pause_ready};
  }
  plc::CtGate ctArmReady() const override { return {true, {}}; }
  bool ctDone(double = 0.1) const override { return true; }

  Result<plc::StatusSnapshot> readStatus(int = 300) override { return snapshot(); }
  Result<plc::IoSnapshot> readIo() override { return io(); }
  Result<std::vector<uint16_t>> readRegisters(int, int count) override {
    return std::vector<uint16_t>(static_cast<size_t>(count > 0 ? count : 0), 0);
  }
  plc::MonitorRegisters monitor() const override { return {}; }
  Result<bool> isSimulator() override { return false; }
  plc::IoStats stats() const override { return {}; }

  Status safeStop() override { return Status::Ok(); }
  Status stop() override { return Status::Ok(); }
  Status resetAlarm() override { return Status::Ok(); }
  Status waitStopped(const AbortFlag&, int = 5000) override { return Status::Ok(); }

  Status servo(bool) override { return Status::Ok(); }
  Status manualMode(bool) override { return Status::Ok(); }
  Status armPosition(bool = false) override { return Status::Ok(); }

  Status jogSpeed(int) override { return Status::Ok(); }
  Status jogBit(int, int, bool) override { return Status::Ok(); }
  Status jogStop() override { return Status::Ok(); }

  Result<int32_t> pointMove(const Joints6&, int = 30, int = 80, int = 80, int = 0) override { return ++cmd_seq_; }
  Status pointMoveRejected() override { return Status::Ok(); }
  plc::AckResult waitCmdAck(int32_t, const AbortFlag&, int = 2000) override {
    plc::AckResult r;
    r.outcome = plc::AckOutcome::Acked;
    r.flags_at_ack = snapshot().flags;
    return r;
  }

  Status ctOwner(bool) override { return Status::Ok(); }
  Status cleanseSlot2() override { return Status::Ok(); }
  Status ctPoint(int, const std::array<int, kNumJoints>&, const Joints6&, const Joints6&, bool = true) override {
    return Status::Ok();
  }
  Status ctArm() override { return Status::Ok(); }
  Result<Joints6> ctRunTrajectory(const std::vector<Joints6>& waypoints_model_deg, const std::vector<double>&,
                                  const Joints6& start_model_deg, const AbortFlag&) override {
    return waypoints_model_deg.empty() ? start_model_deg : waypoints_model_deg.back();
  }
  plc::CtStreamResult ctStream(const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
                               const plc::CtStreamHooks&, const plc::CtStreamOptions& = {}) override {
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Done;
    return r;
  }
  Status ctStop() override { return Status::Ok(); }

  Status pauseRequest() override { return Status::Ok(); }
  Status resumeRequest() override { return Status::Ok(); }

  Status writeOutput(int, bool) override { return Status::Ok(); }
  Status mirrorVariable(int, int) override { return Status::Ok(); }
  Status mirrorVariables(const std::array<int, 16>&) override { return Status::Ok(); }

  void notifyAlive() override {}

 private:
  int32_t cmd_seq_{0};
};

}  // namespace rmc::test
