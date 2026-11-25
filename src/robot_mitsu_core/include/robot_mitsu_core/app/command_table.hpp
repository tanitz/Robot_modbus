// robot_mitsu_core/app/command_table.hpp
//
// THE command catalogue as data: name, minimum role, control-token
// requirement, allowed core states, audit flag. HEADER-ONLY, complete, owned
// by the architect. docs/API.md section 5 documents the same table (args,
// reply data, semantics); a unit test (test/app) checks that every command
// named there is in this table and vice versa.
//
// CoreApp::handleCommand applies the checks in THIS order and answers with
// the first failure:
//   1. command exists                    else unknown_command
//   2. role >= min_role                  else forbidden   (unauthenticated if role none)
//   3. needs_control -> caller holds it  else no_control
//   4. current state in `states`         else bad_state   (fault / monitor_only /
//                                         not_connected when that is the reason)
//   5. a FRESH-ONLY command (isFreshOnly) whose frame was received more than
//      kStaleCommandMs ago             else timeout ("command waited <n> ms
//                                         before it could run - not executed")
//   6. the handler's own argument and domain checks.
// `stop` is the one command with no restriction at all besides role viewer.
//
// Before check 1 every command that can START a motion samples the stop
// epoch (common/cancel.hpp StopEpoch, core_app.hpp STOP VERSUS START).
#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::app {

namespace st {
inline constexpr uint32_t D = stateBit(CoreState::Disconnected);
inline constexpr uint32_t C = stateBit(CoreState::Connecting);
inline constexpr uint32_t M = stateBit(CoreState::MonitorOnly);
inline constexpr uint32_t I = stateBit(CoreState::Idle);
inline constexpr uint32_t J = stateBit(CoreState::Jog);
inline constexpr uint32_t V = stateBit(CoreState::Moving);
inline constexpr uint32_t R = stateBit(CoreState::Running);
inline constexpr uint32_t P = stateBit(CoreState::Paused);
inline constexpr uint32_t F = stateBit(CoreState::Fault);
inline constexpr uint32_t kAny = D | C | M | I | J | V | R | P | F;
inline constexpr uint32_t kLinked = M | I | J | V | R | P | F;  ///< a PLC link exists (or existed: FAULT)
inline constexpr uint32_t kNoMotion = D | C | M | I | F;        ///< nothing is moving on our behalf
}  // namespace st

struct CommandSpec {
  std::string_view name;
  server::Role min_role;
  bool needs_control;
  uint32_t states;  ///< mask of stateBit()
  bool audit;       ///< false: successful calls are not written to the audit log
};

using server::Role;

inline constexpr std::array kCommandTable{
    // ---- session ---------------------------------------------------------
    CommandSpec{"hello", Role::Viewer, false, st::kAny, false},
    CommandSpec{"ping", Role::Viewer, false, st::kAny, false},
    CommandSpec{"account.set_password", Role::Viewer, false, st::kAny, true},
    // ---- control token ---------------------------------------------------
    CommandSpec{"control.take", Role::Operator, false, st::kAny, true},
    CommandSpec{"control.release", Role::Operator, true, st::kAny, true},
    // ---- safety ----------------------------------------------------------
    CommandSpec{"stop", Role::Viewer, false, st::kAny, true},
    CommandSpec{"reset", Role::Operator, true, st::F | st::I, true},
    CommandSpec{"servo.set", Role::Operator, true, st::I, true},
    // ---- connection ------------------------------------------------------
    CommandSpec{"plc.connect", Role::Operator, true, st::D, true},
    CommandSpec{"plc.disconnect", Role::Operator, true, st::kAny & ~st::D, true},
    // ---- jog -------------------------------------------------------------
    CommandSpec{"jog.joint.start", Role::Operator, true, st::I, true},
    CommandSpec{"jog.cart.start", Role::Operator, true, st::I, true},
    CommandSpec{"jog.keepalive", Role::Operator, true, st::kAny, false},
    CommandSpec{"jog.stop", Role::Operator, true, st::kAny, true},
    // ---- manual motion ---------------------------------------------------
    CommandSpec{"move.joints", Role::Operator, true, st::I, true},
    CommandSpec{"move.pose", Role::Operator, true, st::I, true},
    CommandSpec{"move.point", Role::Operator, true, st::I, true},
    CommandSpec{"move.bend", Role::Operator, true, st::I, true},
    // ---- points ----------------------------------------------------------
    CommandSpec{"points.list", Role::Viewer, false, st::kAny, false},
    CommandSpec{"points.teach", Role::Operator, true, st::M | st::I | st::P | st::F, true},
    CommandSpec{"points.rename", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"points.delete", Role::Engineer, true, st::kNoMotion, true},
    // ---- die-centre calibration ------------------------------------------
    CommandSpec{"calib.get", Role::Viewer, false, st::kAny, false},
    CommandSpec{"calib.add_sample", Role::Operator, true, st::M | st::I | st::F, true},
    CommandSpec{"calib.remove_last", Role::Operator, true, st::kAny, true},
    CommandSpec{"calib.clear", Role::Operator, true, st::kAny, true},
    CommandSpec{"calib.save", Role::Operator, true, st::kNoMotion, true},
    // ---- variables -------------------------------------------------------
    CommandSpec{"vars.set", Role::Operator, true, st::kNoMotion | st::P, true},
    CommandSpec{"vars.reset", Role::Operator, true, st::kNoMotion | st::P, true},
    // names / kinds / targets of the variables: moves nothing, so also while RUNNING
    CommandSpec{"vars.meta.list", Role::Viewer, false, st::kAny, false},
    CommandSpec{"vars.meta.set", Role::Engineer, true, st::kNoMotion | st::P | st::R, true},
    // ---- digital outputs -------------------------------------------------
    // FAULT included on purpose (old GUI parity: release a gripper / clamp
    // after an E-stop or alarm); refused by the driver when the link is down.
    CommandSpec{"io.set_output", Role::Operator, true, st::I | st::P | st::F, true},
    // ---- program files ---------------------------------------------------
    CommandSpec{"programs.list", Role::Viewer, false, st::kAny, false},
    CommandSpec{"programs.read", Role::Viewer, false, st::kAny, false},
    CommandSpec{"programs.delete", Role::Engineer, true, st::kNoMotion, true},
    // ---- the open program ------------------------------------------------
    CommandSpec{"program.get", Role::Viewer, false, st::kAny, false},
    CommandSpec{"program.open", Role::Operator, true, st::kNoMotion, true},
    CommandSpec{"program.new", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.save", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.step.add", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.step.record", Role::Engineer, true, st::M | st::I | st::F, true},
    CommandSpec{"program.step.update", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.step.delete", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.step.move", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"program.step.duplicate", Role::Engineer, true, st::kNoMotion, true},
    // ---- run -------------------------------------------------------------
    CommandSpec{"program.run", Role::Operator, true, st::I, true},
    CommandSpec{"program.run_to", Role::Operator, true, st::I, true},
    CommandSpec{"program.pause", Role::Operator, true, st::R, true},
    CommandSpec{"program.resume", Role::Operator, true, st::P, true},
    CommandSpec{"program.set_loop", Role::Operator, true, st::kAny, true},
    // ---- monitor / logs --------------------------------------------------
    CommandSpec{"monitor.registers", Role::Viewer, false, st::kLinked, false},
    CommandSpec{"path.get", Role::Viewer, false, st::kAny, false},
    CommandSpec{"log.history", Role::Viewer, false, st::kAny, false},
    CommandSpec{"notice.dismiss", Role::Operator, false, st::kAny, true},
    CommandSpec{"motionlog.start", Role::Operator, true, st::kAny, true},
    CommandSpec{"motionlog.stop", Role::Operator, true, st::kAny, true},
    CommandSpec{"motionlog.list", Role::Viewer, false, st::kAny, false},
    // ---- settings / users ------------------------------------------------
    CommandSpec{"settings.get", Role::Viewer, false, st::kAny, false},
    CommandSpec{"settings.set", Role::Engineer, true, st::kNoMotion, true},
    CommandSpec{"users.list", Role::Engineer, false, st::kAny, false},
    CommandSpec{"users.add", Role::Engineer, false, st::kAny, true},
    CommandSpec{"users.remove", Role::Engineer, false, st::kAny, true},
    CommandSpec{"users.set_password", Role::Engineer, false, st::kAny, true},
    CommandSpec{"users.set_role", Role::Engineer, false, st::kAny, true},
    CommandSpec{"users.set_disabled", Role::Engineer, false, st::kAny, true},
    CommandSpec{"clients.list", Role::Engineer, false, st::kAny, false},
    CommandSpec{"clients.kick", Role::Engineer, false, st::kAny, true},
};

/// nullptr when the command does not exist.
constexpr const CommandSpec* findCommand(std::string_view name) {
  for (const auto& c : kCommandTable)
    if (c.name == name) return &c;
  return nullptr;
}

/// URGENT commands: executed by the server on its urgent lane, ahead of the
/// connection's other commands (server/command_handler.hpp THREADING OF
/// COMMANDS). app/ copies this list into ServerConfig::urgent_cmds. Their
/// handlers must not wait for anything but the PLC stop writes.
inline constexpr std::array<std::string_view, 2> kUrgentCommands{"stop", "jog.stop"};
constexpr bool isUrgent(std::string_view name) {
  for (const auto& c : kUrgentCommands)
    if (c == name) return true;
  return false;
}

/// FRESH-ONLY commands: an operator pressed something that makes the machine
/// act. If such a command could not be dispatched within kStaleCommandMs of
/// its arrival (it queued behind a slow command of the same connection, or
/// the pool was busy) it is refused with `timeout` - the client gave up or
/// will have, and a motion must never start seconds after the press.
inline constexpr int kStaleCommandMs = 500;
inline constexpr std::array<std::string_view, 13> kFreshOnlyCommands{
    "jog.joint.start", "jog.cart.start", "move.joints", "move.pose", "move.point", "move.bend",
    "program.run", "program.run_to", "program.resume", "io.set_output", "servo.set", "reset", "plc.connect"};
constexpr bool isFreshOnly(std::string_view name) {
  for (const auto& c : kFreshOnlyCommands)
    if (c == name) return true;
  return false;
}

}  // namespace rmc::app
