// command_table.js - OWNER: architect (frozen). The command catalogue as data:
// a line-by-line mirror of include/robot_mitsu_core/app/command_table.hpp
// (a unit test in test/app compares the two files; docs/API.md section 5
// documents the same table). Used by store.js `canSend()` - "a control is
// enabled exactly when its command would pass the checks" - and by the mock
// backend, which applies the checks in the same order as the core.
//
// Row: [name, minimum role, needs the control token, allowed core states, audited]
// States, one letter each:  D DISCONNECTED  C CONNECTING  M MONITOR_ONLY  I IDLE
//                           J JOG  V MOVING  R RUNNING  P PAUSED  F FAULT
export const STATE_LETTER = {
  DISCONNECTED: 'D', CONNECTING: 'C', MONITOR_ONLY: 'M', IDLE: 'I', JOG: 'J', MOVING: 'V', RUNNING: 'R',
  PAUSED: 'P', FAULT: 'F',
};

export const COMMANDS = [
  ['hello', 'viewer', false, 'DCMIJVRPF', false],
  ['ping', 'viewer', false, 'DCMIJVRPF', false],
  ['account.set_password', 'viewer', false, 'DCMIJVRPF', true],
  ['control.take', 'operator', false, 'DCMIJVRPF', true],
  ['control.release', 'operator', true, 'DCMIJVRPF', true],
  ['stop', 'viewer', false, 'DCMIJVRPF', true],
  ['reset', 'operator', true, 'IF', true],
  ['servo.set', 'operator', true, 'I', true],
  ['plc.connect', 'operator', true, 'D', true],
  ['plc.disconnect', 'operator', true, 'CMIJVRPF', true],
  ['jog.joint.start', 'operator', true, 'I', true],
  ['jog.cart.start', 'operator', true, 'I', true],
  ['jog.keepalive', 'operator', true, 'DCMIJVRPF', false],
  ['jog.stop', 'operator', true, 'DCMIJVRPF', true],
  ['move.joints', 'operator', true, 'I', true],
  ['move.pose', 'operator', true, 'I', true],
  ['move.point', 'operator', true, 'I', true],
  ['move.bend', 'operator', true, 'I', true],
  ['points.list', 'viewer', false, 'DCMIJVRPF', false],
  ['points.teach', 'operator', true, 'MIPF', true],
  ['points.rename', 'engineer', true, 'DCMIF', true],
  ['points.delete', 'engineer', true, 'DCMIF', true],
  ['calib.get', 'viewer', false, 'DCMIJVRPF', false],
  ['calib.add_sample', 'operator', true, 'MIF', true],
  ['calib.remove_last', 'operator', true, 'DCMIJVRPF', true],
  ['calib.clear', 'operator', true, 'DCMIJVRPF', true],
  ['calib.save', 'operator', true, 'DCMIF', true],
  ['vars.set', 'operator', true, 'DCMIPF', true],
  ['vars.reset', 'operator', true, 'DCMIPF', true],
  ['vars.meta.list', 'viewer', false, 'DCMIJVRPF', false],
  ['vars.meta.set', 'engineer', true, 'DCMIRPF', true],
  ['io.set_output', 'operator', true, 'IPF', true],
  ['programs.list', 'viewer', false, 'DCMIJVRPF', false],
  ['programs.read', 'viewer', false, 'DCMIJVRPF', false],
  ['programs.delete', 'engineer', true, 'DCMIF', true],
  ['program.get', 'viewer', false, 'DCMIJVRPF', false],
  ['program.open', 'operator', true, 'DCMIF', true],
  ['program.new', 'engineer', true, 'DCMIF', true],
  ['program.save', 'engineer', true, 'DCMIF', true],
  ['program.step.add', 'engineer', true, 'DCMIF', true],
  ['program.step.record', 'engineer', true, 'MIF', true],
  ['program.step.update', 'engineer', true, 'DCMIF', true],
  ['program.step.delete', 'engineer', true, 'DCMIF', true],
  ['program.step.move', 'engineer', true, 'DCMIF', true],
  ['program.step.duplicate', 'engineer', true, 'DCMIF', true],
  ['program.run', 'operator', true, 'I', true],
  ['program.run_to', 'operator', true, 'I', true],
  ['program.pause', 'operator', true, 'R', true],
  ['program.resume', 'operator', true, 'P', true],
  ['program.set_loop', 'operator', true, 'DCMIJVRPF', true],
  ['monitor.registers', 'viewer', false, 'MIJVRPF', false],
  ['path.get', 'viewer', false, 'DCMIJVRPF', false],
  ['log.history', 'viewer', false, 'DCMIJVRPF', false],
  ['notice.dismiss', 'operator', false, 'DCMIJVRPF', true],
  ['motionlog.start', 'operator', true, 'DCMIJVRPF', true],
  ['motionlog.stop', 'operator', true, 'DCMIJVRPF', true],
  ['motionlog.list', 'viewer', false, 'DCMIJVRPF', false],
  ['settings.get', 'viewer', false, 'DCMIJVRPF', false],
  ['settings.set', 'engineer', true, 'DCMIF', true],
  ['users.list', 'engineer', false, 'DCMIJVRPF', false],
  ['users.add', 'engineer', false, 'DCMIJVRPF', true],
  ['users.remove', 'engineer', false, 'DCMIJVRPF', true],
  ['users.set_password', 'engineer', false, 'DCMIJVRPF', true],
  ['users.set_role', 'engineer', false, 'DCMIJVRPF', true],
  ['users.set_disabled', 'engineer', false, 'DCMIJVRPF', true],
  ['clients.list', 'engineer', false, 'DCMIJVRPF', false],
  ['clients.kick', 'engineer', false, 'DCMIJVRPF', true],
];

/** Executed at once, ahead of the connection's other commands (docs/API.md 3.2). */
export const URGENT_COMMANDS = ['stop', 'jog.stop'];

/** Refused with `timeout` when they could not start within STALE_MS of their arrival (docs/API.md 3.2). */
export const FRESH_ONLY_COMMANDS = [
  'jog.joint.start', 'jog.cart.start', 'move.joints', 'move.pose', 'move.point', 'move.bend',
  'program.run', 'program.run_to', 'program.resume', 'io.set_output', 'servo.set', 'reset', 'plc.connect',
];
export const STALE_MS = 500;

const BY_NAME = new Map(COMMANDS.map((c) => [c[0], { name: c[0], role: c[1], control: c[2], states: c[3], audit: c[4] }]));
/** -> { name, role, control, states, audit } or undefined. */
export const findCommand = (name) => BY_NAME.get(name);
