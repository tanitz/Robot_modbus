// mock/mock_args.js - OWNER: UI implementer A.
// Argument checks of the mock backend: the `args` of every command of
// docs/API.md section 5 (check 6 of the list there: missing / unknown key,
// wrong type, out of range -> `bad_args`, the text names the key), the step
// object of 5.10 and the name rules. Unknown keys are an error, exactly as in
// the core, so that a typo in a page is noticed in mock mode already.
import { fail, STEP_TYPES, STEP_DEFAULTS, LIMITS_DEG, MAX_MS, LAST_REF, summaryOf } from './mock_world.js';

// ---- value checks: (value, key) -> throws MockError -------------------------
const isNum = (v) => typeof v === 'number' && Number.isFinite(v);
const bool = (v, k) => { if (typeof v !== 'boolean') throw fail('bad_args', `'${k}' must be true or false`); };
const int = (lo, hi) => (v, k) => {
  if (!Number.isInteger(v) || v < lo || v > hi) throw fail('bad_args', `'${k}' must be a whole number ${lo}..${hi}`);
};
const anyInt = (v, k) => { if (!Number.isInteger(v)) throw fail('bad_args', `'${k}' must be a whole number`); };
const num = (lo, hi) => (v, k) => {
  if (!isNum(v) || v < lo || v > hi) throw fail('bad_args', `'${k}' must be a number ${lo}..${hi}`);
};
const anyNum = (v, k) => { if (!isNum(v)) throw fail('bad_args', `'${k}' must be a number`); };
const str = (v, k) => { if (typeof v !== 'string') throw fail('bad_args', `'${k}' must be text`); };
const oneOf = (...list) => (v, k) => {
  if (!list.includes(v)) throw fail('bad_args', `'${k}' must be one of ${list.map((x) => JSON.stringify(x)).join(', ')}`);
};
const nums = (n) => (v, k) => {
  if (!Array.isArray(v) || v.length !== n || !v.every(isNum)) throw fail('bad_args', `'${k}' must be ${n} numbers`);
};
const intList = (v, k) => {
  if (!Array.isArray(v) || !v.length || !v.every((x) => Number.isInteger(x) && x >= 0) || new Set(v).size !== v.length) {
    throw fail('bad_args', `'${k}' must be a non-empty list of different row numbers`);
  }
};
const obj = (v, k) => { if (!v || typeof v !== 'object' || Array.isArray(v)) throw fail('bad_args', `'${k}' must be an object`); };
const opt = (check) => Object.assign((v, k) => check(v, k), { optional: true });
const dir = oneOf(1, -1);
const speedPct = int(1, 100);
const ROLES = ['viewer', 'operator', 'engineer'];

/** args schema per command: { key: check }; `opt(check)` = may be absent. */
const SCHEMA = {
  hello: {},
  ping: { t: opt(anyNum) },
  'account.set_password': { old_password: str, new_password: str },
  'control.take': { force: opt(bool) },
  'control.release': {},
  stop: {},
  reset: {},
  'servo.set': { on: bool },
  'plc.connect': { ip: opt(str), port: opt(int(1, 65535)), unit_id: opt(int(0, 255)) },
  'plc.disconnect': {},
  'jog.joint.start': { joint: int(0, 5), dir, speed_pct: speedPct },
  'jog.cart.start': { axis: oneOf('x', 'y', 'z', 'rx', 'ry', 'rz'), dir, frame: oneOf('world', 'tool'), mode: oneOf('step', 'hold'),
                      step: opt(anyNum), speed_mms: num(1, 250) },
  'jog.keepalive': { session: int(1, 2147483647) },
  'jog.stop': { session: opt(int(1, 2147483647)) },
  'move.joints': { joints_deg: nums(6), speed_pct: speedPct },
  'move.pose': { pos_mm: nums(3), rpy_deg: nums(3), speed_pct: speedPct, linear: opt(bool) },
  'move.point': { name: str, speed_pct: speedPct },
  'move.bend': { angle_deg: num(-180, 180), speed_dps: num(0.1, 15), point: opt(str), offset_mm: opt(nums(3)) },
  'points.list': {},
  'points.teach': { name: str, overwrite: opt(bool) },
  'points.rename': { name: str, new_name: str },
  'points.delete': { name: str },
  'calib.get': {},
  'calib.add_sample': {},
  'calib.remove_last': {},
  'calib.clear': {},
  'calib.save': { name: str, overwrite: opt(bool), accept_low_quality: opt(bool) },
  'vars.set': { index: int(0, 15), value: int(-32768, 32767) },
  'vars.reset': {},
  'vars.meta.list': {},
  'vars.meta.set': { index: int(0, 15), name: opt(str), kind: opt(oneOf('value', 'counter', 'pallet')), target: opt(int(0, 32767)),
                     show_on_run: opt(bool) },
  'io.set_output': { index: int(0, 15), on: bool },
  'programs.list': {},
  'programs.read': { name: str },
  'programs.delete': { name: str },
  'program.get': {},
  'program.open': { name: str, discard: opt(bool) },
  'program.new': { discard: opt(bool) },
  'program.save': { name: opt(str), overwrite: opt(bool) },
  'program.step.add': { rev: anyInt, step: obj, index: opt(int(0, 1e9)) },
  'program.step.record': { rev: anyInt, kind: oneOf('MOVEJ', 'MOVEL'), index: opt(int(0, 1e9)), speed_pct: opt(speedPct), name: opt(str) },
  'program.step.update': { rev: anyInt, index: int(0, 1e9), step: obj, merge: opt(bool) },
  'program.step.delete': { rev: anyInt, indices: intList },
  'program.step.move': { rev: anyInt, indices: intList, delta: dir },
  'program.step.duplicate': { rev: anyInt, indices: intList },
  'program.run': { loop: opt(bool), loop_count: opt(int(0, 9999)) },
  'program.run_to': { index: int(0, 1e9) },
  'program.pause': {},
  'program.resume': {},
  'program.set_loop': { loop: bool, loop_count: int(0, 9999) },
  'monitor.registers': {},
  'path.get': {},
  'log.history': { limit: opt(int(1, 1000)), min_level: opt(oneOf('info', 'warn')) },
  'notice.dismiss': { id: anyInt },
  'motionlog.start': {},
  'motionlog.stop': {},
  'motionlog.list': {},
  'settings.get': {},
  'settings.set': { plc_ip: opt(str), plc_port: opt(int(1, 65535)), plc_unit_id: opt(int(0, 255)), plc_auto_connect: opt(bool),
                    servo_max_dps: opt(num(1, 100)), default_speed_pct: opt(speedPct), cart_speed_mms_default: opt(num(1, 250)) },
  'users.list': {},
  'users.add': { name: str, password: str, role: oneOf(...ROLES) },
  'users.remove': { name: str },
  'users.set_password': { name: str, password: str },
  'users.set_role': { name: str, role: oneOf(...ROLES) },
  'users.set_disabled': { name: str, disabled: bool },
  'clients.list': {},
  'clients.kick': { conn: int(1, 2147483647) },
};

/** Check `args` of `cmd` against its schema (throws bad_args). Commands without a schema are not checked. */
export function checkArgs(cmd, args) {
  const schema = SCHEMA[cmd];
  if (!schema) return;
  for (const k of Object.keys(args)) if (!(k in schema)) throw fail('bad_args', `unknown key '${k}'`);
  for (const [k, check] of Object.entries(schema)) {
    if (args[k] === undefined) {
      if (!check.optional) throw fail('bad_args', `'${k}' is required`);
    } else {
      check(args[k], k);
    }
  }
}

// ---- names ---------------------------------------------------------------------
const utf8Length = (s) => new TextEncoder().encode(s).length;
// eslint-disable-next-line no-control-regex
const CONTROL = /[\u0000-\u001f\u007f-\u009f]/;

/** Program / CALL-target name rule (docs/API.md 5.10). */
export function checkProgramName(name) {
  if (typeof name !== 'string' || !name || utf8Length(name) > 200 || name.startsWith('.') || /[/\\]/.test(name) || CONTROL.test(name)) {
    throw fail('bad_name', `program name ${JSON.stringify(name)} is not allowed - it must not be empty, start with '.', or contain '/', '\\' or control characters`);
  }
}
/** Point name rule: not empty after trimming, no control characters, <= 200 bytes, not the reserved "<last point>". */
export function checkPointName(name) {
  if (typeof name !== 'string' || !name.trim() || utf8Length(name) > 200 || CONTROL.test(name) || name === LAST_REF) {
    throw fail('bad_name', `point name ${JSON.stringify(name)} is not allowed`);
  }
}
/** User name rule of users.add. */
export function checkUserName(name) {
  if (typeof name !== 'string' || !/^[A-Za-z0-9_.-]{1,32}$/.test(name) || name === 'local') {
    throw fail('bad_args', "'name' must be 1..32 of A-Z a-z 0-9 _ . - and not \"local\"");
  }
}
export function checkPassword(pw, key = 'password') {
  const n = typeof pw === 'string' ? utf8Length(pw) : 0;
  if (n < 8 || n > 128) throw fail('bad_args', `'${key}' must be 8..128 bytes long`);
}

// ---- joint targets -----------------------------------------------------------
/** -> '' when every joint is inside its limits, else the operator text naming the joint. */
export function limitProblem(deg) {
  for (let i = 0; i < 6; i += 1) {
    if (!isNum(deg[i])) return `J${i + 1} target is not a finite number`;
    if (deg[i] < LIMITS_DEG[i][0] - 1e-6) return `J${i + 1} target ${deg[i].toFixed(2)}° is below its limit ${LIMITS_DEG[i][0].toFixed(2)}°`;
    if (deg[i] > LIMITS_DEG[i][1] + 1e-6) return `J${i + 1} target ${deg[i].toFixed(2)}° is above its limit ${LIMITS_DEG[i][1].toFixed(2)}°`;
  }
  return '';
}

// ---- step objects ----------------------------------------------------------------
const STEP_CHECK = {
  type: oneOf(...STEP_TYPES), name: str, joints_deg: nums(6), pos_mm: nums(3), rpy_deg: nums(3), speed_pct: speedPct,
  delay_ms: int(0, MAX_MS), target: str, io_index: int(0, 15), io_state: bool, timeout_ms: int(0, MAX_MS),
  offset_mm: nums(3), bend_angle_deg: num(-360, 360), point_ref: str, off_pos_mm: nums(3), off_rot_deg: nums(3),
  off_frame: oneOf('world', 'tool'), repeat: int(1, 9999), var_index: int(0, 15), var_op: oneOf('=', '+=', '-='),
  var_value: int(-32768, 32767), if_src: oneOf('input', 'var'), cmp_op: oneOf('>', '<', '>=', '<=', '==', '!='),
};

/** A complete, validated step from an API step object (docs/API.md 5.10).
 *  base = null : a missing key takes the DEFAULT, `type` is required;
 *  base = step : only the keys present change (program.step.update with merge).
 *  `summary` and `extra` from the client are ignored; `extra` of the row is kept by the caller. */
export function stepFromApi(input, base = null, where = 'step') {
  const s = {};
  for (const k of Object.keys(input)) {
    if (k === 'summary' || k === 'extra') continue;
    if (!(k in STEP_CHECK)) throw fail('bad_args', `${where}: unknown key '${k}'`);
  }
  if (!base && input.type === undefined) throw fail('bad_args', `${where}: 'type' is required`);
  for (const [k, check] of Object.entries(STEP_CHECK)) {
    let v = input[k] !== undefined ? input[k] : base ? base[k] : STEP_DEFAULTS[k];
    try { check(v, k); } catch (e) { throw fail('bad_args', `${where}: ${e.text}`); }
    if (Array.isArray(v)) v = v.slice();
    s[k] = v;
  }
  const label = `${where} (${s.type} '${s.name}')`;
  if ((s.type === 'MOVEJ' || s.type === 'HOME') && !s.point_ref) {
    const problem = limitProblem(s.joints_deg);
    if (problem) throw fail('bad_args', `${label}: field 'joints_deg': ${problem}`);
  }
  s.summary = summaryOf(s);
  s.extra = base && base.extra ? { ...base.extra } : {};
  return s;
}

/** The loader's rules for a whole program before it is saved (docs/API.md program.save): -> '' or the problem. */
export function programProblem(steps) {
  for (let i = 0; i < steps.length; i += 1) {
    try { stepFromApi(steps[i], null, `step ${i + 1}`); } catch (e) { return e.text; }
  }
  return '';
}
