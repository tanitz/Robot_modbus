// mock/mock_commands.js - OWNER: UI implementer A.
// The command handlers of the mock backend: one per command of docs/API.md
// section 5, with the reply data, the error codes and the events of the
// document. A handler is (args, client) -> data | Promise<data>, and throws a
// MockError for a refusal. The generic checks (command exists, role, control
// token, core state, arguments) have already passed when a handler runs
// (mock_backend.js execute()).
import {
  world, fail, now, wall, emitEvent, setCoreState, setControl, helloData, online, cloneStep, mockStep, REJECT_TEXT, LIMIT,
} from './mock_world.js';
import { checkProgramName, checkPointName, checkUserName, checkPassword, stepFromApi, programProblem, limitProblem } from './mock_args.js';
import {
  startJointJog, startCartJog, keepalive, releaseJog, killJog, killJob, abortMotion, jobMoveJoints, jobMovePose, jobBend,
  currentPose, rpyToMat,
} from './mock_motion.js';
import { startRun, killRun, pauseRun, resumeRun } from './mock_seq.js';

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
const r2 = (v) => Math.round(v * 100) / 100;
const r3 = (v) => Math.round(v * 1000) / 1000;

// ---- safety -----------------------------------------------------------------------
/** What STOP does in the core: the job is aborted, every jog forgotten, a pending pause dropped, the PLC stop pulse sent. */
export function safeStop(text = 'stopped') {
  killRun(text);
  killJob(text);
  killJog(text);
  if (world.motion) abortMotion(text);
  world.goal = null;
  world.target = null;
  world.pauseLatched = false;
  world.pauseReady = false;
  if (online()) world.stoppingUntil = now() + 300;          // the ladder's stop latch (D212.B) for a moment
  if (['JOG', 'MOVING', 'RUNNING', 'PAUSED'].includes(world.coreState)) setCoreState('IDLE');   // a state a fixture forced
}
/** A fault cause appeared (or the PLC link came back with one): everything stops, state FAULT. */
export function refault() {
  const reasons = [];
  if (world.alarm) reasons.push('alarm');
  if (world.estop) reasons.push('estop');
  if (world.hbTrip) reasons.push('watchdog');
  if (world.link === 'lost') reasons.push('plc_lost');
  if (!reasons.length || ['MONITOR_ONLY', 'DISCONNECTED', 'CONNECTING'].includes(world.coreState)) return;
  const text = [world.estop ? 'E-STOP active' : '', world.alarm ? `PLC alarm ${world.alarm}` : '',
                world.hbTrip ? 'PLC watchdog tripped (heartbeat lost)' : '', world.link === 'lost' ? 'PLC link lost' : '']
    .filter(Boolean).join('; ');
  const was = world.coreState;
  killRun(world.link === 'lost' ? 'PLC link lost' : text);
  killJob(text);
  killJog('fault', false);
  if (world.motion) abortMotion(text);
  world.goal = null;
  world.servoOn = false;
  world.pauseLatched = false;
  world.fault = { active: true, reasons, text, alarm: world.alarm };
  if (was !== 'FAULT') emitEvent('error', 'plc', world.link === 'lost' ? 'link_lost' : 'safe_stop', text);
  setCoreState('FAULT', reasons);
}
function leaveFault() {
  world.fault = { active: false, reasons: [], text: '', alarm: 0 };
  setCoreState(world.monitorOnly ? 'MONITOR_ONLY' : 'IDLE');
}

// ---- the open program -------------------------------------------------------------------
const programData = () => ({ name: world.program.name, rev: world.program.rev, dirty: world.program.dirty,
                             steps: world.program.steps.map(cloneStep), warnings: world.program.warnings.slice() });
function changed(reason, dirty = true) {
  // a save is not an edit: the revision stays (API.md 4.1 `program.rev`), only `dirty` / `name` change
  if (reason !== 'save') world.program.rev += 1;
  world.program.dirty = dirty;
  emitEvent('info', 'store', 'program_changed', `program changed (${reason})`,
            { rev: world.program.rev, name: world.program.name, dirty: world.program.dirty, reason });
}
function checkRev(a) {
  if (a.rev !== world.program.rev) throw fail('stale_rev', `the open program changed (rev ${world.program.rev}, not ${a.rev}) - refetch`);
}
function checkRows(indices) {
  const n = world.program.steps.length;
  for (const i of indices) if (i >= n) throw fail('bad_args', `'indices': row ${i} does not exist (the program has ${n} steps)`);
  return indices.slice().sort((x, y) => x - y);
}
const programsChanged = () => emitEvent('info', 'store', 'programs_changed', 'the list of saved programs changed', {});
/** The variable-name rule of the core (store/variable_meta_store.hpp normalizeVarName): trimmed,
 *  no control characters, valid UTF-8 (no lone surrogate), at most 32 characters. */
function varName(raw) {
  const s = raw.replace(/^[ \t\r\n]+|[ \t\r\n]+$/g, '');
  if (/[\ud800-\udbff](?![\udc00-\udfff])|(?:^|[^\ud800-\udbff])[\udc00-\udfff]/.test(s)) throw fail('bad_args', 'name: is not valid UTF-8 text');
  // eslint-disable-next-line no-control-regex
  if (/[\u0000-\u001f\u007f-\u009f]/.test(s)) throw fail('bad_args', 'name: must not contain control characters');
  if ([...s].length > 32) throw fail('bad_args', 'name: is too long (at most 32 characters)');
  return s;
}
const pointsChanged = () => { world.pointsRev += 1; emitEvent('info', 'store', 'points_changed', 'global points changed', { rev: world.pointsRev }); };
const findPoint = (name) => world.points.find((p) => p.name === name);
const clonePoint = (p) => ({ name: p.name, joints_deg: p.joints_deg.slice(), pos_mm: p.pos_mm.slice(), rpy_deg: p.rpy_deg.slice(), kind: p.kind || '' });

// ---- die-centre calibration (docs/API.md 5.8) ------------------------------------------------
function solveLinear(A, b) {
  const n = b.length;
  let rank = n;
  for (let c = 0; c < n; c += 1) {
    let piv = c;
    for (let r = c + 1; r < n; r += 1) if (Math.abs(A[r][c]) > Math.abs(A[piv][c])) piv = r;
    if (Math.abs(A[piv][c]) < 1e-7) { rank -= 1; A[c][c] = 1; for (let k = c + 1; k < n; k += 1) A[c][k] = 0; b[c] = 0; continue; }
    if (piv !== c) { [A[piv], A[c]] = [A[c], A[piv]]; [b[piv], b[c]] = [b[c], b[piv]]; }
    for (let r = c + 1; r < n; r += 1) {
      const f = A[r][c] / A[c][c];
      for (let k = c; k < n; k += 1) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r -= 1) {
    let s = b[r];
    for (let k = r + 1; k < n; k += 1) s -= A[r][k] * x[k];
    x[r] = s / A[r][r];
  }
  return { x, rank };
}
/** Recompute spread and solution of the session: touch one point in several orientations ->
 *  least squares for the centre c and the tip offset o (tool frame): p_i + R_i o = c. */
export function recomputeCalib() {
  const c = world.calib;
  const n = c.samples.length;
  const Rs = c.samples.map((s) => rpyToMat(s.rpy_deg));
  let spread = 0;
  for (let i = 0; i < n; i += 1) {
    for (let j = i + 1; j < n; j += 1) {
      let trace = 0;
      for (let k = 0; k < 9; k += 1) trace += Rs[i][k] * Rs[j][k];           // trace(Ri^T Rj)
      spread = Math.max(spread, Math.acos(Math.max(-1, Math.min(1, (trace - 1) / 2))) * 180 / Math.PI);
    }
  }
  c.min_samples = 3;
  c.spread_deg = r2(spread);
  c.spread_ok = spread >= 15;
  if (n < 3) { c.solution = null; return; }
  // normal equations of [I | -R_i] x = p_i
  const A = Array.from({ length: 6 }, () => new Array(6).fill(0));
  const b = new Array(6).fill(0);
  for (let i = 0; i < n; i += 1) {
    const R = Rs[i], p = c.samples[i].pos_mm;
    for (let r = 0; r < 3; r += 1) {
      const row = [0, 0, 0, -R[3 * r], -R[3 * r + 1], -R[3 * r + 2]];
      row[r] = 1;
      for (let a = 0; a < 6; a += 1) { b[a] += row[a] * p[r]; for (let k = 0; k < 6; k += 1) A[a][k] += row[a] * row[k]; }
    }
  }
  const { x, rank } = solveLinear(A, b);
  const residuals = c.samples.map((s, i) => {
    const R = Rs[i];
    let sum = 0;
    for (let r = 0; r < 3; r += 1) {
      const e = s.pos_mm[r] + R[3 * r] * x[3] + R[3 * r + 1] * x[4] + R[3 * r + 2] * x[5] - x[r];
      sum += e * e;
    }
    return Math.sqrt(sum);
  });
  const rms = Math.sqrt(residuals.reduce((s, v) => s + v * v, 0) / n);
  const degenerate = rank < 6 || spread < 15;
  c.solution = {
    centre_mm: x.slice(0, 3).map(r2), tip_offset_mm: x.slice(3).map(r2), tip_offset_len_mm: r2(Math.hypot(x[3], x[4], x[5])),
    residuals_mm: residuals.map(r2), rms_mm: r2(rms), rank, degenerate, low_quality: !degenerate && rms > 1.5,
  };
}
const calibData = () => JSON.parse(JSON.stringify(world.calib));
function calibChanged() { world.calibRev += 1; return calibData(); }

// ---- the register table (docs/API.md monitor.registers) ------------------------------------------
function registerRows() {
  const up = online();
  const dash = '—';
  const rows = [];
  const add = (key, name, dir, address, type, unit, raw, value) => rows.push({ key, name, dir, address, type, unit,
                                                                              raw: up ? String(raw) : dash, value: up ? String(value) : dash });
  const signed = (v) => `${v >= 0 ? '+' : ''}${v.toFixed(3)}°`;
  const target = world.target || world.goal || world.joints;
  for (let i = 0; i < 6; i += 1) add(`t.j${i + 1}`, `J${i + 1} target`, 'W', `D${100 + 2 * i}-${101 + 2 * i}`, 'FLOAT32', 'deg', target[i].toFixed(4), `${signed(target[i])} (×1)`);
  add('t.speed', 'Common speed', 'W', 'D112-113', 'DINT', '%', world.speedReg, `${world.speedReg} %`);
  add('t.accel', 'Accel', 'W', 'D114-115', 'DINT', '%', 100, '100 %');
  add('t.decel', 'Decel', 'W', 'D116-117', 'DINT', '%', 100, '100 %');
  add('t.move_type', 'Move type', 'W', 'D118-119', 'DINT', '', 0, 'joint');
  add('t.cmd_seq', 'Cmd_Seq', 'W', 'D120-121', 'DINT', '', world.cmdSeq, world.cmdSeq);
  add('t.heartbeat', 'Heartbeat', 'W', 'D122-123', 'DINT', '', world.seq, world.seq);
  for (let i = 0; i < 6; i += 1) add(`s.j${i + 1}`, `J${i + 1} actual`, 'R', `D${200 + 2 * i}-${201 + 2 * i}`, 'FLOAT32', 'deg', world.joints[i].toFixed(4), `${signed(world.joints[i])} (×1)`);
  const frame = world.lastFrame;
  const status = frame ? frame.plc.status_word : 0;
  add('s.status', 'Status word', 'R', 'D212-213', 'DINT', 'bits', status, `0b${status.toString(2)}`);
  add('s.alarm', 'Alarm code', 'R', 'D214-215', 'DINT', '', world.alarm, world.alarm ? `ALARM ${world.alarm}` : 'none');
  add('s.cmd_ack', 'Cmd_Ack', 'R', 'D216-217', 'DINT', '', world.cmdAck, world.cmdAck);
  add('s.hb_echo', 'Heartbeat echo', 'R', 'D218-219', 'DINT', '', world.seq, world.seq);
  add('s.scan', 'Scan counter', 'R', 'D220-221', 'DINT', '', world.seq * 12, world.seq * 12);
  const d126 = frame ? frame.plc.d126 : 0;
  add('j.word', 'JOG word', 'W', 'D126', 'WORD', 'bits', d126, `0b${d126.toString(2).padStart(12, '0')}`);
  for (let i = 0; i < 12; i += 1) {
    const on = (d126 >> i) & 1;
    add(`j.${i}`, `JOG J${(i >> 1) + 1}${i % 2 ? '−' : '+'}`, 'W', `D126.${i.toString(16).toUpperCase()}`, 'BIT', '', on, on ? 'ON' : 'OFF');
  }
  const d124 = frame ? frame.plc.d124 : 0;
  const names = ['Servo ON', 'Start Move', 'Stop', 'Reset Alarm', 'Manual Mode', 'Reserved (M211)', 'CT owner (M212)', 'Pause Req', 'Resume Req'];
  names.forEach((n, i) => { const on = (d124 >> i) & 1; add(`b.${i}`, n, 'W', `D124.${i}`, 'BIT', '', on, on ? 'ON' : 'OFF'); });
  const ct = !!(world.motion && world.motion.type === 'path');
  add('c.cmd', 'Ct_Cmd', 'W', 'D150-151', 'DINT', '', ct ? 1 : 0, ct ? 'write slot' : 'idle');
  add('c.seq', 'Ct_Seq', 'W', 'D152-153', 'DINT', '', world.ctSeq, world.ctSeq);
  add('c.slot', 'Ct_Slot', 'W', 'D154-155', 'DINT', '', ct ? Math.min(99, world.motion.i + 1) : 0, ct ? Math.min(99, world.motion.i + 1) : 0);
  add('c.ack', 'Ct_Ack', 'R', 'D180-181', 'DINT', '', world.ctSeq, world.ctSeq);
  add('c.start_ok', 'Ct_Start_OK', 'R', 'D182-183', 'DINT', '', ct ? 1 : 0, ct ? 'armed' : '0');
  add('c.last_reject', 'Last_Reject', 'R', 'D184-185', 'DINT', '', world.lastReject, REJECT_TEXT[world.lastReject] || 'unknown reason');
  return rows;
}

// ---- users --------------------------------------------------------------------------
const findUser = (name) => world.users.find((u) => u.name === name);
function needUser(name) {
  const u = findUser(name);
  if (!u) throw fail('not_found', `user '${name}' does not exist`);
  return u;
}
const enabledEngineers = () => world.users.filter((u) => u.role === 'engineer' && !u.disabled).length;
function wouldLoseLastEngineer(u) {
  if (u.role === 'engineer' && !u.disabled && enabledEngineers() <= 1) throw fail('last_engineer', 'this would leave no enabled engineer account');
}
/** Sessions of an account are revoked: its WebSockets close (1008). */
function revoke(name, reason, exceptConn = 0) {
  if (world.session && world.session.user === name && !exceptConn) world.session = null;
  for (const c of [...world.clients]) if (c.session && c.user === name && c.conn !== exceptConn) c.close(1008, reason);
}

function stamp() {
  const d = new Date();
  const p = (v) => String(v).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}

export const handlers = {
  // ---- 5.1 session ----
  hello: (_a, client) => helloData(client),
  ping: (a) => ({ t: 't' in a ? a.t : null, time: wall() }),
  'account.set_password': (a, client) => {
    const u = client.session ? findUser(client.user) : null;
    if (!u) throw fail('forbidden', 'not available to user local - log in first');
    if (a.old_password !== u.password) throw fail('forbidden', 'wrong password');
    checkPassword(a.new_password, 'new_password');
    u.password = a.new_password;
    revoke(u.name, 'account_changed', client.conn);
    return {};
  },

  // ---- 5.2 control token ----
  'control.take': (a, client) => {
    const c = world.control;
    if (c && c.conn === client.conn) return { held: true, conn: client.conn };      // already ours: ok, no event
    if (c && !(a.force === true && client.role === 'engineer')) throw fail('control_held', `control is held by ${c.user}`);
    if (c) killJog('control taken over');
    setControl({ conn: client.conn, user: client.user, role: client.role, since: wall() }, c ? 'takeover' : 'take');
    return { held: true, conn: client.conn };
  },
  'control.release': () => { killJog('control released'); setControl(null, 'release'); return {}; },

  // ---- 5.3 safety ----
  stop: () => {
    safeStop('stopped');
    const sent = online();
    emitEvent(sent ? 'info' : 'warn', 'core', 'safe_stop', sent ? 'STOP sent' : 'STOP: PLC not connected');
    return { stop_sent: sent, text: sent ? 'STOP sent' : 'PLC not connected - nothing to stop' };
  },
  reset: async () => {
    await delay(250);                                      // the Reset Alarm pulse and the wait for the status
    if (world.coreState !== 'FAULT') return { state: world.coreState };
    if (world.link === 'lost') throw fail('plc_lost', 'PLC link is down - reconnecting');
    if (world.estop) throw fail('estop', 'E-STOP active - release it first');
    if (world.alarm && world.alarmSticky) throw fail('alarm', `PLC alarm ${world.alarm} is still present`);
    world.alarm = 0;                                       // Reset Alarm (D124.3) clears an alarm whose cause is gone ...
    world.hbTrip = false;                                  // ... and acknowledges the watchdog trip
    leaveFault();
    return { state: world.coreState };
  },
  'servo.set': (a) => {
    if (a.on) {
      if (world.estop) throw fail('estop', 'E-STOP active - release it first');
      if (world.alarm) throw fail('alarm', `PLC alarm ${world.alarm} is present`);
      if (world.hbTrip) throw fail('watchdog', 'PLC heartbeat watchdog tripped - Reset first');
      if (now() < world.stoppingUntil) throw fail('stopping', 'PLC stop latch still active - try again');
      if (world.pauseLatched) throw fail('pause_latched', 'PLC still holds a paused move');
    }
    world.servoOn = !!a.on;
    return {};
  },

  // ---- 5.4 connection ----
  'plc.connect': (a, client) => {
    if (('ip' in a || 'port' in a || 'unit_id' in a) && client.role !== 'engineer') {
      throw fail('forbidden', 'only an engineer may change the connection settings');
    }
    if ('ip' in a || 'port' in a || 'unit_id' in a) {
      if ('ip' in a) world.settings.plc_ip = a.ip;
      if ('port' in a) world.settings.plc_port = a.port;
      if ('unit_id' in a) world.settings.plc_unit_id = a.unit_id;
      emitEvent('info', 'core', 'settings_changed', 'settings changed', { settings: { ...world.settings } });
    }
    world.link = 'connecting';
    setCoreState('CONNECTING');
    world.connectTimer = setTimeout(() => {
      if (world.coreState !== 'CONNECTING') return;
      world.link = 'online';
      world.servoOn = false;
      world.hbTrip = false;                                // the connect grace acknowledges the trip of the time without a PC
      setCoreState(world.monitorOnly ? 'MONITOR_ONLY' : 'IDLE');
      emitEvent('info', 'plc', 'plc_connect', world.monitorOnly ? 'PLC connected - MONITOR ONLY (no protocol marker)' : 'PLC connected (simulator)',
                { ok: true, monitor_only: world.monitorOnly, sim: true, code: '' });
      refault();
    }, 700);
    return { connecting: true };
  },
  'plc.disconnect': () => {
    clearTimeout(world.connectTimer);
    safeStop('PLC disconnected');
    world.stoppingUntil = 0;
    world.link = 'disconnected';
    world.servoOn = false;
    world.fault = { active: false, reasons: [], text: '', alarm: 0 };
    setCoreState('DISCONNECTED');
    return {};
  },

  // ---- 5.5 jog ----
  'jog.joint.start': (a, client) => ({ session: startJointJog(a.joint, a.dir, a.speed_pct, client) }),
  'jog.cart.start': (a, client) => {
    const rot = a.axis.length === 2;
    if (a.mode === 'hold') {
      if ('step' in a) throw fail('bad_args', "'step' is not allowed in hold mode");
    } else {
      const max = rot ? LIMIT.cart_step_max_deg : LIMIT.cart_step_max_mm;
      if (!('step' in a)) throw fail('bad_args', "'step' is required in step mode");
      if (!(a.step > 0 && a.step <= max)) throw fail('bad_args', `'step' must be above 0 and at most ${max} ${rot ? 'deg' : 'mm'}`);
    }
    return { session: startCartJog(a, client) };
  },
  'jog.keepalive': (a) => ({ active: keepalive(a.session) }),
  'jog.stop': (a) => { if (a.session === undefined || a.session === world.jog.session) releaseJog('released'); return {}; },

  // ---- 5.6 manual motion ----
  'move.joints': (a) => { jobMoveJoints('move.joints', a.joints_deg, a.speed_pct, 'joint move'); return {}; },
  'move.pose': (a) => { jobMovePose(a); return a.linear ? { linear: true, tip_speed_max_mms: LIMIT.cart_speed_mms[1] } : {}; },
  'move.point': (a) => {
    const p = findPoint(a.name);
    if (!p) throw fail('not_found', `point '${a.name}' does not exist`);
    jobMoveJoints('move.point', p.joints_deg, a.speed_pct, `go to ${a.name}`);
    return {};
  },
  'move.bend': (a) => {
    if (('point' in a) === ('offset_mm' in a)) throw fail('bad_args', "exactly one of 'point' / 'offset_mm' is required");
    if (a.angle_deg === 0) throw fail('bad_args', "'angle_deg' must not be 0");
    let pivot = null;
    if ('point' in a) {
      const p = findPoint(a.point);
      if (!p) throw fail('not_found', `point '${a.point}' does not exist`);
      if (p.kind !== 'die') throw fail('bad_args', `'point': '${a.point}' is not a die-centre point`);
      pivot = p.pos_mm.slice();
    }
    jobBend(a, pivot);
    return {};
  },

  // ---- 5.7 points ----
  'points.list': () => ({ rev: world.pointsRev, points: world.points.map(clonePoint) }),
  'points.teach': (a) => {
    checkPointName(a.name);
    const old = findPoint(a.name);
    if (old && !a.overwrite) throw fail('exists', `point '${a.name}' already exists (pass overwrite)`);
    const pose = currentPose();
    const p = { name: a.name, joints_deg: pose.joints_deg, pos_mm: pose.pos_mm.map(r3), rpy_deg: pose.rpy_deg.map(r3), kind: '' };
    if (old) world.points[world.points.indexOf(old)] = p; else world.points.push(p);
    pointsChanged();
    return { point: clonePoint(p) };
  },
  'points.rename': (a) => {
    const p = findPoint(a.name);
    if (!p) throw fail('not_found', `point '${a.name}' does not exist`);
    checkPointName(a.new_name);
    if (a.new_name !== a.name && findPoint(a.new_name)) throw fail('exists', `point '${a.new_name}' already exists`);
    p.name = a.new_name;
    let refs = 0;
    for (const s of world.program.steps) if (s.point_ref === a.name) { s.point_ref = a.new_name; s.summary = mockStep(s).summary; refs += 1; }
    pointsChanged();
    if (refs) changed('points.rename');
    return { renamed_refs: refs };
  },
  'points.delete': (a) => {
    const p = findPoint(a.name);
    if (!p) throw fail('not_found', `point '${a.name}' does not exist`);
    world.points = world.points.filter((x) => x !== p);
    pointsChanged();
    return { used_by: world.program.steps.filter((s) => s.point_ref === a.name).length };
  },

  // ---- 5.8 calibration ----
  'calib.get': () => calibData(),
  'calib.add_sample': () => {
    const pose = currentPose();
    world.calib.samples.push({ pos_mm: pose.pos_mm.map(r3), rpy_deg: pose.rpy_deg.map(r3) });
    world.calibJoints = pose.joints_deg;
    recomputeCalib();
    return calibChanged();
  },
  'calib.remove_last': () => { if (world.calib.samples.length) { world.calib.samples.pop(); recomputeCalib(); return calibChanged(); } return calibData(); },
  'calib.clear': () => { world.calib.samples = []; recomputeCalib(); return calibChanged(); },
  'calib.save': (a) => {
    const c = world.calib;
    const sol = c.solution;
    if (c.samples.length < 3 || !sol) throw fail('calibration', `need at least 3 samples (have ${c.samples.length})`);
    if (sol.degenerate) throw fail('calibration', `orientation spread is only ${c.spread_deg.toFixed(1)}° (need ≥ 15°) - re-orient with J4 / J5`);
    if (sol.low_quality && !a.accept_low_quality) throw fail('calibration', `the fit is poor (rms ${sol.rms_mm} mm > 1.5 mm) - pass accept_low_quality to save it anyway`);
    checkPointName(a.name);
    const old = findPoint(a.name);
    if (old && !a.overwrite) throw fail('exists', `point '${a.name}' already exists (pass overwrite)`);
    const last = c.samples[c.samples.length - 1];
    const p = { name: a.name, joints_deg: (world.calibJoints || world.joints).map(r3), pos_mm: sol.centre_mm.slice(), rpy_deg: last.rpy_deg.slice(), kind: 'die' };
    if (old) world.points[world.points.indexOf(old)] = p; else world.points.push(p);
    const rms = sol.rms_mm;
    world.calib.samples = [];
    recomputeCalib();
    world.calibRev += 1;
    pointsChanged();
    return { point: clonePoint(p), rms_mm: rms };
  },

  // ---- 5.9 variables and outputs ----
  'vars.set': (a) => { world.vars[a.index] = a.value; return { index: a.index, value: a.value }; },
  'vars.reset': () => { world.vars = new Array(16).fill(0); return {}; },
  'vars.meta.list': () => ({ rev: world.varsMetaRev, meta: world.varsMeta.map((m) => ({ ...m })) }),
  'vars.meta.set': (a) => {
    const m = { ...world.varsMeta[a.index] };
    if (a.name !== undefined) m.name = varName(a.name);
    if (a.kind !== undefined) m.kind = a.kind;
    if (a.target !== undefined) m.target = a.target;
    if (a.show_on_run !== undefined) m.show_on_run = a.show_on_run;
    const next = world.varsMeta.map((x, i) => (i === a.index ? m : { ...x, show_on_run: m.show_on_run ? false : x.show_on_run }));
    if (JSON.stringify(next) !== JSON.stringify(world.varsMeta)) {
      world.varsMeta = next;
      world.varsMetaRev += 1;
      emitEvent('info', 'store', 'vars_meta_changed', `D${a.index}: name / kind / target changed`, { rev: world.varsMetaRev, index: a.index });
    }
    return { index: a.index, meta: { ...m }, rev: world.varsMetaRev };
  },
  'io.set_output': (a) => {
    if (world.link === 'lost') throw fail('plc_lost', 'PLC link is down');
    if (!online()) throw fail('not_connected', 'no PLC link');
    world.y = a.on ? (world.y | (1 << a.index)) : (world.y & ~(1 << a.index));
    return { index: a.index, on: a.on };
  },

  // ---- 5.10 programs ----
  'programs.list': () => ({ programs: Object.keys(world.programs).sort().map((name) => (
    { name, mtime: (world.programMeta[name] && world.programMeta[name].mtime) || 1761600000,
      size: JSON.stringify(world.programs[name]).length })) }),
  'programs.read': (a) => {
    checkProgramName(a.name);
    if (!world.programs[a.name]) throw fail('not_found', `${a.name}.json: not found`);
    return { name: a.name, steps: world.programs[a.name].map(cloneStep), warnings: [] };
  },
  'programs.delete': (a) => {
    checkProgramName(a.name);
    if (!world.programs[a.name]) throw fail('not_found', `${a.name}.json: not found`);
    delete world.programs[a.name];
    delete world.programMeta[a.name];
    if (world.program.name === a.name) { world.program.name = ''; changed('programs.delete'); }
    programsChanged();
    return {};
  },
  'program.get': () => programData(),
  'program.open': (a) => {
    checkProgramName(a.name);
    if (!world.programs[a.name]) throw fail('not_found', `${a.name}.json: not found`);
    if (world.program.dirty && !a.discard) throw fail('unsaved_changes', 'the open program has unsaved changes (pass discard)');
    world.program = { name: a.name, rev: world.program.rev, dirty: false, steps: world.programs[a.name].map(cloneStep), warnings: [] };
    changed('open', false);
    return programData();
  },
  'program.new': (a) => {
    if (world.program.dirty && !a.discard) throw fail('unsaved_changes', 'the open program has unsaved changes (pass discard)');
    world.program = { name: '', rev: world.program.rev, dirty: false, steps: [], warnings: [] };
    changed('new', false);
    return programData();
  },
  'program.save': (a) => {
    const name = 'name' in a ? a.name : world.program.name;
    if (!name) throw fail('bad_name', 'the program has no name yet - give one');
    checkProgramName(name);
    const problem = programProblem(world.program.steps);
    if (problem) throw fail('invalid_file', `Not saved: ${problem}`);
    if (name !== world.program.name && world.programs[name] && !a.overwrite) throw fail('exists', `${name}.json already exists (pass overwrite)`);
    const isNew = !world.programs[name];
    world.programs[name] = world.program.steps.map(cloneStep);
    world.programMeta[name] = { mtime: Math.floor(wall()) };
    world.program.name = name;
    changed('save', false);
    if (isNew) programsChanged(); else emitEvent('info', 'store', 'programs_changed', `${name} saved`, {});
    return { name, rev: world.program.rev };
  },
  'program.step.add': (a) => {
    checkRev(a);
    const n = world.program.steps.length;
    const index = 'index' in a ? a.index : n;
    if (index > n) throw fail('bad_args', `'index' must be 0..${n}`);
    world.program.steps.splice(index, 0, stepFromApi(a.step, null, `step ${index + 1}`));
    changed('step.add');
    return { rev: world.program.rev, index };
  },
  'program.step.record': (a) => {
    checkRev(a);
    const n = world.program.steps.length;
    const index = 'index' in a ? a.index : n;
    if (index > n) throw fail('bad_args', `'index' must be 0..${n}`);
    const pose = currentPose();
    if (a.kind === 'MOVEJ') { const problem = limitProblem(pose.joints_deg); if (problem) throw fail('target_limit', problem); }
    const name = 'name' in a ? a.name : `${a.kind === 'MOVEJ' ? 'P' : 'L'}${String(index + 1).padStart(3, '0')}`;
    const step = mockStep({ type: a.kind, name, joints_deg: pose.joints_deg, pos_mm: pose.pos_mm.map(r3), rpy_deg: pose.rpy_deg.map(r3),
                            speed_pct: 'speed_pct' in a ? a.speed_pct : 50 });
    world.program.steps.splice(index, 0, step);
    changed('step.record');
    return { rev: world.program.rev, index, step: cloneStep(step) };
  },
  'program.step.update': (a) => {
    checkRev(a);
    const old = world.program.steps[a.index];
    if (!old) throw fail('bad_args', `'index': row ${a.index} does not exist`);
    const step = stepFromApi(a.step, a.merge ? old : null, `step ${a.index + 1}`);
    step.extra = { ...old.extra };
    world.program.steps[a.index] = step;
    changed('step.update');
    return { rev: world.program.rev };
  },
  'program.step.delete': (a) => {
    checkRev(a);
    const rows = new Set(checkRows(a.indices));
    world.program.steps = world.program.steps.filter((_s, i) => !rows.has(i));
    changed('step.delete');
    return { rev: world.program.rev };
  },
  'program.step.move': (a) => {
    checkRev(a);
    const rows = checkRows(a.indices);
    const steps = world.program.steps;
    if (a.delta < 0 ? rows[0] === 0 : rows[rows.length - 1] === steps.length - 1) {
      throw fail('bad_args', `the rows are already at the ${a.delta < 0 ? 'top' : 'bottom'}`);
    }
    for (const i of a.delta < 0 ? rows : rows.slice().reverse()) [steps[i + a.delta], steps[i]] = [steps[i], steps[i + a.delta]];
    changed('step.move');
    return { rev: world.program.rev, indices: rows.map((i) => i + a.delta) };
  },
  'program.step.duplicate': (a) => {
    checkRev(a);
    const rows = checkRows(a.indices);
    const steps = world.program.steps;
    const names = new Set(steps.map((s) => s.name));
    const copies = rows.map((i) => {
      const c = cloneStep(steps[i]);
      const base = c.name.replace(/_\d+$/, '');
      let n = 2;
      while (names.has(`${base}_${n}`)) n += 1;
      c.name = `${base}_${n}`;
      names.add(c.name);
      return c;
    });
    const at = rows[rows.length - 1] + 1;
    steps.splice(at, 0, ...copies);
    changed('step.duplicate');
    return { rev: world.program.rev, indices: copies.map((_c, k) => at + k) };
  },

  // ---- 5.11 run ----
  'program.run': (a) => {
    if ('loop' in a) world.loop.enabled = a.loop;
    if ('loop_count' in a) world.loop.count = a.loop_count;
    startRun({});
    return {};
  },
  'program.run_to': (a) => { startRun({ single: true, index: a.index }); return {}; },
  'program.pause': () => { pauseRun(); if (!world.run) setCoreState('PAUSED'); return {}; },
  'program.resume': () => { resumeRun(); if (!world.run) setCoreState('RUNNING'); return {}; },
  'program.set_loop': (a) => { world.loop = { enabled: a.loop, count: a.loop_count, iter: world.loop.iter }; return {}; },

  // ---- 5.12 monitor and logs ----
  'monitor.registers': () => ({ t: wall(), age_ms: online() ? 80 + (world.seq % 4) * 40 : 0, rows: registerRows(),
                                last_reject: { code: world.lastReject, text: REJECT_TEXT[world.lastReject] || 'unknown reason' } }),
  'path.get': () => ({ rev: world.path.rev, label: world.path.label, joints_deg: world.path.joints_deg.map((q) => q.slice()), times_s: world.path.times_s.slice() }),
  'log.history': (a, client) => {
    const limit = 'limit' in a ? a.limit : 200;
    let ev = world.events.filter((e) => (a.min_level === 'warn' ? e.level !== 'info' : true));
    if (client.role !== 'engineer') ev = ev.filter((e) => e.source !== 'auth');
    return { events: ev.slice(-limit) };
  },
  'notice.dismiss': (a) => {
    if (a.id === world.notice.id && a.id !== 0) {
      world.notice = { id: 0, text: '' };
      emitEvent('info', 'core', 'notice', 'notice dismissed', { id: a.id, dismissed: true });
    }
    return {};
  },
  'motionlog.start': () => {
    if (world.motionLog.active) throw fail('busy', 'a motion log is already recording');
    world.motionLog = { active: true, saving: world.motionLog.saving, rows: 0, base: '' };
    emitEvent('info', 'motion', 'motion_log', 'motion log started', { active: true, saving: false, ok: true, base: '', files: [] });
    return {};
  },
  'motionlog.stop': () => {
    const log = world.motionLog;
    if (!log.active) throw fail('bad_state', 'no motion log is recording');
    if (log.saving) throw fail('busy', 'the previous motion log is still being written');
    const base = `motion_${stamp()}`;
    const rows = log.rows;
    world.motionLog = { active: false, saving: true, rows, base };
    setTimeout(() => {
      const files = [['path', Math.ceil(rows / 8)], ['track', rows], ['events', Math.min(rows, 12)]].filter(([, n]) => n > 0)
        .map(([page, n]) => ({ name: `${base}_${page}.csv`, rows: n, url: `/api/motion_logs/${base}_${page}.csv` }));
      world.motionLog = { active: world.motionLog.active, saving: false, rows: world.motionLog.active ? world.motionLog.rows : 0, base: '' };
      world.motionLogs = files.map((f) => ({ name: f.name, size: 40 + f.rows * 96, mtime: Math.floor(wall()), url: f.url })).concat(world.motionLogs).slice(0, 300);
      emitEvent('info', 'motion', 'motion_log', files.length ? `motion log saved: ${base}` : 'motion log: nothing was recorded',
                { active: false, saving: false, ok: true, base, files });
    }, 600);
    return { saving: true, base };
  },
  'motionlog.list': () => ({ files: world.motionLogs.map((f) => ({ ...f })) }),

  // ---- 5.13 settings and users ----
  'settings.get': (_a, client) => ({
    settings: { ...world.settings },
    config: client.role === 'engineer' ? { mock: true, data_dir: '(mock: in memory)', server: { listen_address: '127.0.0.1', port: 8080, local_role: world.role } } : {},
  }),
  'settings.set': (a) => {
    Object.assign(world.settings, a);
    emitEvent('info', 'core', 'settings_changed', 'settings changed', { settings: { ...world.settings } });
    return { settings: { ...world.settings } };
  },
  'users.list': () => ({ users: world.users.map((u) => ({ name: u.name, role: u.role, disabled: u.disabled })) }),
  'users.add': (a) => {
    checkUserName(a.name);
    checkPassword(a.password);
    if (findUser(a.name)) throw fail('exists', `user '${a.name}' already exists`);
    world.users.push({ name: a.name, role: a.role, disabled: false, password: a.password });
    return {};
  },
  'users.remove': (a) => {
    const u = needUser(a.name);
    wouldLoseLastEngineer(u);
    world.users = world.users.filter((x) => x !== u);
    revoke(u.name, 'account_changed');
    return {};
  },
  'users.set_password': (a) => {
    const u = needUser(a.name);
    checkPassword(a.password);
    u.password = a.password;
    revoke(u.name, 'account_changed');
    return {};
  },
  'users.set_role': (a) => {
    const u = needUser(a.name);
    if (a.role !== 'engineer') wouldLoseLastEngineer(u);
    u.role = a.role;
    revoke(u.name, 'account_changed');
    return {};
  },
  'users.set_disabled': (a) => {
    const u = needUser(a.name);
    if (a.disabled) wouldLoseLastEngineer(u);
    u.disabled = a.disabled;
    if (a.disabled) revoke(u.name, 'account_changed');
    return {};
  },
  'clients.list': () => ({
    clients: world.clients.map((c) => ({ conn: c.conn, user: c.user, role: c.role, remote: '127.0.0.1:0', loopback: true, since: c.since,
                                         holds_control: !!(world.control && world.control.conn === c.conn) }))
      .concat(world.others.map((o) => ({ conn: o.conn, user: o.user, role: o.role, remote: `192.168.3.${20 + (o.conn % 200)}:51234`, loopback: false,
                                         since: o.since, holds_control: !!(world.control && world.control.conn === o.conn) }))),
  }),
  'clients.kick': (a, client) => {
    if (a.conn === client.conn) throw fail('bad_args', "'conn' is this connection - it cannot kick itself");
    const real = world.clients.find((c) => c.conn === a.conn);
    const other = world.others.find((o) => o.conn === a.conn);
    if (!real && !other) throw fail('not_found', `connection ${a.conn} does not exist`);
    if (real) real.close(1008, 'kicked');
    else {
      world.others = world.others.filter((o) => o !== other);
      if (world.control && world.control.conn === a.conn) { killJog('controller disconnected'); setControl(null, 'disconnect'); }
    }
    return {};
  },
};
