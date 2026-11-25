// mock/mock_world.js - OWNER: UI implementer A.
// The simulated core's state ("world"), its constants, the event emitter and
// the `state` frame builder of the mock backend (docs/WEB.md section 7,
// docs/API.md section 4). Everything the mock knows lives in this one object;
// nothing is written to localStorage.
//
// FROZEN for B's fixtures (js/pages/lib/mock_fixtures*.js use
// mock.patchState((world) => ...)): the fields of the skeleton keep their
// names and meanings - coreState, fault, notice, link, monitorOnly, estop,
// alarm, hbTrip, tcpValid, moveitReady, joints, goal, x, y, vars, control,
// clients, jog {active, session}, jogSeq, loop, pointsRev, points, programs,
// program, path, calibRev, calib, events, role, latency, failNext, handlers.
// A jog put there by a fixture (no `kind`) is left alone by the simulation.
import { STATE_LETTER } from '../command_table.js';

export const API = '1.0';
export const STEP_TYPES = ['MOVEJ', 'MOVEL', 'HOME', 'DELAY', 'COMMENT', 'LABEL', 'JUMP', 'IF', 'SET_OUT', 'WAIT_IN',
                           'BEND', 'CALL', 'SET_VAR'];
const LIMITS_RAD = [[-3.2289, 3.2289], [-1.3265, 1.0472], [-3.8397, 2.6180], [-6.2832, 6.2832],
                    [-2.1817, 2.1817], [-6.2832, 6.2832]];
export const RAD2DEG = 180 / Math.PI;
export const LIMITS_DEG = LIMITS_RAD.map(([lo, hi]) => [lo * RAD2DEG, hi * RAD2DEG]);
export const ROLE_RANK = { none: 0, viewer: 1, operator: 2, engineer: 3 };
export const LAST_REF = '<last point>';
export const LIMIT = {
  speed_pct: [1, 100], cart_speed_mms: [1, 250], bend_speed_dps: [0.1, 15],
  cart_steps_mm: [0.1, 1, 10, 50], cart_steps_deg: [0.1, 1, 5],
  cart_step_max_mm: 50, cart_step_max_deg: 5, cart_rot_dps: [0.05, 15],
  cart_hold_ms: 280, jog_keepalive_ms: 100, jog_timeout_ms: 300, stale_ms: 500,
  io_count: 16, var_count: 16, var_range: [-32768, 32767], var_plc_base: 1000, call_max_depth: 5,
};
export const MAX_MS = 86400000;
export const REJECT_TEXT = [
  'accepted', 'Ct_Slot out of range', 'Ct_Pattern is not 0 or 3', 'Ct_Speed below 1',
  'target is not a valid number or outside the axis range', 'CT arm refused by the start gate', 'unknown Ct_Cmd',
  'point_move target is not a valid number or outside the axis range',
  'classic point_move refused: gate closed (manual mode off, module not ready, forced stop or servo OFF)',
];

export class MockError extends Error {
  constructor(code, text) { super(text || code); this.code = code; this.text = text || code; }
}
/** throw fail('bad_args', "...") */
export const fail = (code, text) => new MockError(code, text);
export const now = () => performance.now();
export const wall = () => Date.now() / 1000;

// ---- step objects (docs/API.md 5.10: every key is always present) ---------
export const STEP_DEFAULTS = {
  type: 'COMMENT', name: '', joints_deg: [0, 0, 0, 0, 0, 0], pos_mm: [0, 0, 0], rpy_deg: [0, 0, 0], speed_pct: 50,
  delay_ms: 1000, target: '', io_index: 0, io_state: true, timeout_ms: 5000, offset_mm: [0, 0, 0], bend_angle_deg: 0,
  point_ref: '', off_pos_mm: [0, 0, 0], off_rot_deg: [0, 0, 0], off_frame: 'world', repeat: 1, var_index: 0,
  var_op: '=', var_value: 0, if_src: 'input', cmp_op: '>',
};
const f1 = (v) => (Math.round(v * 10) / 10).toFixed(1);
const sgn = (v, d) => { const t = (Math.round(v * 10 ** d) / 10 ** d).toFixed(d); return Number(t) < 0 ? t : `+${t}`; };
const onOff = (v) => (v ? 'ON' : 'OFF');
/** The read-only "Data" text of a step - the same texts as the core's store::stepSummary (src/store/json_api.cpp). */
export function summaryOf(s) {
  const off = () => {
    if (![...s.off_pos_mm, ...s.off_rot_deg].some((v) => v)) return '';
    const parts = [];
    ['X', 'Y', 'Z'].forEach((n, i) => { if (Math.abs(s.off_pos_mm[i]) > 1e-6) parts.push(`${n}${sgn(s.off_pos_mm[i], 0)}`); });
    ['Rx', 'Ry', 'Rz'].forEach((n, i) => { if (Math.abs(s.off_rot_deg[i]) > 1e-6) parts.push(`${n}${sgn(s.off_rot_deg[i], 0)}°`); });
    return `  +off[${s.off_frame}] ${parts.join(' ')}`;
  };
  switch (s.type) {
    case 'MOVEJ': case 'HOME': return s.point_ref ? `→ ${s.point_ref}` : s.joints_deg.map((v, i) => `J${i + 1}:${sgn(v, 1)}`).join('  ');
    case 'MOVEL': return (s.point_ref ? `→ ${s.point_ref}`
      : `X:${f1(s.pos_mm[0])} Y:${f1(s.pos_mm[1])} Z:${f1(s.pos_mm[2])} mm  Rx:${f1(s.rpy_deg[0])}° Ry:${f1(s.rpy_deg[1])}° Rz:${f1(s.rpy_deg[2])}°`) + off();
    case 'BEND': return s.point_ref ? `⌖ ${s.point_ref}  ∠${sgn(s.bend_angle_deg, 1)}°`
      : `die off X:${s.offset_mm[0].toFixed(0)} Y:${s.offset_mm[1].toFixed(0)} Z:${s.offset_mm[2].toFixed(0)} mm  ∠${sgn(s.bend_angle_deg, 1)}°`;
    case 'DELAY': return `${s.delay_ms} ms`;
    case 'COMMENT': return `// ${s.name}`;
    case 'LABEL': return `label: ${s.target}`;
    case 'JUMP': return `jump → ${s.target}`;
    case 'IF': return s.if_src === 'var' ? `IF D${s.var_index} ${s.cmp_op} ${s.var_value} → jump ${s.target}` : `IF X${s.io_index}=${onOff(s.io_state)} → jump ${s.target}`;
    case 'SET_VAR': return `D${s.var_index} ${s.var_op} ${s.var_value}`;
    case 'SET_OUT': return `SET Y${s.io_index} = ${onOff(s.io_state)}`;
    case 'WAIT_IN': return `WAIT X${s.io_index}=${onOff(s.io_state)} (≤${s.timeout_ms} ms)`;
    case 'CALL': return s.target ? `call → ${s.target}${s.repeat > 1 ? `  ×${s.repeat}` : ''}` : 'call → (no program selected)';
    default: return '';
  }
}
const cloneValue = (v) => (Array.isArray(v) ? v.slice() : v);
/** A complete step object from a partial one (seed data, fixtures). */
export function mockStep(partial) {
  const s = {};
  for (const k of Object.keys(STEP_DEFAULTS)) s[k] = cloneValue(partial && k in partial ? partial[k] : STEP_DEFAULTS[k]);
  s.summary = summaryOf(s);
  s.extra = partial && partial.extra && typeof partial.extra === 'object' ? { ...partial.extra } : {};
  return s;
}
export const cloneStep = (s) => {
  const c = {};
  for (const k of Object.keys(s)) c[k] = k === 'extra' ? { ...s.extra } : cloneValue(s[k]);
  return c;
};

// ---- the simulated world ----------------------------------------------------
const A3_JOINTS = [12.5, 31.0, 80.2, 0, -91.5, 12.5];
export const world = {
  seq: 0, eventSeq: 0,
  coreState: 'IDLE',
  fault: { active: false, reasons: [], text: '', alarm: 0 },
  notice: { id: 0, text: '' }, noticeSeq: 0,
  link: 'online', monitorOnly: false, estop: false, alarm: 0, hbTrip: false,
  tcpValid: true, moveitReady: true,
  joints: [0, 20, 45, 0, -60, 0],
  goal: null,
  x: 1, y: 0,
  vars: [3, 120, 0, -5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  // operator metadata of D0..D15 (docs/API.md 5.9 vars.meta.*), revision vars_meta_rev
  varsMeta: Array.from({ length: 16 }, (_, i) => ({
    name: ['Parts made', 'Total cycles', '', 'Pallet position'][i] || '',
    kind: ['counter', 'value', 'value', 'pallet'][i] || 'value',
    target: [10000, 0, 0, 12][i] || 0,
    show_on_run: i === 0,
  })),
  varsMetaRev: 1,
  control: null,                       // { conn, user, role, since }
  clients: [],                         // open transports
  jog: { active: false, session: 0 }, jogSeq: 0,
  loop: { enabled: false, count: 0, iter: 0 },
  pointsRev: 1,
  points: [
    { name: 'Home', joints_deg: [0, 0, 0, 0, 0, 0], pos_mm: [820.0, 0.0, 1240.0], rpy_deg: [0, 0, 0], kind: '' },
    { name: 'A3', joints_deg: A3_JOINTS.slice(), pos_mm: [902.8, -13.2, 1363.0], rpy_deg: [0.4, 0.1, 16.4], kind: '' },
    { name: 'DieCentre', joints_deg: A3_JOINTS.slice(), pos_mm: [1105.0, 0.0, 980.5], rpy_deg: [0, 30.0, 0], kind: 'die' },
  ],
  programs: {
    A3: [
      mockStep({ type: 'COMMENT', name: 'bend cycle' }),
      mockStep({ type: 'MOVEJ', name: 'P002', point_ref: 'Home', speed_pct: 40 }),
      mockStep({ type: 'LABEL', name: 'top', target: 'top' }),
      mockStep({ type: 'MOVEL', name: 'L004', point_ref: 'A3', speed_pct: 30 }),
      mockStep({ type: 'WAIT_IN', name: 'clamp', io_index: 3, io_state: true, timeout_ms: 8000 }),
      mockStep({ type: 'BEND', name: 'B006', point_ref: 'DieCentre', bend_angle_deg: 35, speed_pct: 20 }),
      mockStep({ type: 'SET_VAR', name: 'count', var_index: 0, var_op: '+=', var_value: 1 }),
      mockStep({ type: 'IF', name: 'more', if_src: 'var', var_index: 0, cmp_op: '<', var_value: 10, target: 'top' }),
      mockStep({ type: 'CALL', name: 'unload', target: 'sub', repeat: 2 }),
      mockStep({ type: 'HOME', name: 'H010', speed_pct: 50 }),
    ],
    sub: [
      mockStep({ type: 'SET_OUT', name: 'grip off', io_index: 2, io_state: false }),
      mockStep({ type: 'DELAY', name: 'wait', delay_ms: 500 }),
    ],
  },
  programMeta: { A3: { mtime: 1761600000 }, sub: { mtime: 1761500000 } },
  program: { name: 'A3', rev: 1, dirty: false, steps: [], warnings: [] },
  path: { rev: 0, label: '', joints_deg: [], times_s: [] },
  calibRev: 0, calib: { samples: [], min_samples: 3, spread_deg: 0, spread_ok: false, solution: null },
  events: [],
  role: 'engineer',                     // the role of a client without a login (`server.local_role`)
  latency: 1,
  failNext: {},                         // cmd -> error code
  handlers: new Map(),                  // cmd -> fn(args, client)  (register())

  // ---- beyond the skeleton (A's full mock) ----
  session: null,                        // { user, role } after POST /api/login
  users: [
    { name: 'eng1', role: 'engineer', disabled: false, password: 'engineer1' },
    { name: 'op1', role: 'operator', disabled: false, password: 'operator1' },
    { name: 'view1', role: 'viewer', disabled: false, password: 'viewer123' },
  ],
  others: [],                           // clients made by mockControl.otherClient: { conn, user, role, since }
  settings: { plc_ip: '192.168.3.250', plc_port: 502, plc_unit_id: 1, plc_auto_connect: false, servo_max_dps: 33.333,
              default_speed_pct: 30, cart_speed_mms_default: 50.0 },
  apiVersion: API, uiBuild: 'mock', insecure: false,
  servoOn: false, stoppingUntil: 0, pauseLatched: false, pauseReady: false,
  lastReject: 0, cmdAck: 0, cmdSeq: 0, ctSeq: 0, target: null, speedReg: 30,
  motion: null,                         // the motion that moves the joints (mock_motion.js)
  jogLast: { ok: true, message: '' },
  job: { active: false, kind: '', phase: '', text: '' },
  jobLast: { ok: true, result: '' },
  run: null,                            // the sequencer's run (mock_seq.js)
  runLast: { ok: true, result: '' },
  motionLog: { active: false, saving: false, rows: 0, base: '' },
  motionLogs: [],                       // fake saved files, newest first
  autoInputs: true,                     // a WAIT_IN is answered by a simulated peripheral after 1.5 s
  fkSeeded: false,                      // the seed points got their real pose from the model
};
world.program.steps = world.programs.A3.map(cloneStep);

export function limitZone(i, deg) {
  const edge = Math.min(deg - LIMITS_DEG[i][0], LIMITS_DEG[i][1] - deg);
  return edge <= 1 ? 2 : edge <= 5 ? 1 : 0;
}

// ---- forward kinematics: the viewer's model (docs/WEB.md 7), else the mock's own copy of it ----
/** -> fk function (deg[6]) -> {pos_mm, rpy_deg}, or null while the viewer has no model. */
export function fkFunction() {
  const rmc = typeof window !== 'undefined' ? window.rmc : null;
  const v = rmc && rmc.ctx && rmc.ctx.viewer ? rmc.ctx.viewer.current : null;
  if (v && typeof v.fk === 'function' && v.fk([0, 0, 0, 0, 0, 0])) return v.fk;
  // No 3D view (the monitor-only layout, or it is not up yet): the mock reads the same URDF itself, so that
  // the simulated core still has a tool pose and a planner - as the real core has, with or without a view.
  if (ownModel.fk) return ownModel.fk;
  loadOwnModel();
  return null;
}
const ownModel = { fk: null, loading: false, retryAt: 0 };
function loadOwnModel() {
  if (ownModel.loading || typeof fetch !== 'function' || performance.now() < ownModel.retryAt) return;
  ownModel.loading = true;
  (async () => {
    const [{ default: URDFLoader }, kin] = await Promise.all([import('../../vendor/urdf-loader/URDFLoader.js'), import('../viewer/kinematics.js')]);
    const res = await fetch('/robot/urdf', { credentials: 'same-origin' });
    if (!res.ok) throw new Error(`/robot/urdf: HTTP ${res.status}`);
    const loader = new URDFLoader();
    loader.parseVisual = false;
    loader.parseCollision = false;
    const chain = kin.buildChain(loader.parse(await res.text()), ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'], 'link6');
    if (!chain) throw new Error('/robot/urdf: joint1..joint6 / link6 not found');
    ownModel.fk = (deg) => kin.fkPose(chain, deg);
  })().catch((e) => {
    // a plain static server has no /robot/urdf: no tool pose, planner_unavailable - and a retry now and then
    console.info('mock: no robot model for the simulated kinematics', e && e.message);
    ownModel.retryAt = performance.now() + 30000;
  }).finally(() => { ownModel.loading = false; });
}

// ---- frames to clients --------------------------------------------------------
export function sendAll(obj) { for (const c of world.clients) c.emit(obj); }
export function emitEvent(level, source, code, text, data = null) {
  world.eventSeq += 1;
  const frame = { type: 'event', v: 1, seq: world.eventSeq, t: wall(), level, source, code, text, data };
  world.events.push(frame);
  if (world.events.length > 1000) world.events.shift();
  // events of source `auth` go to engineers only (docs/API.md 4.2)
  for (const c of world.clients) if (source !== 'auth' || c.role === 'engineer') c.emit(frame);
}
export function setCoreState(to, reasons = []) {
  if (to === world.coreState) return;
  const from = world.coreState;
  world.coreState = to;
  emitEvent(to === 'FAULT' ? 'error' : 'info', 'core', 'core_state', `${from} → ${to}`, { from, to, reasons });
}
export function setControl(holder, reason) {
  const previous = world.control;
  world.control = holder;
  const pub = (h) => (h ? { conn: h.conn, user: h.user, role: h.role } : null);
  emitEvent('info', 'core', 'control', holder ? `${holder.user} has control` : 'control released',
            { holder: pub(holder), previous: pub(previous), reason });
}
export const stateLetter = () => STATE_LETTER[world.coreState];
export const online = () => world.link === 'online';

export function helloData(client) {
  return {
    api: world.apiVersion, core: 'mock', ui: world.uiBuild, sim: true, insecure: world.insecure, time: wall(), state_rate_hz: 20,
    you: { conn: client.conn, user: client.user, role: client.role, loopback: true, session: !!client.session },
    robot: {
      joint_names: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'],
      labels: ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'],
      limits_deg: LIMITS_DEG.map((l) => l.slice()),
      limit_warn_deg: 5, limit_hit_deg: 1,
      base_frame: 'world', tip_link: 'link6',
      urdf_url: '/robot/urdf', packages: { robot_mitsu_description: '/robot' },
      servo_max_dps: 33.33,
    },
    limits: JSON.parse(JSON.stringify(LIMIT)),
    defaults: { speed_pct: world.settings.default_speed_pct, cart_speed_mms: world.settings.cart_speed_mms_default, bend_speed_dps: 5 },
    step_types: STEP_TYPES.slice(),
  };
}

const r3 = (v) => Math.round(v * 1000) / 1000;

/** The `state` frame (docs/API.md 4.1): every key always present. */
export function stateFrame(programState) {
  world.seq += 1;
  const up = online();
  const linked = up || world.link === 'lost';
  const moving = ['JOG', 'MOVING', 'RUNNING', 'PAUSED'].includes(world.coreState);
  const c = world.control;
  const j = world.jog;
  const fk = up && world.tcpValid ? fkFunction() : null;
  const pose = fk ? fk(world.joints) : null;
  const t = now();
  const stopping = t < world.stoppingUntil;
  const servo = world.servoOn && !world.estop && !world.alarm && up;
  const flags = {
    module_ready: up, servo_on: servo, forced_stop_released: up && !world.estop, manual_mode: up && !world.monitorOnly,
    start_request: false, stop_request: stopping, reset_request: false, jog_active: !!j.active && j.kind !== 'cart_step' && j.kind !== 'cart_hold',
    pause_latched: !!world.pauseLatched, pause_ready: !!world.pauseReady, estop: !!world.estop, stopping,
    hb_trip: !!world.hbTrip, proto34: up && !world.monitorOnly,
    any_busy: up && !world.monitorOnly && !!world.motion,
  };
  const bits = ['module_ready', 'servo_on', 'forced_stop_released', 'manual_mode', 'start_request', 'stop_request', 'reset_request',
                'jog_active', 'pause_latched', 'pause_ready', 'estop', 'stopping', 'hb_trip'];
  let status = 0;
  bits.forEach((k, i) => { if (flags[k]) status |= 1 << i; });
  if (flags.any_busy) status |= 1 << 13;
  if (flags.proto34) status |= 1 << 14;
  const ct = !!(world.motion && world.motion.type === 'path');
  const d124 = (servo ? 1 : 0) | (up && !world.monitorOnly ? 16 : 0) | (ct ? 64 : 0);
  let d126 = 0;
  if (j.active && j.kind === 'joint' && j.phase !== 'stopping') d126 = 1 << (j.joint * 2 + (j.dir > 0 ? 0 : 1));
  const cart = j.kind === 'cart_step' || j.kind === 'cart_hold';
  return {
    type: 'state', v: 1, seq: world.seq, t: wall(),
    core: { state: world.coreState, sim: true, fault: { ...world.fault, reasons: world.fault.reasons.slice() }, notice: { ...world.notice } },
    plc: {
      link: world.link, ip: world.settings.plc_ip, port: world.settings.plc_port, unit: world.settings.plc_unit_id,
      auto_connect: world.settings.plc_auto_connect, valid: up, age_ms: up ? 4 + (world.seq % 5) : 0,
      monitor_only: world.monitorOnly,
      status_word: up ? status : 0, alarm: world.alarm, cmd_ack: world.cmdAck, scan: up ? world.seq * 12 : 0,
      last_reject: world.lastReject, last_ack_ms: ct ? 3.2 : 0,
      flags: up ? flags : Object.fromEntries(Object.keys(flags).map((k) => [k, false])),
      d124, d126, ct_owner: ct, ct_active: ct, heartbeat_ok: up && !world.monitorOnly,
      x: world.x, y: world.y, io_valid: up, io_age_ms: up ? 20 + (world.seq % 2) * 50 : 0,
      io: { status_period_ms: 10.2, status_rtt_ms: 1.1, max_cycle_ms: 14.0, errors: 0, queue_depth: ct ? 1 : 0, reconnects: 0 },
    },
    joints: {
      valid: up, deg: world.joints.map(r3), zone: world.joints.map((v, i) => limitZone(i, v)),
      target_deg: moving && linked ? (world.target || world.goal || world.joints).map(r3) : null,
      goal_deg: moving && world.goal ? world.goal.map(r3) : null,
    },
    tcp: pose ? { valid: true, pos_mm: pose.pos_mm.map(r3), rpy_deg: pose.rpy_deg.map(r3) }
              : { valid: false, pos_mm: [0, 0, 0], rpy_deg: [0, 0, 0] },
    control: c ? { held: true, conn: c.conn, user: c.user, role: c.role, since: c.since }
               : { held: false, conn: 0, user: '', role: '', since: 0 },
    clients: world.clients.length + world.others.length,
    jog: {
      active: !!j.active, session: j.active ? j.session : 0, kind: j.active ? j.kind || 'joint' : '',
      joint: j.active && (j.kind || 'joint') === 'joint' && Number.isInteger(j.joint) ? j.joint : -1,
      axis: j.active && cart ? j.axis : '', dir: j.active && j.dir ? j.dir : 0, frame: j.active && cart ? j.frame : '',
      phase: j.active ? j.phase || 'moving' : '', limit_joint: j.active && Number.isInteger(j.limitJoint) ? j.limitJoint : -1,
      last_ok: world.jogLast.ok, last_message: world.jogLast.message,
    },
    job: { active: world.job.active, kind: world.job.kind, phase: world.job.phase, text: world.job.text,
           tip_speed_mms: world.job.active ? Number(world.job.tip_speed_mms) || 0 : 0,
           last_ok: world.jobLast.ok, last_result: world.jobLast.result },
    program: {
      name: world.program.name, rev: world.program.rev, dirty: world.program.dirty, steps: world.program.steps.length,
      ...programState,
      loop: { enabled: !!world.loop.enabled, count: world.loop.count | 0, iter: world.loop.iter | 0 },
      last_ok: world.runLast.ok, last_result: world.runLast.result,
    },
    vars: world.vars.slice(),
    vars_meta_rev: world.varsMetaRev,
    points_rev: world.pointsRev,
    path_rev: world.path.rev,
    calib_rev: world.calibRev,
    motion_log: { active: world.motionLog.active, saving: world.motionLog.saving, rows: world.motionLog.rows },
    moveit: { ready: world.moveitReady, conflict: false },
  };
}
