// mock/mock_motion.js - OWNER: UI implementer A.
// The simulated robot of the mock backend (docs/WEB.md section 7): joints
// that move in real time.
//   * joint moves (move.joints / move.point / MOVEJ / HOME): all joints arrive
//     together, S-curve, the fastest joint at speed_pct of the servo maximum;
//   * Cartesian lines and bend arcs (jog.cart, move.pose linear, MOVEL, BEND,
//     move.bend): planned with NUMERIC inverse kinematics on the viewer's
//     model (ctx.viewer.current.fk) and run as a time-stamped joint path, like
//     a CT block of the core; near a singularity the tip slows down instead of
//     a joint over-speeding; without the model: `planner_unavailable`;
//   * joint jog with acceleration, soft limits and the 300 ms deadman;
//   * pause / resume freeze and release a motion in flight.
// One motion at a time owns the joints (world.motion); the core state decides
// who may start one, exactly as in the core.
import { world, fail, now, emitEvent, setCoreState, fkFunction, online, LIMITS_DEG, LIMIT } from './mock_world.js';
import { limitProblem } from './mock_args.js';

const DEG = Math.PI / 180;
const ROT_LEN_MM = 300;          // 1 rad of orientation error weighs like this many mm in the IK
const JOG_ACCEL_DPS2 = 150;
const RATE_RAMP_S = 0.15;        // a path starts / stops / pauses over this time
const LINE_STEP_MM = 10;
const LINE_STEP_DEG = 2;
const HOLD_LINE_MM = 600;
const HOLD_LINE_DEG = 90;
const MAX_JOINT_STEP_DEG = 12;   // a larger jump between two waypoints = the arm would flip (singularity)

export const servoMaxDps = () => world.settings.servo_max_dps;

// ---- 3x3 rotation matrices (row-major arrays of 9) ---------------------------
const mul = (a, b) => [
  a[0] * b[0] + a[1] * b[3] + a[2] * b[6], a[0] * b[1] + a[1] * b[4] + a[2] * b[7], a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
  a[3] * b[0] + a[4] * b[3] + a[5] * b[6], a[3] * b[1] + a[4] * b[4] + a[5] * b[7], a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
  a[6] * b[0] + a[7] * b[3] + a[8] * b[6], a[6] * b[1] + a[7] * b[4] + a[8] * b[7], a[6] * b[2] + a[7] * b[5] + a[8] * b[8]];
const tr = (a) => [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]];
const apply = (a, v) => [a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2], a[6] * v[0] + a[7] * v[1] + a[8] * v[2]];
/** [rx, ry, rz] degrees, Euler sxyz -> R = Rz * Ry * Rx */
export function rpyToMat(rpy) {
  const [a, b, c] = rpy.map((v) => v * DEG);
  const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b), cc = Math.cos(c), sc = Math.sin(c);
  return [cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa,
          sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa,
          -sb, cb * sa, cb * ca];
}
export function matToRpy(m) {
  const sb = Math.max(-1, Math.min(1, -m[6]));
  const b = Math.asin(sb);
  let a, c;
  if (Math.abs(sb) < 0.999999) { a = Math.atan2(m[7], m[8]); c = Math.atan2(m[3], m[0]); } else { a = 0; c = Math.atan2(-m[1], m[4]); }
  return [a / DEG, b / DEG, c / DEG];
}
/** Rotation by `angle` (rad) about the unit vector `u`. */
export function axisAngle(u, angle) {
  const c = Math.cos(angle), s = Math.sin(angle), k = 1 - c;
  const [x, y, z] = u;
  return [c + x * x * k, x * y * k - z * s, x * z * k + y * s,
          y * x * k + z * s, c + y * y * k, y * z * k - x * s,
          z * x * k - y * s, z * y * k + x * s, c + z * z * k];
}
/** Rotation vector (axis * angle, rad) of a rotation matrix. */
export function rotVec(m) {
  const cos = Math.max(-1, Math.min(1, (m[0] + m[4] + m[8] - 1) / 2));
  const angle = Math.acos(cos);
  const v = [m[7] - m[5], m[2] - m[6], m[3] - m[1]];
  if (angle < 1e-9) return [0, 0, 0];
  if (Math.PI - angle < 1e-6) {                       // 180 degrees: the axis from the diagonal
    const x = Math.sqrt(Math.max(0, (m[0] + 1) / 2)), y = Math.sqrt(Math.max(0, (m[4] + 1) / 2)), z = Math.sqrt(Math.max(0, (m[8] + 1) / 2));
    const sy = m[1] + m[3] < 0 ? -1 : 1, sz = m[2] + m[6] < 0 ? -1 : 1;
    return [x * angle, sy * y * angle, sz * z * angle];
  }
  const k = angle / (2 * Math.sin(angle));
  return [v[0] * k, v[1] * k, v[2] * k];
}
const norm3 = (v) => Math.hypot(v[0], v[1], v[2]);

/** Pose { p: [mm], R } of joints `q` (deg) on the viewer's model. */
export function poseOf(fk, q) {
  const r = fk(q);
  return { p: r.pos_mm.slice(), R: rpyToMat(r.rpy_deg) };
}
export const poseFromApi = (pos_mm, rpy_deg) => ({ p: pos_mm.slice(), R: rpyToMat(rpy_deg) });

// ---- numeric inverse kinematics (damped least squares) --------------------------
function poseError(target, cur) {
  const r = rotVec(mul(target.R, tr(cur.R)));
  return [target.p[0] - cur.p[0], target.p[1] - cur.p[1], target.p[2] - cur.p[2], r[0] * ROT_LEN_MM, r[1] * ROT_LEN_MM, r[2] * ROT_LEN_MM];
}
/** Solve the 6x6 system A y = b in place (Gauss, partial pivoting). -> y or null. */
function solve6(A, b) {
  const n = 6;
  for (let c = 0; c < n; c += 1) {
    let piv = c;
    for (let r = c + 1; r < n; r += 1) if (Math.abs(A[r][c]) > Math.abs(A[piv][c])) piv = r;
    if (Math.abs(A[piv][c]) < 1e-12) return null;
    if (piv !== c) { [A[piv], A[c]] = [A[c], A[piv]]; [b[piv], b[c]] = [b[c], b[piv]]; }
    for (let r = c + 1; r < n; r += 1) {
      const f = A[r][c] / A[c][c];
      if (!f) continue;
      for (let k = c; k < n; k += 1) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  const y = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r -= 1) {
    let s = b[r];
    for (let k = r + 1; k < n; k += 1) s -= A[r][k] * y[k];
    y[r] = s / A[r][r];
  }
  return y;
}
/** -> { ok, q } : joints (deg) that put the tip at `target`, starting from `seed`. */
export function solveIK(fk, target, seed, maxIter = 40) {
  let q = seed.slice();
  let e = poseError(target, poseOf(fk, q));
  const h = 0.02;
  for (let it = 0; it < maxIter; it += 1) {
    const ep = Math.hypot(e[0], e[1], e[2]), er = Math.hypot(e[3], e[4], e[5]);
    if (ep < 0.01 && er < 0.01) return { ok: true, q };
    // J[r][c] = d(pose)/d(q_c) = -(d error / d q_c)
    const J = [[], [], [], [], [], []];
    for (let c = 0; c < 6; c += 1) {
      const q2 = q.slice();
      q2[c] += h;
      const e2 = poseError(target, poseOf(fk, q2));
      for (let r = 0; r < 6; r += 1) J[r][c] = (e[r] - e2[r]) / h;
    }
    const lambda2 = 0.5 + 0.02 * (ep + er);
    const A = [];
    for (let r = 0; r < 6; r += 1) {
      A.push([]);
      for (let c = 0; c < 6; c += 1) {
        let s = r === c ? lambda2 : 0;
        for (let k = 0; k < 6; k += 1) s += J[r][k] * J[c][k];
        A[r].push(s);
      }
    }
    const y = solve6(A, e.slice());
    if (!y) return { ok: false, q };
    const dq = [0, 0, 0, 0, 0, 0];
    let big = 0;
    for (let c = 0; c < 6; c += 1) {
      for (let r = 0; r < 6; r += 1) dq[c] += J[r][c] * y[r];
      big = Math.max(big, Math.abs(dq[c]));
    }
    const scale = big > 8 ? 8 / big : 1;
    q = q.map((v, i) => v + dq[i] * scale);
    e = poseError(target, poseOf(fk, q));
  }
  return { ok: Math.hypot(e[0], e[1], e[2]) < 0.05 && Math.hypot(e[3], e[4], e[5]) < 0.05, q };
}

/** Plan joint waypoints through the poses poseAt(u), u = 0..1 in `n` steps, from joints `q0`.
 *  -> { joints: [q0, ...], frac: part of the way that could be planned (0..1), reason } */
function planThrough(fk, q0, n, poseAt) {
  const joints = [q0.slice()];
  let q = q0.slice();
  for (let i = 1; i <= n; i += 1) {
    const r = solveIK(fk, poseAt(i / n), q);
    if (!r.ok) return { joints, frac: (i - 1) / n, reason: 'IK failed (code -31) - target unreachable' };
    const problem = limitProblem(r.q);
    if (problem) return { joints, frac: (i - 1) / n, reason: problem };
    let jump = 0;
    for (let k = 0; k < 6; k += 1) jump = Math.max(jump, Math.abs(r.q[k] - q[k]));
    if (jump > MAX_JOINT_STEP_DEG) return { joints, frac: (i - 1) / n, reason: 'the arm would flip (singularity)' };
    q = r.q;
    joints.push(q.slice());
  }
  return { joints, frac: 1, reason: '' };
}
/** A straight tool-tip line from pose `a` to pose `b` (position linear, orientation about one axis). */
export function planLine(fk, q0, a, b) {
  const d = [b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]];
  const rv = rotVec(mul(b.R, tr(a.R)));               // world-frame rotation from a to b
  const dist = norm3(d), ang = norm3(rv);
  const n = Math.max(1, Math.ceil(Math.max(dist / LINE_STEP_MM, ang / DEG / LINE_STEP_DEG)));
  const axis = ang > 1e-9 ? rv.map((v) => v / ang) : [0, 0, 1];
  const res = planThrough(fk, q0, n, (u) => ({ p: [a.p[0] + d[0] * u, a.p[1] + d[1] * u, a.p[2] + d[2] * u], R: mul(axisAngle(axis, ang * u), a.R) }));
  return { ...res, distMm: dist, angDeg: ang / DEG };
}
/** An orbit of the tip about World-Y through `pivot` (mm) by `angleDeg` (the bend). */
export function planOrbit(fk, q0, a, pivot, angleDeg) {
  const n = Math.max(1, Math.ceil(Math.abs(angleDeg) / 1));
  const rel = [a.p[0] - pivot[0], a.p[1] - pivot[1], a.p[2] - pivot[2]];
  return planThrough(fk, q0, n, (u) => {
    const Ry = axisAngle([0, 1, 0], angleDeg * DEG * u);
    const r = apply(Ry, rel);
    return { p: [pivot[0] + r[0], pivot[1] + r[1], pivot[2] + r[2]], R: mul(Ry, a.R) };
  });
}
/** Planned durations into each waypoint: `total` seconds for the full way, stretched where a joint would over-speed. */
export function timesFor(joints, total) {
  const n = joints.length - 1;
  const times = [0];
  const vmax = servoMaxDps();
  for (let i = 1; i <= n; i += 1) {
    let dq = 0;
    for (let k = 0; k < 6; k += 1) dq = Math.max(dq, Math.abs(joints[i][k] - joints[i - 1][k]));
    times.push(Math.max(total / n, dq / vmax));
  }
  return times;
}

// ---- the planner's availability (what the core answers) ---------------------------
/** -> the fk function; throws no_pose / planner_unavailable like the core. */
export function needPlanner() {
  if (!world.tcpValid) throw fail('no_pose', 'no tool pose available yet');
  if (!world.moveitReady) throw fail('planner_unavailable', 'MoveIt services not available');
  const fk = fkFunction();
  if (!fk) throw fail('planner_unavailable', 'MoveIt services not available (mock: the 3D view has no robot model)');
  return fk;
}
/** The pose to teach / record: -> { joints_deg, pos_mm, rpy_deg }; throws no_pose / planner_unavailable. */
export function currentPose() {
  if (!online()) throw fail('no_pose', 'no joint state available yet');
  const fk = needPlanner();
  const r = fk(world.joints);
  return { joints_deg: world.joints.map((v) => Math.round(v * 1000) / 1000), pos_mm: r.pos_mm.slice(), rpy_deg: r.rpy_deg.slice() };
}

// ---- the planned block of path.get ---------------------------------------------------
export function publishPath(label, joints, times) {
  world.path = { rev: world.path.rev + 1, label, joints_deg: joints.map((q) => q.map((v) => Math.round(v * 1000) / 1000)),
                 times_s: times.map((v) => Math.round(v * 1000) / 1000) };
}

// ---- the motion that owns the joints ---------------------------------------------------
const smooth = (u) => u * u * (3 - 2 * u);

/** Refusals of a start by the PLC's gate (docs/API.md 5.5 / 5.6). */
export function startGate() {
  if (world.link !== 'online') throw fail('plc_lost', 'PLC link is down');
  if (world.estop) throw fail('estop', 'E-STOP active - release it first');
  if (world.alarm) throw fail('alarm', `PLC alarm ${world.alarm} is present`);
  if (world.hbTrip) throw fail('watchdog', 'PLC heartbeat watchdog tripped - Reset first');
  if (now() < world.stoppingUntil) throw fail('stopping', 'PLC stop latch still active - try again');
  if (world.pauseLatched) throw fail('pause_latched', 'PLC still holds a paused move (D212.8) - press Stop, then Run again');
  if (world.motion || world.jog.active) throw fail('busy', 'another motion is active');
}

function begin(motion) {
  world.servoOn = true;
  world.motion = motion;
}
/** Joint move to `to` (deg). onDone(ok, reason). */
export function startJointMove(to, speedPct, label, onDone) {
  const from = world.joints.slice();
  let big = 0;
  for (let i = 0; i < 6; i += 1) big = Math.max(big, Math.abs(to[i] - from[i]));
  const v = Math.max(0.1, servoMaxDps() * speedPct / 100);
  const T = big < 1e-6 ? 0 : Math.max(0.25, 1.5 * big / v);        // the S-curve peaks at 1.5 x the mean speed
  world.goal = to.slice();
  world.target = to.slice();
  world.speedReg = speedPct;
  world.cmdSeq += 1;
  world.cmdAck = world.cmdSeq;
  world.lastReject = 0;
  publishPath(label, [from, to], [0, 0]);
  begin({ type: 'joint', from, to: to.slice(), T, t: 0, rate: 1, rateTarget: 1, ending: false, onDone });
}
/** Run a planned joint path. times[i] = planned duration into point i. onDone(ok, reason). */
export function startPath(pts, times, label, onDone) {
  const cum = [0];
  for (let i = 1; i < pts.length; i += 1) cum.push(cum[i - 1] + Math.max(1e-4, times[i]));
  world.goal = pts[pts.length - 1].slice();
  world.target = pts[Math.min(2, pts.length - 1)].slice();
  world.ctSeq += 1;
  world.lastReject = 0;
  publishPath(label, pts, times);
  begin({ type: 'path', pts, cum, T: cum[cum.length - 1], t: 0, i: 1, rate: 0, rateTarget: 1, ending: false, onDone });
}
/** STOP: the motion ends where it is, at once. */
export function abortMotion(reason) {
  const m = world.motion;
  world.motion = null;
  world.goal = null;
  world.target = null;
  if (m && m.onDone) m.onDone(false, reason);
}
/** End a path gently (a released Cartesian jog): it decelerates, then onDone(false, reason). */
export function endMotion(reason) {
  const m = world.motion;
  if (!m) return;
  m.rateTarget = 0;
  m.ending = reason;
}
export function pauseMotion() { if (world.motion) world.motion.rateTarget = 0; }
export function resumeMotion() { if (world.motion && !world.motion.ending) world.motion.rateTarget = 1; }
export const motionAtRest = () => !world.motion || world.motion.rate === 0;

function tickMotion(dt) {
  const m = world.motion;
  if (!m) return;
  const step = dt / RATE_RAMP_S;
  m.rate = m.rate < m.rateTarget ? Math.min(m.rateTarget, m.rate + step) : Math.max(m.rateTarget, m.rate - step);
  if (m.ending && m.rate === 0) { abortMotion(m.ending); return; }
  m.t += dt * m.rate;
  let done = false;
  if (m.type === 'joint') {
    const u = m.T > 0 ? Math.min(1, m.t / m.T) : 1;
    const s = smooth(u);
    for (let i = 0; i < 6; i += 1) world.joints[i] = m.from[i] + (m.to[i] - m.from[i]) * s;
    done = u >= 1;
  } else {
    while (m.i < m.pts.length - 1 && m.t >= m.cum[m.i]) m.i += 1;
    const a = m.pts[m.i - 1], b = m.pts[m.i];
    const span = m.cum[m.i] - m.cum[m.i - 1];
    const u = Math.max(0, Math.min(1, (m.t - m.cum[m.i - 1]) / span));
    for (let i = 0; i < 6; i += 1) world.joints[i] = a[i] + (b[i] - a[i]) * u;
    world.target = m.pts[Math.min(m.i + 1, m.pts.length - 1)];
    done = m.t >= m.T;
  }
  if (world.motionLog.active) world.motionLog.rows += 1;
  if (done) {
    const to = m.type === 'joint' ? m.to : m.pts[m.pts.length - 1];
    for (let i = 0; i < 6; i += 1) world.joints[i] = to[i];
    world.motion = null;
    world.goal = null;
    world.target = null;
    if (m.onDone) m.onDone(true, 'done');
  }
}

// ---- jog -------------------------------------------------------------------------------
function finishJog(ok, text) {
  const j = world.jog;
  if (!j.active) return;
  const session = j.session;
  world.jog = { active: false, session: 0 };
  world.jogLast = { ok, message: ok ? '' : text };
  if (world.coreState === 'JOG') setCoreState('IDLE');
  emitEvent(ok ? 'info' : 'warn', 'motion', 'jog_done', text, { session, ok, text });
}
/** End whatever jog is active NOW (stop, fault, control lost). Also a jog a fixture put into the world. */
export function killJog(text, ok = true) {
  const j = world.jog;
  if (!j.active) return;
  if (j.planTimer) clearTimeout(j.planTimer);
  if (world.motion && world.motion.owner === 'jog') { world.motion.onDone = null; abortMotion(text); }
  finishJog(ok, text);
}
/** jog.stop: release - the axis decelerates, a Cartesian line ends gently. */
export function releaseJog(text = 'released') {
  const j = world.jog;
  if (!j.active) return;
  if (j.kind === 'joint') { if (j.phase !== 'stopping') { j.phase = 'stopping'; j.endText = text; j.endOk = true; } return; }
  if ((j.kind === 'cart_step' || j.kind === 'cart_hold') && world.motion && world.motion.owner === 'jog') {
    j.phase = 'stopping';
    j.released = true;
    world.motion.onDone = () => finishJog(true, text);
    endMotion(text);
    return;
  }
  killJog(text);                 // still planning, or a jog the simulation does not run (a fixture's)
}
export function startJointJog(joint, dir, speedPct, client) {
  startGate();
  world.jogSeq += 1;
  world.servoOn = true;
  world.speedReg = speedPct;
  world.jog = { active: true, session: world.jogSeq, kind: 'joint', joint, dir, speed: servoMaxDps() * speedPct / 100, vel: 0,
                phase: 'moving', limitJoint: -1, deadline: now() + LIMIT.jog_timeout_ms, conn: client.conn };
  setCoreState('JOG');
  return world.jog.session;
}

function cartPlan(fk) {
  const j = world.jog;
  const here = poseOf(fk, world.joints);
  const rot = j.axis.length === 2;
  const unit = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }[rot ? j.axis[1] : j.axis];
  const dirW = j.frame === 'tool' ? apply(here.R, unit) : unit;
  const amount = (j.kind === 'cart_step' ? j.step : (rot ? HOLD_LINE_DEG : HOLD_LINE_MM)) * j.dir;
  const end = rot ? { p: here.p.slice(), R: mul(axisAngle(dirW, amount * DEG), here.R) }
                  : { p: [here.p[0] + dirW[0] * amount, here.p[1] + dirW[1] * amount, here.p[2] + dirW[2] * amount], R: here.R };
  const plan = planLine(fk, world.joints, here, end);
  const rotDps = Math.max(LIMIT.cart_rot_dps[0], j.speedMms / 250 * 15);
  const done = Math.abs(amount) * plan.frac;
  return { plan, total: rot ? done / rotDps : done / j.speedMms };
}
function cartRun() {
  const j = world.jog;
  if (!j.active) return;
  const fk = fkFunction();
  if (!fk || !world.moveitReady) { finishJog(false, 'planner unavailable'); return; }
  const { plan, total } = cartPlan(fk);
  if (plan.joints.length < 2) {
    if (j.limitHit) finishJog(true, 'line ended at the reach limit');
    else finishJog(false, `no path: ${plan.reason || 'the line cannot be planned'}`);
    return;
  }
  j.limitHit = plan.frac < 1;
  j.phase = 'moving';
  startPath(plan.joints, timesFor(plan.joints, total), `jog ${j.frame} ${j.dir > 0 ? '+' : '-'}${j.axis}`, (ok, reason) => {
    const cur = world.jog;
    if (!cur.active || cur.session !== j.session) return;
    if (!ok) { finishJog(false, reason); return; }
    if (cur.kind === 'cart_step') { finishJog(true, 'step done'); return; }
    if (cur.limitHit) {
      emitEvent('warn', 'motion', 'jog_limit', `line ended at the reach limit (${plan.reason})`);
      finishJog(true, 'line ended at the reach limit');
      return;
    }
    cur.phase = 'extending';                    // still held at the end of the line: a fresh one from here
    cur.planTimer = setTimeout(cartRun, 0);
  });
  world.motion.owner = 'jog';
}
export function startCartJog(a, client) {
  startGate();
  needPlanner();
  world.jogSeq += 1;
  world.servoOn = true;
  world.jog = { active: true, session: world.jogSeq, kind: a.mode === 'step' ? 'cart_step' : 'cart_hold', axis: a.axis, dir: a.dir,
                frame: a.frame, step: a.step, speedMms: a.speed_mms, phase: 'planning', limitJoint: -1, limitHit: false,
                deadline: now() + LIMIT.jog_timeout_ms, conn: client.conn };
  setCoreState('JOG');
  world.jog.planTimer = setTimeout(cartRun, 30);          // the reply first; planning errors arrive as jog_done
  return world.jog.session;
}
/** jog.keepalive: -> active (true only for a live HELD session: joint jog or Cartesian hold). */
export function keepalive(session) {
  const j = world.jog;
  if (!j.active || j.session !== session || j.kind === 'cart_step' || j.phase === 'stopping') return false;
  if (j.deadline !== undefined) j.deadline = now() + LIMIT.jog_timeout_ms;
  return true;
}

function tickJog(dt, t) {
  const j = world.jog;
  if (!j.active || !j.kind) return;                       // none, or a fixture's jog: not simulated
  const held = j.kind === 'joint' || j.kind === 'cart_hold';
  if (held && j.phase !== 'stopping' && t > j.deadline) {
    emitEvent('warn', 'motion', 'jog_deadman', 'jog stopped: no keepalive for 300 ms');
    if (j.kind === 'joint') { j.phase = 'stopping'; j.endOk = false; j.endText = 'stopped by the deadman (keepalive lost)'; }
    else {
      const text = 'stopped by the deadman (keepalive lost)';
      if (world.motion && world.motion.owner === 'jog') { j.phase = 'stopping'; world.motion.onDone = () => finishJog(false, text); endMotion(text); }
      else killJog(text, false);
    }
  }
  if (j.kind !== 'joint') return;
  const want = j.phase === 'stopping' ? 0 : j.dir * j.speed;
  const dv = JOG_ACCEL_DPS2 * dt;
  j.vel = j.vel < want ? Math.min(want, j.vel + dv) : Math.max(want, j.vel - dv);
  let q = world.joints[j.joint] + j.vel * dt;
  const [lo, hi] = LIMITS_DEG[j.joint];
  if (q <= lo || q >= hi) {
    q = Math.max(lo, Math.min(hi, q));
    j.vel = 0;
    if (j.limitJoint < 0) {
      j.limitJoint = j.joint;
      emitEvent('warn', 'motion', 'jog_limit', `J${j.joint + 1} reached its ${j.dir > 0 ? 'upper' : 'lower'} limit`);
    }
  }
  world.joints[j.joint] = q;
  if (world.motionLog.active && j.vel !== 0) world.motionLog.rows += 1;
  if (j.phase === 'stopping' && j.vel === 0) finishJog(j.endOk !== false, j.endText || 'released');
}

// ---- manual motion jobs (state MOVING) ---------------------------------------------------
function finishJob(ok, text, code = '') {
  const kind = world.job.kind;
  if (!world.job.active) return;
  world.job = { active: false, kind: '', phase: '', text: '' };
  world.jobLast = { ok, result: text };
  world.goal = null;
  if (world.coreState === 'MOVING') setCoreState('IDLE');
  emitEvent(ok || code === 'aborted' ? 'info' : 'error', 'motion', 'job_done', `${kind}: ${text}`, { kind, ok, code, text });
}
function beginJob(kind, text, phase) {
  world.job = { active: true, kind, phase, text };
  setCoreState('MOVING');
}
/** Abort the manual motion in flight (STOP / fault). */
export function killJob(text) {
  if (!world.job.active) return;
  if (world.job.timer) clearTimeout(world.job.timer);
  if (world.motion && world.motion.owner === 'job') { world.motion.onDone = null; abortMotion(text); }
  finishJob(false, text, 'aborted');
}
const jobDone = (ok, reason) => finishJob(ok, ok ? 'done' : reason, ok ? '' : 'aborted');

export function jobMoveJoints(kind, target, speedPct, text) {
  const problem = limitProblem(target);
  if (problem) throw fail('target_limit', problem);
  startGate();
  beginJob(kind, text, 'moving');
  startJointMove(target, speedPct, text, jobDone);
  world.motion.owner = 'job';
}
/** A job that plans first (reply at once, phase `planning`): plan(fk) -> { joints, times, partial? } | throws MockError. */
function jobPlanned(kind, text, plan) {
  startGate();
  needPlanner();
  beginJob(kind, text, 'planning');
  world.servoOn = true;
  world.job.timer = setTimeout(() => {
    if (!world.job.active || world.job.kind !== kind) return;
    world.job.timer = null;
    let p;
    try { p = plan(needPlanner()); } catch (e) { finishJob(false, e.text || String(e), e.code || 'plan_failed'); return; }
    world.job.phase = 'moving';
    const end = (ok, reason) => finishJob(ok, ok ? (p.partial || 'done') : reason, ok ? '' : 'aborted');
    if (p.target) startJointMove(p.target, p.speedPct, text, end);
    else startPath(p.joints, p.times, text, end);
    world.motion.owner = 'job';
  }, 40);
}
export function jobMovePose(a) {
  const target = poseFromApi(a.pos_mm, a.rpy_deg);
  jobPlanned('move.pose', a.linear ? 'linear move to the pose' : 'joint move to the pose', (fk) => {
    if (!a.linear) {
      const r = solveIK(fk, target, world.joints, 200);
      if (!r.ok) throw fail('plan_failed', 'IK failed (code -31) - target unreachable');
      const problem = limitProblem(r.q);
      if (problem) throw fail('plan_failed', `IK solution outside the joint limits: ${problem}`);
      return { target: r.q, speedPct: a.speed_pct };
    }
    const here = poseOf(fk, world.joints);
    const plan = planLine(fk, world.joints, here, target);
    if (plan.frac < 0.999 || plan.joints.length < 2) {
      throw fail('plan_failed', plan.joints.length < 2 && plan.frac >= 0.999 ? 'already at the target'
        : `the line could only be planned to ${Math.round(plan.frac * 100)} % (${plan.reason})`);
    }
    // The core caps the tool speed of this manual line at cart_speed_mms[1] and
    // reports what it runs at (job.tip_speed_mms, job.text - docs/API.md move.pose).
    const mms = LIMIT.cart_speed_mms[1] * a.speed_pct / 100;
    world.job.tip_speed_mms = mms;
    world.job.text = `tool speed up to ${Math.round(mms)} mm/s (limit ${LIMIT.cart_speed_mms[1]} mm/s)`;
    const total = Math.max(plan.distMm / mms, plan.angDeg / Math.max(LIMIT.cart_rot_dps[0], mms / 250 * 15));
    return { joints: plan.joints, times: timesFor(plan.joints, total) };
  });
}
/** The bend arc: orbit about World-Y through `pivot` (mm, world) - or current pose + offset in the tool frame. */
export function planBend(fk, angleDeg, speedDps, pivotOrNull, offsetMm) {
  const here = poseOf(fk, world.joints);
  const off = pivotOrNull ? null : apply(here.R, offsetMm);
  const pivot = pivotOrNull || [here.p[0] + off[0], here.p[1] + off[1], here.p[2] + off[2]];
  const plan = planOrbit(fk, world.joints, here, pivot, angleDeg);
  const done = Math.abs(angleDeg) * plan.frac;
  return { plan, times: timesFor(plan.joints, done / speedDps), doneDeg: done * Math.sign(angleDeg) };
}
export function jobBend(a, pivot) {
  jobPlanned('move.bend', `bend ${a.angle_deg}°`, (fk) => {
    const b = planBend(fk, a.angle_deg, a.speed_dps, pivot, a.offset_mm);
    if (b.plan.joints.length < 2) throw fail('plan_failed', `the bend arc cannot be planned (${b.plan.reason})`);
    return { joints: b.plan.joints, times: b.times,
             partial: b.plan.frac < 0.999 ? `partial arc: ${b.doneDeg.toFixed(1)}° of ${a.angle_deg}° (${b.plan.reason})` : '' };
  });
}

// ---- the simulation step -------------------------------------------------------------------
/** Seed points get the pose the model really has at their joints (once, when the model is there). */
const SEED_POINTS = world.points.map((p) => ({ p, was: JSON.stringify(p) }));
function seedPosesFromModel() {
  const fk = fkFunction();
  if (!fk) return;
  world.fkSeeded = true;
  let touch = null;
  for (const { p, was } of SEED_POINTS) {
    // only the mock's own seed points, and only while nobody (a fixture, a teach) has changed them
    if (!world.points.includes(p) || JSON.stringify(p) !== was) continue;
    const r = fk(p.joints_deg);
    if (p.kind === 'die') { touch = { p, r }; continue; }
    p.pos_mm = r.pos_mm.map((v) => Math.round(v * 100) / 100);
    p.rpy_deg = r.rpy_deg.map((v) => Math.round(v * 1000) / 1000);
  }
  if (touch) {                                           // the die centre: 150 mm ahead of the flange at its touch pose
    const R = rpyToMat(touch.r.rpy_deg);
    const d = apply(R, [0, 0, 150]);
    touch.p.pos_mm = touch.r.pos_mm.map((v, i) => Math.round((v + d[i]) * 100) / 100);
    touch.p.rpy_deg = touch.r.rpy_deg.map((v) => Math.round(v * 1000) / 1000);
  }
  world.pointsRev += 1;
}

export function tickRobot(dt, t) {
  if (!world.fkSeeded) seedPosesFromModel();
  tickJog(dt, t);
  tickMotion(dt);
}
