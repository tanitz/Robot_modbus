// mock/mock_seq.js - OWNER: UI implementer A.
// The program sequencer of the mock backend (docs/API.md 5.11, state frame
// `program.*`): runs the open program with all 13 step types, CALL into the
// mock's stored programs (repeat, depth 5, recursion refused before anything
// moves), loop N / infinite, run-to-step, pause / resume (a move in flight
// is frozen "in the PLC": pause.hardware; DELAY / WAIT_IN deadlines shift by
// the pause time) and STOP. Messages follow the reference sequencer
// (gui/program_ui.py) where the UI shows them.
import { world, fail, emitEvent, setCoreState, cloneStep, LAST_REF, LIMIT } from './mock_world.js';
import { limitProblem } from './mock_args.js';
import {
  startGate, startJointMove, startPath, abortMotion, pauseMotion, resumeMotion, motionAtRest, needPlanner, poseOf,
  planLine, planBend, timesFor, rpyToMat,
} from './mock_motion.js';

const INSTANT_PER_TICK = 8;        // steps without a wait handled in one simulation step (a JUMP loop cannot hang the page)
const AUTO_INPUT_MS = 1500;        // the simulated peripheral answers a WAIT_IN after this long (world.autoInputs)
const AUTO_INPUT_HOLD_MS = 700;    // ... and takes its signal back after this long
const MOTION_STATE = { MOVEJ: 'movej', HOME: 'movej', MOVEL: 'movel', BEND: 'bend' };
const CMP = {
  '>': (a, b) => a > b, '<': (a, b) => a < b, '>=': (a, b) => a >= b, '<=': (a, b) => a <= b, '==': (a, b) => a === b, '!=': (a, b) => a !== b,
};
const mulR = (a, b) => [
  a[0] * b[0] + a[1] * b[3] + a[2] * b[6], a[0] * b[1] + a[1] * b[4] + a[2] * b[7], a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
  a[3] * b[0] + a[4] * b[3] + a[5] * b[6], a[3] * b[1] + a[4] * b[4] + a[5] * b[7], a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
  a[6] * b[0] + a[7] * b[3] + a[8] * b[6], a[6] * b[1] + a[7] * b[4] + a[8] * b[7], a[6] * b[2] + a[7] * b[5] + a[8] * b[8]];
const applyR = (a, v) => [a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2], a[6] * v[0] + a[7] * v[1] + a[8] * v[2]];

const labelsOf = (steps) => {
  const map = new Map();
  steps.forEach((s, i) => { if (s.type === 'LABEL') { const key = s.target || s.name; if (key && !map.has(key)) map.set(key, i); } });
  return map;
};
const point = (name) => world.points.find((p) => p.name === name) || null;

/** Load and validate the whole CALL tree before anything moves. -> Map name -> steps. Throws program_error. */
function loadCallTree(steps, path, cache) {
  for (const s of steps) {
    if (s.type !== 'CALL') continue;
    const name = String(s.target || '').trim();
    if (!name) throw fail('program_error', `CALL '${s.name}': no program name`);
    if (path.includes(name)) throw fail('program_error', `CALL '${name}': recursive call (${[...path, name].join(' → ')})`);
    if (path.length > LIMIT.call_max_depth) throw fail('program_error', `CALL '${name}': nested deeper than ${LIMIT.call_max_depth} levels`);
    const sub = world.programs[name];
    if (!sub) throw fail('program_error', `CALL '${name}': cannot load (${name}.json: not found)`);
    if (!sub.length) throw fail('program_error', `CALL '${name}': cannot load (${name}.json: the program is empty)`);
    if (!cache.has(name)) cache.set(name, sub.map(cloneStep));
    loadCallTree(sub, [...path, name], cache);
  }
  return cache;
}

function frameOf(program, steps, pass, repeat) {
  return { program, steps, index: 0, pass, repeat, labels: labelsOf(steps) };
}

/** program.run / program.run_to. Throws the start refusals of docs/API.md 5.11. */
export function startRun({ single = false, index = 0 } = {}) {
  const steps = world.program.steps.map(cloneStep);
  if (!steps.length) throw fail('program_error', 'the program is empty');
  if (single && (index < 0 || index >= steps.length)) throw fail('bad_args', `'index' must be 0..${steps.length - 1}`);
  const subs = loadCallTree(steps, [world.program.name || '(unsaved)'], new Map());
  startGate();
  world.servoOn = true;
  world.loop.iter = 0;
  const run = {
    single, target: index, subs, frames: [frameOf(world.program.name, steps, 0, 0)], state: 'next', until: 0, waitStep: null,
    result: null, paused: false, pause: { requested: false, phase: '', hardware: false, note: '' }, elapsed: 0,
    text: '', stepType: '', stepName: '', autoAt: 0,
  };
  if (single) run.frames[0].index = index;
  world.run = run;
  setCoreState('RUNNING');
  emitEvent('info', 'seq', 'program_start', single ? `run step ${index + 1}` : `run ${world.program.name || '(unsaved)'}`);
}

function finish(ok, text, code = '') {
  const run = world.run;
  if (!run) return;
  world.run = null;
  world.runLast = { ok, result: text };
  world.goal = null;
  world.pauseLatched = false;
  world.pauseReady = false;
  if (world.coreState === 'RUNNING' || world.coreState === 'PAUSED') setCoreState('IDLE');
  emitEvent(ok || code === 'aborted' ? 'info' : 'error', 'seq', 'program_finish', text, { ok, code: ok ? '' : code || 'program_error', text });
}
/** STOP / fault: the run ends with `text` ("stopped"). */
export function killRun(text = 'stopped') {
  const run = world.run;
  if (!run) return;
  if (world.motion && world.motion.owner === 'run') { world.motion.onDone = null; abortMotion(text); }
  finish(false, text, 'aborted');
}

export function pauseRun() {
  const run = world.run;
  if (!run || run.paused) return;
  run.paused = true;
  const moving = !!(world.motion && world.motion.owner === 'run');
  run.pause = { requested: true, phase: moving ? 'pausing' : 'paused', hardware: moving, note: '' };
  if (moving) { pauseMotion(); world.pauseLatched = true; world.pauseReady = false; }
  setCoreState('PAUSED');
  emitEvent('info', 'seq', moving ? 'pause' : 'pause_local', moving ? 'paused (move frozen in the PLC)' : 'paused between steps');
}
export function resumeRun() {
  const run = world.run;
  if (!run || !run.paused) return;
  if (run.pause.hardware && !motionAtRest()) {
    run.pause.note = 'restart not ready - press Resume again';
    emitEvent('warn', 'seq', 'resume_not_ready', run.pause.note);
    return;
  }
  run.paused = false;
  if (run.pause.hardware) { resumeMotion(); world.pauseLatched = false; world.pauseReady = false; }
  run.pause = { requested: false, phase: '', hardware: false, note: '' };
  setCoreState('RUNNING');
  emitEvent('info', 'seq', 'resume', 'resumed');
}

const top = (run) => run.frames[run.frames.length - 1];
const rowLabel = (frame) => {
  const i = Math.min(frame.index, frame.steps.length - 1);
  return `${i + 1}:${frame.steps[i] ? frame.steps[i].name : ''}`;
};

function advance(run) {
  top(run).index += 1;
  run.state = 'next';
}
function jumpTo(run, step, what) {
  const f = top(run);
  if (!f.labels.has(step.target)) { finish(false, `${what}: label '${step.target}' not found`); return; }
  f.index = f.labels.get(step.target);
  run.state = 'next';
}
function motion(run, step, start) {
  run.state = MOTION_STATE[step.type];
  run.result = null;
  try {
    start((ok, reason) => { if (world.run === run) run.result = { ok, reason }; });
    world.motion.owner = 'run';
  } catch (e) {
    finish(false, `${step.type} ${step.name}: ${e.text || e}`, e.code || 'motion_failed');
  }
}
/** Target pose of a MOVEL step: base (current pose / a point / the step's own) plus the offset. */
function movelTarget(fk, s) {
  let base;
  if (s.point_ref === LAST_REF) base = poseOf(fk, world.joints);
  else if (s.point_ref) {
    const p = point(s.point_ref);
    if (!p) return null;
    base = { p: p.pos_mm.slice(), R: rpyToMat(p.rpy_deg) };
  } else base = { p: s.pos_mm.slice(), R: rpyToMat(s.rpy_deg) };
  const off = rpyToMat(s.off_rot_deg);
  if (s.off_frame === 'tool') {
    const d = applyR(base.R, s.off_pos_mm);
    return { p: [base.p[0] + d[0], base.p[1] + d[1], base.p[2] + d[2]], R: mulR(base.R, off) };
  }
  return { p: [base.p[0] + s.off_pos_mm[0], base.p[1] + s.off_pos_mm[1], base.p[2] + s.off_pos_mm[2]], R: mulR(off, base.R) };
}

function dispatch(run, t) {
  const f = top(run);
  const s = f.steps[f.index];
  const row = f.index + 1;
  run.stepType = s.type;
  run.stepName = s.name;
  const say = (text) => { run.text = `${row}: ${text}`; };
  const announce = () => emitEvent('info', 'seq', 'step_dispatch', `${s.type} ${s.name}`);
  switch (s.type) {
    case 'MOVEJ': case 'HOME': {
      let target = s.joints_deg;
      if (s.type === 'MOVEJ' && s.point_ref === LAST_REF) target = world.joints.slice();
      else if (s.type === 'MOVEJ' && s.point_ref) {
        const p = point(s.point_ref);
        if (!p) { finish(false, `MOVEJ: point '${s.point_ref}' not in the registry`); return; }
        target = p.joints_deg;
      }
      const problem = limitProblem(target);
      if (problem) { finish(false, `${s.type} ${s.name}: ${problem}`, 'target_limit'); return; }
      say(`${s.type} ${s.name}`);
      announce();
      motion(run, s, (cb) => startJointMove(target, s.speed_pct, `${row}:${s.name}`, cb));
      return;
    }
    case 'MOVEL': {
      let fk;
      try { fk = needPlanner(); } catch (e) { finish(false, `MOVEL ${s.name}: ${e.text}`, e.code); return; }
      const target = movelTarget(fk, s);
      if (!target) { finish(false, `MOVEL: point '${s.point_ref}' not in the registry`); return; }
      const plan = planLine(fk, world.joints, poseOf(fk, world.joints), target);
      if (plan.frac < 0.999 || plan.joints.length < 2) {
        emitEvent('warn', 'seq', 'movel_plan_fail', `MOVEL ${s.name}: plan failed (${plan.reason})`);
        finish(false, `MOVEL failed: no path (${Math.round(plan.frac * 100)} % of the line: ${plan.reason})`, 'plan_failed');
        return;
      }
      const mms = LIMIT.cart_speed_mms[1] * s.speed_pct / 100;
      const total = Math.max(plan.distMm / mms, plan.angDeg / Math.max(LIMIT.cart_rot_dps[0], mms / 250 * 15));
      say(`MOVEL ${s.name}`);
      announce();
      motion(run, s, (cb) => startPath(plan.joints, timesFor(plan.joints, total), `${row}:${s.name}`, cb));
      return;
    }
    case 'BEND': {
      if (!s.bend_angle_deg) { advance(run); return; }
      let fk;
      try { fk = needPlanner(); } catch (e) { finish(false, `BEND ${s.name}: ${e.text}`, e.code); return; }
      let pivot = null;
      if (s.point_ref) {
        const p = point(s.point_ref);
        if (!p) { finish(false, `BEND: die point '${s.point_ref}' not in the registry`); return; }
        if (p.kind !== 'die') { finish(false, `BEND: '${s.point_ref}' is not a die-centre point (teach it with Points → Die centre…)`); return; }
        pivot = p.pos_mm.slice();
      }
      const b = planBend(fk, s.bend_angle_deg, Math.max(LIMIT.bend_speed_dps[0], LIMIT.bend_speed_dps[1] * s.speed_pct / 100), pivot, s.offset_mm);
      if (b.plan.frac < 0.999 || b.plan.joints.length < 2) {
        finish(false, `BEND failed: bend arc incomplete - reach/collision limit (${b.plan.reason})`, 'plan_failed');
        return;
      }
      say(`BEND ${s.name}`);
      announce();
      motion(run, s, (cb) => startPath(b.plan.joints, b.times, `${row}:${s.name}`, cb));
      return;
    }
    case 'DELAY':
      run.until = t + s.delay_ms;
      run.state = 'delay';
      say(`DELAY ${s.delay_ms} ms`);
      announce();
      return;
    case 'WAIT_IN':
      run.until = t + s.timeout_ms;
      run.autoAt = t + AUTO_INPUT_MS;
      run.waitStep = s;
      run.state = 'wait_in';
      say(`WAIT X${s.io_index}=${s.io_state ? 'ON' : 'OFF'}`);
      announce();
      return;
    case 'JUMP':
      jumpTo(run, s, 'JUMP');
      return;
    case 'IF': {
      let hit;
      if (s.if_src === 'var') {
        const cur = world.vars[s.var_index];
        hit = (CMP[s.cmp_op] || CMP['>'])(cur, s.var_value);
        say(`IF D${s.var_index}(${cur}) ${s.cmp_op} ${s.var_value} → ${hit ? 'jump' : 'next'}`);
      } else {
        hit = !!(world.x & (1 << s.io_index)) === s.io_state;
        say(`IF X${s.io_index}=${s.io_state ? 'ON' : 'OFF'} → ${hit ? 'jump' : 'next'}`);
      }
      if (hit) jumpTo(run, s, 'IF'); else advance(run);
      return;
    }
    case 'SET_VAR': {
      const cur = world.vars[s.var_index];
      const raw = s.var_op === '+=' ? cur + s.var_value : s.var_op === '-=' ? cur - s.var_value : s.var_value;
      const next = Math.max(LIMIT.var_range[0], Math.min(LIMIT.var_range[1], raw));
      world.vars[s.var_index] = next;
      emitEvent('info', 'seq', 'set_var', `D${s.var_index} ${s.var_op} ${s.var_value} → ${next}`);
      say(`D${s.var_index} = ${next}`);
      advance(run);
      return;
    }
    case 'SET_OUT':
      world.y = s.io_state ? (world.y | (1 << s.io_index)) : (world.y & ~(1 << s.io_index));
      say(`SET Y${s.io_index} = ${s.io_state ? 'ON' : 'OFF'}`);
      advance(run);
      return;
    case 'CALL': {
      const name = String(s.target || '').trim();
      const sub = run.subs.get(name);
      if (!sub) { finish(false, `CALL: program '${name}' not loaded`); return; }
      if (run.frames.length > LIMIT.call_max_depth) { finish(false, `CALL: nested deeper than ${LIMIT.call_max_depth} levels`); return; }
      run.frames.push(frameOf(name, sub, 1, s.repeat));
      run.state = 'next';
      emitEvent('info', 'seq', 'call_enter', `${s.name} → ${name} ×${s.repeat} (${sub.length} steps)`);
      run.text = `CALL ${name}${s.repeat > 1 ? ` 1/${s.repeat}...` : '...'}`;
      return;
    }
    default:                         // COMMENT, LABEL
      advance(run);
  }
}

/** One step of the frame bookkeeping in state `next`. -> false when the run ended. */
function next(run, t) {
  const f = top(run);
  if (run.frames.length === 1) {
    if (run.single && f.index !== run.target) { finish(true, 'done'); return false; }
    if (f.index >= f.steps.length) {
      const loop = world.loop;
      if (!loop.enabled) { finish(true, 'done'); return false; }
      loop.iter += 1;
      if (loop.count > 0 && loop.iter >= loop.count) { finish(true, 'done'); return false; }
      f.index = 0;
      run.text = `Loop ${loop.iter + 1}...`;
      emitEvent('info', 'seq', 'loop_restart', `loop ${loop.iter + 1}${loop.count ? ` of ${loop.count}` : ''}`);
      return true;
    }
  } else if (f.index >= f.steps.length) {
    if (f.pass < f.repeat) {                     // the sub-program again
      f.pass += 1;
      f.index = 0;
      run.text = `CALL ${f.program} ${f.pass}/${f.repeat}...`;
      return true;
    }
    run.frames.pop();
    emitEvent('info', 'seq', 'call_return', `${f.program} → ${top(run).program || '(unsaved)'}`);
    top(run).index += 1;
    return true;
  }
  dispatch(run, t);
  return world.run === run;
}

export function tickRun(dt, t) {
  // the simulated peripheral takes its answer back
  if (world.autoRestore && t >= world.autoRestore.at) {
    const r = world.autoRestore;
    world.autoRestore = null;
    world.x = r.level ? (world.x | (1 << r.index)) : (world.x & ~(1 << r.index));
  }
  const run = world.run;
  if (!run) return;
  run.elapsed += dt;
  if (run.paused) {
    run.until += dt * 1000;                      // DELAY / WAIT_IN deadlines shift by the pause time
    run.autoAt += dt * 1000;
    if (run.pause.hardware && run.pause.phase === 'pausing' && motionAtRest()) { run.pause.phase = 'paused'; world.pauseReady = true; }
    return;
  }
  if (run.state === 'delay') {
    if (t >= run.until) advance(run);
  } else if (run.state === 'wait_in') {
    const s = run.waitStep;
    const level = !!(world.x & (1 << s.io_index));
    if (level === s.io_state) advance(run);
    else if (t >= run.until) { finish(false, `WAIT_IN: timeout waiting on X${s.io_index}`, 'timeout'); return; }
    else if (world.autoInputs && t >= run.autoAt) {
      world.autoRestore = { index: s.io_index, level, at: t + AUTO_INPUT_HOLD_MS };
      world.x = s.io_state ? (world.x | (1 << s.io_index)) : (world.x & ~(1 << s.io_index));
    }
  } else if (run.state !== 'next') {             // a motion in flight
    const r = run.result;
    if (!r) return;
    run.result = null;
    if (r.ok) advance(run);
    else { finish(false, `${run.stepType} failed: ${r.reason}`, 'motion_failed'); return; }
  }
  for (let n = 0; n < INSTANT_PER_TICK && world.run === run && run.state === 'next'; n += 1) {
    if (!next(run, t)) return;
  }
}

const IDLE_PROGRAM = {
  running: false, single: false, state: 'idle', index: -1, label: '', step_type: '', step_name: '', depth: 0, frame: '',
  call_pass: 0, call_repeat: 0, stack: [], retry: { ct: 0, plan: 0 }, text: '',
  pause: { requested: false, phase: '', hardware: false, note: '' }, elapsed_s: 0,
};
/** The sequencer's part of `program` in the state frame. */
export function programState() {
  const run = world.run;
  if (!run) {
    // a fixture forced RUNNING / PAUSED without a run: show it as running, nothing more is known
    const forced = world.coreState === 'RUNNING' || world.coreState === 'PAUSED';
    return { ...IDLE_PROGRAM, running: forced, stack: [], retry: { ct: 0, plan: 0 }, pause: { ...IDLE_PROGRAM.pause } };
  }
  const f = top(run);
  const main = run.frames[0];
  return {
    running: true, single: run.single, state: run.state,
    index: Math.max(0, Math.min(main.index, main.steps.length - 1)),
    label: run.frames.map(rowLabel).join(' > '),
    step_type: run.stepType, step_name: run.stepName,
    depth: run.frames.length - 1, frame: f.program,
    call_pass: run.frames.length > 1 ? f.pass : 0, call_repeat: run.frames.length > 1 ? f.repeat : 0,
    stack: run.frames.map((fr) => ({ program: fr.program, index: Math.max(0, Math.min(fr.index, fr.steps.length - 1)), pass: fr.pass, repeat: fr.repeat })),
    retry: { ct: 0, plan: 0 }, text: run.text,
    pause: { ...run.pause },
    elapsed_s: Math.round(run.elapsed * 10) / 10,
  };
}
