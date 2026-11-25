// pages/lib/b2_step_model.js - OWNER: UI implementer B2.
// The step model of the program page: which fields each of the 13 step types
// edits (exactly the fields gui/program_ui.py StepEditDialog.get_step writes),
// the seeds of a new step (ProgramPanel._add_logic), the range checks done
// before a step is sent (docs/API.md 5.10 step object) and the joints a step
// previews in the 3D view. Pure functions - no Preact, no store.
import { LAST_REF } from './b2_common.js';

export { LAST_REF };
export const STEP_TYPES = ['MOVEJ', 'MOVEL', 'HOME', 'DELAY', 'COMMENT', 'LABEL', 'JUMP', 'IF', 'SET_OUT', 'WAIT_IN',
                           'BEND', 'CALL', 'SET_VAR'];
export const VAR_OPS = ['=', '+=', '-='];
export const CMP_OPS = ['>', '<', '>=', '<=', '==', '!='];
export const MAX_MS = 86400000;            // delay_ms / timeout_ms: one day
export const NAME_MAX = 200;

/** Defaults of docs/API.md 5.10 (a key the client does not send takes these). */
export const STEP_DEFAULTS = {
  name: '', joints_deg: [0, 0, 0, 0, 0, 0], pos_mm: [0, 0, 0], rpy_deg: [0, 0, 0], speed_pct: 50, delay_ms: 1000,
  target: '', io_index: 0, io_state: true, timeout_ms: 5000, offset_mm: [0, 0, 0], bend_angle_deg: 0, point_ref: '',
  off_pos_mm: [0, 0, 0], off_rot_deg: [0, 0, 0], off_frame: 'world', repeat: 1, var_index: 0, var_op: '=',
  var_value: 0, if_src: 'input', cmp_op: '>',
};

/** The keys the editor of each type reads and writes. Only these are ever
 *  sent by an edit (program.step.update with merge: true), so every other
 *  field of the row - also one this UI version does not know - keeps its
 *  value. IF keeps BOTH condition sources, as the reference does. */
export const EDIT_KEYS = {
  MOVEJ: ['name', 'point_ref', 'joints_deg', 'speed_pct'],
  HOME: ['name', 'joints_deg', 'speed_pct'],
  MOVEL: ['name', 'point_ref', 'pos_mm', 'rpy_deg', 'off_pos_mm', 'off_rot_deg', 'off_frame', 'speed_pct'],
  BEND: ['name', 'point_ref', 'offset_mm', 'bend_angle_deg', 'speed_pct'],
  DELAY: ['name', 'delay_ms'],
  COMMENT: ['name'],
  LABEL: ['name', 'target'],
  JUMP: ['name', 'target'],
  IF: ['name', 'if_src', 'io_index', 'io_state', 'var_index', 'cmp_op', 'var_value', 'target'],
  SET_VAR: ['name', 'var_index', 'var_op', 'var_value'],
  CALL: ['name', 'target', 'repeat'],
  SET_OUT: ['name', 'io_index', 'io_state'],
  WAIT_IN: ['name', 'io_index', 'io_state', 'timeout_ms'],
};

const clone = (v) => (Array.isArray(v) ? v.slice() : v);
const same = (a, b) => (Array.isArray(a) && Array.isArray(b)
  ? a.length === b.length && a.every((v, i) => Object.is(v, b[i])) : Object.is(a, b));
const finite = (v) => typeof v === 'number' && Number.isFinite(v);
const intIn = (v, lo, hi) => Number.isInteger(v) && v >= lo && v <= hi;
const vec = (v, n) => Array.isArray(v) && v.length === n && v.every(finite);

/** A working copy of a step object: every known key present, arrays copied.
 *  Keys this UI does not know stay on the copy untouched. */
export function workingCopy(step) {
  const out = {};
  for (const [k, v] of Object.entries(step || {})) out[k] = clone(v);
  for (const [k, v] of Object.entries(STEP_DEFAULTS)) if (out[k] === undefined || out[k] === null) out[k] = clone(v);
  return out;
}

/** The editable keys of `edited` whose value differs from `original`
 *  ({} = nothing changed). */
export function changedFields(original, edited) {
  const out = {};
  for (const k of EDIT_KEYS[edited.type] || ['name']) {
    const before = original[k] === undefined ? STEP_DEFAULTS[k] : original[k];
    if (!same(before, edited[k])) out[k] = clone(edited[k]);
  }
  return out;
}

/** The step object of a NEW row: type + the keys its editor owns. */
export function newStepPayload(edited) {
  const out = { type: edited.type };
  for (const k of EDIT_KEYS[edited.type] || ['name']) out[k] = clone(edited[k]);
  return out;
}

/** Two rows hold the same step (the read-only `summary` is not compared). */
export function sameStep(a, b) {
  if (!a || !b) return false;
  const strip = (s) => { const o = { ...s }; delete o.summary; return o; };
  const ka = Object.keys(strip(a)).sort();
  const kb = Object.keys(strip(b)).sort();
  if (ka.length !== kb.length || ka.some((k, i) => k !== kb[i])) return false;
  return ka.every((k) => JSON.stringify(a[k]) === JSON.stringify(b[k]));
}

const pad3 = (n) => String(n).padStart(3, '0');
const round = (v, d) => { const f = 10 ** d; return Math.round(v * f) / f; };

/** The kinds the "Add" menu offers: the 13 step types, MOVEL twice (the old
 *  GUI's "offsetP" = from a global point or a typed pose, and "offset" =
 *  from the last point). */
export const ADD_KINDS = ['MOVEJ', 'MOVEL', 'MOVEL_LAST', 'HOME', 'BEND', 'DELAY', 'COMMENT', 'LABEL', 'JUMP', 'IF',
                          'SET_OUT', 'WAIT_IN', 'CALL', 'SET_VAR'];

/** Seed of a new step, as ProgramPanel._add_logic: `n` = the row number it
 *  gets when appended (steps + 1), `speedPct` = the action bar's speed.
 *  `joints` (deg[6] | null) and `tcp` ({valid, pos_mm, rpy_deg} | null) are
 *  the live pose: a hand-added MOVEJ / MOVEL starts from where the robot is. */
export function seedStep(kind, { n, speedPct, joints, tcp }) {
  const base = (type, name, more) => workingCopy({ type, name, ...more });
  const speed = intIn(speedPct, 1, 100) ? speedPct : STEP_DEFAULTS.speed_pct;
  const pose = tcp && tcp.valid && vec(tcp.pos_mm, 3) && vec(tcp.rpy_deg, 3)
    ? { pos_mm: tcp.pos_mm.map((v) => round(v, 1)), rpy_deg: tcp.rpy_deg.map((v) => round(v, 2)) } : {};
  switch (kind) {
    case 'MOVEJ': return base('MOVEJ', `P${pad3(n)}`, {
      joints_deg: vec(joints, 6) ? joints.map((v) => round(v, 2)) : [0, 0, 0, 0, 0, 0], speed_pct: speed });
    case 'MOVEL': return base('MOVEL', `OP${pad3(n)}`, { ...pose, point_ref: '', speed_pct: speed });
    case 'MOVEL_LAST': return base('MOVEL', `OF${pad3(n)}`, { ...pose, point_ref: LAST_REF, speed_pct: speed });
    case 'HOME': return base('HOME', `HOME${n}`, { speed_pct: speed });
    case 'BEND': return base('BEND', `B${pad3(n)}`, { speed_pct: speed });
    case 'DELAY': return base('DELAY', `D${pad3(n)}`);
    case 'COMMENT': return base('COMMENT', 'comment');
    case 'LABEL': return base('LABEL', `LBL${n}`, { target: `L${n}` });
    case 'JUMP': return base('JUMP', `JMP${n}`);
    case 'IF': return base('IF', `IF${n}`);
    case 'SET_OUT': return base('SET_OUT', `OUT${n}`);
    case 'WAIT_IN': return base('WAIT_IN', `WAIT${n}`);
    case 'CALL': return base('CALL', `CALL${n}`);
    case 'SET_VAR': return base('SET_VAR', `SET${n}`, { var_op: '+=', var_value: 1 });
    default: return null;
  }
}

/** Joint limits for the keypad: the exact limits rounded INWARD to two
 *  decimals (the server checks the exact ones, so a value the keypad accepts
 *  is never refused for its range). -> [[lo, hi] x 6] */
export function keypadJointLimits(limitsDeg) {
  return [0, 1, 2, 3, 4, 5].map((i) => {
    const l = Array.isArray(limitsDeg) && Array.isArray(limitsDeg[i]) ? limitsDeg[i] : [-360, 360];
    return [Math.ceil(l[0] * 100 - 1e-9) / 100, Math.floor(l[1] * 100 + 1e-9) / 100];
  });
}

/** Check a step before it is sent.
 *  env: { t, limitsDeg, speedRange, labels (names of the OTHER label rows),
 *         points [{name, kind}], programs [names] | null, openName, ioCount, varCount, varRange }
 *  -> { errors: [text], warnings: [text] }. An error blocks OK; a warning is
 *  what the old GUI only found at run time (a label, point or program that
 *  does not exist). */
export function checkStep(step, env) {
  const t = env.t;
  const errors = [];
  const warnings = [];
  const type = step.type;
  const speed = env.speedRange || [1, 100];
  const ioMax = (env.ioCount || 16) - 1;
  const varMax = (env.varCount || 16) - 1;
  const varRange = env.varRange || [-32768, 32767];
  const points = env.points || [];
  const point = (name) => points.find((p) => p.name === name);

  if (typeof step.name !== 'string') errors.push(t('page.program.err_name'));
  if (['MOVEJ', 'MOVEL', 'HOME', 'BEND'].includes(type) && !intIn(step.speed_pct, speed[0], speed[1])) {
    errors.push(t('page.program.err_speed', { min: speed[0], max: speed[1] }));
  }
  if (type === 'MOVEJ' || type === 'HOME') {
    if (!vec(step.joints_deg, 6)) errors.push(t('page.program.err_joints'));
    else if (type === 'HOME' || !step.point_ref) {
      const lim = env.limitsDeg || [];
      step.joints_deg.forEach((v, i) => {
        if (lim[i] && (v < lim[i][0] || v > lim[i][1])) {
          errors.push(t('page.program.err_joint_limit', { joint: `J${i + 1}`, value: v.toFixed(2),
                                                          min: lim[i][0].toFixed(2), max: lim[i][1].toFixed(2) }));
        }
      });
    }
  }
  if (type === 'MOVEL') {
    if (!vec(step.pos_mm, 3) || !vec(step.rpy_deg, 3)) errors.push(t('page.program.err_pose'));
    if (!vec(step.off_pos_mm, 3) || !vec(step.off_rot_deg, 3)) errors.push(t('page.program.err_offset'));
    if (step.off_frame !== 'world' && step.off_frame !== 'tool') errors.push(t('page.program.err_frame'));
    if (step.point_ref === LAST_REF && vec(step.off_pos_mm, 3) && vec(step.off_rot_deg, 3)
        && !step.off_pos_mm.some(Boolean) && !step.off_rot_deg.some(Boolean)) {
      warnings.push(t('page.program.warn_last_no_offset'));
    }
  }
  if (type === 'MOVEJ' || type === 'MOVEL') {
    if (typeof step.point_ref !== 'string') errors.push(t('page.program.err_point_ref'));
    else if (step.point_ref && (step.point_ref !== LAST_REF || type === 'MOVEJ') && !point(step.point_ref)) {
      warnings.push(t('page.program.warn_point_missing', { name: step.point_ref }));   // "<last point>" is MOVEL only
    }
  }
  if (type === 'BEND') {
    if (!vec(step.offset_mm, 3)) errors.push(t('page.program.err_bend_offset'));
    if (!finite(step.bend_angle_deg) || Math.abs(step.bend_angle_deg) > 360) errors.push(t('page.program.err_bend_angle'));
    else if (step.bend_angle_deg === 0) warnings.push(t('page.program.warn_bend_zero'));
    if (typeof step.point_ref !== 'string') errors.push(t('page.program.err_point_ref'));
    else if (step.point_ref) {
      const p = point(step.point_ref);
      if (!p) warnings.push(t('page.program.warn_point_missing', { name: step.point_ref }));
      else if (p.kind !== 'die') warnings.push(t('page.program.warn_not_die', { name: step.point_ref }));
    }
  }
  if (type === 'DELAY' && !intIn(step.delay_ms, 0, MAX_MS)) errors.push(t('page.program.err_ms', { max: MAX_MS }));
  if (type === 'WAIT_IN' && !intIn(step.timeout_ms, 0, MAX_MS)) errors.push(t('page.program.err_ms', { max: MAX_MS }));
  if ((type === 'SET_OUT' || type === 'WAIT_IN' || type === 'IF') && !intIn(step.io_index, 0, ioMax)) {
    errors.push(t('page.program.err_io', { max: ioMax }));
  }
  if ((type === 'SET_OUT' || type === 'WAIT_IN' || type === 'IF') && typeof step.io_state !== 'boolean') {
    errors.push(t('page.program.err_io_state'));
  }
  if (type === 'IF' || type === 'SET_VAR') {
    if (!intIn(step.var_index, 0, varMax)) errors.push(t('page.program.err_var', { max: varMax }));
    if (!intIn(step.var_value, varRange[0], varRange[1])) {
      errors.push(t('page.program.err_var_value', { min: varRange[0], max: varRange[1] }));
    }
  }
  if (type === 'SET_VAR' && !VAR_OPS.includes(step.var_op)) errors.push(t('page.program.err_var_op'));
  if (type === 'IF') {
    if (step.if_src !== 'input' && step.if_src !== 'var') errors.push(t('page.program.err_if_src'));
    if (!CMP_OPS.includes(step.cmp_op)) errors.push(t('page.program.err_cmp_op'));
  }
  if (type === 'LABEL' || type === 'JUMP' || type === 'IF' || type === 'CALL') {
    if (typeof step.target !== 'string') errors.push(t('page.program.err_target'));
  }
  if (type === 'LABEL' && typeof step.target === 'string') {
    if (!step.target) warnings.push(t('page.program.warn_label_empty'));
    else if ((env.labels || []).includes(step.target)) warnings.push(t('page.program.warn_label_dup', { name: step.target }));
  }
  if ((type === 'JUMP' || type === 'IF') && typeof step.target === 'string') {
    if (!step.target) warnings.push(t('page.program.warn_target_empty'));
    else if (!(env.labels || []).includes(step.target)) warnings.push(t('page.program.warn_target_missing', { name: step.target }));
  }
  if (type === 'CALL') {
    if (!intIn(step.repeat, 1, 9999)) errors.push(t('page.program.err_repeat'));
    if (typeof step.target === 'string') {
      if (!step.target) warnings.push(t('page.program.warn_call_empty'));
      else if (env.openName && step.target === env.openName) warnings.push(t('page.program.warn_call_self', { name: step.target }));
      else if (Array.isArray(env.programs) && !env.programs.includes(step.target)) {
        warnings.push(t('page.program.warn_call_missing', { name: step.target }));
      }
    }
  }
  return { errors, warnings };
}

/** What is wrong with a ROW of the table, judged without the editor: a
 *  reference to a label / point / program that does not exist. -> text or ''. */
export function rowProblem(step, env) {
  const t = env.t;
  const points = env.points || [];
  if ((step.type === 'JUMP' || step.type === 'IF') && !(env.labels || []).includes(step.target)) {
    return step.target ? t('page.program.warn_target_missing', { name: step.target }) : t('page.program.warn_target_empty');
  }
  if ((step.type === 'MOVEJ' || step.type === 'MOVEL' || step.type === 'BEND') && step.point_ref
      && step.point_ref !== LAST_REF && !points.some((p) => p.name === step.point_ref)) {
    return t('page.program.warn_point_missing', { name: step.point_ref });
  }
  if (step.type === 'CALL') {
    if (!step.target) return t('page.program.warn_call_empty');
    if (env.openName && step.target === env.openName) return t('page.program.warn_call_self', { name: step.target });
    if (Array.isArray(env.programs) && !env.programs.includes(step.target)) {
      return t('page.program.warn_call_missing', { name: step.target });
    }
  }
  return '';
}

/** The "Spd" column of the old table. */
export function speedText(step) {
  if (step.type === 'DELAY') return `${step.delay_ms} ms`;
  if (['MOVEJ', 'MOVEL', 'HOME', 'BEND'].includes(step.type)) return `${step.speed_pct} %`;
  return '—';
}

/** The joints (deg[6]) a step shows as the preview robot, or null when the
 *  UI cannot know where the step ends without planning:
 *    MOVEJ / HOME  its joints, or those of the bound global point;
 *    MOVEL         the joints of the bound point when there is no offset;
 *                  its own taught joints when they really belong to its pose
 *                  (checked with the viewer's FK where the model is loaded -
 *                  a MOVEL typed in by hand has no joints);
 *    everything else, "<last point>", an offset pose: null. */
export function previewJoints(step, points, fk) {
  if (!step) return null;
  const pt = step.point_ref && step.point_ref !== LAST_REF ? (points || []).find((p) => p.name === step.point_ref) : null;
  if (step.type === 'HOME') return vec(step.joints_deg, 6) ? step.joints_deg : null;
  if (step.type === 'MOVEJ') {
    if (step.point_ref) return pt && vec(pt.joints_deg, 6) ? pt.joints_deg : null;
    return vec(step.joints_deg, 6) ? step.joints_deg : null;
  }
  if (step.type === 'MOVEL') {
    const offset = (vec(step.off_pos_mm, 3) && step.off_pos_mm.some(Boolean))
      || (vec(step.off_rot_deg, 3) && step.off_rot_deg.some(Boolean));
    if (offset || step.point_ref === LAST_REF) return null;
    if (step.point_ref) return pt && pt.kind !== 'die' && vec(pt.joints_deg, 6) ? pt.joints_deg : null;
    if (!vec(step.joints_deg, 6) || !vec(step.pos_mm, 3)) return null;
    let tip = null;
    try { tip = typeof fk === 'function' ? fk(step.joints_deg) : null; } catch (e) { tip = null; }
    if (tip && vec(tip.pos_mm, 3)) {
      const d = Math.hypot(tip.pos_mm[0] - step.pos_mm[0], tip.pos_mm[1] - step.pos_mm[1], tip.pos_mm[2] - step.pos_mm[2]);
      return d <= 2.0 ? step.joints_deg : null;            // mm: taught joints and pose agree
    }
    return step.joints_deg.some(Boolean) ? step.joints_deg : null;   // no model: all zeros = never taught
  }
  return null;
}
