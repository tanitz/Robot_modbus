// pages/lib/b2_step_editor.js - OWNER: UI implementer B2.
// The step editor of the program page: an in-page dialog (ctx.dialog.open)
// that offers, for each of the 13 step types, exactly the fields of
// gui/program_ui.py StepEditDialog:
//   MOVEJ    global point (or raw joints J1..J6 inside the joint limits), speed
//   HOME     joints, speed
//   MOVEL    global point / "<last point>" / raw pose, offset X Y Z Rx Ry Rz in the
//            World or Tool frame, speed
//   BEND     die point (or tool-frame offset link6 -> die), bend angle, speed
//   DELAY    duration            COMMENT  the text (= name)
//   LABEL    label name          JUMP     label to go to
//   IF       condition on an X input or on a variable (operator, value), label
//   SET_VAR  variable, = / += / -=, value
//   CALL     saved program, repeat count
//   SET_OUT  Y output, level     WAIT_IN  X input, level, time-out
// A bound global point drives the target: its values are shown and the raw
// fields are locked (edit the point itself to move it). The dialog resolves
// with { step } (the edited working copy) or undefined when cancelled; the
// page turns that into program.step.add / program.step.update.
import { html, useEffect, useState } from '../../lib.js';
import { canSend } from '../../store.js';
import { send, useViewerPreview } from './b2_common.js';
import { workingCopy, checkStep, keypadJointLimits, previewJoints, LAST_REF, VAR_OPS, CMP_OPS, MAX_MS,
         NAME_MAX } from './b2_step_model.js';

const sameVec = (a, b) => Array.isArray(a) && Array.isArray(b) && a.length === b.length && a.every((v, i) => v === b[i]);
const isVec = (v, n) => Array.isArray(v) && v.length === n && v.every((x) => typeof x === 'number' && Number.isFinite(x));

/** The reference's _sync_target: a step bound to an existing global point
 *  shows (and stores) that point's joints / pose. */
function withBoundPoint(w, points) {
  if (!w.point_ref || w.point_ref === LAST_REF) return w;
  const pt = points.find((p) => p.name === w.point_ref);
  if (!pt) return w;
  if (w.type === 'MOVEJ' && isVec(pt.joints_deg, 6) && !sameVec(w.joints_deg, pt.joints_deg)) {
    return { ...w, joints_deg: pt.joints_deg.slice() };
  }
  if (w.type === 'MOVEL' && isVec(pt.pos_mm, 3) && isVec(pt.rpy_deg, 3)
      && (!sameVec(w.pos_mm, pt.pos_mm) || !sameVec(w.rpy_deg, pt.rpy_deg))) {
    return { ...w, pos_mm: pt.pos_mm.slice(), rpy_deg: pt.rpy_deg.slice() };
  }
  return w;
}

/** StepEditor({ ctx, step, isNew, rowNumber, labels, openName, close })
 *  step      the row as program.get returned it, or the seed of a new step
 *  labels    label names of the OTHER rows of the open program
 *  openName  name of the open program ('' = unsaved): a CALL to it would recurse */
export function StepEditor({ ctx, step, isNew = false, rowNumber = 0, labels = [], openName = '', close }) {
  const { Button, TextField, NumberField, Select, Toggle } = ctx.ui;
  const t = ctx.t;
  const type = step.type;
  const points = ctx.useStore((s) => s.points.points);
  const robot = ctx.useStore((s) => (s.hello ? s.hello.robot : null));
  const limits = ctx.useStore((s) => (s.hello ? s.hello.limits : null));
  const can = ctx.useStore((s) => canSend(s, isNew ? 'program.step.add' : 'program.step.update'));
  const [w, setW] = useState(() => withBoundPoint(workingCopy(step), points));
  const [programs, setPrograms] = useState(null);          // CALL: names of the saved programs (null = not known)
  const set = (patch) => setW((old) => withBoundPoint({ ...old, ...patch }, points));
  const setAt = (key, i, v) => setW((old) => ({ ...old, [key]: old[key].map((x, k) => (k === i ? v : x)) }));

  useEffect(() => { setW((old) => withBoundPoint(old, points)); }, [points]);   // the point was re-taught meanwhile
  useEffect(() => {
    if (type !== 'CALL') return undefined;
    let gone = false;
    send(ctx, 'programs.list', {}, { silent: true }).then((r) => {
      if (!gone) setPrograms(r.ok && Array.isArray(r.data.programs) ? r.data.programs.map((p) => p.name) : []);
    });
    return () => { gone = true; };
  }, []);

  const ro = !can;
  const speedRange = (limits && limits.speed_pct) || [1, 100];
  const ioCount = (limits && limits.io_count) || 16;
  const varCount = (limits && limits.var_count) || 16;
  const varRange = (limits && limits.var_range) || [-32768, 32767];
  const jointLabels = (robot && robot.labels) || ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
  const jointLimits = keypadJointLimits(robot && robot.limits_deg);
  const check = checkStep(w, { t, limitsDeg: robot && robot.limits_deg, speedRange, labels, points, programs, openName,
                               ioCount, varCount, varRange });
  const boundPoint = w.point_ref && w.point_ref !== LAST_REF ? points.find((p) => p.name === w.point_ref) : null;
  const fk = (deg) => (ctx.viewer && ctx.viewer.current ? ctx.viewer.current.fk(deg) : null);
  useViewerPreview(ctx, previewJoints(w, points, fk));

  const ok = () => {
    if (ro || check.errors.length) return;
    const out = { ...w, name: (typeof w.name === 'string' && w.name.trim()) || step.name || '' };
    if (typeof out.target === 'string') out.target = out.target.trim();
    close({ step: out });
  };

  // ---- field builders -------------------------------------------------------
  const num = (key, label, min, max, decimals, unit, disabled = false) => html`<${NumberField} label=${label}
      value=${w[key]} min=${min} max=${max} decimals=${decimals} unit=${unit} disabled=${ro || disabled}
      onChange=${(v) => set({ [key]: v })} />`;
  const vecField = (key, i, label, min, max, decimals, unit, disabled = false) => html`<div class="pg-program-ed-cell" key=${`${key}${i}`}>
      <${NumberField} label=${label} value=${w[key][i]} min=${min} max=${max} decimals=${decimals} unit=${unit}
          disabled=${ro || disabled} onChange=${(v) => setAt(key, i, v)} /></div>`;
  const speedField = () => num('speed_pct', t('page.program.ed_speed'), speedRange[0], speedRange[1], 0, t('page.program.unit_pct'));
  const cap = (text) => html`<div class="pg-program-ed-cap">${text}</div>`;
  const note = (text) => html`<div class="pg-program-ed-note">${text}</div>`;
  const levelToggle = (caption) => html`<div class="pg-program-ed-pair">
      <span class="pg-program-ed-lbl">${caption}</span>
      <${Toggle} value=${w.io_state === true} label=${w.io_state ? t('page.program.on') : t('page.program.off')}
          disabled=${ro} onChange=${(v) => set({ io_state: !!v })} /></div>`;
  const ioSelect = (label, key) => html`<${Select} label=${label} value=${w.io_index} disabled=${ro}
      options=${Array.from({ length: ioCount }, (_, i) => ({ value: i, label: t(key, { n: i }) }))}
      onChange=${(v) => set({ io_index: v })} />`;
  const varSelect = () => html`<${Select} label=${t('page.program.ed_var')} value=${w.var_index} disabled=${ro}
      options=${Array.from({ length: varCount }, (_, i) => ({ value: i, label: t('page.program.d_n', { n: i }) }))}
      onChange=${(v) => set({ var_index: v })} />`;
  const varValue = () => num('var_value', t('page.program.ed_value'), varRange[0], varRange[1], 0, '');
  const pointSelect = (label, { allowLast = false, dieOnly = false, noneLabel }) => {
    const options = [{ value: '', label: noneLabel }];
    if (allowLast) options.push({ value: LAST_REF, label: t('page.program.ed_last_point') });
    for (const p of points) {
      if (dieOnly && p.kind !== 'die') continue;
      options.push({ value: p.name, label: p.kind === 'die' ? t('page.program.ed_die_name', { name: p.name }) : p.name });
    }
    if (w.point_ref && !options.some((o) => o.value === w.point_ref)) {
      options.push({ value: w.point_ref, label: t('page.program.ed_missing', { name: w.point_ref }) });
    }
    return html`<${Select} label=${label} value=${w.point_ref} options=${options} disabled=${ro}
        onChange=${(v) => set({ point_ref: v })} />`;
  };
  const labelPicker = (caption) => {
    const names = [...new Set(labels.filter(Boolean))];
    const options = [{ value: '', label: t('page.program.ed_no_label') }, ...names.map((n) => ({ value: n, label: n }))];
    if (w.target && !names.includes(w.target)) options.push({ value: w.target, label: t('page.program.ed_missing', { name: w.target }) });
    return html`<div class="pg-program-ed-row">
      <${Select} label=${caption} value=${w.target} options=${options} disabled=${ro} onChange=${(v) => set({ target: v })} />
      <${TextField} label=${t('page.program.ed_label_type')} value=${w.target} maxLength=${NAME_MAX} disabled=${ro}
          onChange=${(v) => set({ target: v.trim() })} />
    </div>`;
  };

  // ---- the fields of each step type --------------------------------------------
  let fields = null;
  let head = null;           // fields that share the first row with the name (speed, bound point)
  if (type === 'MOVEJ' || type === 'HOME') {
    head = html`${speedField()}${type === 'MOVEJ' ? pointSelect(t('page.program.ed_point'), { noneLabel: t('page.program.ed_raw_joints') }) : null}`;
    fields = html`
      ${cap(boundPoint ? t('page.program.ed_joints_bound', { name: boundPoint.name }) : t('page.program.ed_joints'))}
      <div class="pg-program-ed-grid">
        ${[0, 1, 2, 3, 4, 5].map((i) => vecField('joints_deg', i, jointLabels[i], jointLimits[i][0], jointLimits[i][1], 2,
                                                 t('page.program.unit_deg'), !!boundPoint))}
      </div>`;
  } else if (type === 'MOVEL') {
    const last = w.point_ref === LAST_REF;
    const poseLocked = !!boundPoint || last;
    head = html`${speedField()}${pointSelect(t('page.program.ed_point'), { allowLast: true, noneLabel: t('page.program.ed_raw_pose') })}`;
    fields = html`
      ${cap(last ? t('page.program.ed_pose_last') : boundPoint ? t('page.program.ed_pose_bound', { name: boundPoint.name })
                                                                 : t('page.program.ed_pose'))}
      <div class="pg-program-ed-grid">
        ${['X', 'Y', 'Z'].map((a, i) => vecField('pos_mm', i, t(`page.program.axis_${a.toLowerCase()}`), -2000, 2000, 1,
                                                 t('page.program.unit_mm'), poseLocked))}
        ${['rx', 'ry', 'rz'].map((a, i) => vecField('rpy_deg', i, t(`page.program.axis_${a}`), -180, 180, 2,
                                                    t('page.program.unit_deg'), poseLocked))}
      </div>
      <div class="pg-program-ed-grid">
        <span class="pg-program-ed-cap pg-program-ed-span2">${t('page.program.ed_offset')}</span>
        <${Select} label=${t('page.program.ed_frame')} value=${w.off_frame} disabled=${ro}
            options=${[{ value: 'world', label: t('page.program.frame_world') }, { value: 'tool', label: t('page.program.frame_tool') }]}
            onChange=${(v) => set({ off_frame: v })} />
      </div>
      <div class="pg-program-ed-grid">
        ${['x', 'y', 'z'].map((a, i) => vecField('off_pos_mm', i, t(`page.program.axis_${a}`), -2000, 2000, 1, t('page.program.unit_mm')))}
        ${['rx', 'ry', 'rz'].map((a, i) => vecField('off_rot_deg', i, t(`page.program.axis_${a}`), -180, 180, 1, t('page.program.unit_deg')))}
      </div>`;
  } else if (type === 'BEND') {
    head = speedField();
    fields = html`
      ${cap(t('page.program.ed_bend'))}
      <div class="pg-program-ed-row">
        ${pointSelect(t('page.program.ed_die_point'), { dieOnly: true, noneLabel: t('page.program.ed_die_offset') })}
        ${num('bend_angle_deg', t('page.program.ed_bend_angle'), -360, 360, 1, t('page.program.unit_deg'))}
      </div>
      ${cap(w.point_ref ? t('page.program.ed_bend_offset_unused') : t('page.program.ed_bend_offset'))}
      <div class="pg-program-ed-grid">
        ${['x', 'y', 'z'].map((a, i) => vecField('offset_mm', i, t(`page.program.axis_${a}`), -2000, 2000, 1,
                                                 t('page.program.unit_mm'), !!w.point_ref))}
      </div>
      ${note(t('page.program.ed_bend_note'))}`;
  } else if (type === 'DELAY') {
    fields = html`<div class="pg-program-ed-row">
      ${num('delay_ms', t('page.program.ed_duration'), 0, MAX_MS, 0, t('page.program.unit_ms'))}</div>`;
  } else if (type === 'COMMENT') {
    fields = note(t('page.program.ed_comment_note'));
  } else if (type === 'LABEL') {
    fields = html`<div class="pg-program-ed-row">
      <${TextField} label=${t('page.program.ed_label_name')} value=${w.target} maxLength=${NAME_MAX} disabled=${ro}
          onChange=${(v) => set({ target: v.trim() })} /></div>`;
  } else if (type === 'JUMP') {
    fields = labelPicker(t('page.program.ed_goto_label'));
  } else if (type === 'IF') {
    const isVar = w.if_src === 'var';
    fields = html`
      <div class="pg-program-ed-row">
        <${Select} label=${t('page.program.ed_condition')} value=${w.if_src} disabled=${ro}
            options=${[{ value: 'input', label: t('page.program.if_input') }, { value: 'var', label: t('page.program.if_var') }]}
            onChange=${(v) => set({ if_src: v })} />
      </div>
      ${isVar ? html`
        ${cap(t('page.program.ed_if_var'))}
        <div class="pg-program-ed-row">
          ${varSelect()}
          <${Select} label=${t('page.program.ed_cmp')} value=${w.cmp_op} disabled=${ro}
              options=${CMP_OPS.map((o) => ({ value: o, label: o }))} onChange=${(v) => set({ cmp_op: v })} />
          ${varValue()}
        </div>` : html`
        ${cap(t('page.program.ed_if_input'))}
        <div class="pg-program-ed-row">
          ${ioSelect(t('page.program.ed_input'), 'page.program.x_n')}
          ${levelToggle(t('page.program.ed_is'))}
        </div>`}
      ${labelPicker(t('page.program.ed_jump_label'))}
      ${note(t('page.program.ed_if_note'))}`;
  } else if (type === 'SET_VAR') {
    fields = html`
      ${cap(t('page.program.ed_set_var'))}
      <div class="pg-program-ed-row">
        ${varSelect()}
        <${Select} label=${t('page.program.ed_op')} value=${w.var_op} disabled=${ro}
            options=${VAR_OPS.map((o) => ({ value: o, label: t(`page.program.op_${o === '=' ? 'set' : o === '+=' ? 'add' : 'sub'}`) }))}
            onChange=${(v) => set({ var_op: v })} />
        ${varValue()}
      </div>`;
  } else if (type === 'CALL') {
    const names = programs || [];
    const options = [{ value: '', label: t('page.program.ed_no_program') }, ...names.map((n) => ({ value: n, label: n }))];
    if (w.target && !names.includes(w.target)) {
      options.push({ value: w.target, label: programs === null ? w.target : t('page.program.ed_missing', { name: w.target }) });
    }
    fields = html`
      ${cap(t('page.program.ed_call'))}
      <div class="pg-program-ed-row">
        <${Select} label=${t('page.program.ed_program')} value=${w.target} options=${options} disabled=${ro}
            onChange=${(v) => set({ target: v })} />
        ${num('repeat', t('page.program.ed_repeat'), 1, 9999, 0, t('page.program.unit_times'))}
      </div>
      ${programs !== null && !names.length ? html`<div class="pg-program-ed-warn">${t('page.program.ed_no_programs')}</div>` : null}
      ${note(t('page.program.ed_call_note'))}`;
  } else if (type === 'SET_OUT') {
    fields = html`
      ${cap(t('page.program.ed_set_out'))}
      <div class="pg-program-ed-row">
        ${ioSelect(t('page.program.ed_output'), 'page.program.y_n')}
        ${levelToggle(t('page.program.ed_set'))}
      </div>`;
  } else if (type === 'WAIT_IN') {
    fields = html`
      ${cap(t('page.program.ed_wait_in'))}
      <div class="pg-program-ed-row">
        ${ioSelect(t('page.program.ed_input'), 'page.program.x_n')}
        ${levelToggle(t('page.program.ed_until'))}
      </div>
      <div class="pg-program-ed-row">
        ${num('timeout_ms', t('page.program.ed_timeout'), 0, MAX_MS, 0, t('page.program.unit_ms'))}</div>`;
  }

  const title = isNew ? t('page.program.ed_title_add', { type, row: rowNumber })
    : ro ? t('page.program.ed_title_view', { type, row: rowNumber })
         : t('page.program.ed_title_edit', { type, row: rowNumber });
  return html`<div class=${`pg-program-ed pg-program-ed--${type}`} data-step-type=${type}>
    <div class="pg-program-ed-title">${title}</div>
    <div class="pg-program-ed-body ui-scroll">
      <div class="pg-program-ed-grid pg-program-ed-head">
        <${TextField} label=${type === 'COMMENT' ? t('page.program.ed_text') : t('page.program.ed_name')} value=${w.name}
            maxLength=${NAME_MAX} disabled=${ro} onChange=${(v) => set({ name: v })} />
        ${head}
      </div>
      ${fields}
      ${check.errors.map((e) => html`<div class="pg-program-ed-err" key=${e}>${e}</div>`)}
      ${check.warnings.map((e) => html`<div class="pg-program-ed-warn" key=${e}>${e}</div>`)}
      ${ro ? html`<div class="pg-program-ed-note">${t('page.program.ed_read_only')}</div>` : null}
    </div>
    <div class="pg-program-ed-foot">
      <${Button} label=${ro ? t('page.program.close') : t('page.program.cancel')} onClick=${() => close(undefined)} />
      <${Button} label=${isNew ? t('page.program.ed_ok_add') : t('page.program.ed_ok')} kind="primary"
          disabled=${ro || check.errors.length > 0} onClick=${ok} />
    </div>
  </div>`;
}
