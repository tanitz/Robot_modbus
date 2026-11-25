// pages/program.js - OWNER: UI implementer B2.
// The program page (dock 'program': the left column of the three-column
// layout, an ordinary tab otherwise) - the old GUI's "Program (teach & run)"
// column on the shared server-side document of docs/API.md 5.10:
//   * file: Open / New / Delete (picker), Save, Save as - with the name rules;
//   * the step table: current-step highlight (state.program.index), the CALL
//     path of a nested run (state.program.stack) and a read-only view of the
//     called program with ITS current row;
//   * add (all 13 types) / record the current pose / edit / duplicate /
//     delete / move up-down - every edit carries the revision the page last
//     saw; a `stale_rev` reloads the document and tells the user;
//   * run-to-step and loop on / off / count;
//   * the RECORD SPEED (ui.program_rec_speed, default 50 %): the speed a
//     recorded (Rec J / Rec L) or added motion step gets. It is this page's own
//     value, shown beside those buttons - never the speed of the action bar,
//     which the operator turns down to creep onto a point.
// Run, Pause and Resume are NOT here: they exist once, in the action bar.
// The page keeps only view state; the document lives in the core, its cache
// in the store (kept current by the shell), the selection in ui.selectedRows.
import { html, useEffect, useRef, useState } from '../lib.js';
import { canSend, jointsDeg, tcp as tcpOf } from '../store.js';
import { send, programNameProblem, useBoxMm, useViewerPreview } from './lib/b2_common.js';
import { changedFields, newStepPayload, sameStep, seedStep, rowProblem, speedText, previewJoints } from './lib/b2_step_model.js';
import { StepEditor } from './lib/b2_step_editor.js';
import { AddKindPicker, ProgramPicker, SubProgramView, InfoDialog, typeCell, callPathText } from './lib/b2_program_dialogs.js';

const SETTLE_MS = 1500;      // longest wait for the shell's cache to show an edit this page made
const REC_SPEED_DEFAULT = 50;   // % - the old GUI's "speed stamped onto newly recorded steps"

/** The record speed in force: ui.program_rec_speed, a whole number inside the core's speed range. */
function recSpeedOf(s) {
  const range = (s.hello && s.hello.limits && s.hello.limits.speed_pct) || [1, 100];
  const v = Math.round(Number(s.ui.program_rec_speed));
  return Math.min(range[1], Math.max(range[0], Number.isFinite(v) && v > 0 ? v : REC_SPEED_DEFAULT));
}

const whole = (v) => { const n = Math.round(Number(v)); return Number.isFinite(n) ? String(n === 0 ? 0 : n) : '—'; };
/** The Data cell of a row. A motion step with its own target gets a SHORT text - the core's summary of a
 *  MOVEL ("X:402.3 Y:-19.9 Z:1057.6 mm  Rx:0.0° ...") never fits the column, so the operator could not see
 *  where a step goes without opening it: position in whole mm, orientation / joints in whole degrees. The
 *  exact values are in the editor (Edit / View) and in the cell's title. Every other row: the core's summary. */
function dataText(step, t) {
  const vec = (a, n) => Array.isArray(a) && a.length === n && a.every((v) => typeof v === 'number' && Number.isFinite(v));
  if (step.point_ref) return step.summary || '';
  if ((step.type === 'MOVEJ' || step.type === 'HOME') && vec(step.joints_deg, 6)) {
    return t('page.program.data_joints', { j: step.joints_deg.map(whole).join(t('page.program.data_sep')) });
  }
  if (step.type === 'MOVEL' && vec(step.pos_mm, 3) && vec(step.rpy_deg, 3)) {
    const off = [...(Array.isArray(step.off_pos_mm) ? step.off_pos_mm : []), ...(Array.isArray(step.off_rot_deg) ? step.off_rot_deg : [])].some((v) => v);
    return t(off ? 'page.program.data_pose_off' : 'page.program.data_pose',
             { p: step.pos_mm.map(whole).join(t('page.program.data_sep')), r: step.rpy_deg.map(whole).join(t('page.program.data_sep')) });
  }
  return step.summary || '';
}

const byNumber = (a, b) => a - b;
const labelsOf = (steps, exceptIndex) => steps.filter((s, i) => i !== exceptIndex && s.type === 'LABEL' && s.target).map((s) => s.target);

/** All of the program editor (document, selection, every flow) as one hook: the program page and the teach
 *  page (2026-11-21) render from the same logic, so an edit behaves the same on both. */
export function useProgramEditor(ctx) {
  const { Button, Table, Toggle, NumberField, Badge } = ctx.ui;
  const t = ctx.t;
  const doc = ctx.useStore((s) => s.program);
  const points = ctx.useStore((s) => s.points.points);
  const selRaw = ctx.useStore((s) => s.ui.selectedRows);
  const multi = ctx.useStore((s) => !!s.ui.program_multi);
  const recSpeed = ctx.useStore(recSpeedOf);
  const speedRange = ctx.useStore((s) => (s.hello && s.hello.limits && s.hello.limits.speed_pct) || [1, 100]);
  const can = ctx.useStore((s) => ({
    open: canSend(s, 'program.open') || canSend(s, 'program.new') || canSend(s, 'programs.delete'),
    list: canSend(s, 'programs.list'),
    save: canSend(s, 'program.save'),
    add: canSend(s, 'program.step.add'),
    record: canSend(s, 'program.step.record'),
    update: canSend(s, 'program.step.update'),
    del: canSend(s, 'program.step.delete'),
    move: canSend(s, 'program.step.move'),
    dup: canSend(s, 'program.step.duplicate'),
    runTo: canSend(s, 'program.run_to'),
    loop: canSend(s, 'program.set_loop'),
    read: canSend(s, 'programs.read'),
    joints: !!jointsDeg(s),
    pose: !!(s.state && s.state.tcp && s.state.tcp.valid),
  }));
  const live = ctx.useStore((s) => {
    const p = s.state ? s.state.program : null;
    if (!p) return null;
    return { name: p.name, dirty: p.dirty, running: p.running, single: p.single, index: p.index, text: p.text,
             depth: p.depth, loopOn: p.loop.enabled, loopCount: p.loop.count, loopIter: p.loop.iter,
             lastOk: p.last_ok, lastResult: p.last_result, pauseNote: p.pause.note,
             retryCt: p.retry.ct, retryPlan: p.retry.plan };
  });
  const stackJson = ctx.useStore((s) => (s.state ? JSON.stringify(s.state.program.stack || []) : '[]'));
  const [programNames, setProgramNames] = useState(null);     // saved programs, for the CALL check (null = not known)
  const [previewNonce, setPreviewNonce] = useState(0);
  const box = useBoxMm(ctx);          // the page box: picks the layout variant
  const tbox = useBoxMm(ctx);         // the table frame: how wide the Name / Data columns may be

  const steps = doc && Array.isArray(doc.steps) ? doc.steps : [];
  const sel = (Array.isArray(selRaw) ? selRaw : []).filter((i) => Number.isInteger(i) && i >= 0 && i < steps.length)
    .filter((v, i, a) => a.indexOf(v) === i).sort(byNumber);
  const setSel = (rows) => ctx.store.setIn('ui', { selectedRows: rows.slice().sort(byNumber) });

  // ---- the revision this page edits against -----------------------------------
  // Every edit carries the revision of the document THE USER SEES (the store's
  // cache). The reply of an edit arrives before the shell has refetched the
  // document, so `awaiting` remembers the revision the cache must show next:
  // the following action waits for it (bounded) and then works on the rows
  // that are on the screen - a quick second tap neither gets `stale_rev` from
  // the page's own edit nor acts on rows that have moved.
  const rev = useRef({ awaiting: null });
  const cachedRev = () => { const p = ctx.store.get().program; return p ? p.rev : -1; };
  const settle = () => new Promise((resolve) => {
    const r = rev.current;
    // revisions only grow while the core runs: a cache that is already past the awaited one (another
    // edit came in between) is just as current
    const shown = () => cachedRev() >= r.awaiting;
    if (r.awaiting === null || shown()) { r.awaiting = null; resolve(); return; }
    let off = null;
    let timer = null;
    const done = () => { if (off) off(); clearTimeout(timer); r.awaiting = null; resolve(); };
    off = ctx.store.subscribe(() => { if (shown()) done(); });
    timer = setTimeout(done, SETTLE_MS);
  });
  const noteRev = (data) => { if (data && typeof data.rev === 'number') rev.current.awaiting = data.rev; };
  /** One edit command with the optimistic revision.
   *  `seenRev`: the revision of the document the rows / indices in `args` were read from, when a
   *  question or the editor stood between reading them and sending (the cache may have moved on
   *  meanwhile - the edit must then be refused as stale, not applied to rows that are not the ones
   *  the user was shown). Without it: the revision the cache shows now.
   *  -> { ok: true, data } | { ok: false, stale: true, fresh: document | null } | { ok: false, stale: false } */
  const edit = async (cmd, args, seenRev) => {
    await settle();
    const r = await send(ctx, cmd, { rev: Number.isInteger(seenRev) ? seenRev : cachedRev(), ...args }, { expect: ['stale_rev'] });
    if (r.ok) { noteRev(r.data); return { ok: true, data: r.data }; }
    if (r.code !== 'stale_rev') return { ok: false, stale: false };
    // someone else changed the document: reload it (the shell's cache follows the state frame)
    const fresh = await send(ctx, 'program.get', {}, { silent: true });
    if (fresh.ok) noteRev(fresh.data);
    return { ok: false, stale: true, fresh: fresh.ok ? fresh.data : null };
  };
  const staleNotice = () => ctx.toast.warn(t('page.program.stale'));

  // user actions run one after another (a second tap never overtakes the first)
  const queue = useRef(Promise.resolve());
  const pending = useRef(0);          // actions queued or under way
  const act = (fn) => {
    pending.current += 1;
    queue.current = queue.current.then(fn).catch((e) => {
      console.error(e);
      ctx.toast.error(t('page.program.failed', { text: e && e.message ? e.message : String(e) }));
    }).then(() => { pending.current -= 1; });
    return queue.current;
  };
  const now = () => ctx.store.get();
  const currentSel = () => {
    const s = now();
    const n = s.program ? s.program.steps.length : 0;
    return (s.ui.selectedRows || []).filter((i) => Number.isInteger(i) && i >= 0 && i < n).sort(byNumber);
  };
  /** New rows go below the selection, or to the end (the old _push). */
  const insertIndex = () => {
    const rows = currentSel();
    const s = now();
    return rows.length ? rows[rows.length - 1] + 1 : (s.program ? s.program.steps.length : 0);
  };

  useEffect(() => {
    let gone = false;
    const load = () => {
      if (!canSend(now(), 'programs.list')) return;
      send(ctx, 'programs.list', {}, { silent: true }).then((r) => {
        if (!gone && r.ok && Array.isArray(r.data.programs)) setProgramNames(r.data.programs.map((p) => p.name));
      });
    };
    load();
    const offEvent = ctx.api.on('event', (ev) => { if (ev && ev.code === 'programs_changed') load(); });
    const offHello = ctx.api.on('hello', load);
    return () => { gone = true; offEvent(); offHello(); };
  }, []);

  // ---- file ---------------------------------------------------------------------
  const liveDirty = () => { const st = now().state; return !!(st && st.program.dirty); };
  const liveName = () => { const st = now().state; return st ? st.program.name : ''; };
  const openFlow = () => act(async () => {
    const pick = await ctx.dialog.open(ProgramPicker, { ctx, current: liveName() });
    if (!pick || !pick.action) return;
    const isNew = pick.action === 'new';
    const cmd = isNew ? 'program.new' : 'program.open';
    const args = isNew ? {} : { name: pick.name };
    const askDiscard = () => ctx.dialog.confirm({ title: t('page.program.discard_title'), text: t('page.program.discard_text'),
                                                  okLabel: t('page.program.discard'), danger: true });
    let discard = false;
    if (liveDirty()) {
      if (!(await askDiscard())) return;
      discard = true;
    }
    let r = await send(ctx, cmd, discard ? { ...args, discard: true } : args, { expect: ['unsaved_changes'] });
    if (!r.ok && r.code === 'unsaved_changes') {            // edited by someone since the picker opened
      if (!(await askDiscard())) return;
      r = await send(ctx, cmd, { ...args, discard: true });
    }
    if (!r.ok) return;
    noteRev(r.data);
    setSel([]);
    const n = Array.isArray(r.data.steps) ? r.data.steps.length : 0;
    ctx.toast.info(isNew ? t('page.program.new_done') : t('page.program.opened', { name: pick.name, n }));
    if (Array.isArray(r.data.warnings) && r.data.warnings.length) ctx.toast.warn(t('page.program.warnings_n', { n: r.data.warnings.length }));
  });
  const saveFlow = (saveAs) => act(async () => {
    await settle();
    const current = liveName();
    let name = current;
    if (saveAs || !current) {
      const typed = await ctx.keyboard.text({ title: t('page.program.save_name'), value: current, maxLength: 200 });
      if (typed === null) return;
      name = typed.trim();
      const problem = programNameProblem(name);
      if (problem) { ctx.toast.error(t(problem)); return; }
    }
    let r = await send(ctx, 'program.save', name === current ? {} : { name }, { expect: ['exists'] });
    if (!r.ok && r.code === 'exists') {
      const yes = await ctx.dialog.confirm({ title: t('page.program.overwrite_title'), text: t('page.program.overwrite_text', { name }),
                                             okLabel: t('page.program.overwrite'), danger: true });
      if (!yes) return;
      r = await send(ctx, 'program.save', { name, overwrite: true });
    }
    if (!r.ok) return;
    noteRev(r.data);
    ctx.toast.info(t('page.program.saved', { name: r.data.name || name }));
  });
  const showWarnings = () => act(async () => {
    const d = now().program;
    if (d && Array.isArray(d.warnings) && d.warnings.length) {
      await ctx.dialog.open(InfoDialog, { ctx, title: t('page.program.warnings_title'), lines: d.warnings });
    }
  });

  // ---- steps --------------------------------------------------------------------
  const addFlow = () => act(async () => {
    const pick = await ctx.dialog.open(AddKindPicker, { ctx });
    if (!pick || !pick.kind) return;
    await settle();
    const s = now();
    if (!s.program) return;
    const seed = seedStep(pick.kind, { n: s.program.steps.length + 1, speedPct: recSpeedOf(s),
                                       joints: jointsDeg(s), tcp: tcpOf(s) });
    if (!seed) return;
    const res = await ctx.dialog.open(StepEditor, { ctx, step: seed, isNew: true, rowNumber: insertIndex() + 1,
                                                    labels: labelsOf(s.program.steps, -1), openName: s.program.name });
    setPreviewNonce((n) => n + 1);
    if (!res || !res.step) return;
    const step = newStepPayload(res.step);
    let index = insertIndex();
    let r = await edit('program.step.add', { step, index });
    if (!r.ok && r.stale) {
      if (!r.fresh) { staleNotice(); return; }
      index = Math.min(index, r.fresh.steps.length);
      const yes = await ctx.dialog.confirm({ title: t('page.program.stale_title'), text: t('page.program.stale_add', { row: index + 1 }),
                                             okLabel: t('page.program.stale_apply') });
      if (!yes) return;
      r = await edit('program.step.add', { step, index });
      if (!r.ok && r.stale) { staleNotice(); return; }
    }
    if (r.ok) setSel([r.data.index]);
  });
  const recordFlow = (kind) => act(async () => {
    await settle();
    // the page's own record speed - NOT the action bar's (jog / go-to) speed
    const r = await edit('program.step.record', { kind, index: insertIndex(), speed_pct: recSpeedOf(now()) });
    if (r.ok) setSel([r.data.index]);
    else if (r.stale) staleNotice();
  });
  const editFlow = (row) => act(async () => {
    await settle();
    const d = now().program;
    if (!d) return;
    const rows = currentSel();
    const index = Number.isInteger(row) ? row : rows[0];
    const original = Number.isInteger(index) ? d.steps[index] : null;
    if (!original) return;
    const seen = d.rev;
    const res = await ctx.dialog.open(StepEditor, { ctx, step: original, rowNumber: index + 1, labels: labelsOf(d.steps, index),
                                                    openName: d.name });
    setPreviewNonce((n) => n + 1);
    if (!res || !res.step) return;
    const changes = changedFields(original, res.step);
    if (!Object.keys(changes).length) return;
    // merge: only the edited keys travel - every other field of the row (also
    // the unknown ones of a newer file) keeps its value
    let r = await edit('program.step.update', { index, step: changes, merge: true }, seen);
    if (r.ok || !r.stale) return;
    if (!r.fresh || !sameStep(r.fresh.steps[index], original)) { ctx.toast.warn(t('page.program.stale_lost', { row: index + 1 })); return; }
    const yes = await ctx.dialog.confirm({ title: t('page.program.stale_title'), text: t('page.program.stale_update', { row: index + 1 }),
                                           okLabel: t('page.program.stale_apply') });
    if (!yes) return;
    r = await edit('program.step.update', { index, step: changes, merge: true });
    if (!r.ok && r.stale) staleNotice();
  });
  const duplicateFlow = () => act(async () => {
    await settle();
    const rows = currentSel();
    if (!rows.length) return;
    const r = await edit('program.step.duplicate', { indices: rows });
    if (r.ok) { if (Array.isArray(r.data.indices)) setSel(r.data.indices); } else if (r.stale) staleNotice();
  });
  const deleteFlow = () => act(async () => {
    await settle();
    const d = now().program;
    const rows = currentSel();
    if (!d || !rows.length) return;
    const seen = d.rev;
    const one = d.steps[rows[0]];
    const yes = await ctx.dialog.confirm({
      title: t('page.program.del_title'),
      text: rows.length === 1 ? t('page.program.del_one', { row: rows[0] + 1, type: one.type, name: one.name })
                              : t('page.program.del_many', { n: rows.length }),
      okLabel: t('page.program.del'), danger: true });
    if (!yes) return;
    const r = await edit('program.step.delete', { indices: rows }, seen);
    if (r.ok) setSel([]); else if (r.stale) staleNotice();
  });
  const moveFlow = (delta) => act(async () => {
    await settle();
    const d = now().program;
    const rows = currentSel();
    if (!d || !rows.length) return;
    if (delta < 0 ? rows[0] === 0 : rows[rows.length - 1] >= d.steps.length - 1) return;     // at the border
    const r = await edit('program.step.move', { indices: rows, delta });
    if (r.ok) { if (Array.isArray(r.data.indices)) setSel(r.data.indices); } else if (r.stale) staleNotice();
  });
  // Run-to-step MOVES THE ROBOT. It is therefore never queued behind another action of this page (a
  // motion command must not fire late), it names the step and asks first, and it is sent the moment
  // the user confirms - but only when the step that was shown is still that row of the document.
  const runToFlow = () => {
    if (pending.current > 0) return;
    act(async () => {
      await settle();                 // the table shows this page's last edit (bounded); the question comes after it
      const d = now().program;
      const rows = currentSel();
      if (!d || rows.length !== 1) return;
      const index = rows[0];
      const step = d.steps[index];
      const yes = await ctx.dialog.confirm({
        title: t('page.program.run_to_title'),
        text: t('page.program.run_to_text', { row: index + 1, type: step.type, name: step.name || '', data: step.summary || '' }),
        okLabel: t('page.program.run_to_ok', { row: index + 1 }), danger: true });
      if (!yes) return;
      const s = now();
      if (!s.program || s.program.rev !== d.rev || !sameStep(s.program.steps[index], step)) {
        ctx.toast.warn(t('page.program.run_to_changed'));
        return;
      }
      if (!canSend(s, 'program.run_to')) { ctx.toast.warn(t('page.program.run_to_not_now')); return; }
      await send(ctx, 'program.run_to', { index });
    });
  };
  const setLoop = (patch) => act(async () => {
    const st = now().state;
    if (!st) return;
    await send(ctx, 'program.set_loop', { loop: st.program.loop.enabled, loop_count: st.program.loop.count, ...patch });
  });
  const viewCall = (target) => act(async () => {
    await ctx.dialog.open(SubProgramView, { ctx, name: target || '' });
  });

  // ---- what is shown ----------------------------------------------------------------
  const firstStep = sel.length ? steps[sel[0]] : null;
  const fk = (deg) => (ctx.viewer && ctx.viewer.current ? ctx.viewer.current.fk(deg) : null);
  useViewerPreview(ctx, previewJoints(firstStep, points, fk), undefined, previewNonce);

  let stack = [];
  try { stack = JSON.parse(stackJson); } catch (e) { stack = []; }
  const name = live ? live.name : (doc ? doc.name : '');
  const dirty = live ? live.dirty : !!(doc && doc.dirty);
  const running = !!(live && live.running);
  const warnings = doc && Array.isArray(doc.warnings) ? doc.warnings : [];
  const env = { t, labels: labelsOf(steps, -1), points, programs: programNames, openName: name };
  const side = box.h > 0 && box.h < 100 && box.w >= 100;      // mm: a short, wide box - the tools go beside the table
  const callTarget = firstStep && firstStep.type === 'CALL' ? firstStep.target : '';
  const inCall = running && live.depth > 0;

  let status = '';
  let statusKind = '';
  if (!doc) status = t('page.program.no_doc');
  else if (running) {
    const parts = [live.text];
    if (inCall) parts.push(callPathText(stack, t));
    if (live.loopOn) {
      parts.push(live.loopCount > 0 ? t('page.program.loop_pass_of', { n: live.loopIter + 1, total: live.loopCount })
                                    : t('page.program.loop_pass', { n: live.loopIter + 1 }));
    }
    if (live.retryCt || live.retryPlan) parts.push(t('page.program.retries', { ct: live.retryCt, plan: live.retryPlan }));
    if (live.pauseNote) parts.push(live.pauseNote);
    status = parts.filter(Boolean).join(t('page.program.sep'));
    statusKind = 'run';
  } else if (live && live.lastResult) {
    status = t('page.program.last_result', { text: live.lastResult });
    statusKind = live.lastOk ? 'ok' : 'error';
  } else if (!steps.length) status = t('page.program.empty');

  // the Data column is the one that gives way: it wraps to two lines (a tap row is 9 mm high) and is cut after those,
  // so that the table needs no sideways scrolling
  // (measured: 47 mm go to #, Type, Spd, the cell paddings and the scroll bar; Name gets under a third of the rest)
  const flexMm = Math.max(26, (tbox.w > 0 ? tbox.w : 90) - 48);
  const nameMm = Math.max(11, Math.min(34, Math.round(flexMm * 0.3)));
  const nameCap = `max-width: calc(${nameMm} * var(--mm))`;
  const dataCap = `max-width: calc(${Math.max(14, Math.min(140, flexMm - nameMm))} * var(--mm))`;
  const columns = [
    { key: 'n', label: t('page.program.col_no'), align: 'right', render: (_r, i) => i + 1 },
    { key: 'type', label: t('page.program.col_type'), render: (r) => typeCell(r.type) },
    { key: 'name', label: t('page.program.col_name'), render: (r) => html`<span class="pg-program-cell-name" style=${nameCap} title=${r.name}>${r.name}</span>` },
    { key: 'data', label: t('page.program.col_data'), render: (r) => {
      const problem = rowProblem(r, env);
      const extra = r.extra && typeof r.extra === 'object' ? Object.keys(r.extra).length : 0;
      return html`<span class="pg-program-cell-data" style=${dataCap} title=${problem || r.summary || ''}>
        ${problem ? html`<span class="pg-program-flag" title=${problem}>${t('page.program.flag')}</span>` : null}
        ${dataText(r, t)}
        ${extra ? html`<span class="pg-program-extra" title=${Object.keys(r.extra).join(', ')}>${t('page.program.extra_n', { n: extra })}</span>` : null}
      </span>`;
    } },
    { key: 'speed', label: t('page.program.col_speed'), align: 'right',
      render: (r) => html`<span class="pg-program-cell-speed">${speedText(r)}</span>` },
  ];
  // "Multi" on: a plain tap TOGGLES the row (the Table reports a plain tap as
  // "select this row alone"). The Table's own multi-select gestures (Ctrl /
  // Shift + click, long press) already report the complete new selection and
  // are taken as they are - `plainTap` tells the two apart: it is set while
  // the click event of an unmodified tap is being dispatched.
  const plainTap = useRef(false);
  const onClickCapture = (e) => {
    plainTap.current = !(e.ctrlKey || e.metaKey || e.shiftKey);
    Promise.resolve().then(() => { plainTap.current = false; });
  };
  const onSelect = (keys) => {
    if (multi && plainTap.current && keys.length === 1) {
      const k = keys[0];
      setSel(sel.includes(k) ? sel.filter((x) => x !== k) : [...sel, k]);
    } else setSel(keys);
  };
  const some = sel.length > 0;
  const atTop = some && sel[0] === 0;
  const atBottom = some && sel[sel.length - 1] >= steps.length - 1;

  return { Button, Table, Toggle, NumberField, Badge, t, box, side, name, dirty, warnings, showWarnings, can, openFlow, saveFlow, tbox, onClickCapture, columns, steps, sel, setSel, onSelect, editFlow, running, live, addFlow, recordFlow, recSpeed, speedRange, some, duplicateFlow, deleteFlow, runToFlow, atTop, atBottom, moveFlow, status, statusKind, multi, inCall, callTarget, viewCall, setLoop, doc, firstStep };
}

function ProgramPage({ ctx }) {
  const { Button, Table, Toggle, NumberField, Badge, t, box, side, name, dirty, warnings, showWarnings, can, openFlow, saveFlow, tbox, onClickCapture, columns, steps, sel, setSel, onSelect, editFlow, running, live, addFlow, recordFlow, recSpeed, speedRange, some, duplicateFlow, deleteFlow, runToFlow, atTop, atBottom, moveFlow, status, statusKind, multi, inCall, callTarget, viewCall, setLoop, doc, firstStep } = useProgramEditor(ctx);
  return html`<div class="pg-program-root ui-scroll" ref=${box.ref}>
    <div class=${`pg-program-page${side ? ' pg-program-page--side' : ''}`}>
      <div class="pg-program-file">
        <div class="pg-program-title" title=${name || t('page.program.unsaved')}>
          <span class="pg-program-name">${name || t('page.program.unsaved')}</span>
          ${dirty ? html`<${Badge} text=${t('page.program.modified')} kind="warn" />` : null}
          <span class="pg-program-count">${t('page.program.steps_n', { n: steps.length })}</span>
        </div>
        ${warnings.length ? html`<${Button} label=${t('page.program.warnings_btn', { n: warnings.length })}
            title=${t('page.program.warnings_title')} onClick=${showWarnings} />` : null}
        <${Button} label=${t('page.program.open_btn')} title=${t('page.program.open_tip')} disabled=${!can.list || !can.open} onClick=${openFlow} />
        <${Button} label=${t('page.program.save')} title=${t('page.program.save_tip')} kind=${dirty ? 'primary' : ''} disabled=${!can.save}
            onClick=${() => saveFlow(false)} />
        <${Button} label=${t('page.program.save_as')} title=${t('page.program.save_as_tip')} disabled=${!can.save} onClick=${() => saveFlow(true)} />
      </div>
      <div class="pg-program-table" ref=${tbox.ref} onClickCapture=${onClickCapture}>
        <${Table} columns=${columns} rows=${steps} rowKey=${(_r, i) => i} selected=${sel} onSelect=${onSelect}
            onActivate=${(row) => { const i = steps.indexOf(row); if (i >= 0) editFlow(i); }}
            activeKey=${running && live.index >= 0 ? live.index : null}
            rowClass=${(r) => (r.type === 'COMMENT' ? 'pg-program-row--comment' : r.type === 'LABEL' ? 'pg-program-row--label' : '')} />
      </div>
      <div class="pg-program-tools">
        <${Button} label=${t('page.program.add')} title=${t('page.program.add_tip')} disabled=${!can.add || !doc} onClick=${addFlow} />
        <${Button} label=${t('page.program.rec_j')} title=${t('page.program.rec_j_tip')} disabled=${!can.record || !can.joints || !doc}
            onClick=${() => recordFlow('MOVEJ')} />
        <${Button} label=${t('page.program.rec_l')} title=${t('page.program.rec_l_tip')}
            disabled=${!can.record || !can.joints || !can.pose || !doc} onClick=${() => recordFlow('MOVEL')} />
        <div class="pg-program-recspeed" title=${t('page.program.rec_speed_tip')}>
          <${NumberField} label=${t('page.program.rec_speed')} value=${recSpeed} min=${speedRange[0]} max=${speedRange[1]} decimals=${0}
              unit=${t('page.program.unit_pct')} step=${5} onChange=${(v) => ctx.store.setIn('ui', { program_rec_speed: Math.round(v) })} />
        </div>
        <${Button} label=${can.update ? t('page.program.edit') : t('page.program.view')} title=${t('page.program.edit_tip')}
            disabled=${!some} onClick=${() => editFlow()} />
        <${Button} label=${t('page.program.dup')} title=${t('page.program.dup_tip')} disabled=${!can.dup || !some} onClick=${duplicateFlow} />
        <${Button} label=${t('page.program.del')} title=${t('page.program.del_tip')} disabled=${!can.del || !some} onClick=${deleteFlow} />
        <div class="pg-program-tool--wide">
          <${Button} label=${t('page.program.run_to')} title=${t('page.program.run_to_tip')} kind="primary" disabled=${!can.runTo || sel.length !== 1}
              onClick=${runToFlow} />
        </div>
        <${Button} label=${t('page.program.up')} title=${t('page.program.up_tip')} disabled=${!can.move || !some || atTop} onClick=${() => moveFlow(-1)} />
        <${Button} label=${t('page.program.down')} title=${t('page.program.down_tip')} disabled=${!can.move || !some || atBottom}
            onClick=${() => moveFlow(1)} />
      </div>
      <div class="pg-program-foot">
        <div class=${`pg-program-status${statusKind ? ` pg-program-status--${statusKind}` : ''}`} title=${status}>${status}</div>
        <${Toggle} label=${t('page.program.multi')} value=${multi} onChange=${(v) => ctx.store.setIn('ui', { program_multi: !!v })} />
        <${Button} label=${t('page.program.call_view')} title=${t('page.program.call_view_tip')}
            disabled=${!can.read || !(inCall || callTarget)} onClick=${() => viewCall(inCall ? '' : callTarget)} />
        <${Toggle} label=${t('page.program.loop')} value=${!!(live && live.loopOn)} disabled=${!can.loop || !live}
            onChange=${(v) => setLoop({ loop: !!v })} />
        <${NumberField} label=${t('page.program.loop_count')} value=${live ? live.loopCount : 0} min=${0} max=${9999} decimals=${0}
            unit=${t('page.program.unit_times')} disabled=${!can.loop || !live} onChange=${(v) => setLoop({ loop_count: v })} />
      </div>
    </div>
  </div>`;
}

export default {
  id: 'program',
  title: 'page.program.title',
  order: 30,
  minRole: 'viewer',
  dock: 'program',
  monitor: false,
  component: ProgramPage,
};
