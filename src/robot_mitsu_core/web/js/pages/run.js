// pages/run.js - the RUN page (2026-11-21, "teach pendant" layout; look of the approved draft 2026-11-22).
// Production view of the open program, as the draft's RUN screen:
//   [ step list panel (read-only, the step in flight amber) | 3D toggle + production panel | keys ]
// keys = PROGRAM ▾, the huge RUN / RESUME, PAUSE, run ONE selected step, loop on / passes.
// Run / Pause / Resume go through ctx.actions - still THE one implementation (shell/actions.js); the status
// bar also offers Pause / Resume on every page while a program runs. "One step" is the program page's
// run-to-step (it asks first, it moves the robot). Every button in .pg-run-keys sends a command (the stale
// selftest expects them all disabled then) - the local 3D toggle stays outside it.
import { html } from '../lib.js';
import { canSend } from '../store.js';
import { useProgramEditor } from './program.js';
import { callPathText } from './lib/b2_program_dialogs.js';
import { useVarsMeta } from './lib/vars_meta.js';

const pad3 = (n) => String(n).padStart(3, '0');

/** The production counter (the variable with show_on_run) as the draft's first PRODUCTION row. */
function useCounter(ctx) {
  const vm = useVarsMeta(ctx);
  const meta = vm ? vm.meta : null;
  const vars = ctx.useStore((s) => (s.state && Array.isArray(s.state.vars) ? s.state.vars.join(',') : ''));
  const values = vars ? vars.split(',').map(Number) : [];
  const i = meta ? meta.findIndex((m) => m && m.show_on_run) : -1;
  if (i < 0) return null;
  const m = meta[i];
  const v = Number.isFinite(values[i]) ? values[i] : null;
  const target = Number(m.target) || 0;
  return { i, m, v, target, pct: target > 0 && v !== null ? Math.max(0, Math.min(100, Math.round((v / target) * 100))) : 0 };
}

function Production({ ctx, rows, what, whatKind }) {
  const { t } = ctx;
  const c = useCounter(ctx);
  let line = '';
  if (c && c.m.kind === 'counter' && c.target > 0 && c.v !== null) line = t('page.run.counter_of', { v: c.v, target: c.target, left: Math.max(0, c.target - c.v) });
  else if (c && c.m.kind === 'pallet' && c.target > 0 && c.v !== null) line = t('page.run.pallet_of', { v: c.v, target: c.target });
  // the draft's PRODUCTION panel: equal stat rows, the counter one of them ("D0 PARTS MADE  9230 / 10000")
  const val = c ? (c.v === null ? '—' : c.target > 0 && c.m.kind !== 'value' ? `${c.v} / ${c.target}` : String(c.v)) : '';
  return html`<section class="ui-panel pg-run-prod">
    <div class="ui-panel__head pg-run-prod__head"><span class="pg-run-ellipsis">${t('page.run.production')}</span></div>
    ${c ? html`<div class="pg-run-stat pg-run-stat--counter" title=${line}>
        <span class="pg-run-stat__label pg-run-ellipsis">${t('page.run.var', { n: c.i, name: c.m.name || '' })}</span>
        <span class="pg-run-stat__val ui-mono">${val}</span>
        ${c.target > 0 && c.m.kind !== 'value' ? html`<div class="pg-run-bar"><div class="pg-run-bar__fill" style=${`width: ${c.pct}%`}></div></div>` : null}
      </div>`
      : html`<div class="pg-run-stat pg-run-stat--none">${t('page.run.no_counter')}</div>`}
    ${rows.map(([k, v]) => html`<div class="pg-run-stat" key=${k}>
      <span class="pg-run-stat__label">${k}</span><span class="pg-run-stat__val ui-mono">${v}</span></div>`)}
    <div class=${`pg-run-stat pg-run-stat--what${whatKind ? ` pg-run-what--${whatKind}` : ''}`} title=${what}>
      <span class="pg-run-what">${what}</span></div>
  </section>`;
}

function RunPage({ ctx }) {
  const e = useProgramEditor(ctx);
  const { Table, Toggle, NumberField, Badge, t, name, dirty, can, openFlow, tbox, onClickCapture, columns, steps, sel,
          onSelect, running, live, runToFlow, setLoop, inCall } = e;
  const side = ctx.useStore((s) => (s.ui.jogSide === 'left' ? 'left' : 'right'));
  const view = ctx.useStore((s) => !!s.ui.run_view3d);
  const c = ctx.useStore((s) => ({
    run: canSend(s, 'program.run') && !!s.program && Array.isArray(s.program.steps) && s.program.steps.length > 0,
    pause: canSend(s, 'program.pause'), resume: canSend(s, 'program.resume'),
    paused: !!s.state && s.state.core.state === 'PAUSED',
    pausing: !!s.state && s.state.program.pause.phase === 'pausing',
  }));
  const stackJson = ctx.useStore((s) => (s.state ? JSON.stringify(s.state.program.stack || []) : '[]'));
  let stack = [];
  try { stack = JSON.parse(stackJson); } catch (err) { stack = []; }

  const cur = running && live && live.index >= 0 ? live.index : -1;
  const info = [];
  info.push([t('page.run.step'), running ? t('page.run.step_of', { n: live.index + 1, total: steps.length }) : '—']);
  if (running) {
    if (inCall) info.push([t('page.run.call'), callPathText(stack, t)]);
    if (live.loopOn) info.push([t('page.run.pass'), live.loopCount > 0 ? t('page.program.loop_pass_of', { n: live.loopIter + 1, total: live.loopCount })
                                                                       : t('page.program.loop_pass', { n: live.loopIter + 1 })]);
    if (live.retryCt || live.retryPlan) info.push([t('page.run.retries'), t('page.program.retries', { ct: live.retryCt, plan: live.retryPlan })]);
  }
  const what = !live ? t('page.program.no_doc') : running ? (live.pauseNote || live.text || '') : (live.lastResult ? t('page.program.last_result', { text: live.lastResult }) : t('page.run.idle'));
  const whatKind = running ? (c.paused ? 'warn' : 'run') : live && live.lastResult ? (live.lastOk ? 'ok' : 'error') : '';

  // the draft's head "PROGRAM: A3 · STEP 003 / 010": the step in flight, else the selected step
  const at = cur >= 0 ? cur + 1 : sel.length === 1 && typeof sel[0] === 'number' ? sel[0] + 1 : 0;
  const head = `${t('page.program.title')}: ${name || t('page.program.unsaved')} · ${t('page.run.step')} ${at ? pad3(at) : '—'} / ${pad3(steps.length)}`;
  // the draft's state column: >> on the step in flight, || when paused there
  const runCols = [...columns.map((col) => (col.key === 'n' ? { ...col, align: 'left', render: (_r, i) => pad3(i + 1) } : col)), { key: '_run', label: '', align: 'right',
    render: (_r, i) => html`<span class="pg-run-flight">${i === cur ? (c.paused ? '||' : '>>') : ''}</span>` }];
  const rowClass = (r) => {
    const k = r.type === 'COMMENT' ? 'pg-program-row--comment' : r.type === 'LABEL' ? 'pg-program-row--label' : '';
    return cur >= 0 && steps.indexOf(r) === cur ? `${k} pg-run-row--cur` : k;
  };

  const bigLabel = c.paused ? (c.pausing ? t('action.pausing') : t('action.resume')) : t('action.run');
  const bigOn = running && !c.paused;                          // the draft's green RUN while the program runs

  return html`<div class=${`pg-run-page pg-run-page--${side}${running ? ' pg-run-page--running' : ''}`}>
    <section class="ui-panel pg-run-list">
      <div class="ui-panel__head pg-run-list__head">
        <span class="pg-run-ellipsis pg-run-list__title" title=${head}>${head}</span>
        ${dirty ? html`<${Badge} text=${t('page.program.modified')} kind="warn" />` : null}
        <span class="pg-run-list__count">${t('page.program.steps_n', { n: steps.length })}</span>
      </div>
      ${view ? html`<${ctx.ui.ViewSlot} className="pg-run-view" />` : html`<div class="pg-program-table pg-run-table" ref=${tbox.ref} onClickCapture=${onClickCapture}>
        <${Table} columns=${runCols} rows=${steps} rowKey=${(_r, i) => i} selected=${sel} onSelect=${onSelect}
            activeKey=${cur >= 0 ? cur : null} rowClass=${rowClass} />
      </div>`}
    </section>
    <div class="pg-run-mid">
      <button type="button" class="ui-btn pg-run-3d" onClick=${() => ctx.store.setIn('ui', { run_view3d: !view })}>
        ${view ? t('page.run.show_list') : t('page.run.show_3d')}</button>
      <${Production} ctx=${ctx} rows=${info} what=${what} whatKind=${whatKind} />
    </div>
    <div class="pg-run-keys">
      <button type="button" class="ui-btn pg-run-prog" disabled=${!can.list || !can.open || running} onClick=${openFlow}
              title=${name || t('page.program.unsaved')}>
        <span class="pg-run-ellipsis">${t('page.teach.program', { name: name || t('page.program.unsaved') })}</span></button>
      ${c.paused
        ? html`<button type="button" class="ui-btn ui-btn--primary pg-run-big" disabled=${!c.resume || c.pausing}
                       onClick=${() => ctx.actions.resume()}>${bigLabel}</button>`
        : html`<button type="button" class=${`ui-btn pg-run-big ${bigOn ? 'ui-btn--ok pg-run-big--on' : 'ui-btn--primary'}`} disabled=${!c.run}
                       onClick=${() => ctx.actions.run()}>${bigLabel}</button>`}
      <button type="button" class="ui-btn pg-run-pause" disabled=${!c.pause} onClick=${() => ctx.actions.pause()}>${t('action.pause')}</button>
      <button type="button" class="ui-btn pg-run-one" title=${t('page.program.run_to_tip')} disabled=${!can.runTo || sel.length !== 1}
              onClick=${runToFlow}>${t('page.run.one_step')}</button>
      <span class="pg-run-fill"></span>
      <div class="pg-run-loop">
        <${Toggle} label=${t('page.program.loop')} value=${!!(live && live.loopOn)} disabled=${!can.loop || !live} onChange=${(v) => setLoop({ loop: !!v })} />
        <${NumberField} label=${t('page.program.loop_count')} value=${live ? live.loopCount : 0} min=${0} max=${9999} decimals=${0}
            unit=${t('page.program.unit_times')} disabled=${!can.loop || !live} onChange=${(v) => setLoop({ loop_count: v })} />
      </div>
    </div>
  </div>`;
}

export default {
  id: 'run',
  title: 'page.run.title',
  order: 16,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: RunPage,
};
