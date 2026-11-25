// pages/vars.js - OWNER: UI implementer B2.
// The variables page - the old GUI's "Vars" tab: the integer variables D0-D15
// a program counts with (SET_VAR writes, IF compares). The core owns the
// values; every change is saved and mirrored, best effort, to the PLC at
// D(1000+n) (hello.limits.var_plc_base).
//
// Layout (the approved pendant draft): LEFT a panel - its header says what the
// variables are and whether the PLC mirror is fine - holding a grid of
// 16 tiles, D0-D7 in the first column and D8-D15 in the second - each shows
// Dn, its name, a kind line ("counter · target 10000") and the value large;
// a tap selects (ui.vars_sel). RIGHT the selected variable: header, name, the
// value very large, the counter progress / pallet position, the steps of the
// open program that use it; under it the large amber Set value… and the other
// controls in pairs. A narrow box (< 110 mm) stacks
// the two parts and scrolls inside the page root.
//
// Metadata (name / kind / target / show on Run) comes from `vars.meta.list`
// (lib/vars_meta.js) and is changed with `vars.meta.set` (engineer); values
// with `vars.set` / `vars.reset` (operator, not while RUNNING). Every control
// is enabled exactly when canSend() of its command allows it.
//
// The mirror line says whether the PLC copy can be trusted: link online,
// MONITOR-ONLY (nothing is written), not connected (mirrored at the next
// connect), or the last failed mirror write.
import { html, useMemo } from '../lib.js';
import { canSend } from '../store.js';
import { send, clock, useBoxMm } from './lib/b2_common.js';
import { useVarsMeta, metaOf, varNameCheck, VAR_KINDS, VAR_NAME_MAX, VAR_TARGET_MAX } from './lib/vars_meta.js';

const USED_LIST_MAX = 5;
const STACK_BELOW_MM = 110;

/** "counter · target 10000" / "pallet · 12 places" / "value". */
function kindLine(t, m) {
  if (m.kind === 'counter') return m.target > 0 ? t('page.vars.kindline_counter', { target: m.target }) : t('page.vars.kindline_counter_none');
  if (m.kind === 'pallet') return m.target > 0 ? t('page.vars.kindline_pallet', { target: m.target }) : t('page.vars.kindline_pallet_none');
  return t('page.vars.kindline_value');
}

/** The rows of the open program that read or write D{index}: SET_VAR, and IF on a variable. */
export function stepsUsing(steps, index) {
  const out = [];
  (Array.isArray(steps) ? steps : []).forEach((s, row) => {
    if (!s || s.var_index !== index) return;
    if (s.type === 'SET_VAR' || (s.type === 'IF' && s.if_src === 'var')) out.push({ row: row + 1, type: s.type });
  });
  return out;
}

function Tile({ ctx, i, value, meta, selected, base, onSelect }) {
  const t = ctx.t;
  const name = meta.name;
  return html`<button type="button" class=${`pg-vars-tile${selected ? ' pg-vars-tile--sel' : ''}${meta.show_on_run ? ' pg-vars-tile--run' : ''}`}
      data-var=${i} aria-pressed=${selected ? 'true' : 'false'}
      title=${`${t('page.vars.tile_tip', { n: i, name, plc: base + i })}${meta.show_on_run ? ` · ${t('page.vars.on_run_tip')}` : ''}`}
      onClick=${() => onSelect(i)}>
    <span class="pg-vars-tile-id">${t('page.vars.name', { n: i })}</span>
    <span class=${`pg-vars-tile-name${name ? '' : ' pg-vars-tile-name--none'}`}>${name || t('page.vars.no_name')}</span>
    <span class="pg-vars-tile-value">${value === null ? '—' : String(value)}</span>
    <span class="pg-vars-tile-kind">${kindLine(t, meta)}</span>
  </button>`;
}

function VarsPage({ ctx }) {
  const { Button, Led, Toggle } = ctx.ui;
  const t = ctx.t;
  const vars = ctx.useStore((s) => (s.state && Array.isArray(s.state.vars) ? s.state.vars : null));
  const limits = ctx.useStore((s) => (s.hello ? s.hello.limits : null));
  const plc = ctx.useStore((s) => (s.state ? { link: s.state.plc.link, monitorOnly: s.state.plc.monitor_only } : null));
  const can = ctx.useStore((s) => ({ set: canSend(s, 'vars.set'), reset: canSend(s, 'vars.reset'), meta: canSend(s, 'vars.meta.set') }));
  const running = ctx.useStore((s) => !!(s.state && s.state.program.running));
  const events = ctx.useStore((s) => s.events);
  const steps = ctx.useStore((s) => (s.program ? s.program.steps : null));
  const selRaw = ctx.useStore((s) => s.ui.vars_sel);
  const vm = useVarsMeta(ctx);
  const box = useBoxMm(ctx);

  const count = (limits && limits.var_count) || 16;
  const range = (limits && limits.var_range) || [-32768, 32767];
  const base = limits && Number.isInteger(limits.var_plc_base) ? limits.var_plc_base : 1000;
  const values = Array.from({ length: count }, (_, i) => (vars && Number.isInteger(vars[i]) ? vars[i] : null));
  const sel = Number.isInteger(selRaw) && selRaw >= 0 && selRaw < count ? selRaw : 0;
  const select = (i) => ctx.store.setIn('ui', { vars_sel: i });
  const value = values[sel];
  const meta = metaOf(vm, sel);
  const metaKnown = !!vm;

  // The newest of: a failed mirror write, a (re)connect that mirrored everything again.
  const mirrorFail = useMemo(() => {
    for (let i = events.length - 1; i >= 0; i -= 1) {
      const e = events[i];
      if (e.code === 'var_mirror_fail') return e;
      if (e.code === 'link_online' || (e.code === 'plc_connect' && e.data && e.data.ok)) return null;
    }
    return null;
  }, [events]);

  let mirror = { on: false, kind: '', text: t('page.vars.mirror_unknown') };
  if (plc) {
    if (plc.monitorOnly) mirror = { on: true, kind: 'warn', text: t('page.vars.mirror_monitor') };
    else if (plc.link !== 'online') mirror = { on: false, kind: '', text: t('page.vars.mirror_offline') };
    else if (mirrorFail) {
      mirror = { on: true, kind: 'warn', text: t('page.vars.mirror_failed', { time: clock(mirrorFail.t), text: mirrorFail.text }) };
    } else mirror = { on: true, kind: '', text: t('page.vars.mirror_ok', { from: base, to: base + count - 1 }) };
  }

  const used = useMemo(() => stepsUsing(steps, sel), [steps, sel]);
  let usedText = t('page.vars.used_none');
  if (used.length) {
    const list = used.slice(0, USED_LIST_MAX).map((u) => t('page.vars.step_ref', u)).join(', ');
    usedText = used.length > USED_LIST_MAX ? t('page.vars.used_by_more', { list, n: used.length - USED_LIST_MAX })
      : t('page.vars.used_by', { list });
  }

  // ---- value commands (vars.set / vars.reset) ----
  const setVar = async (index, v) => {
    if (!Number.isInteger(v) || v < range[0] || v > range[1]) {     // the keypad checks too; never send a bad value
      ctx.toast.error(t('page.vars.range', { min: range[0], max: range[1] }));
      return;
    }
    await send(ctx, 'vars.set', { index, value: v });
  };
  const askValue = async () => {
    const v = await ctx.keypad.number({ title: t('page.vars.set_value_title', { n: sel }), value: value ?? 0,
                                        min: range[0], max: range[1], decimals: 0 });
    if (v !== null && v !== undefined) await setVar(sel, v);
  };
  const resetOne = async () => {
    const yes = await ctx.dialog.confirm({ title: t('page.vars.reset_one_title', { n: sel }),
                                           text: t('page.vars.reset_one_text', { n: sel, value: value ?? '—' }),
                                           okLabel: t('page.vars.reset_one'), danger: true });
    if (yes) await setVar(sel, 0);
  };
  const resetAll = async () => {
    const yes = await ctx.dialog.confirm({ title: t('page.vars.reset_title'), text: t('page.vars.reset_text', { last: count - 1 }),
                                           okLabel: t('page.vars.reset'), danger: true });
    if (yes) await send(ctx, 'vars.reset', {});
  };

  // ---- metadata commands (vars.meta.set) ----
  const setMeta = (patch) => send(ctx, 'vars.meta.set', { index: sel, ...patch });
  const askName = async () => {
    const typed = await ctx.keyboard.text({ title: t('page.vars.rename_title', { n: sel, max: VAR_NAME_MAX }),
                                            value: meta.name, maxLength: 2 * VAR_NAME_MAX });
    if (typed === null || typed === undefined) return;
    const c = varNameCheck(typed);
    if (c.problem) { ctx.toast.error(t(c.problem)); return; }
    if (c.name !== meta.name) await setMeta({ name: c.name });
  };
  const nextKind = VAR_KINDS[(VAR_KINDS.indexOf(meta.kind) + 1) % VAR_KINDS.length];
  const askTarget = async () => {
    const v = await ctx.keypad.number({
      title: t(meta.kind === 'pallet' ? 'page.vars.target_title_pallet' : 'page.vars.target_title_counter', { n: sel }),
      value: meta.target, min: 0, max: VAR_TARGET_MAX, decimals: 0,
    });
    if (v === null || v === undefined) return;
    if (!Number.isInteger(v) || v < 0 || v > VAR_TARGET_MAX) { ctx.toast.error(t('page.vars.range', { min: 0, max: VAR_TARGET_MAX })); return; }
    if (v !== meta.target) await setMeta({ target: v });
  };

  // ---- the read-out of the selected variable ----
  let progress = null;
  if (meta.kind === 'counter') {
    if (meta.target > 0 && value !== null) {
      const pct = Math.max(0, Math.min(100, (value / meta.target) * 100));
      const text = value >= meta.target ? t('page.vars.counter_done', { value, target: meta.target })
        : t('page.vars.counter_progress', { value, target: meta.target, left: meta.target - value });
      progress = html`<div class="pg-vars-progress">
        <div class="pg-vars-progress-text">${text}</div>
        <div class="pg-vars-bar" role="progressbar" aria-valuemin="0" aria-valuemax=${meta.target} aria-valuenow=${value}>
          <div class=${`pg-vars-bar-fill${value >= meta.target ? ' pg-vars-bar-fill--done' : ''}`} style=${`--w:${pct.toFixed(1)}%`}></div>
        </div>
      </div>`;
    } else if (meta.target <= 0) progress = html`<div class="pg-vars-progress"><div class="pg-vars-progress-text">${t('page.vars.counter_no_target')}</div></div>`;
  } else if (meta.kind === 'pallet') {
    let text = t('page.vars.pallet_no_size');
    if (meta.target > 0 && value !== null) {
      text = value >= 1 && value <= meta.target ? t('page.vars.pallet_position', { value, target: meta.target })
        : t('page.vars.pallet_outside', { value, target: meta.target });
    }
    progress = html`<div class="pg-vars-progress"><div class="pg-vars-progress-text">${text}</div></div>`;
  }

  const stacked = box.w > 0 && box.w < STACK_BELOW_MM;
  const valueOff = !can.set || value === null;
  const metaOff = !can.meta || !metaKnown;
  const order = Array.from({ length: count }, (_, i) => i);

  return html`<div class="pg-vars-root ui-scroll" ref=${box.ref}>
    <div class=${`pg-vars-page${stacked ? ' pg-vars-page--stacked' : ''}`}>
      <div class="ui-panel pg-vars-list">
        <div class="ui-panel__head pg-vars-list-head">
          <span class="pg-vars-list-title">${t('page.vars.panel_head', { last: count - 1, from: base, to: base + count - 1 })}</span>
          <span class="pg-vars-mirror" title=${mirror.text}><${Led} on=${mirror.on} kind=${mirror.kind} label=${mirror.text} /></span>
        </div>
        <div class="pg-vars-grid">
          ${order.map((i) => html`<${Tile} key=${i} ctx=${ctx} i=${i} value=${values[i]} meta=${metaOf(vm, i)} selected=${i === sel}
                                           base=${base} onSelect=${select} />`)}
        </div>
      </div>
      <div class="pg-vars-detail" data-var=${sel}>
        <div class="ui-panel pg-vars-info">
          <div class="pg-vars-head">${t('page.vars.head', { n: sel, plc: base + sel, kind: t(`page.vars.kind_caps_${meta.kind}`) })}</div>
          <div class=${`pg-vars-dname${meta.name ? '' : ' pg-vars-dname--none'}`} title=${meta.name}>${meta.name || t('page.vars.no_name')}</div>
          <div class="pg-vars-big">${value === null ? '—' : String(value)}</div>
          <div class="pg-vars-progress-slot">${progress}</div>
          <div class="pg-vars-used" title=${usedText}>${usedText}</div>
          <div class="pg-vars-note">${running && !can.set ? t('page.vars.note_running') : t('page.vars.note', { from: base, to: base + count - 1 })}</div>
        </div>
        <div class="pg-vars-set">
          <${Button} label=${t('page.vars.set_value')} title=${t('page.vars.set_value_tip')} kind="primary" disabled=${valueOff} onClick=${askValue} />
        </div>
        <div class="pg-vars-pair">
          <${Button} label=${t('page.vars.minus_one')} title=${t('page.vars.minus_tip', { n: sel })}
                     disabled=${valueOff || value <= range[0]} onClick=${() => setVar(sel, value - 1)} />
          <${Button} label=${t('page.vars.plus_one')} title=${t('page.vars.plus_tip', { n: sel })}
                     disabled=${valueOff || value >= range[1]} onClick=${() => setVar(sel, value + 1)} />
        </div>
        <div class="pg-vars-pair">
          <${Button} label=${t('page.vars.rename')} title=${t('page.vars.rename_tip', { n: sel })} disabled=${metaOff} onClick=${askName} />
          <${Button} label=${t('page.vars.kind_btn', { kind: t(`page.vars.kind_${meta.kind}`) })} title=${t('page.vars.kind_tip')}
                     disabled=${metaOff} onClick=${() => setMeta({ kind: nextKind })} />
        </div>
        <div class="pg-vars-pair">
          <${Button} label=${t('page.vars.set_target')} title=${t('page.vars.set_target_tip')}
                     disabled=${metaOff || meta.kind === 'value'} onClick=${askTarget} />
          <div class="pg-vars-run" title=${t('page.vars.on_run_tip')}>
            <${Toggle} value=${meta.show_on_run} label=${t('page.vars.show_on_run')} disabled=${metaOff}
                       onChange=${(on) => setMeta({ show_on_run: on })} />
          </div>
        </div>
        <div class="pg-vars-pair">
          <${Button} label=${t('page.vars.reset_one')} title=${t('page.vars.reset_one_tip', { n: sel })} kind="danger"
                     disabled=${valueOff} onClick=${resetOne} />
          <${Button} label=${t('page.vars.reset')} title=${t('page.vars.reset_tip')} disabled=${!can.reset} onClick=${resetAll} />
        </div>
      </div>
    </div>
  </div>`;
}

export default {
  id: 'vars',
  title: 'page.vars.title',
  order: 50,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: VarsPage,
};
