// pages/io.js - OWNER: UI implementer B1.
// Digital I/O: inputs X0..X15 as indicators, outputs Y0..Y15 as toggles. An
// output is written only after an in-page confirmation (docs/API.md
// io.set_output). The shown level is always the one the PLC reports
// (plc.y), never an optimistic guess. Indices are 0..15 = Modbus address
// 0..15, labelled like the old GUI (OPEN_ISSUES C1).
// Look (2026-11-22 pendant draft, I/O screen): an info line on top, then two
// panels side by side - INPUTS (read only) and OUTPUTS (tap to switch) - each
// a 2-column grid of rows filled column first (X0..X7 | X8..X15), every row
// with a mono ON / OFF pill. A narrow box stacks the two panels.
// The pill's word is drawn from data-text (CSS), so a cell's text stays its
// name alone (X3 / Y3): the selftests find the cells by that text.
import { html, useState } from '../lib.js';
import { Badge } from '../ui/index.js';
import { canSend, coreState } from '../store.js';
import { refusalKey, stateText, useBoxMm, useMounted } from './lib/b1_common.js';

const SIDE_MM = 110;       // from this box width on the two panels stand side by side (2 x ~52 mm)
const WIDE_STACK_MM = 100; // stacked panels: 4 columns of ~23 mm from this width on, else 2
const NARROW_MM = 55;      // below this a panel has one column

function Pill({ t, on, valid }) {
  const lit = valid && on;
  const word = t(lit ? 'page.io.on' : 'page.io.off');
  // ui-led--on marks a lit input for the page selftest (it looks for it, as it did on the old Led)
  return html`<span class=${`ui-pill pg-io-pill${lit ? ' ui-pill--on ui-led--on' : ''}`} data-text=${word}
                    role="img" aria-label=${word}></span>`;
}

function IoPage({ ctx }) {
  const { t } = ctx;
  const count = ctx.useStore((s) => (s.hello ? s.hello.limits.io_count : 16));
  const x = ctx.useStore((s) => (s.state ? s.state.plc.x : 0));
  const y = ctx.useStore((s) => (s.state ? s.state.plc.y : 0));
  const valid = ctx.useStore((s) => !!s.state && s.state.plc.io_valid);
  const can = ctx.useStore((s) => canSend(s, 'io.set_output'));
  const why = ctx.useStore((s) => refusalKey(s, 'io.set_output'));
  const state = ctx.useStore(coreState);
  const [pending, setPending] = useState(-1);          // the output whose confirmation / write is under way
  const mounted = useMounted();
  const [ref, box] = useBoxMm(ctx);
  const side = box.w === 0 || box.w >= SIDE_MM;
  const cols = side ? 2 : (box.w >= WIDE_STACK_MM ? 4 : box.w >= NARROW_MM ? 2 : 1);
  const rows = Math.max(1, Math.ceil(count / cols));
  const indices = Array.from({ length: count }, (_, i) => i);
  const bit = (mask, i) => ((mask >> i) & 1) === 1;
  const last = Math.max(0, count - 1);

  const toggle = async (index, on) => {
    if (pending >= 0) return;
    setPending(index);
    try {
      const name = t('page.io.y_name', { n: index });
      const yes = await ctx.dialog.confirm({
        title: t('page.io.confirm_title'),
        text: t(on ? 'page.io.confirm_on' : 'page.io.confirm_off', { name }),
        okLabel: t(on ? 'page.io.switch_on' : 'page.io.switch_off', { name }),
        danger: on,
      });
      if (!yes) return;
      // the core state may have changed while the question was open
      const s = ctx.store.get();
      if (!canSend(s, 'io.set_output')) {
        ctx.toast.warn(t(refusalKey(s, 'io.set_output') || 'page.b1.why.state', { state: stateText(t, coreState(s)) }));
        return;
      }
      await ctx.cmd('io.set_output', { index, on });
    } finally {
      if (mounted.current) setPending(-1);
    }
  };

  // the info line of the draft: why the outputs are locked, else how to use the page
  const info = can && !valid ? { cls: 'pg-io-why', text: t('page.io.stale_hint') }
    : why ? { cls: 'pg-io-why', text: t(why, { state: stateText(t, state) }) }
      : { cls: 'pg-io-hint', text: t('page.io.hint') };
  const grid = `pg-io-grid${valid ? '' : ' pg-io-grid--stale'}`;
  const gridStyle = `--pg-io-cols:${cols};--pg-io-rows:${rows}`;
  const stale = valid ? null : html`<${Badge} text=${t('page.io.stale')} kind="warn" />`;

  return html`<div class=${`pg-io-root ui-scroll${side ? '' : ' pg-io-root--stack'}`} ref=${ref}>
    <div class="pg-io-top">
      <p class=${`pg-io-info ${info.cls}`} role="status">${info.text}</p>
    </div>
    <div class="pg-io-panels">
      <section class="ui-panel pg-io-panel">
        <header class="ui-panel__head pg-io-head">
          <h3 class="pg-io-title">${t('page.io.inputs_head', { first: t('page.io.x_name', { n: 0 }), last: t('page.io.x_name', { n: last }) })}</h3>${stale}
        </header>
        <div class=${grid} style=${gridStyle}>
          ${indices.map((i) => html`<span class="pg-io-x" key=${i}>
            <${Pill} t=${t} on=${bit(x, i)} valid=${valid} /><span class="pg-io-id">${t('page.io.x_name', { n: i })}</span></span>`)}
        </div>
      </section>
      <section class="ui-panel pg-io-panel">
        <header class="ui-panel__head pg-io-head">
          <h3 class="pg-io-title">${t('page.io.outputs_head', { first: t('page.io.y_name', { n: 0 }), last: t('page.io.y_name', { n: last }) })}</h3>${stale}
        </header>
        <div class=${grid} style=${gridStyle}>
          ${indices.map((i) => {
            const on = valid && bit(y, i);
            return html`<span class="pg-io-y" key=${i}>
              <button type="button" class="ui-btn" role="switch" aria-checked=${on ? 'true' : 'false'}
                      disabled=${!can || !valid || pending >= 0} onClick=${() => toggle(i, !on)}>
                <span class="pg-io-id">${t('page.io.y_name', { n: i })}</span><${Pill} t=${t} on=${on} valid=${valid} />
              </button></span>`;
          })}
        </div>
      </section>
    </div>
  </div>`;
}

export default {
  id: 'io',
  title: 'page.io.title',
  order: 60,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: IoPage,
};
