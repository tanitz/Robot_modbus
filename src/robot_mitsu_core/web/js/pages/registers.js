// pages/registers.js - OWNER: UI implementer B1.
// The live PLC register table (docs/API.md monitor.registers): targets
// D100-D123, status D200-D221, the jog word D126 and the command word D124
// bit by bit, the CT block, and Last_Reject with its decoded text.
//
// Polling: one request at a time, the next one POLL_MS after the reply
// (<= 4 Hz, the API allows 5), ERROR_RETRY_MS after a failure. It runs only while this page is mounted (the
// shell unmounts a hidden tab), the browser window is visible, the command
// is allowed in the current core state and the operator has not paused it.
import { html, useEffect, useState } from '../lib.js';
import { Badge, Button, Table } from '../ui/index.js';
import { canSend, coreState } from '../store.js';
import { DASH, Segmented, fmt, refusalKey, rejectText, stateText, useBoxMm, usePageVisible } from './lib/b1_common.js';

const POLL_MS = 250;
const ERROR_RETRY_MS = 2000;
const REPLY_TIMEOUT_MS = 2000;
const GROUPS = ['all', 't', 's', 'j', 'b', 'c'];           // key prefixes of docs/API.md: t. s. j. b. c.
const WIDE_MM = 112;                                       // all seven columns
const MEDIUM_MM = 78;                                      // name, address, raw, value

/** Poll monitor.registers while `enabled`. -> { data, error, polling } */
function useRegisters(ctx, enabled) {
  const [data, setData] = useState(null);
  const [error, setError] = useState('');
  useEffect(() => {
    if (!enabled) return undefined;
    let gone = false;
    let timer = null;
    const tick = async () => {
      let failed = false;
      try {
        const d = await ctx.api.command('monitor.registers', {}, { timeoutMs: REPLY_TIMEOUT_MS });
        if (gone) return;
        setData(d);
        setError('');
      } catch (e) {
        if (gone) return;
        failed = true;
        setError((e && e.text) || String(e));          // shown in the status line
      }
      // after a failure the next try waits: a refusal is audited by the core, 4 a second would flood its log
      timer = setTimeout(tick, failed ? ERROR_RETRY_MS : POLL_MS);
    };
    tick();
    return () => { gone = true; clearTimeout(timer); };
  }, [enabled]);
  return { data, error };
}

function RegistersPage({ ctx }) {
  const { t } = ctx;
  const visible = usePageVisible();
  const allowed = ctx.useStore((s) => canSend(s, 'monitor.registers'));
  const whyKey = ctx.useStore((s) => refusalKey(s, 'monitor.registers', 'viewer', false));
  const state = ctx.useStore(coreState);
  const paused = ctx.useStore((s) => !!s.ui.registers_paused);
  const group = ctx.useStore((s) => (GROUPS.includes(s.ui.registers_group) ? s.ui.registers_group : 'all'));
  const frame = ctx.useStore((s) => (s.state ? { reject: s.state.plc.last_reject, valid: s.state.plc.valid } : null));
  const polling = visible && allowed && !paused;
  const { data, error } = useRegisters(ctx, polling);
  const [ref, box] = useBoxMm(ctx);

  const rows = data && Array.isArray(data.rows) ? data.rows : [];
  const shown = group === 'all' ? rows : rows.filter((r) => typeof r.key === 'string' && r.key.startsWith(`${group}.`));

  // Last_Reject: the table's own answer while it is live, else the value of the state frame.
  const live = polling && data && !error;
  let rejCode = null;
  let rejText = '';
  if (live && data.last_reject) {
    rejCode = data.last_reject.code;
    rejText = data.last_reject.text || rejectText(t, rejCode);       // text of the core, shown as it is
  } else if (frame && frame.valid) {
    rejCode = frame.reject;
    rejText = rejectText(t, rejCode);
  }

  const status = !allowed ? t(whyKey || 'page.b1.why.state', { state: stateText(t, state) })
    : paused ? t('page.registers.paused')
    : !visible ? t('page.registers.hidden')
    : error ? t('page.registers.error', { text: error })
    : data ? t('page.registers.age', { ms: fmt(data.age_ms, 0) }) : t('page.registers.waiting');

  const name = { key: 'name', label: t('page.registers.col.name') };
  const address = { key: 'address', label: t('page.registers.col.address') };
  const raw = { key: 'raw', label: t('page.registers.col.raw'), align: 'right' };
  const value = { key: 'value', label: t('page.registers.col.value'), align: 'right' };
  const columns = box.w >= WIDE_MM
    ? [name, { key: 'dir', label: t('page.registers.col.dir') }, address, { key: 'type', label: t('page.registers.col.type') },
       { key: 'unit', label: t('page.registers.col.unit') }, raw, value]
    : box.w >= MEDIUM_MM ? [name, address, raw, value]
    : [{ ...name, render: (r) => html`<span class="pg-registers-two"><span>${r.name}</span><span class="pg-registers-sub">${r.address}</span></span>` }, value];
  const rowClass = (r) => (r.key === 'c.last_reject' && r.raw !== '0' && r.raw !== DASH ? 'pg-registers-row--bad'
    : r.type === 'BIT' && r.raw === '1' ? 'pg-registers-row--on' : '');

  return html`<div class="pg-registers-root" ref=${ref}>
    <div class="pg-registers-head">
      <span class="pg-registers-reject">
        <span class="pg-registers-label">${t('page.registers.last_reject')}</span>
        <${Badge} text=${rejCode === null ? DASH : String(rejCode)} kind=${rejCode === null ? '' : rejCode === 0 ? 'ok' : 'error'} />
        <span class=${`pg-registers-rejtext${rejCode ? ' pg-registers-rejtext--bad' : ''}`}>${rejCode === null ? '' : rejText}</span>
      </span>
      <p class=${`pg-registers-status${!allowed || error ? ' pg-registers-status--warn' : ''}`} role="status">${status}</p>
    </div>
    <div class="pg-registers-bar">
      <${Segmented} cls="pg-registers-groups" value=${group} onChange=${(v) => ctx.store.setIn('ui', { registers_group: v })}
                    options=${GROUPS.map((g) => ({ value: g, label: t(`page.registers.group.${g}`) }))} />
      <${Button} label=${t(paused ? 'page.registers.resume' : 'page.registers.pause')} disabled=${!allowed}
                 onClick=${() => ctx.store.setIn('ui', { registers_paused: !paused })} />
    </div>
    <div class=${`pg-registers-table${live ? '' : ' pg-registers-table--stale'}`}>
      <${Table} columns=${columns} rows=${shown} rowKey="key" rowClass=${rowClass} />
    </div>
  </div>`;
}

export default {
  id: 'registers',
  title: 'page.registers.title',
  order: 70,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: RegistersPage,
};
