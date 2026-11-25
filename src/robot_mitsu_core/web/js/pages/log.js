// pages/log.js - OWNER: UI implementer B1.
// The message log (the event frames the store keeps, newest first, with a
// level filter) and the motion log (start / stop the CSV recording, list and
// download the saved files).
//
// In a wide box the two sit side by side; in a narrow one a switch shows one
// of them - two tables stacked would need a scroll inside a scroll.
import { html, useEffect, useMemo, useRef, useState } from '../lib.js';
import { Badge, Button, Led, Section, Table } from '../ui/index.js';
import { canSend } from '../store.js';
import { Segmented, Why, clockText, dateText, downloadUrl, fmt, lastEvent, useBoxMm, useMounted } from './lib/b1_common.js';

const LEVELS = ['info', 'warn', 'error'];
const SIDE_BY_SIDE_MM = 114;
const FULL_COLUMNS_MM = 100;
const MAX_ROWS = 500;
const HISTORY_LIMIT = 1000;            // docs/API.md log.history: limit 1..1000
const LEVEL_KIND = { info: '', warn: 'warn', error: 'error' };

function Messages({ ctx }) {
  const { t } = ctx;
  const events = ctx.useStore((s) => s.events);
  const level = ctx.useStore((s) => (LEVELS.includes(s.ui.log_level) ? s.ui.log_level : 'info'));
  const open = ctx.useStore((s) => s.conn.status === 'open');
  const [older, setOlder] = useState([]);
  const [ref, box] = useBoxMm(ctx);

  // The store keeps the newest 500 events of ALL levels. With a filter on, ask the core for its own ring of
  // warnings and errors, which a looping program cannot push out (docs/API.md 4.2 "History").
  useEffect(() => {
    if (level === 'info' || !open) { setOlder([]); return undefined; }
    let gone = false;
    ctx.api.command('log.history', { limit: HISTORY_LIMIT, min_level: 'warn' })
      .then((d) => { if (!gone) setOlder(Array.isArray(d.events) ? d.events : []); })
      .catch((e) => { if (!gone) ctx.toast.warn(t('page.log.history_failed', { text: (e && e.text) || String(e) })); });
    return () => { gone = true; };
  }, [level, open]);

  // While a filter is on, every warning / error that was seen stays in the list: the store drops its oldest
  // events when 500 newer ones of ANY level arrived, and the reason of a stop must not scroll away behind
  // the step messages of a looping program while the operator is looking at it.
  const kept = useRef(new Map());
  const rows = useMemo(() => {
    const want = (e) => (level === 'info' ? true : level === 'warn' ? e.level !== 'info' : e.level === 'error');
    if (level === 'info') {
      kept.current = new Map();
      const all = new Map();
      for (const e of events) all.set(e.seq, e);
      return [...all.values()].sort((x, y) => y.seq - x.seq).slice(0, MAX_ROWS);         // newest first
    }
    const bySeq = kept.current;
    for (const e of older) if (e.level !== 'info') bySeq.set(e.seq, e);
    for (const e of events) if (e.level !== 'info') bySeq.set(e.seq, e);
    if (bySeq.size > 2 * HISTORY_LIMIT) {                                                // bounded: keep the newest
      kept.current = new Map([...bySeq.entries()].sort((x, y) => y[0] - x[0]).slice(0, HISTORY_LIMIT));
    }
    return [...kept.current.values()].filter(want).sort((x, y) => y.seq - x.seq).slice(0, MAX_ROWS);   // newest first
  }, [events, older, level]);

  const badge = (e) => html`<${Badge} text=${t(`page.log.level.${LEVELS.includes(e.level) ? e.level : 'info'}`)} kind=${LEVEL_KIND[e.level] || ''} />`;
  const columns = box.w >= FULL_COLUMNS_MM
    ? [{ key: 't', label: t('page.log.col.time'), width: 'calc(21 * var(--mm))', render: (e) => html`<span class="pg-log-time">${clockText(e.t)}</span>` },
       { key: 'level', label: t('page.log.col.level'), width: 'calc(15 * var(--mm))', render: badge },
       { key: 'source', label: t('page.log.col.source'), width: 'calc(13 * var(--mm))' },
       { key: 'text', label: t('page.log.col.text'), render: (e) => html`<span class="pg-log-text">${e.text}</span>` }]
    : [{ key: 'text', label: t('page.log.col.text'),
         render: (e) => html`<span class="pg-log-text"><span class="pg-log-time">${clockText(e.t)}</span> ${badge(e)} ${e.text}</span>` }];
  const rowClass = (e) => (e.level === 'error' ? 'pg-log-row--error' : e.level === 'warn' ? 'pg-log-row--warn' : '');

  return html`<div class="pg-log-pane pg-log-pane--messages" ref=${ref}>
    <div class="pg-log-bar">
      <${Segmented} cls="pg-log-seg" value=${level} onChange=${(v) => ctx.store.setIn('ui', { log_level: v })}
                    options=${LEVELS.map((l) => ({ value: l, label: t(`page.log.filter.${l}`) }))} />
      <span class="pg-log-count">${t('page.log.count', { n: rows.length })}</span>
    </div>
    <div class="pg-log-table">
      <${Table} columns=${columns} rows=${rows} rowKey="seq" rowClass=${rowClass} />
    </div>
  </div>`;
}

function MotionLog({ ctx }) {
  const { t } = ctx;
  const mounted = useMounted();
  const ml = ctx.useStore((s) => (s.state ? { active: s.state.motion_log.active, saving: s.state.motion_log.saving, rows: s.state.motion_log.rows } : null));
  const can = ctx.useStore((s) => ({ start: canSend(s, 'motionlog.start'), stop: canSend(s, 'motionlog.stop'), list: canSend(s, 'motionlog.list') }));
  const mock = ctx.useStore((s) => s.conn.mock);
  const last = ctx.useStore((s) => lastEvent(s, 'motion_log'));
  const [files, setFiles] = useState(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const active = !!ml && ml.active;
  const saving = !!ml && ml.saving;

  const load = () => ctx.api.command('motionlog.list', {})
    .then((d) => { if (mounted.current) { setFiles(Array.isArray(d.files) ? d.files : []); setError(''); } })
    .catch((e) => { if (mounted.current) setError((e && e.text) || String(e)); });
  // on entry, when the connection opens, after every motion_log event and when saving ends
  useEffect(() => { if (can.list) load(); }, [can.list, last ? last.seq : 0, saving]);

  const send = async (cmd) => {
    if (busy) return;
    setBusy(true);
    try { await ctx.cmd(cmd, {}); } finally { if (mounted.current) setBusy(false); }
  };
  const download = (f) => { if (!downloadUrl(f.url, f.name, mock)) ctx.toast.error(t('page.log.bad_url', { name: f.name })); };

  const failed = last && last.data && last.data.ok === false;
  const columns = [
    { key: 'name', label: t('page.log.motion.file'), render: (f) => html`<span class="pg-log-file">
        <span class="pg-log-filename">${f.name}</span>
        <span class="pg-log-filemeta">${t('page.log.motion.meta', { kb: fmt(f.size / 1024, 1), date: dateText(f.mtime) })}</span></span>` },
    { key: 'get', label: '', align: 'right', render: (f) => html`<span class="pg-log-dl"><${Button} label=${t('page.log.motion.download')} onClick=${() => download(f)} /></span>` },
  ];
  return html`<div class="pg-log-pane pg-log-pane--motion">
    <${Section} title=${t('page.log.motion.title')}>
     <div class="pg-log-stack">
      <div class="pg-log-bar">
        <${Led} on=${active} kind="out" label=${active ? t('page.log.motion.recording', { rows: ml.rows }) : saving ? t('page.log.motion.saving') : t('page.log.motion.idle')} />
      </div>
      <div class="pg-log-bar">
        <${Button} label=${t('page.log.motion.start')} kind="primary" disabled=${!can.start || active || busy} onClick=${() => send('motionlog.start')} />
        <${Button} label=${t('page.log.motion.stop')} disabled=${!can.stop || !active || busy} onClick=${() => send('motionlog.stop')} />
        <${Button} label=${t('page.log.motion.refresh')} disabled=${!can.list} onClick=${load} />
      </div>
      <${Why} ctx=${ctx} cmd="motionlog.start" cls="pg-log-why" />
      ${last ? html`<p class=${`pg-log-result${failed ? ' pg-log-result--error' : ''}`} role="status">${last.text}</p>` : null}
      ${error ? html`<p class="pg-log-result pg-log-result--error" role="alert">${t('page.log.motion.list_failed', { text: error })}</p>` : null}
     </div>
    <//>
    <div class="pg-log-table">
      ${files && files.length === 0 ? html`<p class="pg-log-empty">${t('page.log.motion.none')}</p>`
        : html`<${Table} columns=${columns} rows=${files || []} rowKey="name" />`}
    </div>
  </div>`;
}

function LogPage({ ctx }) {
  const { t } = ctx;
  const [ref, box] = useBoxMm(ctx);
  const view = ctx.useStore((s) => (s.ui.log_view === 'motion' ? 'motion' : 'messages'));
  const both = box.w >= SIDE_BY_SIDE_MM;
  return html`<div class=${`pg-log-root${both ? ' pg-log-root--both' : ''}`} ref=${ref}>
    ${both ? null : html`<${Segmented} cls="pg-log-seg" value=${view} onChange=${(v) => ctx.store.setIn('ui', { log_view: v })}
        options=${[{ value: 'messages', label: t('page.log.view.messages') }, { value: 'motion', label: t('page.log.view.motion') }]} />`}
    ${both || view === 'messages' ? html`<${Messages} ctx=${ctx} />` : null}
    ${both || view === 'motion' ? html`<${MotionLog} ctx=${ctx} />` : null}
  </div>`;
}

export default {
  id: 'log',
  title: 'page.log.title',
  order: 80,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: LogPage,
};
