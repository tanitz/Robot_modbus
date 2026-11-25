// pages/connection.js - OWNER: UI implementer B1.
// PLC connection: link state, SIM / REAL, connect / disconnect, the stored
// connection settings (IP / port / unit id / auto-connect), the PLC I/O
// statistics, the run-time settings of the core and - for engineers - the
// effective configuration (read-only).
//
// Role rules (docs/API.md 5.4, 5.13): an operator connects with the STORED
// settings (plc.connect {}); only an engineer who holds the control token may
// change a setting (settings.set), and only while nothing moves. A setting is
// sent the moment it is entered - the page keeps no unsaved draft, because a
// page is unmounted when its tab is left.
import { html, useEffect, useState } from '../lib.js';
import { Badge, Button, NumberField, Section, Table, TextField, Toggle } from '../ui/index.js';
import { canSend, coreState, isSim, roleAtLeast } from '../store.js';
import { DASH, Why, fmt, lastEvent, lastEventSeq, round, useMounted } from './lib/b1_common.js';

const LINK_KIND = { online: 'ok', connecting: 'warn', lost: 'error', disconnected: '' };
const MOTION_STATES = ['JOG', 'MOVING', 'RUNNING', 'PAUSED'];
// docs/API.md settings.set ranges
// servo_max_dps is kept by the core exactly as sent (FC10 / PAR-4): the field
// shows and re-enters up to 6 decimals (33.333333), never a 3-decimal rounding.
const SERVO_MAX_DECIMALS = 6;
const exact = (v) => (typeof v === 'number' && Number.isFinite(v) ? String(Number(v.toFixed(SERVO_MAX_DECIMALS))) : '—');
const RANGE = { plc_port: [1, 65535], plc_unit_id: [0, 255], servo_max_dps: [1, 100], default_speed_pct: [1, 100], cart_speed_mms_default: [1, 250] };

/** A host the core may be given: an IPv4 address (each part 0..255), an IPv6 address or a DNS name. */
function validHost(text) {
  if (!text || text.length > 253 || !/^[A-Za-z0-9.:-]+$/.test(text)) return false;
  if (/^[0-9.]+$/.test(text)) {
    const parts = text.split('.');
    return parts.length === 4 && parts.every((p) => /^\d{1,3}$/.test(p) && Number(p) <= 255);
  }
  return true;
}

function flatten(obj, prefix, out) {
  for (const [k, v] of Object.entries(obj || {})) {
    const key = prefix ? `${prefix}.${k}` : k;
    if (v && typeof v === 'object' && !Array.isArray(v)) flatten(v, key, out);
    else out.push({ key, value: typeof v === 'string' ? v : JSON.stringify(v) });
  }
  return out;
}

function LinkPanel({ ctx }) {
  const { t } = ctx;
  const mounted = useMounted();
  const plc = ctx.useStore((s) => (s.state ? {
    link: s.state.plc.link, ip: s.state.plc.ip, port: s.state.plc.port, unit: s.state.plc.unit, auto: s.state.plc.auto_connect,
    monitorOnly: s.state.plc.monitor_only,
  } : null));
  const sim = ctx.useStore(isSim);
  const configuredSim = ctx.useStore((s) => (s.hello ? s.hello.sim : null));
  const mock = ctx.useStore((s) => s.conn.mock);
  const can = ctx.useStore((s) => ({ connect: canSend(s, 'plc.connect'), disconnect: canSend(s, 'plc.disconnect') }));
  const disconnected = ctx.useStore((s) => coreState(s) === 'DISCONNECTED');
  const result = ctx.useStore((s) => lastEvent(s, 'plc_connect'));
  const [busy, setBusy] = useState(false);

  const send = async (cmd) => {
    if (busy) return;
    setBusy(true);
    try {
      if (cmd === 'plc.disconnect' && MOTION_STATES.includes(coreState(ctx.store.get()))) {
        const yes = await ctx.dialog.confirm({ title: t('page.connection.disconnect'), text: t('page.connection.disconnect_moving'),
                                               okLabel: t('page.connection.disconnect'), danger: true });
        if (!yes) return;
      }
      await ctx.cmd(cmd, {});
    } finally {
      if (mounted.current) setBusy(false);
    }
  };

  const mode = mock ? html`<${Badge} text=${t('page.connection.mode_mock')} kind="sim" />`
    : sim === null ? html`<${Badge} text=${DASH} />`
    : sim ? html`<${Badge} text=${t('page.connection.mode_sim')} kind="sim" />` : html`<${Badge} text=${t('page.connection.mode_real')} kind="real" />`;
  const link = plc ? plc.link : 'disconnected';
  return html`<${Section} title=${t('page.connection.link')}>
   <div class="pg-connection-stack">
    <div class="pg-connection-badges">
      <${Badge} text=${t(`page.connection.link.${LINK_KIND[link] === undefined ? 'disconnected' : link}`)} kind=${LINK_KIND[link] || ''} />
      ${mode}
      ${plc && plc.monitorOnly ? html`<${Badge} text=${t('page.connection.monitor_only')} kind="warn" />` : null}
    </div>
    <div class="pg-connection-facts">
      <span class="pg-connection-line">${plc ? t('page.connection.in_force', { ip: plc.ip, port: plc.port, unit: plc.unit }) : t('page.connection.no_state')}</span>
      <span class="pg-connection-line">${plc ? t(plc.auto ? 'page.connection.auto_on' : 'page.connection.auto_off') : ''}</span>
    </div>
    ${sim !== null && configuredSim !== null && sim !== configuredSim
      ? html`<p class="pg-connection-line pg-connection-line--warn" role="alert">${t(sim ? 'page.connection.sim_mismatch_sim' : 'page.connection.sim_mismatch_real')}</p>` : null}
    ${plc && plc.monitorOnly ? html`<p class="pg-connection-line pg-connection-line--warn">${t('page.connection.monitor_only_hint')}</p>` : null}
    <div class="pg-connection-actions">
      <${Button} label=${t('page.connection.connect')} kind="primary" disabled=${!can.connect || busy} onClick=${() => send('plc.connect')} />
      <${Button} label=${t('page.connection.disconnect')} disabled=${!can.disconnect || busy} onClick=${() => send('plc.disconnect')} />
    </div>
    <${Why} ctx=${ctx} cmd=${disconnected ? 'plc.connect' : 'plc.disconnect'} cls="pg-connection-why" />
    ${result ? html`<p class=${`pg-connection-line${result.level === 'error' ? ' pg-connection-line--error' : ''}`} role="status">${result.text}</p>` : null}
   </div>
  <//>`;
}

function Stats({ ctx }) {
  const { t } = ctx;
  const v = ctx.useStore((s) => (s.state ? {
    valid: s.state.plc.valid, period: round(s.state.plc.io.status_period_ms, 1), rtt: round(s.state.plc.io.status_rtt_ms, 1),
    worst: round(s.state.plc.io.max_cycle_ms, 0), errors: s.state.plc.io.errors, queue: s.state.plc.io.queue_depth,
    reconnects: s.state.plc.io.reconnects, age: round(s.state.plc.age_ms, 0), ack: round(s.state.plc.last_ack_ms, 1),
    ioAge: round(s.state.plc.io_age_ms, 0), ioValid: s.state.plc.io_valid, clients: s.state.clients,
  } : null));
  const ms = t('page.b1.unit.ms');
  const cell = (key, value, unit = '', warn = false) => html`<span class="pg-connection-stat" key=${key}>
    <span class="pg-connection-statname">${t(`page.connection.stat.${key}`)}</span>
    <span class=${`pg-connection-statval${warn ? ' pg-connection-statval--warn' : ''}`}>${unit && value !== DASH ? t('page.b1.value_unit', { value, unit }) : value}</span></span>`;
  const n = (x, d = 0) => (v && v.valid ? fmt(x, d) : DASH);
  return html`<${Section} title=${t('page.connection.stats')}
                         actions=${v && v.valid ? null : html`<${Badge} text=${t('page.connection.no_status')} kind="warn" />`}>
    <div class="pg-connection-stats">
      ${cell('period', n(v && v.period, 1), ms)}
      ${cell('rtt', n(v && v.rtt, 1), ms)}
      ${cell('worst', n(v && v.worst), ms)}
      ${cell('age', n(v && v.age), ms)}
      ${cell('ack', n(v && v.ack, 1), ms)}
      ${cell('io_age', v && v.ioValid ? fmt(v.ioAge, 0) : DASH, ms)}
      ${cell('errors', n(v && v.errors), '', !!v && v.valid && v.errors > 0)}
      ${cell('queue', n(v && v.queue))}
      ${cell('reconnects', n(v && v.reconnects), '', !!v && v.valid && v.reconnects > 0)}
      ${cell('clients', v ? fmt(v.clients, 0) : DASH)}
    </div>
  <//>`;
}

function ConnectionPage({ ctx }) {
  const { t } = ctx;
  const mounted = useMounted();
  const open = ctx.useStore((s) => s.conn.status === 'open');
  const role = ctx.useStore((s) => s.conn.role);
  const engineer = ctx.useStore((s) => roleAtLeast(s, 'engineer'));
  const canSet = ctx.useStore((s) => canSend(s, 'settings.set'));
  const configuredSim = ctx.useStore((s) => (s.hello ? s.hello.sim : null));
  const changed = ctx.useStore((s) => lastEventSeq(s, ['settings_changed']));
  const [data, setData] = useState(null);            // reply of settings.get
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);

  const load = () => ctx.api.command('settings.get', {})
    .then((d) => { if (mounted.current) { setData(d); setError(''); } })
    .catch((e) => { if (mounted.current) setError((e && e.text) || String(e)); });
  // on entry, after a (re)connect or a change of role, and whenever anybody changed a setting
  useEffect(() => { if (open) load(); }, [open, role, changed]);

  const settings = data && data.settings ? data.settings : null;
  const apply = async (patch) => {
    if (busy) return;
    setBusy(true);
    try {
      const d = await ctx.cmd('settings.set', patch);
      if (d && d.settings && mounted.current) setData((old) => ({ ...(old || {}), settings: d.settings }));
    } finally {
      if (mounted.current) setBusy(false);
    }
  };
  const applyHost = (text) => {
    const host = String(text).trim();
    if (!validHost(host)) { ctx.toast.error(t('page.connection.bad_ip', { text: host })); return; }
    apply({ plc_ip: host });
  };
  const applyServoMax = async (v) => {
    const yes = await ctx.dialog.confirm({
      title: t('page.connection.set.servo_max_dps'),
      text: t('page.connection.servo_max_confirm', { from: exact(settings.servo_max_dps), to: exact(v) }), danger: true,
    });
    if (yes) apply({ servo_max_dps: v });
  };
  const off = !canSet || !settings || busy;
  const val = (key) => (settings ? settings[key] : undefined);
  const config = data && data.config ? flatten(data.config, '', []) : [];

  return html`<div class="pg-connection-root ui-scroll">
    <div class="pg-connection-col">
      <${LinkPanel} ctx=${ctx} />
      <${Section} title=${t('page.connection.plc_settings')}>
       <div class="pg-connection-stack">
        <div class="pg-connection-form">
          <${TextField} label=${t('page.connection.set.plc_ip')} value=${settings ? settings.plc_ip : ''} maxLength=${253} disabled=${off} onChange=${applyHost} />
          <${NumberField} label=${t('page.connection.set.plc_port')} value=${val('plc_port')} min=${RANGE.plc_port[0]} max=${RANGE.plc_port[1]}
                          decimals=${0} disabled=${off} onChange=${(v) => apply({ plc_port: v })} />
          <${NumberField} label=${t('page.connection.set.plc_unit_id')} value=${val('plc_unit_id')} min=${RANGE.plc_unit_id[0]} max=${RANGE.plc_unit_id[1]}
                          decimals=${0} disabled=${off} onChange=${(v) => apply({ plc_unit_id: v })} />
        </div>
        <div class="pg-connection-toggle">
          <${Toggle} label=${t('page.connection.set.plc_auto_connect')} value=${!!val('plc_auto_connect')} disabled=${off}
                     onChange=${(v) => apply({ plc_auto_connect: v })} />
        </div>
        <p class="pg-connection-line">${t(configuredSim ? 'page.connection.settings_hint_sim' : 'page.connection.settings_hint')}</p>
        <${Why} ctx=${ctx} cmd="settings.set" role="engineer" cls="pg-connection-why" />
        ${error ? html`<p class="pg-connection-line pg-connection-line--error" role="alert">${t('page.connection.settings_failed', { text: error })}</p>` : null}
       </div>
      <//>
    </div>
    <div class="pg-connection-col">
      <${Stats} ctx=${ctx} />
      <${Section} title=${t('page.connection.core_settings')}>
        <div class="pg-connection-form">
          <${NumberField} label=${t('page.connection.set.default_speed_pct')} value=${val('default_speed_pct')} min=${RANGE.default_speed_pct[0]}
                          max=${RANGE.default_speed_pct[1]} decimals=${0} unit=${t('page.b1.unit.pct')} disabled=${off}
                          onChange=${(v) => apply({ default_speed_pct: v })} />
          <${NumberField} label=${t('page.connection.set.cart_speed_mms_default')} value=${val('cart_speed_mms_default')}
                          min=${RANGE.cart_speed_mms_default[0]} max=${RANGE.cart_speed_mms_default[1]} decimals=${1}
                          unit=${t('page.b1.unit.mms')} disabled=${off} onChange=${(v) => apply({ cart_speed_mms_default: v })} />
          <${NumberField} label=${t('page.connection.set.servo_max_dps')} value=${val('servo_max_dps')} min=${RANGE.servo_max_dps[0]}
                          max=${RANGE.servo_max_dps[1]} decimals=${SERVO_MAX_DECIMALS} trim=${true} unit=${t('page.b1.unit.dps')} disabled=${off} onChange=${applyServoMax} />
        </div>
      <//>
    </div>
    <div class="pg-connection-config">
      <${Section} title=${t('page.connection.config')}>
        ${!engineer ? html`<p class="pg-connection-line">${t('page.connection.config_engineer')}</p>`
          : config.length === 0 ? html`<p class="pg-connection-line">${t('page.connection.config_empty')}</p>`
          : html`<${Table} columns=${[{ key: 'key', label: t('page.connection.config_key') }, { key: 'value', label: t('page.connection.config_value') }]}
                           rows=${config} rowKey="key" />`}
      <//>
    </div>
  </div>`;
}

export default {
  id: 'connection',
  title: 'page.connection.title',
  order: 90,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: ConnectionPage,
};
