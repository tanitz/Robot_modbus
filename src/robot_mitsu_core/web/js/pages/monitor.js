// pages/monitor.js - OWNER: UI implementer B1.
// Monitor: J1-J6 with limit bars (warning zone and limit zone at both ends),
// the tool pose, the PLC flags and the core flags. Read-only: it is also the
// page of the monitor-only layout (< 600 px), so it reflows down to one column.
import { html } from '../lib.js';
import { Badge, Led, Section, Value } from '../ui/index.js';
import { coreState, isSim } from '../store.js';
import { DASH, clamp, fmt, rejectText, round, stateText, useBoxMm } from './lib/b1_common.js';

const FALLBACK_LABELS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
const POSE_AXES = ['x', 'y', 'z', 'rx', 'ry', 'rz'];
const NARROW_MM = 64;

/** One joint: name, lower limit, bar with the zones and the position marker, upper limit, value. */
function JointRow({ t, name, deg, zone, limits, warn, hit }) {
  const lo = limits ? limits[0] : null;
  const hi = limits ? limits[1] : null;
  const span = limits ? hi - lo : 0;
  const have = deg !== null && span > 0;
  const pct = (v) => `${clamp((v / span) * 100, 0, 50)}%`;
  const pos = have ? `${clamp(((deg - lo) / span) * 100, 0, 100)}%` : '0%';
  const zero = span > 0 && lo < 0 && hi > 0 ? `${((0 - lo) / span) * 100}%` : null;
  return html`<div class="pg-monitor-jrow">
    <span class="pg-monitor-jname">${name}</span>
    <span class="pg-monitor-jlim pg-monitor-jlim--lo">${limits ? fmt(lo, 0) : DASH}</span>
    <div class="pg-monitor-bar" role="meter" aria-label=${name} aria-valuemin=${limits ? lo : 0} aria-valuemax=${limits ? hi : 0}
         aria-valuenow=${have ? deg : ''} title=${t('page.monitor.bar_title', { name })}>
      ${span > 0 ? html`
        <span class="pg-monitor-bar-warn pg-monitor-bar--lo" style=${`--w:${pct(warn)}`}></span>
        <span class="pg-monitor-bar-hit pg-monitor-bar--lo" style=${`--w:${pct(hit)}`}></span>
        <span class="pg-monitor-bar-warn pg-monitor-bar--hi" style=${`--w:${pct(warn)}`}></span>
        <span class="pg-monitor-bar-hit pg-monitor-bar--hi" style=${`--w:${pct(hit)}`}></span>` : null}
      ${zero ? html`<span class="pg-monitor-bar-zero" style=${`--pos:${zero}`}></span>` : null}
      ${have ? html`<span class="pg-monitor-bar-mark" style=${`--pos:${pos}`}></span>` : null}
    </div>
    <span class="pg-monitor-jlim">${limits ? fmt(hi, 0) : DASH}</span>
    <span class="pg-monitor-jval"><${Value} value=${deg === null ? DASH : fmt(deg, 2, true)} unit=${t('page.b1.unit.deg')} zone=${deg === null ? 0 : zone} /></span>
  </div>`;
}

function Joints({ ctx }) {
  const { t } = ctx;
  const robot = ctx.useStore((s) => (s.hello ? s.hello.robot : null));
  const valid = ctx.useStore((s) => !!s.state && s.state.joints.valid);
  const deg = ctx.useStore((s) => (s.state ? s.state.joints.deg.map((v) => round(v, 2)) : null));
  const zone = ctx.useStore((s) => (s.state ? s.state.joints.zone : null));
  const labels = robot ? robot.labels : FALLBACK_LABELS;
  const worst = valid && zone ? Math.max(...zone) : 0;
  const note = !valid ? html`<${Badge} text=${t('page.monitor.no_positions')} kind="warn" />`
    : worst === 2 ? html`<${Badge} text=${t('page.monitor.at_limit')} kind="error" />`
    : worst === 1 ? html`<${Badge} text=${t('page.monitor.near_limit')} kind="warn" />` : null;
  return html`<${Section} title=${t('page.monitor.joints')} actions=${note}>
    <div class="pg-monitor-joints">
      ${labels.map((name, i) => html`<${JointRow} key=${name} t=${t} name=${name}
          deg=${valid && deg ? deg[i] : null} zone=${zone ? zone[i] : 0}
          limits=${robot ? robot.limits_deg[i] : null} warn=${robot ? robot.limit_warn_deg : 5} hit=${robot ? robot.limit_hit_deg : 1} />`)}
    </div>
  <//>`;
}

function Pose({ ctx }) {
  const { t } = ctx;
  const pose = ctx.useStore((s) => (s.state && s.state.tcp.valid
    ? [...s.state.tcp.pos_mm, ...s.state.tcp.rpy_deg].map((v) => round(v, 2)) : null));
  const note = pose ? null : html`<${Badge} text=${t('page.monitor.no_pose')} kind="warn" />`;
  return html`<${Section} title=${t('page.monitor.tcp')} actions=${note}>
    <div class="pg-monitor-pose">
      ${POSE_AXES.map((axis, i) => html`<span class="pg-monitor-posecell" key=${axis}>
        <${Value} label=${t(`page.b1.axis.${axis}`)} value=${pose ? fmt(pose[i], 2, true) : DASH}
                  unit=${t(i < 3 ? 'page.b1.unit.mm' : 'page.b1.unit.deg')} /></span>`)}
    </div>
  <//>`;
}

function PlcFlags({ ctx }) {
  const { t } = ctx;
  const f = ctx.useStore((s) => (s.state ? s.state.plc.flags : null));
  const p = ctx.useStore((s) => (s.state ? {
    link: s.state.plc.link, valid: s.state.plc.valid, alarm: s.state.plc.alarm, hb: s.state.plc.heartbeat_ok,
    owner: s.state.plc.ct_owner, active: s.state.plc.ct_active, reject: s.state.plc.last_reject,
  } : null));
  const on = (name) => !!(f && p && p.valid && f[name]);
  const led = (key, value, kind = '') => html`<span class="pg-monitor-flag" key=${key}><${Led} on=${value} kind=${kind} label=${t(`page.monitor.flag.${key}`)} /></span>`;
  const stale = !p || !p.valid;
  return html`<${Section} title=${t('page.monitor.plc_flags')}
                         actions=${stale ? html`<${Badge} text=${t('page.monitor.plc_stale')} kind="warn" />` : null}>
    <div class="pg-monitor-flags">
      ${led('link', !!p && p.link === 'online')}
      ${led('module_ready', on('module_ready'))}
      ${led('servo_on', on('servo_on'))}
      ${led('manual_mode', on('manual_mode'))}
      ${led('forced_stop_released', on('forced_stop_released'))}
      ${led('heartbeat_ok', !!p && p.hb)}
      ${led('estop', on('estop'), 'error')}
      <span class="pg-monitor-flag"><${Led} on=${!stale && p.alarm !== 0} kind="error"
          label=${!stale && p.alarm !== 0 ? t('page.monitor.flag.alarm_code', { code: p.alarm }) : t('page.monitor.flag.alarm')} /></span>
      ${led('hb_trip', on('hb_trip'), 'error')}
      ${led('stopping', on('stopping'), 'warn')}
      ${led('pause_latched', on('pause_latched'), 'warn')}
      ${led('pause_ready', on('pause_ready'))}
      ${led('jog_active', on('jog_active'))}
      ${led('start_request', on('start_request'))}
      ${led('stop_request', on('stop_request'), 'warn')}
      ${led('reset_request', on('reset_request'))}
      ${led('ct_owner', !!p && p.valid && p.owner)}
      ${led('ct_active', !!p && p.valid && p.active)}
      ${led('any_busy', on('any_busy'), 'warn')}
      ${led('proto34', on('proto34'))}
    </div>
    ${p && p.valid && p.reject !== 0 ? html`<div class="pg-monitor-notes"><p class="pg-monitor-note pg-monitor-note--error">
        ${t('page.monitor.last_reject', { code: p.reject, text: rejectText(t, p.reject) })}</p></div>` : null}
  <//>`;
}

const STATE_KIND = { IDLE: 'ok', FAULT: 'error', DISCONNECTED: 'warn', CONNECTING: 'warn', MONITOR_ONLY: 'warn' };

function CoreFlags({ ctx }) {
  const { t } = ctx;
  const state = ctx.useStore(coreState);
  const sim = ctx.useStore(isSim);
  const mock = ctx.useStore((s) => s.conn.mock);
  const c = ctx.useStore((s) => (s.state ? {
    fault: s.state.core.fault.active ? s.state.core.fault.text : '', monitorOnly: s.state.plc.monitor_only,
    moveit: s.state.moveit.ready, conflict: s.state.moveit.conflict, tcp: s.state.tcp.valid, joints: s.state.joints.valid,
    held: s.state.control.held, holder: s.state.control.user, clients: s.state.clients,
    running: s.state.program.running, jog: s.state.jog.active, job: s.state.job.active,
    logging: s.state.motion_log.active,
  } : null));
  const mode = mock ? html`<${Badge} text=${t('page.monitor.mode_mock')} kind="sim" />`
    : sim === null ? null
    : sim ? html`<${Badge} text=${t('page.monitor.mode_sim')} kind="sim" />` : html`<${Badge} text=${t('page.monitor.mode_real')} kind="real" />`;
  const led = (key, value, kind = '') => html`<span class="pg-monitor-flag" key=${key}><${Led} on=${!!value} kind=${kind} label=${t(`page.monitor.core.${key}`)} /></span>`;
  return html`<${Section} title=${t('page.monitor.core_flags')}
                         actions=${html`<span class="pg-monitor-badges">${mode}<${Badge} text=${stateText(t, state)} kind=${STATE_KIND[state] || ''} /></span>`}>
    <div class="pg-monitor-flags">
      ${led('joints_valid', c && c.joints)}
      ${led('tcp_valid', c && c.tcp)}
      ${led('moveit_ready', c && c.moveit)}
      ${led('moveit_conflict', c && c.conflict, 'error')}
      ${led('monitor_only', c && c.monitorOnly, 'warn')}
      ${led('program_running', c && c.running)}
      ${led('jog_active', c && c.jog)}
      ${led('job_active', c && c.job)}
      ${led('motion_log', c && c.logging, 'out')}
    </div>
    <div class="pg-monitor-notes">
      <p class="pg-monitor-note">${c && c.held ? t('page.monitor.control_held', { user: c.holder }) : t('page.monitor.control_free')}
        ${' '}${t('page.monitor.clients', { n: c ? c.clients : 0 })}</p>
      ${c && c.fault ? html`<p class="pg-monitor-note pg-monitor-note--error" role="alert">${c.fault}</p>` : null}
    </div>
  <//>`;
}

function MonitorPage({ ctx }) {
  const [ref, box] = useBoxMm(ctx);
  // below this width the two limit numbers beside each bar are left out (the bar and the value stay)
  const narrow = box.w > 0 && box.w < NARROW_MM;
  const layout = ctx.useStore((s) => s.ui.layout);    // 2026-11-21: the 3D view stands beside the read-outs (not in the monitor-only layout)
  return html`<div class=${`pg-monitor-root ui-scroll${narrow ? ' pg-monitor-root--narrow' : ''}`} ref=${ref}>
    <div class="pg-monitor-col pg-monitor-col--values">
      <${Joints} ctx=${ctx} />
      <${Pose} ctx=${ctx} />
    </div>
    <div class="pg-monitor-col pg-monitor-col--flags">
      <${CoreFlags} ctx=${ctx} />
      <${PlcFlags} ctx=${ctx} />
    </div>
    ${layout === 'monitor' ? null : html`<${ctx.ui.ViewSlot} className="pg-monitor-view" />`}
  </div>`;
}

export default {
  id: 'monitor',
  title: 'page.monitor.title',
  order: 10,
  minRole: 'viewer',
  dock: 'panel',
  monitor: true,
  component: MonitorPage,
};
