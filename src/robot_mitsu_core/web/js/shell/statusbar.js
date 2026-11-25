// shell/statusbar.js - OWNER: UI implementer A.
// The status bar (docs/WEB.md 6): always visible at the top.
//   SIM / REAL / MOCK   from core.sim - the value the core VERIFIED on the wire -
//                       large and coloured; MOCK when the backend is the mock;
//                       "- - -" while there is no state frame (never a guess)
//   core state          the nine states; NO CORE while not connected
//   status line         connection trouble > state frames overdue (STALE) > fault text > monitor-only >
//                       program / job / jog progress (texts of the core as they are)
//   flags               PLC link, servo, E-stop, stopping, watchdog, pause
//   NO TLS              permanent warning when hello.insecure
//   quick buttons       (2026-11-21 pendant layout) control take / release with the holder,
//                       Servo on / off, Reset (in FAULT), Pause / Resume while a program runs
//                       + the theme switch (dark / light, a device setting) of the approved draft
//   user / role badge   opens Login / Logout / Change password
//   connection + gear   state of the link to the core; device settings
//   page block          (amber, right end, as the approved draft) navigation group · open program
// Order left to right as the draft (2026-11-22): mode, state, quick buttons, message, flags, holder,
// account, connection, gear, page block.
import { html, useEffect, useState } from '../lib.js';
import { Button, Led } from '../ui/index.js';
import { canSend, coreState, hasControl, isFault } from '../store.js';
import { ControlButton, NAV, navOf } from './actionbar.js';
import { prefs } from './device.js';

const STATE_CLASS = {
  IDLE: 'idle', JOG: 'busy', MOVING: 'busy', RUNNING: 'busy', PAUSED: 'warn', MONITOR_ONLY: 'warn', CONNECTING: 'warn',
  FAULT: 'fault', DISCONNECTED: 'off',
};

// State frames come at 20 Hz. When none came for STALE_STATE_MS (600 ms, api.js) while the socket is open,
// everything on the screen is old: the ApiClient raises `stale` (store: conn.stale - every control except
// STOP is disabled, the robot is greyed out) and this bar says so at once, with the age in seconds. (The
// client gives the socket up only after STALE_STREAM_MS = 3 s.)

/** -> whole seconds (>= 1) since the last state frame while conn.stale, else 0. */
function useStaleSeconds(ctx) {
  const flag = ctx.useStore((s) => !!s.conn.stale);
  const [secs, setSecs] = useState(0);
  useEffect(() => {
    if (!flag) { setSecs(0); return undefined; }
    const tick = () => {
      const v = Math.max(1, Math.round(ctx.api.staleAgeMs() / 1000));
      setSecs((old) => (old === v ? old : v));
    };
    tick();
    const timer = setInterval(tick, 200);
    return () => clearInterval(timer);
  }, [ctx, flag]);
  return flag ? Math.max(1, secs) : 0;
}

function statusLine(s, t) {
  const st = s.state;
  if (s.conn.status === 'version_mismatch') return { text: t('conn.version_mismatch'), kind: 'error' };
  if (s.conn.status !== 'open') {
    const reason = s.conn.error ? t(`conn.reason.${s.conn.error}`) : '';
    const text = t(`conn.${s.conn.status}`);
    return { text: reason ? `${reason} - ${text}` : text, kind: s.conn.status === 'connecting' && !s.conn.error ? 'warn' : 'error' };
  }
  if (!st) return { text: t('conn.connecting'), kind: 'warn' };
  if (st.core.fault.active) return { text: st.core.fault.text, kind: 'error' };
  if (st.core.state === 'MONITOR_ONLY') return { text: t('status.monitor_only'), kind: 'warn' };
  if (st.program.running) return { text: st.program.pause.note || st.program.text, kind: st.core.state === 'PAUSED' ? 'warn' : '' };
  if (st.job.active) return { text: st.job.text, kind: '' };
  if (st.jog.active) return { text: '', kind: '' };
  if (st.core.state === 'DISCONNECTED') return { text: t('status.plc_off'), kind: '' };
  if (!st.program.last_ok && st.program.last_result) return { text: st.program.last_result, kind: 'warn' };
  if (!st.job.last_ok && st.job.last_result) return { text: st.job.last_result, kind: 'warn' };
  if (!st.jog.last_ok && st.jog.last_message) return { text: st.jog.last_message, kind: 'warn' };
  return { text: '', kind: '' };
}

/** -> the device setting `theme`, re-rendering when it changes. */
function useTheme() {
  const [theme, setTheme] = useState(() => prefs.get('theme'));
  useEffect(() => prefs.subscribe((key, v) => { if (key === 'theme') setTheme(v); }), []);
  return theme;
}

/** Dark / light (the device setting `theme`, as the draft's quick button). A LOCAL control: it stays
 *  enabled while the state frames are stale, so it is not one of the command buttons of .shell-status__quick. */
function ThemeButton({ ctx }) {
  const { t } = ctx;
  const theme = useTheme();
  const layout = ctx.useStore((s) => s.ui.layout);
  if (layout === 'monitor') return null;
  return html`<button type="button" class="ui-btn shell-status__theme" title=${t('settings.theme')}
                      onClick=${() => prefs.set('theme', theme === 'light' ? 'dark' : 'light')}>
    ${theme === 'light' ? t('settings.theme_dark') : t('settings.theme_light')}</button>`;
}

/** The amber block at the right end: the navigation group of the visible page and the open program. */
function PageBlock({ ctx }) {
  const { t } = ctx;
  const tab = ctx.useStore((s) => s.ui.tab);
  const prog = ctx.useStore((s) => (s.state && s.state.program.name) || (s.program && s.program.name) || '');
  const layout = ctx.useStore((s) => s.ui.layout);
  if (layout === 'monitor') return null;
  const g = navOf(tab) || NAV[0];
  const label = t(g.label);
  return html`<span class="shell-status__page" title=${prog ? `${label} · ${prog}` : label}>
    <span>${label}</span>${prog ? html`<span aria-hidden="true">·</span><span class="shell-status__page-prog">${prog}</span>` : null}
  </span>`;
}

/** Servo, Reset, Pause / Resume: the buttons a pendant keeps in reach on every page. */
function QuickButtons({ ctx }) {
  const { t } = ctx;
  const c = ctx.useStore((s) => ({
    servo: canSend(s, 'servo.set'), servoOn: !!(s.state && s.state.plc.flags.servo_on),
    reset: canSend(s, 'reset') && isFault(s), fault: isFault(s),
    pause: canSend(s, 'program.pause'), resume: canSend(s, 'program.resume'),
    running: !!(s.state && s.state.program.running), paused: !!s.state && s.state.core.state === 'PAUSED',
    // a hardware pause is still decelerating: Resume would only be refused ("restart not ready")
    pausing: !!s.state && s.state.program.pause.phase === 'pausing',
    monitor: s.ui.layout === 'monitor',
  }));
  if (c.monitor) return null;
  return html`<span class="shell-status__quick">
    ${c.running ? (c.paused
      ? html`<${Button} label=${c.pausing ? t('action.pausing') : t('action.resume')} kind="primary" disabled=${!c.resume || c.pausing}
                       onClick=${() => ctx.actions.resume()} />`
      : html`<${Button} label=${t('action.pause')} kind="warn" disabled=${!c.pause} onClick=${() => ctx.actions.pause()} />`) : null}
    <${Button} label=${c.servoOn ? t('action.servo_off') : t('action.servo_on')} kind=${c.servoOn ? 'ok' : ''} disabled=${!c.servo}
               onClick=${() => ctx.cmd('servo.set', { on: !c.servoOn })} />
    <${Button} label=${t('action.reset')} kind=${c.fault ? 'danger' : ''} disabled=${!c.reset}
               onClick=${() => ctx.cmd('reset', {}, { timeoutMs: 3000 })} />
    <${ControlButton} ctx=${ctx} />
  </span>`;
}

export function StatusBar({ ctx, onAccount, onSettings }) {
  const { t } = ctx;
  const conn = ctx.useStore((s) => s.conn);
  const state = ctx.useStore((s) => (s.conn.status === 'open' || s.conn.status === 'version_mismatch' ? coreState(s) : ''));
  const sim = ctx.useStore((s) => (s.state ? s.state.core.sim : null));
  const stale = useStaleSeconds(ctx);
  const line0 = ctx.useStore((s) => statusLine(s, t));
  const line1 = stale && conn.status === 'open' ? { text: t('conn.stale', { s: stale }), kind: 'error' } : line0;
  // E-stop / FAULT: the message turns into the draft's red alarm row - inside the bar, so that it never takes
  // height from the page (the jog pad must stay at the screen edge without a scroll bar)
  const alarm = ctx.useStore((s) => (s.conn.status === 'open' && s.state
    ? (s.state.plc.flags.estop ? 'estop' : s.state.core.fault.active ? 'fault' : '') : ''));
  const line = alarm && !stale && !line1.text && alarm === 'estop' ? { text: t('status.estop'), kind: 'error' } : line1;
  const link = ctx.useStore((s) => (s.state ? s.state.plc.link : ''));
  const flags = ctx.useStore((s) => (s.state ? s.state.plc.flags : null));
  const insecure = ctx.useStore((s) => !!(s.hello && s.hello.insecure));
  const holder = ctx.useStore((s) => (s.state && s.state.control.held ? s.state.control.user : ''));
  const mine = ctx.useStore(hasControl);
  const linked = conn.status === 'open' || conn.status === 'version_mismatch';
  // SIM / REAL is shown only once the core has said which it is.
  const mode = conn.mock ? 'mock' : !linked || sim === null ? 'unknown' : sim ? 'sim' : 'real';
  const f = linked && flags ? flags : {};
  const who = conn.role === 'none' || !conn.user ? t('status.login') : `${conn.user} · ${t(`role.${conn.role}`)}`;
  return html`<header class="shell-status" data-mode=${mode} data-stale=${stale ? String(stale) : null}>
    <span class=${`shell-mode shell-mode--${mode}`} title=${t(`mode.${mode}_title`)} role="status">${t(`mode.${mode}`)}</span>
    <span class=${`shell-state shell-state--${state ? STATE_CLASS[state] || 'off' : 'off'}`}>${state ? t(`state.${state}`) : t('state.offline')}</span>
    <${QuickButtons} ctx=${ctx} />
    <${ThemeButton} ctx=${ctx} />
    <span class=${`shell-status__text${line.kind ? ` shell-status__text--${line.kind}` : ''}${alarm && !stale && line.text ? ' shell-status__text--alarm' : ''}`}
          title=${line.text} role=${alarm ? 'alert' : null}>${line.text}</span>
    <span class="shell-status__flags">
      <${Led} on=${linked && (link === 'online' || link === 'lost' || link === 'connecting')} label=${t('status.plc')}
              kind=${link === 'lost' ? 'error' : link === 'connecting' ? 'warn' : ''} />
      ${f.estop ? html`<${Led} on=${true} label=${t('status.estop')} kind="error" />` : null}
      ${f.stopping ? html`<${Led} on=${true} label=${t('status.stopping')} kind="warn" />` : null}
      ${f.hb_trip ? html`<${Led} on=${true} label=${t('status.watchdog')} kind="error" />` : null}
      ${f.pause_latched ? html`<${Led} on=${true} label=${t('status.pause')} kind="warn" />` : null}
      ${insecure ? html`<span class="ui-badge ui-badge--warn" title=${t('status.insecure_title')}>${t('status.insecure')}</span>` : null}
    </span>
    <span class=${`shell-status__holder${mine ? ' shell-status__holder--mine' : ''}`}>${linked
      ? (holder ? t('status.control', { user: holder }) : t('status.control_none')) : ''}</span>
    <button type="button" class="ui-btn shell-status__btn" title=${t('status.account')} onClick=${onAccount}>${who}</button>
    <span class=${`shell-conn shell-conn--${conn.status === 'open' ? (stale ? 'connecting' : 'open') : conn.status === 'connecting' ? 'connecting' : 'closed'}`}
          title=${t(`conn.${conn.status}`)} role="img" aria-label=${t(`conn.${conn.status}`)}></span>
    <button type="button" class="ui-btn shell-status__btn shell-status__btn--icon" title=${t('status.settings')}
            aria-label=${t('status.settings')} onClick=${onSettings}>⚙</button>
    <${PageBlock} ctx=${ctx} />
  </header>`;
}
