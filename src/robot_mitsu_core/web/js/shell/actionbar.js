// shell/actionbar.js - OWNER: UI implementer A.
// The bottom bar (docs/WEB.md 6), "teach pendant" layout of 2026-11-21: the
// navigation keys F1 TEACH ... F8 SETTINGS (also the keyboard keys F1-F8) and
// STOP at the right end. Control take / release, Servo, Reset and Pause /
// Resume moved to the status bar (statusbar.js uses ControlButton / Holder
// from here); Run is on the RUN page (ctx.actions, still the ONE
// implementation). In the monitor-only layout the bar holds the holder's name
// and STOP, nothing else.
//
// STOP fires on pointerdown (not on click), is never disabled, works for
// every role with or without the control token, in every state, also while a
// dialog is open (the dialog layer cannot reach this bar). It is a plain
// element outside every disabled / busy logic of the bar.
import { html, useEffect, useRef, useState } from '../lib.js';
import { Button } from '../ui/index.js';
import { canSend, hasControl } from '../store.js';

/** The navigation groups, in key order. A group shows its first page the role may see (or the one it
 *  showed last); a group of several pages gets sub-tabs above the page (app.js). */
export const NAV = [
  { id: 'teach', key: 'F1', label: 'nav.teach', pages: ['teach', 'program', 'jog'] },
  { id: 'run', key: 'F2', label: 'nav.run', pages: ['run'] },
  { id: 'points', key: 'F3', label: 'nav.points', pages: ['points'] },
  { id: 'io', key: 'F4', label: 'nav.io', pages: ['io'] },
  { id: 'vars', key: 'F5', label: 'nav.vars', pages: ['vars'] },
  { id: 'log', key: 'F6', label: 'nav.log', pages: ['log'] },
  { id: 'monitor', key: 'F7', label: 'nav.monitor', pages: ['monitor', 'registers'] },
  { id: 'settings', key: 'F8', label: 'nav.settings', pages: ['connection', 'users'] },
];
/** -> the group of a page id, or null. */
export function navOf(pageId) { return NAV.find((g) => g.pages.includes(pageId)) || null; }
const lastInGroup = {};

function StopButton({ ctx }) {
  const ref = useRef(null);
  const [fired, setFired] = useState(false);
  useEffect(() => {
    const el = ref.current;
    let timer = null;
    const fire = (e) => {
      e.preventDefault();
      ctx.actions.stop();
      setFired(true);
      clearTimeout(timer);
      timer = setTimeout(() => setFired(false), 400);
    };
    const onDown = (e) => { if (e.button === undefined || e.button === 0) fire(e); };
    const onKey = (e) => { if ((e.key === 'Enter' || e.key === ' ') && !e.repeat) fire(e); };
    const swallow = (e) => e.preventDefault();
    el.addEventListener('pointerdown', onDown);
    el.addEventListener('keydown', onKey);
    el.addEventListener('contextmenu', swallow);
    return () => {
      clearTimeout(timer);
      el.removeEventListener('pointerdown', onDown);
      el.removeEventListener('keydown', onKey);
      el.removeEventListener('contextmenu', swallow);
    };
  }, []);
  return html`<button ref=${ref} type="button" class=${`ui-btn ui-btn--stop shell-action__stop${fired ? ' ui-btn--fired' : ''}`}>${ctx.t('action.stop')}</button>`;
}

export function Holder({ ctx }) {
  const { t } = ctx;
  const c = ctx.useStore((s) => (s.state && s.state.control.held ? { user: s.state.control.user, mine: hasControl(s) } : { user: '', mine: false }));
  const name = !c.user ? t('action.control_none') : c.mine ? t('action.control_you', { user: c.user }) : c.user;
  return html`<span class=${`shell-action__holder${c.mine ? ' shell-action__holder--mine' : ''}`} title=${name}>
    <span class="ui-small">${t('action.control')}</span><span class="shell-action__holder-name">${name}</span>
  </span>`;
}

export function ControlButton({ ctx }) {
  const { t } = ctx;
  const c = ctx.useStore((s) => ({
    mine: hasControl(s),
    other: !!s.state && s.state.control.held && !hasControl(s) ? s.state.control.user || '?' : '',
    canTake: canSend(s, 'control.take'), canRelease: canSend(s, 'control.release'), engineer: s.conn.role === 'engineer',
  }));
  if (c.mine) return html`<${Button} label=${t('action.release')} disabled=${!c.canRelease} onClick=${() => ctx.cmd('control.release', {})} />`;
  if (c.other && c.engineer) {
    const takeover = async () => {
      const ok = await ctx.dialog.confirm({ title: t('action.takeover_title'), text: t('action.takeover_text', { user: c.other }),
                                            okLabel: t('action.takeover'), danger: true });
      if (ok) ctx.cmd('control.take', { force: true });
    };
    return html`<${Button} label=${t('action.takeover')} disabled=${!c.canTake} onClick=${takeover} />`;
  }
  // held by somebody else and this client may not take it over: the holder's name is next to the button
  return html`<${Button} label=${t('action.take')} kind="primary" disabled=${!c.canTake || !!c.other} onClick=${() => ctx.cmd('control.take', {})} />`;
}

export function ActionBar({ ctx, pages = [], page = null, onTab }) {
  const { t } = ctx;
  const layout = ctx.useStore((s) => s.ui.layout);
  const stopFailed = ctx.useStore((s) => !!s.ui.stopFailed);
  const monitor = layout === 'monitor';
  const ids = pages.map((p) => p.id);
  if (page) { const g = navOf(page.id); if (g) lastInGroup[g.id] = page.id; }
  const go = (g) => {
    const avail = g.pages.filter((id) => ids.includes(id));
    if (!avail.length || !onTab) return;
    // 2026-12-08: the key of the group that is ALREADY open steps to its next view and wraps round
    // (F1: program + jog -> program only -> 3D + jog -> ...); from another group it opens the view shown last
    const here = page ? avail.indexOf(page.id) : -1;
    if (here >= 0) { if (avail.length > 1) onTab(avail[(here + 1) % avail.length]); return; }
    const last = lastInGroup[g.id];
    onTab(avail.includes(last) ? last : avail[0]);
  };
  // the keyboard keys F1..F8 (a teach pendant's function keys); never while a dialog or the login form is up
  useEffect(() => {
    if (monitor) return undefined;
    const onKey = (e) => {
      const i = /^F([1-8])$/.exec(e.key);
      if (!i || e.altKey || e.ctrlKey || e.metaKey || e.repeat) return;
      if (document.querySelector('.ui-dialog, .shell-login')) return;
      e.preventDefault();
      go(NAV[Number(i[1]) - 1]);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  });
  const active = page ? navOf(page.id) : null;
  return html`<footer class=${`shell-action${monitor ? '' : ' shell-action--nav'}`}>
    ${stopFailed ? html`<div class="shell-stop-failed" role="alert">${t('action.stop_failed')}</div>` : null}
    ${monitor ? html`<div class="shell-action__left"><div class="shell-action__group"><${Holder} ctx=${ctx} /></div></div>`
      : html`<nav class="shell-nav" aria-label=${t('app.title')}>
        ${NAV.map((g) => {
          const on = active && active.id === g.id;
          const views = g.pages.filter((id) => ids.includes(id));
          const none = !views.length;
          return html`<button type="button" key=${g.id} data-nav=${g.id} aria-current=${on ? 'page' : null}
              class=${`ui-btn shell-nav__key${on ? ' shell-nav__key--on' : ''}`} aria-disabled=${none ? 'true' : null}
              title=${none ? t('nav.no_page') : `${g.key} ${t(g.label)}`} onClick=${() => go(g)}>
            <span class="shell-nav__f">${g.key}${on && views.length > 1 ? ` · ${views.indexOf(page.id) + 1}/${views.length}` : ''}</span><span class="shell-nav__label">${t(g.label)}</span></button>`;
        })}
      </nav>`}
    <${StopButton} ctx=${ctx} />
  </footer>`;
}
