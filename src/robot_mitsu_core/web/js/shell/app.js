// shell/app.js - OWNER: UI implementer A.
// The application shell (docs/WEB.md 6, ARCHITECTURE 8) - "teach pendant"
// layout of 2026-11-21 (user's choice of design 4):
//
//   status bar            always visible (statusbar.js): state, flags and the quick buttons
//                         control / servo / reset / pause-resume
//   main area             banners; then ONE full-width panel with the visible page. A group of
//                         several pages (MONITOR: monitor + registers, ...) gets a row of sub-tabs.
//                         The 3D view is no fixed column any more: a page puts a ViewSlot (ui/index.js)
//                         where it wants it and the shell lays the one viewer over that box
//                         (monitor-only layout: no 3D).
//                         Dialogs, keypad, keyboard, toasts and the login form are layers of THIS
//                         area - they cannot reach the bars.
//   navigation bar        always visible (actionbar.js): F1 TEACH ... F8 SETTINGS, STOP at the right end
//
// A page is mounted while it is visible. A page that throws while rendering is
// replaced by an error note - the shell, the other pages and STOP keep working.
import { html, Component, useEffect, useRef, useState } from '../lib.js';
import { Button, Tabs, watchViewSlot } from '../ui/index.js';
import { DialogHost, dialog } from '../services/dialog.js';
import { Toasts } from '../services/toast.js';
import { StatusBar } from './statusbar.js';
import { ActionBar, NAV, navOf } from './actionbar.js';
import { Banners } from './banners.js';
import { AccountDialog, LoginScreen } from './login.js';
import { DeviceSettings } from './settings.js';
import { prefs, viewerQuality } from './device.js';

const RANK = { none: 0, viewer: 1, operator: 2, engineer: 3 };

/** Catches a page that throws while rendering. */
class PageBoundary extends Component {
  constructor(props) { super(props); this.state = { error: null }; }
  componentDidCatch(error) {
    console.error(`page '${this.props.page.id}' failed`, error);
    this.setState({ error });
  }
  render() {
    const { page, ctx } = this.props;
    if (this.state.error) {
      const e = this.state.error;
      return html`<div class="shell-page-error" role="alert">
        <p>${ctx.t('app.page_failed', { error: (e && e.message) || String(e) })}</p>
        <div><${Button} label=${ctx.t('app.page_retry')} onClick=${() => this.setState({ error: null })} /></div>
      </div>`;
    }
    const C = page.component;
    return html`<${C} ctx=${ctx} />`;
  }
}

const VIEWS = ['iso', 'front', 'side', 'top'];

/** The planned tip path is shown only while the motion it belongs to is under way: a go-to / bend job, a
 *  program run (also paused), a Cartesian jog. After a STOP, at the end of the motion and while the core
 *  is not connected an old plan must not look like a current one. -> the path to draw, or null. */
function pathToShow(s) {
  const st = s.state;
  const p = s.path;
  if (!st || s.conn.status !== 'open' || !p || !p.rev || p.rev !== st.path_rev || !Array.isArray(p.joints_deg) || p.joints_deg.length < 2) return null;
  const active = st.job.active || st.program.running || (st.jog.active && st.jog.kind !== 'joint');
  return active ? p : null;
}

/** The 3D view with its buttons and - under them - the toasts. The viewer code (three.js) is loaded lazily,
 *  so the controls - and STOP - are on the screen first. */
function ViewerPane({ ctx, mainRef }) {
  const { t } = ctx;
  const host = useRef(null);
  const bar = useRef(null);
  const box = useRef(null);
  // ---- where the view stands: over the newest ViewSlot of the visible page, hidden without one
  useEffect(() => {
    let slot = null;
    let ro = null;
    let raf = 0;
    const place = () => {
      raf = 0;
      const el = box.current, main = mainRef.current;
      if (!el || !main) return;
      if (!slot || !slot.isConnected) { el.style.display = 'none'; return; }
      const r = slot.getBoundingClientRect(), m = main.getBoundingClientRect();
      if (r.width < 1 || r.height < 1) { el.style.display = 'none'; return; }
      el.style.display = '';
      el.style.left = `${r.left - m.left}px`; el.style.top = `${r.top - m.top}px`;
      el.style.width = `${r.width}px`; el.style.height = `${r.height}px`;
    };
    const later = () => { if (!raf) raf = requestAnimationFrame(place); };
    const off = watchViewSlot((el) => {
      if (ro) { ro.disconnect(); ro = null; }
      slot = el;
      if (slot && typeof ResizeObserver === 'function') { ro = new ResizeObserver(later); ro.observe(slot); if (mainRef.current) ro.observe(mainRef.current); }
      place();
    });
    window.addEventListener('resize', later);
    document.addEventListener('scroll', later, true);        // a page frame that scrolls moves its slot
    const timer = setInterval(place, 500);                   // layout changes no observer reports (rows above the slot)
    return () => {
      off(); if (ro) ro.disconnect(); if (raf) cancelAnimationFrame(raf); clearInterval(timer);
      window.removeEventListener('resize', later); document.removeEventListener('scroll', later, true);
    };
  }, []);
  const [trail, setTrail] = useState(prefs.get('trail'));
  // antialiasing belongs to the WebGL context: a change of that device setting creates the view anew
  const [antialias, setAntialias] = useState(viewerQuality().antialias);
  useEffect(() => prefs.subscribe(() => setAntialias(viewerQuality().antialias)), []);
  useEffect(() => {
    let handle = null;
    let gone = false;
    const unsubs = [];
    import('../viewer/viewer.js').then((m) => {
      if (gone || !host.current) return;
      const s = ctx.store.get();
      // the height the view buttons cover (they may wrap to two rows): the camera presets fit the robot below it
      const topInset = () => {
        if (!bar.current || !host.current) return 0;
        return Math.max(0, bar.current.getBoundingClientRect().bottom - host.current.getBoundingClientRect().top);
      };
      handle = m.createViewer(host.current, { hello: s.hello, quality: viewerQuality(), topInset });
      ctx.viewer.current = handle;
      // what the shell feeds (docs/WEB.md 3.4); the per-frame part is in main.js
      let hello = s.hello, points = null, path = null;
      const push = (v) => {
        if (v.hello !== hello) { hello = v.hello; if (hello && hello.robot) handle.setModel(hello.robot); }
        if (v.points !== points) {
          points = v.points;
          handle.setPoints(points.points.map((p) => ({ name: p.name, pos_mm: p.pos_mm, kind: p.kind })));
        }
        const want = pathToShow(v);
        if (want !== path) {
          path = want;
          if (path) handle.setPlannedPath(path.joints_deg); else handle.clearPath();
        }
      };
      push(s);
      unsubs.push(ctx.store.subscribe(push));
      const view = () => {
        handle.setAxes({ world: prefs.get('axesWorld'), tool: prefs.get('axesTool') });
        handle.setTrailEnabled(prefs.get('trail'));
        handle.setQuality(viewerQuality());
        handle.refreshTheme();
      };
      view();
      unsubs.push(prefs.subscribe((key, value) => { view(); if (key === 'trail') setTrail(value); }));
      const st = s.state;
      if (st) {
        handle.setLive(st.joints.valid && !s.conn.stale);
        handle.setJoints(st.joints.deg); handle.setGhost(st.joints.goal_deg); handle.setLimitZones(st.joints.zone);
      }
    }).catch((e) => {
      console.error(e);
      ctx.toast.error(t('viewer.load_failed', { error: (e && e.message) || String(e) }));
    });
    return () => {
      gone = true;
      for (const u of unsubs) u();
      ctx.viewer.current = null;
      if (handle) handle.dispose();
    };
  }, [antialias]);
  const v = () => ctx.viewer.current;
  return html`<section class="shell-viewer" ref=${box} style="display: none">
    <div class="viewer" ref=${host}></div>
    <div class="viewer__top">
      <div class="viewer__toolbar" ref=${bar}>
        ${VIEWS.map((name) => html`<button type="button" class="ui-btn" key=${name} data-view=${name}
            onClick=${() => { if (v()) v().setView(name); }}>${t(`viewer.${name}`)}</button>`)}
        <button type="button" class=${`ui-btn${trail ? ' viewer__btn--on' : ''}`} aria-pressed=${trail ? 'true' : 'false'}
                onClick=${() => prefs.set('trail', !trail)}>${t('viewer.trail')}</button>
        <button type="button" class="ui-btn" onClick=${() => { if (v()) v().clearTrail(); }}>${t('viewer.clear_trail')}</button>
      </div>
    </div>
  </section>`;
}

function PageFrame({ ctx, page }) {
  if (!page) return html`<div class="ui-scroll shell-page-frame"><p class="ui-small shell-page">${ctx.t('app.no_pages')}</p></div>`;
  return html`<div class="ui-scroll shell-page-frame" data-page=${page.id}><${PageBoundary} key=${page.id} page=${page} ctx=${ctx} /></div>`;
}

export function App({ ctx, pages }) {
  const role = ctx.useStore((s) => s.conn.role);
  const layout = ctx.useStore((s) => s.ui.layout);
  const wanted = ctx.useStore((s) => s.ui.tab);
  const loginRequired = ctx.useStore((s) => s.conn.status === 'login_required');
  const main = useRef(null);
  // a page below the role is not offered; before the role is known every page is
  const allowed = [...pages].filter((p) => role === 'none' || (RANK[role] || 0) >= (RANK[p.minRole] || 0))
    .sort((a, b) => a.order - b.order);
  const monitor = layout === 'monitor';
  const offered = allowed.filter((p) => !monitor || p.monitor);
  const page = offered.find((p) => p.id === wanted) || offered.find((p) => p.id === (NAV[0].pages[0])) || offered[0] || null;
  const setTab = (id) => { ctx.store.setIn('ui', { tab: id }); prefs.set('tab', id); };
  // the pages of the navigation group of the visible page: more than one -> a row of sub-tabs
  const group = monitor ? offered : (() => { const g = navOf(page ? page.id : ''); return g ? offered.filter((p) => g.pages.includes(p.id)) : (page ? [page] : []); })();
  // TEACH in the wide layouts (the approved draft): no sub-tab row above the page - its program panel starts right
  // under the status bar; the page shows the other pages of its group as keys of its own (ctx.nav). The one-column
  // layout keeps the row (the page is a column there and has no room for the keys).
  const wide = layout === 'two' || layout === 'three';
  const inlineTabs = !!page && page.id === 'teach' && wide && group.length > 1;
  // 2026-12-08: the three views of TEACH (program + jog, program only, 3D + jog) are stepped through with the
  // F1 key - no sub-tab row above them in the wide layouts (the F1 key shows "1/3")
  const g0 = page ? navOf(page.id) : null;
  const noTabs = inlineTabs || (wide && !!g0 && g0.id === 'teach');
  ctx.nav = { inline: inlineTabs, current: page ? page.id : '', group: group.map((p) => ({ id: p.id, title: p.title })), go: setTab };
  return html`
    <${StatusBar} ctx=${ctx} onAccount=${() => dialog.open(AccountDialog, { ctx })}
                  onSettings=${() => dialog.open(DeviceSettings, { ctx })} />
    <main class="shell-main" ref=${main}>
      <${Banners} ctx=${ctx} />
      <div class="shell-cols">
        <section class="shell-panel" data-page=${page ? page.id : ''}>
          ${group.length > 1 && !noTabs ? html`<div class="shell-tabs">
            <${Tabs} tabs=${group.map((p) => ({ id: p.id, label: ctx.t(p.title) }))} value=${page ? page.id : ''} onChange=${setTab} />
          </div>` : null}
          <${PageFrame} ctx=${ctx} page=${page} />
        </section>
      </div>
      ${monitor ? null : html`<${ViewerPane} ctx=${ctx} mainRef=${main} />`}
      ${loginRequired ? html`<${LoginScreen} ctx=${ctx} />` : null}
      <${DialogHost} />
      <${Toasts} main=${true} />
    </main>
    <${ActionBar} ctx=${ctx} pages=${offered} page=${page} onTab=${setTab} />`;
}
