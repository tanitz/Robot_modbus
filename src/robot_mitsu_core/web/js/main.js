// main.js - OWNER: UI implementer A. Boot sequence (docs/WEB.md section 2):
//   1. read URL parameters: ?mock=1 (mock backend), ?mm=<px per mm>, ?theme=light|dark
//      - mock=1 is honoured ONLY when no real core answers on this address
//   2. set --mm on <html> (URL > localStorage "rmc.mm" when fixed > fit to the window, shell/device.js)
//   3. create the store and the API client (real WebSocket, or the mock transport)
//   4. build the page context `ctx` and render the shell
//   5. connect; frames flow api -> store -> components
//
// The page modules (js/pages/, owned by B) and their strings are loaded with
// dynamic imports: a broken page file is reported in a banner, and the shell
// - status bar, 3D view, STOP - starts all the same.
import { html, render } from './lib.js';
import { ApiClient, defaultHttp } from './api.js';
import * as selectors from './store.js';
import { createStore, makeUseStore } from './store.js';
import { t, loadPageStrings } from './strings.js';
import { toast } from './services/toast.js';
import { dialog } from './services/dialog.js';
import { keypad } from './services/keypad.js';
import { keyboard } from './services/keyboard.js';
import { ui, bindUi } from './ui/index.js';
import { App } from './shell/app.js';
import { createActions } from './shell/actions.js';
import { prefs, currentMm } from './shell/device.js';
import { watchLayout } from './shell/layout.js';

const REFETCH_RETRY_MS = 1000;      // a failed cache fetch is not repeated faster than this

/** mock=1 may only be used where NO real core answers: GET /api/version fails
 *  or is not the core's answer (a plain static server), or says "mock": true
 *  (robot_mitsu_webdev). When a real core answers, the parameter is ignored -
 *  a panel must never show a simulated robot and a STOP that reaches nobody
 *  because of a bookmark or a typo. */
async function mockAllowed() {
  try {
    const v = await defaultHttp.get('/api/version', { timeoutMs: 3000 });
    if (v && v.mock === true) return true;
    return !(v && typeof v.api === 'string');
  } catch (e) {
    return true;
  }
}

async function loadPages() {
  try {
    const m = await import('./pages/index.js');
    const list = Array.isArray(m.pages) ? m.pages : [];
    const good = list.filter((p) => p && typeof p.id === 'string' && typeof p.component === 'function');
    return { pages: good, error: good.length === list.length ? '' : 'a page module has no id / component' };
  } catch (e) {
    console.error('pages/index.js could not be loaded', e);
    return { pages: [], error: (e && e.message) || String(e) };
  }
}

async function boot() {
  const params = new URLSearchParams(location.search);
  const root = document.getElementById('app');

  // ---- 2. device scale, theme ---------------------------------------------------
  prefs.init(params);
  const stringsError = await loadPageStrings();
  const mockWanted = params.get('mock') === '1';
  const mock = mockWanted && await mockAllowed();

  // ---- 3. store + api -----------------------------------------------------------
  const store = createStore();
  store.setIn('ui', { mm: currentMm(), tab: prefs.get('tab') || '', jogSide: prefs.get('jogSide') });
  // the layout is also on <html>: the CSS chooses by it (not by px media queries - with "fit to the screen"
  // a 1920 px monitor shows the 10.1" panel's layout, only bigger)
  watchLayout((layout) => { root.dataset.layout = layout; document.documentElement.dataset.layout = layout; store.setIn('ui', { layout }); });
  // device setting "jog side": the edge of the screen the held jog buttons - and the panel that holds
  // them - stand at (css/shell.css [data-jogside], the jog page reads ui.jogSide)
  root.dataset.jogside = prefs.get('jogSide');
  prefs.subscribe((key, value) => {
    if (key === 'jogSide') { root.dataset.jogside = value; store.setIn('ui', { jogSide: value }); }
    if (key === 'mm') store.setIn('ui', { mm: currentMm() });   // a fixed number, or the fit to a new window size
  });
  let api;
  if (mock) {
    const m = await import('./mock/mock_backend.js');     // never loaded in real mode
    api = new ApiClient({ transportFactory: m.createMockTransport, http: m.mockHttp });
    window.rmcMock = m.mockControl;
    m.mockControl.applyUrlFlags(params);                   // ?role= ?fault= ... (see mock/mock_backend.js)
    await m.loadFixtures();                                // B's js/pages/lib/mock_fixtures.js
  } else {
    api = new ApiClient();
  }
  bindUi({ api });
  store.setIn('conn', { mock });

  const loaded = await loadPages();
  if (loaded.error || stringsError) {
    store.setIn('ui', { pagesError: loaded.error || (stringsError && stringsError.message) || String(stringsError) });
  }

  // ---- 4. page context ------------------------------------------------------------
  const ctx = {
    api, store, t, toast, dialog, keypad, keyboard, ui,
    useStore: makeUseStore(store),
    viewer: { current: null },          // ViewerHandle once the 3D view is up
    /** command with the standard error toast; resolves to data, or null on error. */
    async cmd(name, args, opts = {}) {
      try { return await api.command(name, args, opts); } catch (e) {
        if (!opts.silent) toast.error((e && e.text) || String(e));
        return null;
      }
    },
  };
  ctx.actions = createActions(ctx);

  // ---- caches the shell keeps current (docs/WEB.md 2 step 6) -------------------
  const cache = {
    // a save changes name / dirty but NOT the revision (API.md 4.1): the key is all three
    program: { rev: null, retryAt: 0, cmd: 'program.get', of: (st) => `${st.program.rev}|${st.program.name}|${st.program.dirty}`, put: (program) => store.set({ program }) },
    points: { rev: null, retryAt: 0, cmd: 'points.list', of: (st) => st.points_rev, put: (points) => store.set({ points }) },
    path: { rev: null, retryAt: 0, cmd: 'path.get', of: (st) => st.path_rev, put: (path) => store.set({ path }) },
  };
  const refetch = (force) => {
    const st = store.get().state;
    if (!st || api.status !== 'open') return;
    const now = Date.now();
    for (const c of Object.values(cache)) {
      const rev = c.of(st);
      if (!force && (rev === c.rev || now < c.retryAt)) continue;
      c.rev = rev;                                  // also marks "in flight": one request per revision
      c.retryAt = 0;
      api.command(c.cmd).then(c.put).catch(() => { c.rev = null; c.retryAt = Date.now() + REFETCH_RETRY_MS; });
    }
  };

  let uiBuild = null;
  let defaultsTaken = false;
  api.on('status', (status) => {
    const linked = status === 'open' || status === 'version_mismatch';
    store.setIn('conn', { status, error: linked ? '' : (api.closeReason || store.get().conn.error) });
    if (!linked) {
      // nothing stale may look live: no state frame, robot greyed out, caches re-read after the reconnect
      if (store.get().state) store.set({ state: null });
      // an old plan must not look current while the core is away (and path_rev starts again after a restart)
      if (store.get().path.rev) store.set({ path: { rev: 0, label: '', joints_deg: [], times_s: [] } });
      // the connection id belongs to the socket that is gone: hasControl() must be false until the next
      // `hello` says who this client is now (a reconnect never restores the control token)
      store.setIn('conn', { connId: 0 });
      for (const c of Object.values(cache)) { c.rev = null; c.retryAt = 0; }
      const v = ctx.viewer.current;
      if (v) { v.setLive(false); v.setGhost(null); }
    }
    if (status === 'login_required') {
      dialog.closeAll();
      store.setIn('conn', { connId: 0, user: '', role: 'none', loopback: false, session: false });
    }
  });
  // State frames overdue with the socket open (a frozen core, a stalled network): nothing on the screen may
  // look live. conn.stale disables every control except STOP (canSend) and the robot is greyed out; the
  // ApiClient itself refuses the commands (api.js). The next state frame ends it.
  api.on('stale', (stale) => {
    store.setIn('conn', { stale });
    const v = ctx.viewer.current;
    if (stale && v) v.setLive(false);
  });
  api.on('hello', (hello) => {
    const me = store.get().conn;
    const you = hello.you || {};
    if (me.user && (me.user !== you.user || me.role !== you.role)) dialog.closeAll();   // another identity: its dialogs are void
    store.set({ hello });
    store.setIn('conn', { connId: you.conn, user: you.user, role: you.role, loopback: !!you.loopback, session: !!you.session });
    if (uiBuild !== null && hello.ui !== uiBuild) store.setIn('ui', { uiUpdated: true });
    if (uiBuild === null) uiBuild = hello.ui;
    if (!defaultsTaken && hello.defaults) {
      defaultsTaken = true;
      store.setIn('ui', { speedPct: hello.defaults.speed_pct, cartSpeedMms: hello.defaults.cart_speed_mms });
    }
    api.command('log.history', { limit: 500 }).then((d) => store.set({ events: d.events || [] })).catch(() => {});
    refetch(true);
  });
  api.on('state', (frame) => {
    store.set({ state: frame });
    refetch(false);
    const v = ctx.viewer.current;
    if (v) {                                   // the shell is the ONLY caller of these four
      v.setLive(frame.joints.valid);
      v.setJoints(frame.joints.deg);
      v.setGhost(frame.joints.goal_deg);
      v.setLimitZones(frame.joints.zone);
    }
  });
  api.on('event', (frame) => store.pushEvent(frame));

  // a kiosk has no use for the browser's own long-press / right-click menu and drag ghosts
  document.addEventListener('contextmenu', (e) => {
    const el = e.target;
    if (!(el && el.closest && el.closest('input, textarea, .ui-dialog__text'))) e.preventDefault();
  });
  document.addEventListener('dragstart', (e) => e.preventDefault());

  // ---- 5. render + connect -----------------------------------------------------
  root.textContent = '';
  render(html`<${App} ctx=${ctx} pages=${loaded.pages} />`, root);
  // for debugging in the browser console and for scripts/check_web_browser.py
  // (which must use THESE module instances, not ones it imports itself)
  window.rmc = { api, store, ctx, selectors, prefs, lib: { html, render } };
  if (mockWanted && !mock) toast.warn(t('mock.ignored'), 15000);
  api.connect();
}

boot().catch((e) => {
  console.error(e);
  const el = document.getElementById('boot-msg') || document.getElementById('app');
  if (el) {
    el.classList.add('boot-msg', 'boot-msg--error');
    el.textContent = `UI failed to start: ${e && e.message ? e.message : e}`;
  }
});
