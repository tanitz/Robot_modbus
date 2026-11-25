#!/usr/bin/env python3
"""check_web_browser.py - load the UI in headless Firefox and check what the
page did. Uses geckodriver through plain WebDriver HTTP - no selenium, no
node. Needs `firefox` and `geckodriver` on PATH.

For every URL and every window size of ARCHITECTURE 8 (1280x800, 1920x1080,
2560x1440, 800x1280 - the VIEWPORT is made exactly that size, not the outer
window) it checks:
  * the page booted (window.rmc) and state frames arrive;
  * the STOP button is there, at least 15 mm high, inside the viewport, nothing painted over it;
  * no page-level scrolling;
  * no tab of the tab bar is clipped or scrolled out of view;
  * the hold-to-jog buttons (joint and Cartesian pad) stand at the SCREEN EDGE: outer button column within
    5 mm of it, inner column within 25 mm, every button >= 12 mm (not in the monitor-only layout);
  * nothing was logged with console.error.
With --selftest (mock mode only) it also exercises the frozen skeleton
contracts in the browser: control.take through ctx.cmd, the selectors, a
confirm dialog, and the HoldButton deadman (start -> keepalives -> release ->
jog.stop; release while the start is pending; a disabled button; a tap).

With --selftest it also measures the jog pad with the device setting "jog side: left" at every size, and
it then runs the pages' own regression tests (js/pages/lib/b1_selftest.js 'jog', 'states',
'layout' at every size, and b2_selftest.js), each on a freshly loaded page; --no-page-tests skips them.

usage: check_web_browser.py [--selftest [--no-page-tests]] [--sizes 1280x800,800x1280] [--profile-root DIR] [--gl WAYLAND_DISPLAY] URL [URL...]
       --profile-root DIR   Firefox profiles (and geckodriver temp files) under DIR - parallel runs do not collide
       --gl wayland-N       run Firefox NOT headless on that Wayland display (e.g. a `gnome-shell --headless
                            --virtual-monitor` compositor), so that WebGL - the 3D view - is really rendered
       e.g.  check_web_browser.py --selftest "http://127.0.0.1:8099/?mock=1&mm=5.9"
exit code 0 = every check passed; 1 = a check failed; 2 = no browser."""
import json, os, re, subprocess, sys, time, urllib.error, urllib.request, socket

# --gl: Firefox in a window of a headless compositor. Without the vsync pref it treats the window as
# hidden (document.hidden, timers throttled to 1 Hz, no animation frames) - which would break the jog deadman.
GL_PREFS = {'webgl.force-enabled': True, 'widget.wayland.vsync.enabled': False}

DEFAULT_SIZES = [(1280, 800), (1920, 1080), (2560, 1440), (800, 1280)]

def free_port():
    s = socket.socket(); s.bind(('127.0.0.1', 0)); p = s.getsockname()[1]; s.close(); return p

def call(base, method, path, body=None):
    req = urllib.request.Request(base + path, method=method,
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=330) as r:
            return json.loads(r.read().decode())['value']
    except urllib.error.HTTPError as e:            # say what WebDriver refused, not just "400"
        raise RuntimeError(f'{method} {path}: HTTP {e.code} {e.read().decode(errors="replace")[:400]}') from None

PAGE_PROBE = '''
    const s = window.rmc ? window.rmc.store.get() : null;
    const stop = document.querySelector('.ui-btn--stop');
    const sr = stop ? stop.getBoundingClientRect() : null;
    const mm = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
    const clipped = [];
    for (const bar of document.querySelectorAll('.shell-tabs')) {
      const br = bar.getBoundingClientRect();
      if (bar.scrollWidth > bar.clientWidth + 1) clipped.push('tab bar scrolls sideways');
      for (const tab of bar.querySelectorAll('[role=tab]')) {
        const r = tab.getBoundingClientRect();
        if (r.left < br.left - 1 || r.right > br.right + 1 || r.top < br.top - 1 || r.bottom > br.bottom + 1 ||
            r.right > window.innerWidth + 1 || r.bottom > window.innerHeight + 1) clipped.push(tab.textContent);
      }
    }
    return {
      inner: [window.innerWidth, window.innerHeight],
      booted: !!window.rmc,
      bootMsg: (document.getElementById('boot-msg') || {}).textContent || null,
      status: document.querySelector('.shell-status') ? document.querySelector('.shell-status').innerText : null,
      stopBtn: !!stop,
      stopHmm: sr ? sr.height / mm : 0,
      // nothing is painted over STOP: a 7 x 7 grid of points over the button all hit the button itself
      stopCovered: sr ? [0.05, 0.2, 0.35, 0.5, 0.65, 0.8, 0.95].some((fx) => [0.05, 0.2, 0.35, 0.5, 0.65, 0.8, 0.95].some((fy) => {
        const e = document.elementFromPoint(sr.left + sr.width * fx, sr.top + sr.height * fy); return e !== stop && !stop.contains(e); })) : false,
      stopInside: sr ? (sr.left >= -1 && sr.top >= -1 && sr.right <= window.innerWidth + 1 && sr.bottom <= window.innerHeight + 1) : false,
      conn: s ? s.conn.status : null,
      coreState: s && s.state ? s.state.core.state : null,
      seq: s && s.state ? s.state.seq : null,
      hello: s && s.hello ? s.hello.api : null,
      pageScroll: document.documentElement.scrollHeight > window.innerHeight + 1 || document.documentElement.scrollWidth > window.innerWidth + 1,
      clippedTabs: clipped,
      errors: window.__rmcErrors || [],
      mm: mm,
    };'''

# The jog page's hold buttons against the screen edge (user feedback: buttons in the middle of the screen are
# hard to press). arguments[0] = 'right' | 'left' | null (the device setting to measure with; null = as it is).
# Resolves with { layout, side, views: [{ mode, n, outer, inner, minW, minH, inside }] } - distances in mm from the
# screen edge of that side to the far side of the outer / inner button column.
JOG_EDGE = r'''
const done = arguments[arguments.length - 1];
const want = arguments[0];
(async () => {
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  const { store, prefs } = window.rmc;
  const mm = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
  const out = { layout: store.get().ui.layout, side: '', views: [] };
  if (out.layout === 'monitor') { done(out); return; }
  const before = { tab: store.get().ui.tab, jog_mode: store.get().ui.jog_mode };
  const sideBefore = prefs.get('jogSide');
  if (want && want !== sideBefore) { prefs.set('jogSide', want); await sleep(300); }
  const before2 = { teach_jog: store.get().ui.teach_jog };
  // the jog page's two pads, and (2026-11-21) the TEACH page's two pads: the same edge rule
  for (const [mode, tab, sel, patch] of [['joint', 'jog', '.pg-jog-root', { jog_mode: 'joint' }], ['cart', 'jog', '.pg-jog-root', { jog_mode: 'cart' }],
                                         ['teach joint', 'teach', '.pg-teach-root', { teach_jog: 'joint' }], ['teach cart', 'teach', '.pg-teach-root', { teach_jog: 'cart' }]]) {
    store.setIn('ui', { tab, ...patch });
    await sleep(450);
    const root = document.querySelector(sel);
    const side = root && root.dataset.side === 'left' ? 'left' : 'right';
    out.side = side;
    const rects = root ? [...root.querySelectorAll('.ui-btn--jog')].map((b) => b.getBoundingClientRect()).filter((r) => r.width > 0) : [];
    // distance from the screen edge to the side of the button that is FARTHEST from it
    const far = rects.map((r) => (side === 'left' ? r.right : window.innerWidth - r.left) / mm);
    const near = rects.map((r) => (side === 'left' ? r.left : window.innerWidth - r.right) / mm);
    const nearMin = near.length ? Math.min(...near) : -1;
    const outerCol = rects.map((r, i) => i).filter((i) => near[i] < nearMin + 2);
    const innerCol = rects.map((r, i) => i).filter((i) => near[i] >= nearMin + 2);
    out.views.push({ mode, n: rects.length,
      outer: outerCol.length ? Math.max(...outerCol.map((i) => near[i])) : -1,
      inner: innerCol.length ? Math.max(...innerCol.map((i) => near[i])) : -1,
      outerN: outerCol.length, innerN: innerCol.length, farthest: far.length ? Math.max(...far) : -1,
      minW: rects.length ? Math.min(...rects.map((r) => r.width)) / mm : 0, minH: rects.length ? Math.min(...rects.map((r) => r.height)) / mm : 0,
      inside: rects.every((r) => r.left >= -0.5 && r.right <= window.innerWidth + 0.5) });
  }
  if (want && want !== sideBefore) prefs.set('jogSide', sideBefore);
  store.setIn('ui', { ...before, ...before2 });
  await sleep(200);
  done(out);
})().catch((e) => done({ error: String(e && e.stack ? e.stack : e) }));
'''
JOG_OUTER_MM = 5.0      # the outer button column lies within this distance of the screen edge
JOG_INNER_MM = 25.0     # ... and the inner one within this
JOG_MIN_MM = 11.99      # hold buttons are at least 12 mm in both directions

def jog_edge_problems(base, sid, side=None):
    """-> (problems, text): the edge-distance check of the jog page and the TEACH page at the current window size."""
    res = call(base, 'POST', f'/session/{sid}/execute/async', {'args': [side], 'script': JOG_EDGE})
    if res.get('error'):
        return [f"jog edge check crashed: {res['error'][:300]}"], ''
    if res['layout'] == 'monitor':
        return [], 'jog: monitor-only layout'
    problems, parts = [], []
    for v in res['views']:
        tag = f"{v['mode'] if v['mode'].startswith('teach') else 'jog ' + v['mode']} ({res['side']} edge)"
        if v['n'] != 12 or v['outerN'] != 6 or v['innerN'] != 6:
            problems.append(f"{tag}: expected two columns of 6 hold buttons, found {v['outerN']} + {v['innerN']} of {v['n']}"); continue
        if not v['inside']: problems.append(f"{tag}: a hold button is outside the viewport")
        if v['outer'] > JOG_OUTER_MM: problems.append(f"{tag}: outer button column is {v['outer']:.1f} mm from the screen edge (> {JOG_OUTER_MM:.0f})")
        if v['inner'] > JOG_INNER_MM: problems.append(f"{tag}: inner button column is {v['inner']:.1f} mm from the screen edge (> {JOG_INNER_MM:.0f})")
        if v['minW'] < JOG_MIN_MM or v['minH'] < JOG_MIN_MM:
            problems.append(f"{tag}: a hold button is {v['minW']:.1f} x {v['minH']:.1f} mm (< 12)")
        parts.append(f"{v['mode']} {v['outer']:.1f}/{v['inner']:.1f}")
    return problems, f"jog edge[{res['side']}] outer/inner mm: " + ', '.join(parts)

# Runs in the page (mock mode): resolves with a list of [name, ok, detail].
SELFTEST = r'''
const done = arguments[arguments.length - 1];
(async () => {
  const out = [];
  const check = (name, ok, detail) => out.push([name, !!ok, detail === undefined ? '' : String(detail)]);
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  try {
    const { ctx, store } = window.rmc;
    const mock = window.rmcMock;
    // the page's OWN module instances (an import() from here would load second copies)
    const st = window.rmc.selectors;
    const uiMod = ctx.ui;
    const lib = window.rmc.lib;
    check('mock present', !!mock && typeof mock.register === 'function');
    // ---- state frame shape (docs/API.md 4.1 additions) ----
    const f = store.get().state;
    check('state: notice object', f && typeof f.core.notice === 'object' && 'id' in f.core.notice);
    check('state: joints.valid / goal_deg', f && f.joints.valid === true && 'goal_deg' in f.joints);
    check('state: plc.io', f && typeof f.plc.io === 'object');
    check('state: program.stack', f && Array.isArray(f.program.stack));
    check('state: path_rev / calib_rev', f && 'path_rev' in f && 'calib_rev' in f);
    // ---- selectors + control token ----
    check('canMove false without control', st.canMove(store.get()) === false);
    check('canSend(stop) for everybody', st.canSend(store.get(), 'stop') === true);
    const take = await ctx.cmd('control.take', {});
    await sleep(120);
    check('control.take', take && take.held === true);
    check('hasControl', st.hasControl(store.get()) === true);
    check('canMove with control in IDLE', st.canMove(store.get()) === true);
    check('canJog with control in IDLE', st.canJog(store.get()) === true);
    check('canEdit as engineer', st.canEdit(store.get()) === true);
    const again = await ctx.cmd('control.take', {});
    check('control.take twice is ok', again && again.held === true);
    // ---- caches the shell keeps current ----
    await sleep(150);
    check('program cache', store.get().program && store.get().program.steps.length === 10, JSON.stringify(store.get().program && store.get().program.steps.length));
    check('points cache incl. a die point', store.get().points.points.some((p) => p.kind === 'die'));
    check('step objects are complete', Object.keys(store.get().program.steps[0]).length >= 25);
    // ---- unknown / unimplemented commands answer like the core ----
    let code = '';
    try { await ctx.api.command('no.such.command'); } catch (e) { code = e.code; }
    check('unknown_command', code === 'unknown_command', code);
    // The skeleton answered move.joints with not_implemented; the full mock implements EVERY command
    // (WEB.md 7) - checked here instead, together with a real joint move that STOP ends.
    const missing = mock.commands.filter((c) => !mock.implemented().includes(c));
    check('mock implements every command of the catalogue', missing.length === 0, missing.join(','));
    code = '';
    try { await ctx.api.command('move.joints', { joints_deg: [0, 0, 0, 0, 0], speed_pct: 10 }); } catch (e) { code = e.code; }
    check('move.joints with 5 joints -> bad_args', code === 'bad_args', code);
    code = '';
    try { await ctx.api.command('move.joints', { joints_deg: [0, 0, 400, 0, 0, 0], speed_pct: 10 }); } catch (e) { code = e.code; }
    check('move.joints outside the limits -> target_limit', code === 'target_limit', code);
    const j0 = store.get().state.joints.deg.slice();
    const mv = await ctx.cmd('move.joints', { joints_deg: [10, 10, 30, 0, -50, 5], speed_pct: 50 });
    await sleep(400);
    const j1 = store.get().state.joints.deg;
    check('move.joints: MOVING, joints move, ghost at the goal', mv !== null && st.coreState(store.get()) === 'MOVING'
          && j1.some((v, i) => Math.abs(v - j0[i]) > 0.05) && Array.isArray(store.get().state.joints.goal_deg), JSON.stringify(j1));
    code = '';
    try { await ctx.api.command('move.joints', { joints_deg: [0, 0, 0, 0, 0, 0], speed_pct: 10 }); } catch (e) { code = e.code; }
    check('a second move while MOVING -> bad_state', code === 'bad_state', code);
    await ctx.actions.stop();
    await sleep(500);
    check('STOP ends the move: IDLE, no ghost', st.coreState(store.get()) === 'IDLE' && store.get().state.joints.goal_deg === null
          && store.get().events.some((e) => e.code === 'job_done' && e.data && e.data.ok === false));
    // ---- fixtures: register a command ----
    mock.register('jog.joint.start', () => {
      mock.patchState((w) => { w.jogSeq += 1; w.jog = { active: true, session: w.jogSeq }; });
      mock.setCoreState('JOG');
      return { session: mock.world.jog.session };
    });
    // ---- dialog.confirm (in-page, inside the main area) ----
    const pending = ctx.dialog.confirm({ title: 'T', text: 'really?' });
    await sleep(80);
    const dlg = document.querySelector('.shell-main .ui-dialog');
    check('confirm dialog is inside the main area', !!dlg);
    const bar = document.querySelector('.shell-action').getBoundingClientRect();
    check('dialog does not cover the action bar', dlg && dlg.getBoundingClientRect().bottom <= bar.top + 1);
    if (dlg) dlg.querySelector('.ui-btn--primary').click();
    check('confirm resolves true', (await pending) === true);
    // ---- HoldButton deadman ----
    const host = document.createElement('div');
    document.querySelector('.shell-main').appendChild(host);
    const log = [];
    let disabled = false;
    const render = () => lib.render(lib.html`<${uiMod.HoldButton} label="J1+" disabled=${disabled}
        onStart=${() => ctx.cmd('jog.joint.start', { joint: 0, dir: 1, speed_pct: 10 }).then((d) => { log.push('start'); return d && d.session; })}
        onStop=${(session) => { log.push('stop:' + session); return ctx.cmd('jog.stop', { session }, { silent: true }); }} />`, host);
    render();
    await sleep(30);
    const btn = host.querySelector('button');
    const ev = (target, type, id) => target.dispatchEvent(new PointerEvent(type, { pointerId: id, bubbles: true, cancelable: true, button: 0 }));
    check('hold button never uses the native disabled attribute', btn && btn.disabled === false && btn.getAttribute('aria-disabled') === 'false');
    ev(btn, 'pointerdown', 7);
    await sleep(450);
    const s1 = mock.world.jog.session;
    check('hold: jog started', mock.world.jog.active === true && s1 > 0, log.join(','));
    check('hold: state JOG, canJog still true, canMove false', st.coreState(store.get()) === 'JOG' && st.canJog(store.get()) && !st.canMove(store.get()));
    disabled = true; render();                                   // the page disables the button while JOG
    await sleep(250);
    check('hold: survives the disabled prop', mock.world.jog.active === true && btn.getAttribute('aria-disabled') === 'true');
    btn.dispatchEvent(new MouseEvent('contextmenu', { bubbles: true, cancelable: true }));
    await sleep(150);
    check('hold: contextmenu is not a release', mock.world.jog.active === true);
    ev(window, 'pointerup', 7);                                  // released on window, not on the button
    await sleep(200);
    check('hold: released -> jog.stop of that session', mock.world.jog.active === false && log.includes('stop:' + s1), log.join(','));
    check('hold: onStop exactly once', log.filter((x) => x.startsWith('stop:')).length === 1, log.join(','));
    // disabled: a press does nothing
    log.length = 0;
    ev(btn, 'pointerdown', 8); await sleep(150); ev(window, 'pointerup', 8); await sleep(100);
    check('disabled hold button ignores a press', log.length === 0, log.join(','));
    // released while the start is still pending: the session is stopped when it arrives
    disabled = false; render(); await sleep(30);
    mock.latencyMs(200);
    ev(btn, 'pointerdown', 9); await sleep(40); ev(window, 'pointerup', 9);
    await sleep(700);
    mock.latencyMs(1);
    check('release during a pending start still stops the session', mock.world.jog.active === false && log.some((x) => x.startsWith('stop:')), log.join(','));
    // keepalive says "not active" -> the hold ends by itself
    log.length = 0;
    ev(btn, 'pointerdown', 10); await sleep(300);
    mock.patchState((w) => { w.jog = { active: false, session: 0 }; }); mock.setCoreState('IDLE');
    await sleep(400);
    check('keepalive active:false ends the hold', log.filter((x) => x.startsWith('stop:')).length === 1, log.join(','));
    ev(window, 'pointerup', 10);
    // window blur releases
    log.length = 0;
    ev(btn, 'pointerdown', 11); await sleep(300);
    window.dispatchEvent(new Event('blur'));
    await sleep(200);
    check('window blur releases', mock.world.jog.active === false && log.some((x) => x.startsWith('stop:')), log.join(','));
    // a second finger on another hold button while one is held: ignored (one hold at a time)
    log.length = 0;
    const host2 = document.createElement('div');
    document.querySelector('.shell-main').appendChild(host2);
    const log2 = [];
    lib.render(lib.html`<${uiMod.HoldButton} label="J2+" onStart=${() => { log2.push('start'); return Promise.resolve(0); }}
        onStop=${() => log2.push('stop')} />`, host2);
    await sleep(30);
    const btn2 = host2.querySelector('button');
    ev(btn, 'pointerdown', 20); await sleep(250);
    ev(btn2, 'pointerdown', 21); await sleep(150);
    check('multi-touch: a second hold button is ignored while one is held', log2.length === 0 && mock.world.jog.active === true, log2.join(','));
    ev(window, 'pointerup', 21); await sleep(100);
    check('multi-touch: lifting the second finger does not release the first', mock.world.jog.active === true);
    ev(window, 'pointercancel', 20); await sleep(200);
    check('pointercancel releases', mock.world.jog.active === false && log.some((x) => x.startsWith('stop:')), log.join(','));
    // released while the start is pending: the lock holds until the session is known and stopped
    log.length = 0; log2.length = 0;
    mock.latencyMs(250);
    ev(btn, 'pointerdown', 22); await sleep(40); ev(window, 'pointerup', 22);
    ev(btn2, 'pointerdown', 23); await sleep(60); ev(window, 'pointerup', 23);
    await sleep(800);
    mock.latencyMs(1);
    check('no second hold while a start is pending', log2.length === 0 && log.some((x) => x.startsWith('stop:')), log.join(',') + '|' + log2.join(','));
    // visibilitychange (hidden) releases
    log.length = 0;
    ev(btn, 'pointerdown', 24); await sleep(250);
    Object.defineProperty(document, 'hidden', { configurable: true, get: () => true });
    document.dispatchEvent(new Event('visibilitychange'));
    delete document.hidden;
    await sleep(200);
    check('a hidden page releases', mock.world.jog.active === false && log.some((x) => x.startsWith('stop:')), log.join(','));
    ev(window, 'pointerup', 24);
    // unmount releases
    log.length = 0;
    ev(btn, 'pointerdown', 25); await sleep(250);
    lib.render(null, host);
    await sleep(200);
    check('unmount releases', mock.world.jog.active === false && log.some((x) => x.startsWith('stop:')), log.join(','));
    ev(window, 'pointerup', 25);
    lib.render(null, host2); host2.remove();
    lib.render(null, host);
    mock.unregister('jog.joint.start');
    // ---- the mock's own joint jog: session ids, keepalive, the 300 ms deadman (layer 2) ----
    const js = await ctx.cmd('jog.joint.start', { joint: 0, dir: 1, speed_pct: 20 });
    await sleep(120);
    const ka = js && await ctx.cmd('jog.keepalive', { session: js.session }, { silent: true });
    check('mock jog: session > 0, keepalive active', js && js.session > 0 && ka && ka.active === true, JSON.stringify(js) + JSON.stringify(ka));
    const kaOther = js && await ctx.cmd('jog.keepalive', { session: js.session + 1000 }, { silent: true });
    check('keepalive of another session -> active:false', kaOther && kaOther.active === false);
    await sleep(700);
    check('mock jog: no keepalive for 300 ms -> stopped by the deadman', st.coreState(store.get()) === 'IDLE'
          && store.get().events.some((e) => e.code === 'jog_deadman'), st.coreState(store.get()));
    // ---- a program run: RUNNING, pause, resume, STOP ----
    const ran = await ctx.actions.run();
    await sleep(500);
    check('actions.run -> RUNNING with a step in flight', ran === true && st.isRunning(store.get()) && store.get().state.program.index >= 0,
          JSON.stringify(store.get().state.program.text));
    await ctx.actions.pause(); await sleep(400);
    check('actions.pause -> PAUSED', st.coreState(store.get()) === 'PAUSED');
    await ctx.actions.resume(); await sleep(200);
    check('actions.resume -> RUNNING', st.coreState(store.get()) === 'RUNNING');
    await ctx.actions.stop(); await sleep(300);
    check('STOP ends the run with "stopped"', st.coreState(store.get()) === 'IDLE' && !st.isRunning(store.get())
          && store.get().state.program.last_result === 'stopped', store.get().state.program.last_result);
    // ---- TapHoldButton: a quick press is a tap, no start ----
    const tlog = [];
    lib.render(lib.html`<${uiMod.TapHoldButton} label="X+" holdMs=${280} onTap=${() => tlog.push('tap')}
        onHoldStart=${() => { tlog.push('hold'); return Promise.resolve(0); }} onHoldStop=${() => tlog.push('stop')} />`, host);
    await sleep(30);
    const tbtn = host.querySelector('button');
    ev(tbtn, 'pointerdown', 12); await sleep(60); ev(window, 'pointerup', 12); await sleep(350);
    check('tap: onTap only', tlog.join(',') === 'tap', tlog.join(','));
    tlog.length = 0;
    ev(tbtn, 'pointerdown', 13); await sleep(60); window.dispatchEvent(new Event('blur')); await sleep(350);
    check('tap: a blur before holdMs is neither a tap nor a hold', tlog.length === 0, tlog.join(','));
    tlog.length = 0;
    ev(tbtn, 'pointerdown', 14); await sleep(400); ev(window, 'pointerup', 14); await sleep(100);
    check('hold after holdMs starts the hold', tlog[0] === 'hold', tlog.join(','));
    lib.render(null, host);
    host.remove();
    // ---- STOP works with and without the WebSocket ----
    const r1 = await ctx.actions.stop();
    check('actions.stop over the WebSocket', r1 === true);
    mock.dropConnection();
    await sleep(30);
    const r2 = await ctx.actions.stop();
    check('actions.stop over HTTP when the socket is down', r2 === true && !store.get().ui.stopFailed);
    await sleep(1200);
    check('client reconnected by itself', store.get().conn.status === 'open', store.get().conn.status);
    check('reconnect does not restore the control token', st.hasControl(store.get()) === false);
    // ---- faults ----
    mock.estop(true); await sleep(150);
    check('E-stop -> FAULT', st.isFault(store.get()) && store.get().state.core.fault.reasons.includes('estop'));
    check('io.set_output in FAULT still needs the control token', st.canSend(store.get(), 'io.set_output') === false);
    await ctx.cmd('control.take', {}); await sleep(120);
    check('io.set_output allowed in FAULT with control', st.canSend(store.get(), 'io.set_output') === true);
    check('canMove false in FAULT', st.canMove(store.get()) === false);
    mock.estop(false); mock.clearFault(); await sleep(120);
    check('fault cleared', st.coreState(store.get()) === 'IDLE');
    // ---- reset leaves FAULT only when the cause is gone ----
    mock.watchdog(true); await sleep(120);
    code = '';
    mock.estop(true); await sleep(60);
    try { await ctx.api.command('reset', {}, { timeoutMs: 3000 }); } catch (e) { code = e.code; }
    check('reset with the E-stop still pressed -> estop, stays FAULT', code === 'estop' && st.isFault(store.get()), code);
    mock.estop(false);
    const rs = await ctx.cmd('reset', {}, { timeoutMs: 3000 }); await sleep(120);
    check('reset after the cause is gone -> IDLE', rs && rs.state === 'IDLE' && st.coreState(store.get()) === 'IDLE', JSON.stringify(rs));
    // ---- notice banner + dismiss ----
    mock.notice('selftest notice'); await sleep(150);
    const nb = document.querySelector('.shell-banner[data-notice]');
    check('core.notice shows as a banner', !!nb && nb.textContent.includes('selftest notice'));
    if (nb) nb.querySelector('button').click();
    await sleep(200);
    check('Dismiss sends notice.dismiss and the banner goes', !document.querySelector('.shell-banner[data-notice]')
          && store.get().state.core.notice.id === 0);
    // ---- STOP button: pointerdown fires, also while a dialog is open ----
    const pend = ctx.dialog.confirm({ title: 'T', text: 'still open' });
    await sleep(60);
    const nStop = store.get().events.filter((e) => e.code === 'safe_stop').length;
    const sb = document.querySelector('.ui-btn--stop');
    sb.dispatchEvent(new PointerEvent('pointerdown', { pointerId: 30, bubbles: true, cancelable: true, button: 0 }));
    await sleep(250);
    check('STOP fires on pointerdown while a dialog is open', store.get().events.filter((e) => e.code === 'safe_stop').length > nStop);
    ctx.dialog.closeAll(); await pend;
    // ---- login: role none -> login form; log in as engineer; logout ----
    mock.setRole('none'); await sleep(900);
    check('role none -> status login_required and the login form', store.get().conn.status === 'login_required'
          && !!document.querySelector('.shell-login'), store.get().conn.status);
    const bad = await ctx.api.http.post('/api/login', { user: 'eng1', password: 'nope' });
    check('wrong password -> unauthenticated', bad && bad.ok === false && bad.error.code === 'unauthenticated');
    const good = await ctx.api.http.post('/api/login', { user: 'eng1', password: 'engineer1' });
    ctx.api.reconnect(); await sleep(700);
    check('login -> reconnect as eng1 / engineer, form gone', good && good.ok && store.get().conn.status === 'open'
          && store.get().conn.user === 'eng1' && store.get().conn.role === 'engineer' && store.get().conn.session === true
          && !document.querySelector('.shell-login'), JSON.stringify(store.get().conn));
    await ctx.api.http.post('/api/logout', {}); ctx.api.reconnect(); await sleep(700);
    check('logout -> back to the login form', store.get().conn.status === 'login_required', store.get().conn.status);
    mock.setRole('engineer'); ctx.api.reconnect(); await sleep(700);
    check('back to the local engineer', store.get().conn.status === 'open' && store.get().conn.role === 'engineer');
    // ==== review additions (webA review) ====================================================
    const mmPx = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
    const errCode = async (p) => { try { await p; return 'ok'; } catch (e) { return e.code; } };
    await ctx.cmd('control.take', {}); await sleep(150);
    // ---- hold button: every way a hold ends sends jog.stop and ends the keepalives ----
    {
      const sent = [];
      const origCommand = ctx.api.command.bind(ctx.api);
      ctx.api.command = (c, a, o) => { sent.push([performance.now(), c]); return origCommand(c, a, o); };
      const h3 = document.createElement('div');
      document.querySelector('.shell-main').appendChild(h3);
      lib.render(lib.html`<${uiMod.HoldButton} label="J1-"
          onStart=${() => ctx.cmd('jog.joint.start', { joint: 0, dir: -1, speed_pct: 5 }).then((d) => d && d.session)}
          onStop=${(session) => ctx.cmd('jog.stop', { session }, { silent: true })} />`, h3);
      await sleep(40);
      const b3 = h3.querySelector('button');
      const r3 = b3.getBoundingClientRect();
      const pe = (target, type, id, x, y, bubbles = true) => target.dispatchEvent(new PointerEvent(type, { pointerId: id, bubbles, cancelable: true, button: 0,
          clientX: x === undefined ? r3.left + 4 : x, clientY: y === undefined ? r3.top + 4 : y }));
      const ends = async (name, id, cause, wantRelease = true) => {
        for (let i = 0; i < 30 && st.coreState(store.get()) !== 'IDLE'; i++) await sleep(50);
        sent.length = 0;
        pe(b3, 'pointerdown', id); await sleep(480);
        const started = mock.world.jog.active === true;
        const ka = sent.filter((x) => x[1] === 'jog.keepalive').map((x) => x[0]);
        const t = performance.now();
        await cause(id); await sleep(420);
        const stops = sent.filter((x) => x[1] === 'jog.stop').length;
        const late = sent.filter((x) => x[1] === 'jog.keepalive' && x[0] > t + 300).length;
        if (wantRelease) check('hold ends on ' + name + ': one jog.stop, keepalives end', started && stops === 1 && late === 0 && mock.world.jog.active === false,
                               `started=${started} stops=${stops} late=${late} active=${mock.world.jog.active}`);
        else check('hold goes on through ' + name, started && stops === 0 && late > 0 && mock.world.jog.active === true, `started=${started} stops=${stops} late=${late}`);
        pe(window, 'pointerup', id); await sleep(200);
        return ka;
      };
      const ka = await ends('pointerup', 61, async (id) => pe(b3, 'pointerup', id));
      const gaps = ka.slice(1).map((v, i) => v - ka[i]);
      const mean = gaps.length ? gaps.reduce((a, b) => a + b, 0) / gaps.length : 0;
      check('keepalive every 100 ms while held', ka.length >= 3 && mean > 80 && mean < 140 && Math.max(...gaps) < 280, gaps.map((g) => Math.round(g)).join(','));
      await ends('the pointer moving off the button', 62, async (id) => pe(window, 'pointermove', id, r3.left - 12 * mmPx, r3.top - 12 * mmPx));
      await ends('pointerleave', 63, async (id) => pe(b3, 'pointerleave', id, undefined, undefined, false));
      await ends('lostpointercapture', 64, async (id) => pe(b3, 'lostpointercapture', id));
      await ends('pagehide', 65, async () => window.dispatchEvent(new Event('pagehide')));
      await ends('a move inside the slop', 66, async (id) => pe(window, 'pointermove', id, r3.left - 2 * mmPx, r3.top + 4), false);
      await ends('a second pointer on the same button', 67, async (id) => { pe(b3, 'pointerdown', id + 100); await sleep(40); pe(window, 'pointerup', id + 100); }, false);
      await ends('a keepalive that is not answered in 250 ms', 68, async () => mock.latencyMs(600));
      mock.latencyMs(1); await sleep(700);
      // the WebSocket closes under the finger: keepalives end, and NOTHING starts again after the reconnect
      for (let i = 0; i < 30 && st.coreState(store.get()) !== 'IDLE'; i++) await sleep(50);
      sent.length = 0;
      pe(b3, 'pointerdown', 69); await sleep(450);
      const t0 = performance.now();
      mock.dropConnection(); await sleep(60);
      check('socket closed: this client no longer counts as the controller', st.hasControl(store.get()) === false && store.get().conn.connId === 0
            && store.get().state === null);
      await sleep(1700);
      check('socket closed under a hold: keepalives end, the jog is over, no start after the reconnect',
            sent.filter((x) => x[1] === 'jog.keepalive' && x[0] > t0 + 300).length === 0 && mock.world.jog.active === false
            && sent.filter((x) => /^jog\..*start$/.test(x[1])).length === 1 && store.get().conn.status === 'open' && b3.getAttribute('aria-pressed') === 'false',
            sent.map((x) => x[1]).join(','));
      pe(window, 'pointerup', 69);
      ctx.api.command = origCommand;
      lib.render(null, h3); h3.remove();
      await ctx.cmd('control.take', {}); await sleep(150);
    }
    // ---- keypad / keyboard: Enter on the focused Cancel key cancels ----
    {
      const enter = (el) => el.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true, cancelable: true }));
      let p = ctx.keypad.number({ title: 'n', value: 5, min: 0, max: 10 }); await sleep(80);
      let c = document.querySelector('.ui-keypad [data-key=cancel]');
      const notOk = enter(c);                      // not prevented = the key's own click follows in a browser
      c.click();
      check('keypad: Enter on Cancel is Cancel', notOk === true && (await p) === null);
      p = ctx.keypad.number({ title: 'n', value: 5, min: 0, max: 10 }); await sleep(80);
      enter(document.querySelector('.ui-keypad input'));
      check('keypad: Enter in the field is OK', (await p) === 5);
      p = ctx.keyboard.text({ title: 't', value: 'abc' }); await sleep(80);
      c = document.querySelector('.ui-kbd [data-key=cancel]');
      const notOk2 = c ? enter(c) : false;
      if (c) c.click();
      check('keyboard: Enter on Cancel is Cancel', notOk2 === true && (await p) === null);
      ctx.dialog.closeAll();
    }
    // ---- geometry: no layer of the main area reaches the action bar; keys and gaps keep their sizes ----
    {
      const barTop = document.querySelector('.shell-action').getBoundingClientRect().top;
      const stopBtn = document.querySelector('.ui-btn--stop');
      const sr = stopBtn.getBoundingClientRect();
      const free = () => {
        for (const el of document.querySelectorAll('.ui-dialog-layer, .ui-dialog, .ui-toasts, .ui-toast, .shell-login, .shell-banners')) {
          const r = el.getBoundingClientRect();
          if (r.width > 0 && r.height > 0 && r.bottom > barTop + 1) return el.className;
        }
        return document.elementFromPoint(sr.left + sr.width / 2, sr.top + sr.height / 2) === stopBtn ? '' : 'STOP is covered';
      };
      const layers = [];
      const probe = async (name, open) => { open(); await sleep(200); const f = free(); if (f) layers.push(name + ': ' + f); ctx.dialog.closeAll(); await sleep(60); };
      await probe('confirm', () => ctx.dialog.confirm({ title: 'T', text: 'long text '.repeat(200) }));
      await probe('keypad', () => ctx.keypad.number({ title: 'n', value: 1, step: 1 }));
      let keys = '';
      await probe('keyboard', () => { ctx.keyboard.text({ title: 't', value: '' }); });
      ctx.keyboard.text({ title: 't', value: '' }); await sleep(150);
      const kr = [...document.querySelectorAll('.ui-kbd__row')].map((row) => [...row.querySelectorAll('button')].map((b) => b.getBoundingClientRect()));
      for (const row of kr) for (let i = 0; i < row.length; i++) {
        if (row[i].width < 9 * mmPx - 0.6 || row[i].height < 9 * mmPx - 0.6) keys = `key ${(row[i].width / mmPx).toFixed(2)} x ${(row[i].height / mmPx).toFixed(2)} mm`;
        if (i && row[i].left - row[i - 1].right < 1.5 * mmPx - 0.6) keys = `gap ${((row[i].left - row[i - 1].right) / mmPx).toFixed(2)} mm`;
      }
      check('on-screen keyboard: keys >= 9 mm, gaps >= 1.5 mm', kr.length === 5 && keys === '', keys);
      ctx.dialog.closeAll(); await sleep(60);
      await probe('account', () => document.querySelector('.shell-status__btn').click());
      await probe('settings', () => document.querySelector('.shell-status__btn--icon').click());
      for (let i = 0; i < 6; i++) ctx.toast.error('toast ' + i + ' ' + 'x'.repeat(150), 1500);
      await probe('toasts', () => {});
      for (const el of document.querySelectorAll('.ui-toast__close')) el.click();
      check('dialogs, keypad, keyboard, settings and toasts stay clear of the action bar and STOP', layers.length === 0, layers.join('; '));
      store.setIn('ui', { tab: 'teach', teach_view: 'split' }); await sleep(400);     // 2026-11-21: the 3D view lives in a page slot
      const tb = [...document.querySelectorAll('.viewer__toolbar button')].map((b) => b.getBoundingClientRect());
      check('3D toolbar: gaps >= 1.5 mm', tb.length >= 2 && tb.every((r, i) => !i || Math.abs(r.top - tb[i - 1].top) > 2 || r.left - tb[i - 1].right >= 1.5 * mmPx - 0.6));
    }
    // ---- texts of the core are shown as text, never as markup ----
    {
      const X = '<img src=x onerror="window.__xss=1"><b>bold</b>';
      mock.notice(X); ctx.toast.warn(X, 800);
      const pc = ctx.dialog.confirm({ title: X, text: X });
      await sleep(250);
      const nb2 = document.querySelector('.shell-banner[data-notice]');
      check('core / user texts are never parsed as HTML', !window.__xss && document.querySelectorAll('.shell-main img, .shell-main b').length === 0
            && !!nb2 && nb2.textContent.includes('<img'));
      ctx.dialog.closeAll(); await pc;
      await ctx.cmd('notice.dismiss', { id: store.get().state.core.notice.id }); await sleep(100);
    }
    // ---- mock fidelity (docs/API.md 5 / the core's rules) ----
    {
      check('stop is executed whatever its args are', (await errCode(ctx.api.command('stop', { stray: 1 }))) === 'ok');
      check('jog.keepalive: session must be > 0', (await errCode(ctx.api.command('jog.keepalive', { session: 0 }))) === 'bad_args');
      mock.estop(true); await sleep(120);
      check('FAULT: a command IDLE would accept -> fault; one it would not -> bad_state',
            (await errCode(ctx.api.command('move.joints', { joints_deg: [0, 0, 0, 0, 0, 0], speed_pct: 10 }))) === 'fault'
            && (await errCode(ctx.api.command('program.pause', {}))) === 'bad_state');
      mock.estop(false); mock.clearFault(); await sleep(120);
      mock.setCoreState('CONNECTING'); await sleep(80);
      check('CONNECTING: not_connected', (await errCode(ctx.api.command('monitor.registers', {}))) === 'not_connected');
      mock.setCoreState('IDLE'); await sleep(120);
      const lo = await ctx.api.http.post('/api/logout', {});
      check('logout without a session -> unauthenticated', lo && lo.ok === false && lo.error.code === 'unauthenticated');
      // a save keeps the revision; the shell's program cache must follow name / dirty all the same
      const rev0 = store.get().state.program.rev;
      const dup = await ctx.cmd('program.step.duplicate', { rev: rev0, indices: [0] });
      await sleep(250);
      const dirty1 = store.get().program.dirty === true && store.get().program.rev === (dup && dup.rev);
      const sv = await ctx.cmd('program.save', { name: 'selftest_save' });
      await sleep(300);
      check('program.save keeps the revision', dirty1 && sv && sv.rev === dup.rev && store.get().state.program.rev === dup.rev, JSON.stringify([dup, sv]));
      check('program cache follows a save (name, dirty) without a new revision', store.get().program.dirty === false && store.get().program.name === 'selftest_save',
            JSON.stringify([store.get().program.name, store.get().program.dirty]));
    }
    // ---- ApiClient on a silent / closing transport: bounded, never queued, never re-sent ----
    {
      const Api = ctx.api.constructor;
      const socks = [];
      const fake = () => {
        const ws = { readyState: 0, sent: [], close() { this.readyState = 3; },
          send(text) { const m = JSON.parse(text); this.sent.push(m.cmd);
            if (m.cmd === 'hello') setTimeout(() => this.onmessage && this.onmessage({ data: JSON.stringify({ type: 'reply', id: m.id, ok: true, data: { api: '1.0', ui: 'x', you: {} } }) }), 5); } };
        socks.push(ws);
        setTimeout(() => { ws.readyState = 1; if (ws.onopen) ws.onopen(); }, 5);
        return ws;
      };
      let posts = 0;
      const a2 = new Api({ transportFactory: fake, http: { get: async () => ({ login_required: false }),
                                                          post: async () => { posts += 1; return { ok: true, data: { stop_sent: true, text: 'http' } }; } } });
      a2.connect();
      const early = await errCode(a2.command('move.joints', {}));
      await sleep(80);
      check('a command before the socket is open -> disconnected, and is not sent later', early === 'disconnected' && socks[0].sent.join() === 'hello', socks[0].sent.join());
      const t1 = performance.now();
      const slow = await errCode(a2.command('program.run', {}, { timeoutMs: 150 }));
      check('command time-out', slow === 'timeout' && performance.now() - t1 < 400, slow);
      const pend = errCode(a2.command('jog.joint.start', {}));
      await sleep(20);
      socks[0].readyState = 3; socks[0].onclose({ code: 1006, reason: '' });
      const lost = await pend;
      await sleep(800);
      check('a pending command fails with the socket and is NOT re-sent after the reconnect', lost === 'disconnected' && socks.length === 2
            && socks[1].sent.join() === 'hello' && a2.status === 'open', `${lost} ${socks.length} ${socks[1] && socks[1].sent.join()}`);
      const t2 = performance.now();
      const sp = await a2.stop().then((d) => d.text, () => 'rejected');
      const dt = performance.now() - t2;
      check('STOP not answered on the socket -> POST /api/stop after 300 ms', sp === 'http' && posts === 1 && dt >= 280 && dt < 700, `${sp} ${posts} ${Math.round(dt)}`);
      a2.close();
    }

    // ======== regression tests of the webA review (2026-11) ========
    await ctx.cmd('control.take', {}); await sleep(150);
    // ---- HoldButton against the mock's own jog: every way a hold can end ----
    const sent = [];
    const origCommand = ctx.api.command.bind(ctx.api);
    ctx.api.command = (c, a, o) => { sent.push([performance.now(), c]); return origCommand(c, a, o); };
    const hh = document.createElement('div');
    document.querySelector('.shell-main').appendChild(hh);
    lib.render(lib.html`<${uiMod.HoldButton} label="J1+"
        onStart=${() => ctx.cmd('jog.joint.start', { joint: 0, dir: 1, speed_pct: 5 }).then((d) => d && d.session)}
        onStop=${(session) => ctx.cmd('jog.stop', { session }, { silent: true })} />`, hh);
    await sleep(30);
    const hb = hh.querySelector('button');
    const pe = (target, type, id, extra) => target.dispatchEvent(new PointerEvent(type, Object.assign({ pointerId: id, bubbles: true, cancelable: true, button: 0,
        clientX: hb.getBoundingClientRect().left + 5, clientY: hb.getBoundingClientRect().top + 5 }, extra || {})));
    const idle = async () => { for (let i = 0; i < 30 && st.coreState(store.get()) !== 'IDLE'; i++) await sleep(100); await sleep(80); };
    let hid = 200;
    const holdEnds = async (name, cause) => {
      await idle(); sent.length = 0;
      const id = ++hid;
      pe(hb, 'pointerdown', id); await sleep(450);
      const started = mock.world.jog.active === true;
      const t0 = performance.now();
      await cause(id); await sleep(450);
      const stops = sent.filter((x) => x[1] === 'jog.stop').length;
      const late = sent.filter((x) => x[1] === 'jog.keepalive' && x[0] > t0 + 320).length;
      check('hold ends: ' + name, started && stops === 1 && late === 0 && mock.world.jog.active === false, `started=${started} stops=${stops} lateKeepalives=${late}`);
      pe(window, 'pointerup', id); await sleep(120);
    };
    await holdEnds('pointerleave (capture lost / failed)', async (id) => pe(hb, 'pointerleave', id, { bubbles: false }));
    await holdEnds('the pointer moves off the button', async (id) => pe(window, 'pointermove', id, { clientX: 3, clientY: 3 }));
    await holdEnds('lostpointercapture', async (id) => pe(hb, 'lostpointercapture', id));
    await holdEnds('pagehide', async () => window.dispatchEvent(new Event('pagehide')));
    await holdEnds('no keepalive reply within 250 ms', async () => { mock.latencyMs(600); await sleep(500); mock.latencyMs(1); });
    // keepalive cadence: every 100 ms while held (the core's deadman is 300 ms)
    await idle(); sent.length = 0;
    pe(hb, 'pointerdown', ++hid); await sleep(1100);
    const kas = sent.filter((x) => x[1] === 'jog.keepalive').map((x) => x[0]);
    const gaps = kas.slice(1).map((v, i) => v - kas[i]);
    check('keepalive cadence about 100 ms, never a gap near the 300 ms deadman', kas.length >= 7 && Math.max(...gaps) < 250, gaps.map((g) => Math.round(g)).join(','));
    // a second pointer on the SAME button neither restarts nor (on lifting) releases
    pe(hb, 'pointerdown', hid + 50); await sleep(60); pe(window, 'pointerup', hid + 50); await sleep(250);
    check('a second pointer on the held button changes nothing', mock.world.jog.active === true && sent.filter((x) => /^jog\..*start$/.test(x[1])).length === 1);
    // the WebSocket closes under a held button: keepalives stop, nothing restarts after the reconnect
    const tDrop = performance.now();
    mock.dropConnection(); await sleep(60);
    check('connection lost: hasControl is false at once (connId forgotten)', st.hasControl(store.get()) === false && store.get().conn.connId === 0);
    await sleep(1700);
    check('socket closed under a hold: keepalives stop, the jog is over, nothing restarts on reconnect',
          sent.filter((x) => x[1] === 'jog.keepalive' && x[0] > tDrop + 320).length === 0 && mock.world.jog.active === false
          && sent.filter((x) => /^jog\..*start$/.test(x[1])).length === 1 && store.get().conn.status === 'open' && hb.getAttribute('aria-pressed') === 'false');
    pe(window, 'pointerup', hid); await sleep(100);
    lib.render(null, hh); hh.remove();
    // the button becomes DISABLED during a hold because the cause reached this client (WEB.md: `disabled` itself
    // ends nothing - the jog must end through the keepalive): control taken over by an engineer, E-stop
    {
      await ctx.cmd('control.take', {}); await sleep(150);
      const hd = document.createElement('div');
      document.querySelector('.shell-main').appendChild(hd);
      const Wrapped = () => lib.html`<${uiMod.HoldButton} label="J2+" disabled=${!ctx.useStore(st.canJog)}
          onStart=${() => ctx.cmd('jog.joint.start', { joint: 1, dir: 1, speed_pct: 5 }).then((d) => d && d.session)}
          onStop=${(session) => ctx.cmd('jog.stop', { session }, { silent: true })} />`;
      lib.render(lib.html`<${Wrapped} />`, hd);
      await sleep(60);
      const db = hd.querySelector('button');
      const dpe = (type, id) => db.dispatchEvent(new PointerEvent(type, { pointerId: id, bubbles: true, cancelable: true, button: 0,
          clientX: db.getBoundingClientRect().left + 5, clientY: db.getBoundingClientRect().top + 5 }));
      const disabledEnds = async (name, cause, undo) => {
        await idle(); sent.length = 0;
        const id = ++hid;
        dpe('pointerdown', id); await sleep(450);
        const started = mock.world.jog.active === true && db.getAttribute('aria-disabled') === 'false';
        const t0 = performance.now();
        await cause(); await sleep(700);
        const late = sent.filter((x) => x[1] === 'jog.keepalive' && x[0] > t0 + 450).length;
        check('hold ends when the button becomes disabled: ' + name, started && db.getAttribute('aria-disabled') === 'true' && late === 0
              && mock.world.jog.active === false && db.getAttribute('aria-pressed') === 'false' && sent.filter((x) => x[1] === 'jog.stop').length <= 1,
              `started=${started} late=${late} active=${mock.world.jog.active} stops=${sent.filter((x) => x[1] === 'jog.stop').length}`);
        window.dispatchEvent(new PointerEvent('pointerup', { pointerId: id, bubbles: true }));
        await undo(); await sleep(200);
      };
      ctx.api.command = (c, a, o) => { sent.push([performance.now(), c]); return origCommand(c, a, o); };
      await disabledEnds('an engineer takes the control token over', async () => mock.otherClient({ user: 'eng2', role: 'engineer', take: true, force: true }),
                         async () => { await ctx.cmd('control.take', { force: true }); await sleep(150); });
      await disabledEnds('E-stop (FAULT)', async () => mock.estop(true), async () => { mock.estop(false); mock.clearFault(); await sleep(150); });
      ctx.api.command = origCommand;
      lib.render(null, hd); hd.remove();
    }
    // a core that goes silent with the socket open: the status bar says so within a second, and stops saying it
    {
      mock.freezeFrames(true); await sleep(1100);
      const hdr = document.querySelector('.shell-status');
      const shown = hdr.hasAttribute('data-stale') && hdr.querySelector('.shell-status__text--error') !== null;
      mock.freezeFrames(false); await sleep(500);
      check('state frames overdue: the status bar shows STALE at once (before the 3 s socket give-up)', shown && !hdr.hasAttribute('data-stale'),
            `${shown} ${hdr.getAttribute('data-stale')}`);
    }
    ctx.api.command = origCommand;
    // ---- ApiClient on a fake socket: nothing queued, nothing re-sent, every wait bounded ----
    {
      const { ApiClient } = await import('/js/api.js');
      const socks = []; const posts = [];
      const fake = () => {
        const ws = { readyState: 0, sent: [], close() { this.readyState = 3; },
          send(text) { const m = JSON.parse(text); this.sent.push(m);
            if (m.cmd === 'hello') setTimeout(() => this.onmessage && this.onmessage({ data: JSON.stringify({ type: 'reply', id: m.id, ok: true, data: { api: '1.0', ui: 'x', you: {} } }) }), 5); } };
        socks.push(ws);
        setTimeout(() => { ws.readyState = 1; if (ws.onopen) ws.onopen(); }, 5);
        ws.tick = setInterval(() => { if (ws.readyState === 1 && ws.onmessage) ws.onmessage({ data: '{"type":"state","seq":1}' }); }, 50);
        return ws;
      };
      let httpOk = true;
      const a2 = new ApiClient({ transportFactory: fake, http: { get: async () => ({ login_required: false }),
        post: async (path) => { posts.push([performance.now(), path]); if (!httpOk) throw new Error('net'); return { ok: true, data: { stop_sent: true, text: 'http' } }; } } });
      const codeOf = async (pr) => { try { await pr; return 'resolved'; } catch (e) { return e.code; } };
      a2.connect();
      check('api: a command before the socket is open -> disconnected', (await codeOf(a2.command('move.joints', {}))) === 'disconnected');
      await sleep(80);
      check('api: ... and it is not sent once the socket opens', socks[0].sent.map((m) => m.cmd).join(',') === 'hello', socks[0].sent.map((m) => m.cmd).join(','));
      const pend = codeOf(a2.command('program.run', {}));
      await sleep(20);
      socks[0].readyState = 3; socks[0].onclose({ code: 1006, reason: '' });
      check('api: a pending command fails with disconnected when the socket closes', (await pend) === 'disconnected');
      await sleep(800);
      check('api: after the reconnect only hello is sent - no command is ever re-sent', a2.status === 'open' && socks.length === 2
            && socks[1].sent.map((m) => m.cmd).join(',') === 'hello', socks.length + ':' + (socks[1] ? socks[1].sent.map((m) => m.cmd).join(',') : ''));
      const tt = performance.now();
      const to = await a2.command('move.joints', {}, { timeoutMs: 200 }).then(() => 'resolved', (e) => e.code + '@' + Math.round(performance.now() - tt));
      check('api: no reply -> timeout after timeoutMs, sent once', /^timeout@(19|2\d)\d$/.test(to) && socks[1].sent.filter((m) => m.cmd === 'move.joints').length === 1, to);
      posts.length = 0; const ts = performance.now();
      const sr = await a2.stop().then((d) => d.text, (e) => 'rejected:' + e.code);
      check('api.stop: no WebSocket reply -> POST /api/stop after 300 ms', sr === 'http' && posts.length === 1 && posts[0][0] - ts >= 280 && posts[0][0] - ts < 600, sr + ' ' + (posts[0] ? Math.round(posts[0][0] - ts) : ''));
      httpOk = false;
      const sn = await a2.stop().then(() => 'resolved', (e) => 'rejected');
      check('api.stop: rejects only when NEITHER way answered', sn === 'rejected', sn);
      a2.close(); for (const w of socks) clearInterval(w.tick);
    }
    // ---- keypad / keyboard: Enter on the focused Cancel is Cancel ----
    {
      const pk = ctx.keypad.number({ title: 'n', value: 5, min: 0, max: 10 }); await sleep(120);
      const c1 = document.querySelector('.ui-dialog [data-key="cancel"]'); c1.focus();
      const notHandled = c1.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true, cancelable: true }));
      if (notHandled) c1.click();                       // what the browser does for Enter on a focused button
      check('keypad: Enter on Cancel cancels (null), never OK', (await pk) === null);
      const pt = ctx.keyboard.text({ title: 't', value: 'abc' }); await sleep(120);
      const c2 = document.querySelector('.ui-dialog [data-key="cancel"]'); c2.focus();
      if (c2.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true, cancelable: true }))) c2.click();
      check('keyboard: Enter on Cancel cancels (null), never OK', (await pt) === null);
      const pc = ctx.dialog.confirm({ title: 'move?', text: 'x', focus: 'cancel' }); await sleep(120);
      const act = document.activeElement;
      check("confirm {focus: 'cancel'}: the focus starts on Cancel, OK keeps its normal style", act && act.textContent === ctx.t('ui.cancel')
            && !!document.querySelector('.ui-dialog .ui-btn--primary') && !document.querySelector('.ui-dialog .ui-btn--danger'));
      ctx.dialog.closeAll(); await pc;
      // WB2R-1: the DEFAULT is Cancel too (io OFF, stale re-apply ... pass no option); Enter there answers false
      const pd = ctx.dialog.confirm({ title: 'switch?', text: 'x' }); await sleep(120);
      const act2 = document.activeElement;
      if (act2 && act2.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true, cancelable: true }))) act2.click();
      check('confirm without options: the focus starts on Cancel, a stray Enter answers false', act2 && act2.textContent === ctx.t('ui.cancel') && (await pd) === false);
      const po = ctx.dialog.confirm({ title: 'ok?', text: 'x', focus: 'ok' }); await sleep(120);
      check("confirm {focus: 'ok'} starts on OK", document.activeElement && document.activeElement.textContent === ctx.t('ui.ok'));
      ctx.dialog.closeAll(); await po;
    }
    // ---- nothing covers STOP or the action bar; tap targets keep their size and gaps ----
    {
      const mmPx = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm'));
      const rc = (el) => el.getBoundingClientRect();
      const stopBtn = document.querySelector('.ui-btn--stop');
      const covered = (tag) => {
        const sr2 = rc(stopBtn), br = rc(document.querySelector('.shell-action')); const bad = [];
        for (const [fx, fy] of [[0.5, 0.5], [0.04, 0.1], [0.96, 0.1], [0.04, 0.9], [0.96, 0.9]]) {
          if (document.elementFromPoint(sr2.left + sr2.width * fx, sr2.top + sr2.height * fy) !== stopBtn) bad.push('STOP covered');
        }
        for (const el of document.querySelectorAll('.ui-dialog-layer, .ui-dialog, .ui-toasts, .ui-toast, .shell-login, .shell-banners')) {
          const r = rc(el); if (r.width > 0 && r.height > 0 && r.bottom > br.top + 1) bad.push(el.className + ' reaches into the action bar');
        }
        check('STOP and the action bar stay free: ' + tag, bad.length === 0, [...new Set(bad)].join('; '));
      };
      const small = (root, minMm) => [...root.querySelectorAll('button')].map(rc).filter((r) => r.width > 0 && (r.width < minMm * mmPx - 0.6 || r.height < minMm * mmPx - 0.6)).length;
      const tight = (root) => { const bs = [...root.querySelectorAll('button')].map(rc).filter((r) => r.width > 0); let n = 0;
        for (const a of bs) for (const b of bs) if (a !== b && Math.abs(a.top - b.top) < 2 && b.left >= a.right - 0.5 && b.left - a.right < 1.5 * mmPx - 0.6) n += 1; return n; };
      const p1 = ctx.keypad.number({ title: 'Speed', value: 30, min: 1, max: 100, decimals: 1, unit: '%', step: 5 }); await sleep(150);
      covered('keypad'); check('keypad keys >= 9 mm', small(document.querySelector('.ui-dialog'), 9) === 0);
      ctx.dialog.closeAll(); await p1;
      const p2 = ctx.keyboard.text({ title: 'Name', value: 'A3', password: true }); await sleep(150);
      covered('keyboard');
      check('keyboard keys >= 9 mm with >= 1.5 mm between them', small(document.querySelector('.ui-dialog'), 9) === 0 && tight(document.querySelector('.ui-dialog')) === 0,
            small(document.querySelector('.ui-dialog'), 9) + ' small, ' + tight(document.querySelector('.ui-dialog')) + ' tight');
      ctx.dialog.closeAll(); await p2;
      document.querySelector('.shell-status__btn--icon').click(); await sleep(150); covered('device settings'); ctx.dialog.closeAll();
      document.querySelector('.shell-status__btn').click(); await sleep(150); covered('account dialog'); ctx.dialog.closeAll();
      const p3 = ctx.dialog.confirm({ title: 'T', text: 'a long question '.repeat(60) }); await sleep(150); covered('a long confirm'); ctx.dialog.closeAll(); await p3;
      for (let i = 0; i < 6; i++) ctx.toast.error('a long error text ' + i + ' ' + 'x'.repeat(150), 1500);
      await sleep(150); covered('six toasts');
      for (const el of document.querySelectorAll('.ui-toast__close')) el.click();
      await sleep(100);
      store.setIn('ui', { tab: 'teach', teach_view: 'split' }); await sleep(400);
      check('3D view buttons: >= 9 mm, >= 1.5 mm apart', small(document.querySelector('.shell-viewer'), 9) === 0 && tight(document.querySelector('.shell-viewer')) === 0);
      check('navigation bar buttons: >= 9 mm, >= 1.5 mm apart', small(document.querySelector('.shell-action'), 9) === 0 && tight(document.querySelector('.shell-action')) === 0);
      check('status bar quick buttons: >= 7.5 mm high, >= 1.5 mm apart', tight(document.querySelector('.shell-status__quick')) === 0
            && [...document.querySelectorAll('.shell-status__quick button')].every((b) => rc(b).height >= 7.5 * mmPx - 0.6));
      // ---- text from the core is never parsed as HTML ----
      const X = '<img src=x onerror="window.__rmcXss=1"><b>x</b>';
      mock.notice(X); ctx.toast.warn(X, 1500); const p4 = ctx.dialog.confirm({ title: X, text: X, okLabel: X });
      mock.otherClient({ user: X, role: 'engineer', take: true, force: true });
      if (ctx.viewer.current) ctx.viewer.current.setPoints([{ name: X, pos_mm: [500, 0, 500], kind: 'die' }]);
      await sleep(350);
      covered('notice banner + dialog + toast');
      check('texts of the core / of files are shown as text, never as HTML', !window.__rmcXss && document.querySelectorAll('.shell-main img, .shell-status img, .shell-action img, .shell-main b').length === 0
            && document.querySelector('.shell-banner[data-notice]').textContent.includes('<img'));
      ctx.dialog.closeAll(); await p4;
      await ctx.cmd('notice.dismiss', { id: store.get().state.core.notice.id });
      await ctx.cmd('control.take', { force: true }); await sleep(150);
      if (ctx.viewer.current) ctx.viewer.current.setPoints(store.get().points.points.map((q) => ({ name: q.name, pos_mm: q.pos_mm, kind: q.kind })));
    }
    // ---- mock fidelity (docs/API.md, the core's own rules) ----
    {
      const codeOf = async (c, a) => { try { await ctx.api.command(c, a || {}); return 'ok'; } catch (e) { return e.code; } };
      await ctx.cmd('move.joints', { joints_deg: [5, 5, 5, 0, 0, 0], speed_pct: 20 }); await sleep(150);
      check('stop is executed whatever its args are', (await codeOf('stop', { stray: 1 })) === 'ok');
      await sleep(300);
      check('... and a STOP is not an error line in the log', st.coreState(store.get()) === 'IDLE'
            && store.get().events.filter((e) => e.code === 'job_done').pop().level === 'info');
      check('jog.keepalive / jog.stop: session must be > 0', (await codeOf('jog.keepalive', { session: 0 })) === 'bad_args' && (await codeOf('jog.stop', { session: -1 })) === 'bad_args');
      // a save is not an edit: rev stays, and the shell's cache still follows name / dirty
      const before = store.get().program;
      await ctx.cmd('program.step.duplicate', { rev: before.rev, indices: [0] }); await sleep(300);
      const edited = store.get().program;
      const saved = await ctx.cmd('program.save', { name: 'selftest_save', overwrite: true }); await sleep(400);
      const after = store.get().program;
      check('program.save keeps the revision; the program cache follows dirty / name all the same', edited.dirty === true && edited.rev === before.rev + 1
            && saved && saved.rev === edited.rev && after.rev === edited.rev && after.dirty === false && after.name === 'selftest_save',
            JSON.stringify([before.rev, edited.rev, edited.dirty, saved, after.rev, after.dirty, after.name]));
      mock.estop(true); await sleep(120);
      check('FAULT: fault for a command IDLE would accept, bad_state for one it would not',
            (await codeOf('move.joints', { joints_deg: [0, 0, 0, 0, 0, 0], speed_pct: 10 })) === 'fault' && (await codeOf('program.pause')) === 'bad_state');
      mock.estop(false); mock.clearFault(); await sleep(120);
      mock.setCoreState('CONNECTING'); await sleep(80);
      check('CONNECTING: not_connected', (await codeOf('monitor.registers')) === 'not_connected');
      mock.setCoreState('IDLE'); await sleep(80);
      const lo = await ctx.api.http.post('/api/logout', {});
      check('POST /api/logout without a session -> unauthenticated', lo && lo.ok === false && lo.error.code === 'unauthenticated', JSON.stringify(lo));
    }
    // ======== final round (w4): UI-2 UI-3 UI-4 UI-5 UI-6 UI-7 UI-8 UI-10 UI-11 ========
    {
      const mmPx = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
      const prefs = window.rmc.prefs;
      const rc = (el) => el.getBoundingClientRect();
      const codeOf = async (c, a) => { try { await ctx.api.command(c, a || {}); return 'ok'; } catch (e) { return e.code; } };
      // Run is on the RUN page since 2026-11-21 (Pause / Resume also in the status bar)
      const barBtn = (label) => [...document.querySelectorAll('.shell-action button, .shell-status button, .pg-run-keys button')].find((b) => b.textContent.trim() === label);
      store.setIn('ui', { tab: 'run' }); await sleep(300);
      const waitFor = async (fn, ms) => { const t0 = performance.now(); while (performance.now() - t0 < ms) { if (fn()) return true; await sleep(25); } return !!fn(); };
      for (const el of document.querySelectorAll('.ui-toast__close')) el.click();
      ctx.dialog.closeAll();
      await ctx.cmd('control.take', { force: true }); await sleep(200);
      for (let i = 0; i < 40 && st.coreState(store.get()) !== 'IDLE'; i++) await sleep(100);

      // ---- UI-2: state frames overdue = STALE: nothing but STOP is enabled, nothing but stop is sent ----
      const viewer = () => ctx.viewer.current;
      const liveBefore = viewer() ? viewer().stats().live : null;
      check('not stale while frames arrive: controls enabled', store.get().conn.stale === false && ctx.api.stale === false && st.canMove(store.get())
            && barBtn(ctx.t('action.run')).disabled === false && liveBefore !== false, JSON.stringify([store.get().conn.stale, liveBefore]));
      const servoBefore = store.get().state.plc.flags.servo_on;
      const t0 = performance.now();
      mock.freezeFrames(true);
      const became = await waitFor(() => store.get().conn.stale === true, 1500);
      const dt = performance.now() - t0;
      check('frames overdue: conn.stale within 600-900 ms, the socket stays open', became && dt >= 550 && dt < 950 && store.get().conn.status === 'open', Math.round(dt) + ' ms ' + store.get().conn.status);
      await sleep(80);
      const s1 = store.get();
      check('stale: canSend is false for every command except stop / jog.stop / jog.keepalive', !st.canMove(s1) && !st.canJog(s1) && !st.canEdit(s1)
            && !st.canSend(s1, 'servo.set') && !st.canSend(s1, 'program.run') && !st.canSend(s1, 'control.release') && !st.canSend(s1, 'monitor.registers')
            && st.canSend(s1, 'stop') && st.canSend(s1, 'jog.stop') && st.canSend(s1, 'jog.keepalive') && st.isStale(s1) === true);
      const leftBtns = [...document.querySelectorAll('.shell-status__quick button, .pg-run-keys button')];
      check('stale: every command button (status bar, RUN page) is disabled, STOP is not', leftBtns.length >= 5 && leftBtns.every((b) => b.disabled)
            && document.querySelector('.ui-btn--stop').disabled === false, leftBtns.filter((b) => !b.disabled).map((b) => b.textContent).join(','));
      check('stale: the 3D robot is greyed out (setLive(false))', !viewer() || viewer().stats().live === false);
      check('stale: api.command refuses a command (code stale) - it is never sent', (await codeOf('servo.set', { on: !servoBefore })) === 'stale'
            && (await codeOf('move.joints', { joints_deg: [0, 0, 0, 0, 0, 0], speed_pct: 10 })) === 'stale' && (await codeOf('program.run')) === 'stale'
            && (await codeOf('ping')) === 'stale');
      check('stale: stop, jog.stop and jog.keepalive are still sent', (await codeOf('stop')) === 'ok' && (await codeOf('jog.stop', { session: 12345 })) === 'ok'
            && (await codeOf('jog.keepalive', { session: 12345 })) === 'ok');
      const stopOk = await ctx.actions.stop();
      check('stale: the STOP button path works', stopOk === true);
      // the jog page: every hold button disabled, and the page says why
      store.setIn('ui', { tab: 'jog', jog_mode: 'joint' }); await sleep(300);
      const jb = [...document.querySelectorAll('.pg-jog-root .ui-btn--jog')];
      check('stale: jog buttons disabled with the reason', jb.length === 12 && jb.every((b) => b.getAttribute('aria-disabled') === 'true')
            && document.querySelector('.pg-jog-root').textContent.includes(ctx.t('page.b1.why.stale')));
      mock.freezeFrames(false);
      const back = await waitFor(() => store.get().conn.stale === false, 1000);
      await sleep(250);
      check('frames again: live at once - controls enabled, robot not grey, the refused commands were NOT executed late', back && st.canMove(store.get())
            && (!viewer() || viewer().stats().live === true) && store.get().state.plc.flags.servo_on === servoBefore && st.coreState(store.get()) === 'IDLE'
            && jb.every((b) => b.getAttribute('aria-disabled') === 'false'), JSON.stringify([back, st.coreState(store.get())]));
      for (const el of document.querySelectorAll('.ui-toast__close')) el.click();
      await sleep(100);

      // ---- UI-3: toasts - top of the main area AWAY from the jog edge, at most two, transparent to taps except their close button ----
      for (let i = 0; i < 5; i++) ctx.toast.error('refusal ' + i + ' ' + 'x'.repeat(60), 4000);
      await sleep(200);
      const toasts = [...document.querySelectorAll('.ui-toast')];
      const vr = rc(document.querySelector('.shell-main'));
      const padL = Math.min(...jb.map((b) => rc(b).left));
      const inside = (r, o) => r.left >= o.left - 1 && r.right <= o.right + 1 && r.top >= o.top - 1 && r.bottom <= o.bottom + 1;
      const apart = (r, o) => r.right <= o.left + 1 || r.left >= o.right - 1 || r.bottom <= o.top + 1 || r.top >= o.bottom - 1;
      check('toasts: at most two are shown', toasts.length === 2, toasts.length);
      check('toasts: inside the main area, left of the jog pad (jog side right)', toasts.length > 0 && toasts.every((e) => inside(rc(e), vr) && rc(e).right <= padL + 1),
            JSON.stringify(toasts.map((e) => [Math.round(rc(e).left), Math.round(rc(e).top), Math.round(rc(e).right), Math.round(rc(e).bottom)])));
      check('toasts: no jog button is covered', jb.every((b) => { const r = rc(b); const e = document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2); return e === b || b.contains(e); }));
      const hit = toasts.map((e) => { const r = rc(e.querySelector('.ui-toast__text')); return document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2); });
      check('toasts: a tap on the text goes through (pointer-events none)', toasts.length > 0 && hit.every((e, i) => !toasts[i].contains(e)), hit.map((e) => e && e.className).join(' | '));
      const closeBtns = toasts.map((e) => e.querySelector('.ui-toast__close'));
      check('toasts: the close button is a tap target >= 9 mm and is hit', closeBtns.every((b) => { const r = rc(b); const e = document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2);
            return r.width >= 9 * mmPx - 0.6 && r.height >= 9 * mmPx - 0.6 && (e === b || b.contains(e)); }));
      closeBtns[0].click(); await sleep(120);
      check('toasts: the close button dismisses that toast', document.querySelectorAll('.ui-toast').length === 1);
      for (const el of document.querySelectorAll('.ui-toast__close')) el.click();
      await sleep(100);

      // ---- UI-7: gaps between tap targets >= 1.5 mm (tab bar, device settings) ----
      const minGap = (els) => { let m = 1e9; const rs = els.map(rc).filter((r) => r.width > 0);
        for (let i = 0; i < rs.length; i++) for (let j = i + 1; j < rs.length; j++) {
          const dx = Math.max(0, Math.max(rs[i].left, rs[j].left) - Math.min(rs[i].right, rs[j].right));
          const dy = Math.max(0, Math.max(rs[i].top, rs[j].top) - Math.min(rs[i].bottom, rs[j].bottom));
          m = Math.min(m, Math.hypot(dx, dy)); }
        return m / mmPx; };
      const tabGap = minGap([...document.querySelectorAll('.shell-tabs [role=tab]')]);
      check('tab bar: >= 1.5 mm between the tabs', tabGap >= 1.49, tabGap.toFixed(2) + ' mm');
      document.querySelector('.shell-status__btn--icon').click(); await sleep(200);
      const sd = document.querySelector('.shell-settings');
      const setGap = sd ? minGap([...sd.querySelectorAll('button')]) : 0;
      check('device settings: >= 1.5 mm between all tap targets', !!sd && setGap >= 1.49, setGap.toFixed(2) + ' mm');
      const sBtn = (label) => [...sd.querySelectorAll('button')].find((b) => b.textContent.trim() === label);

      // ---- UI-1: device setting "jog side" (default right, stored per device) ----
      check('jog side: default right, offered in the device settings', prefs.get('jogSide') === 'right' && store.get().ui.jogSide === 'right'
            && !!sBtn(ctx.t('settings.jog_side_left')) && sBtn(ctx.t('settings.jog_side_right')).classList.contains('ui-btn--primary'));
      sBtn(ctx.t('settings.jog_side_left')).click(); await sleep(300);
      const rootL = document.querySelector('.pg-jog-root');
      const padLeft = Math.min(...[...rootL.querySelectorAll('.ui-btn--jog')].map((b) => rc(b).left));
      check('jog side left: stored, the page is mirrored, the pad at the left screen edge', prefs.get('jogSide') === 'left' && localStorage.getItem('rmc.jogSide') === 'left'
            && store.get().ui.jogSide === 'left' && document.getElementById('app').dataset.jogside === 'left' && rootL.dataset.side === 'left'
            && padLeft <= 5 * mmPx, JSON.stringify([prefs.get('jogSide'), rootL.dataset.side, Math.round(padLeft)]));
      const rowL = [...rootL.querySelectorAll('.ui-btn--jog')].slice(0, 2).map((b) => [b.textContent.trim(), rc(b).left]);
      check('jog side left: "-" stays left of "+"', rowL.length === 2 && /−$/.test(rowL[0][0]) && /\+$/.test(rowL[1][0]) && rowL[0][1] < rowL[1][1], JSON.stringify(rowL));
      sBtn(ctx.t('settings.jog_side_right')).click(); await sleep(300);
      check('jog side right again', prefs.get('jogSide') === 'right' && document.querySelector('.pg-jog-root').dataset.side === 'right');

      // ---- UI-5: frame cap and antialiasing of the 3D view are device settings; the panel preset is the cheap one ----
      if (viewer()) {
        const panel = Math.abs(parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) - 5.9) < 0.005;   // fit or fixed
        const q0 = viewer().stats();
        check('3D view follows the scale preset (panel: 15 fps, no antialiasing, pixel ratio 1; else 30 fps, antialiasing)',
              prefs.get('viewFps') === null && prefs.get('viewAA') === null && (panel ? q0.maxFps === 15 && q0.antialias === false && q0.pixelRatio === 1
                                                                                     : q0.maxFps === 30 && q0.antialias === true), JSON.stringify([panel, q0.maxFps, q0.antialias, q0.pixelRatio]));
        sBtn('30').click(); await sleep(200);
        check('frame cap: a device setting, applied to the running view', prefs.get('viewFps') === 30 && viewer().stats().maxFps === 30 && localStorage.getItem('rmc.viewFps') === '30');
        sBtn('20').click(); await sleep(200);
        check('frame cap 20', viewer().stats().maxFps === 20);
        const aaWas = viewer().stats().antialias;
        const old = viewer();
        prefs.set('viewAA', !aaWas);
        const renewed = await waitFor(() => viewer() && viewer() !== old && viewer().stats().antialias === !aaWas, 4000);
        check('antialiasing: a device setting; the view is created anew with it', renewed && (!viewer().stats().webgl || viewer().stats().pixelRatio >= 1), String(renewed));
        prefs.set('viewFps', null); prefs.set('viewAA', null);
        const reset = await waitFor(() => viewer() && viewer().stats().antialias === q0.antialias && viewer().stats().maxFps === q0.maxFps, 4000);
        check('3D settings back to the preset (nothing stored)', reset && localStorage.getItem('rmc.viewFps') === null && localStorage.getItem('rmc.viewAA') === null);
        await sleep(600);
      }
      ctx.dialog.closeAll(); await sleep(150);

      // ---- UI-8: contrast of text on the coloured controls (WCAG AA 4.5 : 1) ----
      const lum = (c) => { const m = c.match(/[\d.]+/g).map(Number); const f = (v) => { v /= 255; return v <= 0.03928 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); };
        return 0.2126 * f(m[0]) + 0.7152 * f(m[1]) + 0.0722 * f(m[2]); };
      const bgOf = (el) => { for (let a = el; a; a = a.parentElement) { const c = getComputedStyle(a).backgroundColor; if (!/rgba\(.*, 0\)|transparent/.test(c)) return c; } return 'rgb(0,0,0)'; };
      const contrast = (el) => { const a = lum(getComputedStyle(el).color), b = lum(bgOf(el)); return (Math.max(a, b) + 0.05) / (Math.min(a, b) + 0.05); };
      const probeHost = document.createElement('div');
      document.querySelector('.shell-panel').appendChild(probeHost);
      lib.render(lib.html`<div><${uiMod.Button} label="primary" kind="primary" /><${uiMod.Button} label="danger" kind="danger" />
          <${uiMod.Badge} text="IDLE" kind="ok" /><${uiMod.Badge} text="SIM" kind="sim" /><${uiMod.Badge} text="REAL" kind="real" /><${uiMod.Badge} text="err" kind="error" />
          <${uiMod.Badge} text="warn" kind="warn" /></div>`, probeHost);
      await sleep(60);
      const low = [];
      const probeEls = [...probeHost.querySelectorAll('button, .ui-badge'), document.querySelector('.ui-tab--active'), document.querySelector('.shell-nav__key--on .shell-nav__label'), barBtn(ctx.t('action.run')),
                        document.querySelector('.viewer__btn--on') || document.querySelector('.viewer__toolbar button'), document.querySelector('.shell-state')];
      for (const el of probeEls) { if (!el) continue; const c = contrast(el); if (c < 4.5) low.push(el.textContent.trim() + ' ' + c.toFixed(2)); }
      check('contrast: text on primary / danger buttons, the active tab, ok / SIM / REAL / error badges, the Trail toggle >= 4.5 : 1', low.length === 0, low.join('; '));
      lib.render(null, probeHost); probeHost.remove();

      // ---- UI-6 / UI-11: the planned path is shown only while its motion is under way, in its own colour ----
      if (viewer()) {
        store.setIn('ui', { tab: 'teach', teach_view: 'split' }); await sleep(300);
        check('no planned path while idle', viewer().stats().path === false);
        const model = viewer().stats().model === 'ready';
        await ctx.cmd('move.joints', { joints_deg: [25, 25, 40, 0, -50, 0], speed_pct: 20 });
        const drawn = await waitFor(() => viewer().stats().path === true, 1500);
        check('planned path shown while the move is under way', !model || drawn, viewer().stats().model);
        await ctx.actions.stop();
        const gone = await waitFor(() => st.coreState(store.get()) === 'IDLE' && viewer().stats().path === false, 2000);
        check('planned path gone after STOP (state IDLE, nothing in flight)', gone && store.get().path.rev > 0);
        await ctx.cmd('move.joints', { joints_deg: [0, 20, 45, 0, -60, 0], speed_pct: 20 }); await sleep(300);
        mock.dropConnection(); await sleep(80);
        check('connection lost: the path cache is cleared, no path is drawn', store.get().path.rev === 0 && store.get().path.joints_deg.length === 0 && viewer().stats().path === false);
        await waitFor(() => store.get().conn.status === 'open' && !!store.get().state, 4000);
        await ctx.cmd('control.take', { force: true }); await sleep(200);
        await ctx.actions.stop(); await sleep(300);
        const css = getComputedStyle(document.documentElement);
        const pathColor = css.getPropertyValue('--c-path').trim().toLowerCase();
        check('the planned path has a colour of its own (not the blue of the Z axes, the goal or the trail)', !['#3d8bfd', css.getPropertyValue('--c-ghost').trim().toLowerCase(),
              css.getPropertyValue('--c-trail').trim().toLowerCase(), css.getPropertyValue('--c-preview').trim().toLowerCase(), css.getPropertyValue('--c-accent').trim().toLowerCase()].includes(pathColor), pathColor);
        const inset = viewer().stats().inset;
        const tb2 = rc(document.querySelector('.viewer__toolbar')), vw = rc(document.querySelector('.viewer'));
        check('camera presets are fitted below the view buttons (top inset = their height)', Math.abs(inset - (tb2.bottom - vw.top)) < 2 && inset >= 9 * mmPx, inset + ' vs ' + (tb2.bottom - vw.top));
        // ---- UI-4: point labels never lie on one another, never under the view buttons (needs WebGL: --gl) ----
        if (viewer().stats().webgl) {
          const pts = [];
          for (let i = 0; i < 6; i++) pts.push({ name: 'near' + i, pos_mm: [700 + i * 4, -13, 1043 + (i % 2) * 3], kind: i === 2 ? 'die' : '' });
          pts.push({ name: 'far', pos_mm: [300, 600, 300], kind: '' });
          const overlaps = async (view) => {
            viewer().setView(view); await sleep(500);
            const ls = [...document.querySelectorAll('.viewer__label')].filter((e) => getComputedStyle(e).display !== 'none');
            const rs = ls.map(rc); const tbar = rc(document.querySelector('.viewer__toolbar')); let bad = 0;
            for (let i = 0; i < rs.length; i++) {
              if (rs[i].top < tbar.bottom - 1 || !inside(rs[i], vw)) bad += 1;
              for (let j = i + 1; j < rs.length; j++) if (!apart(rs[i], rs[j])) bad += 1;
            }
            return [bad, ls.length, ls.map((e) => e.textContent)];
          };
          viewer().setPoints(pts); viewer().highlightPoint('near3');
          const res = [];
          for (const view of ['iso', 'front', 'side', 'top']) res.push(await overlaps(view));
          check('3D labels: no overlap, none under the view buttons, in every view', res.every((r) => r[0] === 0) && res.some((r) => r[1] >= 2), JSON.stringify(res.map((r) => [r[0], r[1]])));
          check('3D labels: the highlighted point keeps its label in every view', res.every((r) => r[2].includes('near3')), JSON.stringify(res.map((r) => r[2])));
          viewer().highlightPoint(null); viewer().setView('iso');
          viewer().setPoints(store.get().points.points.map((q) => ({ name: q.name, pos_mm: q.pos_mm, kind: q.kind })));
        }
      }

      // ---- UI-12 (2026-11-21): teach-pendant layout - F keys, TEACH, Run / Pause / Resume, the 3D slot ----
      {
        const qb = (label) => [...document.querySelectorAll('.shell-status__quick button')].find((b) => b.textContent.trim() === label);
        await ctx.cmd('control.take', { force: true }); await ctx.cmd('servo.set', { on: true }); await sleep(300);
        store.setIn('ui', { tab: 'teach', teach_view: 'list', selectedRows: [0] }); await sleep(400);
        const n0 = store.get().program ? store.get().program.steps.length : -1;
        const tb = document.querySelector('.pg-teach-teach');
        if (tb) tb.click();
        const added = await waitFor(() => store.get().program && store.get().program.steps.length === n0 + 1, 2000);
        check('TEACH: the TEACH key records the current pose as a MOVEL below the selection', !!tb && added && store.get().program.steps[1].type === 'MOVEL',
              `${n0} -> ${store.get().program ? store.get().program.steps.length : -1}`);
        window.dispatchEvent(new KeyboardEvent('keydown', { key: 'F2' })); await sleep(300);
        check('F2 (keyboard) opens RUN', store.get().ui.tab === 'run', store.get().ui.tab);
        document.querySelector('[data-nav="monitor"]').click(); await sleep(300);
        check('MONITOR key opens the monitor group with its sub-tabs', store.get().ui.tab === 'monitor' && document.querySelectorAll('.shell-tabs [role=tab]').length === 2,
              store.get().ui.tab);
        document.querySelector('[data-nav="run"]').click(); await sleep(300);
        const runB = barBtn(ctx.t('action.run'));
        if (runB) runB.click();
        const running = await waitFor(() => store.get().state.program.running, 2000);
        check('RUN page: Run starts the program; the status bar then offers Pause', running && !!qb(ctx.t('action.pause')));
        document.querySelector('[data-nav="io"]').click(); await sleep(250);
        if (qb(ctx.t('action.pause'))) qb(ctx.t('action.pause')).click();
        const paused = await waitFor(() => st.coreState(store.get()) === 'PAUSED', 2000);
        // a hardware pause first decelerates: the button says "Pausing…" and is disabled until the move is at rest
        const ready = await waitFor(() => store.get().state.program.pause.phase !== 'pausing' && !!qb(ctx.t('action.resume')), 3000);
        check('Pause from the status bar on another page -> PAUSED, Resume offered once the move is at rest', paused && ready);
        if (qb(ctx.t('action.resume'))) qb(ctx.t('action.resume')).click();
        check('Resume from the status bar -> RUNNING', await waitFor(() => st.coreState(store.get()) === 'RUNNING', 2000), st.coreState(store.get()));
        await ctx.actions.stop();
        await waitFor(() => !store.get().state.program.running, 3000); await sleep(200);
        check('after STOP the status bar offers no Pause / Resume', !qb(ctx.t('action.pause')) && !qb(ctx.t('action.resume')));
        store.setIn('ui', { tab: 'teach', teach_view: 'split' }); await sleep(600);
        const sv = rc(document.querySelector('.shell-viewer')), sl = rc(document.querySelector('.pg-teach-view'));
        check('the 3D view lies over the page slot (TEACH split)', Math.abs(sv.left - sl.left) < 2 && Math.abs(sv.top - sl.top) < 2
              && Math.abs(sv.width - sl.width) < 2 && Math.abs(sv.height - sl.height) < 2, JSON.stringify([sv, sl].map((r) => [r.left, r.top, r.width, r.height].map(Math.round))));
        store.setIn('ui', { tab: 'io' }); await sleep(600);
        check('no slot on the page -> the 3D view is hidden', getComputedStyle(document.querySelector('.shell-viewer')).display === 'none');
        store.setIn('ui', { teach_view: 'list' });
      }

      // ---- UI-10: Run is not offered for an empty program ----
      store.setIn('ui', { tab: 'run' });
      await ctx.cmd('program.new', { discard: true });
      await waitFor(() => store.get().program && store.get().program.steps.length === 0, 2000); await sleep(150);
      check('Run is disabled for an empty program although program.run would pass the checks', st.canSend(store.get(), 'program.run') === true
            && barBtn(ctx.t('action.run')).disabled === true);
      const g = await ctx.cmd('program.get', {});
      await ctx.cmd('program.step.add', { rev: g.rev, step: { type: 'DELAY', name: 'D1', delay_ms: 100 } });
      await waitFor(() => store.get().program && store.get().program.steps.length === 1, 2000); await sleep(150);
      check('Run is enabled again with one step', barBtn(ctx.t('action.run')).disabled === false);
      await ctx.cmd('program.new', { discard: true });
    }
  } catch (e) {
    out.push(['selftest crashed', false, String(e && e.stack ? e.stack : e)]);
  }
  done(out);
})();
'''

def doc_examples():
    """The `state` frame and the `hello` data printed in docs/API.md (the two big JSON examples)."""
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'docs', 'API.md')
    try:
        text = open(path, encoding='utf-8').read()
    except OSError:
        return None, None
    blocks = [json.loads(b) for b in re.findall(r'```json\n(\{\n.*?\n\})\n```', text, flags=re.S)]
    state = next((b for b in blocks if b.get('type') == 'state'), None)
    hello = next((b for b in blocks if 'you' in b and 'robot' in b), None)
    return state, hello

def shape_diff(doc, got, path=''):
    """Keys that the documented example has and the frame lacks, or the other way round (recursive)."""
    out = []
    if isinstance(doc, dict) and isinstance(got, dict):
        for k in doc:
            if k not in got: out.append(f'missing {path}{k}')
            else: out += shape_diff(doc[k], got[k], f'{path}{k}.')
        for k in got:
            if k not in doc: out.append(f'undocumented {path}{k}')
    elif isinstance(doc, dict) != isinstance(got, dict) and doc is not None and got is not None:
        out.append(f'type differs at {path[:-1]}')
    return out

def set_viewport(base, sid, w, h):
    """Make the VIEWPORT (innerWidth x innerHeight) exactly w x h."""
    call(base, 'POST', f'/session/{sid}/window/rect', {'width': w, 'height': h})
    for _ in range(6):
        time.sleep(0.3)                       # a compositor (--gl) applies the new size asynchronously
        iw, ih = call(base, 'POST', f'/session/{sid}/execute/sync',
                      {'args': [], 'script': 'return [window.innerWidth, window.innerHeight];'})
        if (iw, ih) == (w, h):
            return True
        rect = call(base, 'GET', f'/session/{sid}/window/rect')
        call(base, 'POST', f'/session/{sid}/window/rect',
             {'width': max(w, rect['width'] + (w - iw)), 'height': max(h, rect['height'] + (h - ih))})
    return False

# The regression tests of the pages live with the pages (OPEN_ISSUES WB1R-4 / WB2R-2); --selftest runs each part
# on a FRESHLY loaded mock page. (module, argument or None, run at every window size?)
PAGE_SELFTESTS = [('js/pages/lib/b1_selftest.js', 'jog', False), ('js/pages/lib/b1_selftest.js', 'states', False),
                  ('js/pages/lib/b2_selftest.js', None, False), ('js/pages/lib/b1_selftest.js', 'layout', True)]
PAGE_SELFTEST = r'''
const done = arguments[arguments.length - 1];
const [path, arg] = [arguments[0], arguments[1]];
import(new URL(path, document.baseURI).href)
  .then((m) => (arg === null ? m.default() : m.default(arg)))
  .then((r) => done(Array.isArray(r) ? r.map((x) => [String(x[0]), !!x[1], x[2] === undefined ? '' : String(x[2])]) : [[path + ' returned no list', false, '']]),
        (e) => done([[path + ' crashed', false, String(e && e.stack ? e.stack : e)]]));
'''

def load_fresh(base, sid, url, need_program=True):
    """Load `url` and wait (<= 18 s) until the shell has its first state frame (and the program cache)."""
    call(base, 'POST', f'/session/{sid}/url', {'url': url})
    time.sleep(2.5)
    cond = 'window.rmc.store.get().state' + (' && window.rmc.store.get().program' if need_program else '')
    for _ in range(30):
        if call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script': f'return !!(window.rmc && {cond});'}):
            return True
        time.sleep(0.5)
    return False

def run_page_selftests(base, sid, url, sizes):
    """-> number of failed checks. Each part on a fresh page; the layout part at every window size."""
    failed = 0
    for path, arg, every_size in PAGE_SELFTESTS:
        for (w, h) in (sizes if every_size else [(1280, 800)]):
            set_viewport(base, sid, w, h)
            if not load_fresh(base, sid, url):
                print(f'  FAIL {path} {arg or ""} {w}x{h}: the page did not boot'); failed += 1; continue
            results = call(base, 'POST', f'/session/{sid}/execute/async', {'args': [path, arg], 'script': PAGE_SELFTEST})
            bad = [r for r in results if not r[1]]
            for name, ok, detail in bad:
                print(f'  FAIL {name}{"  [" + detail + "]" if detail else ""}')
            print(f"  {'ok  ' if not bad else 'FAIL'} {os.path.basename(path)} {arg or ''} {w}x{h}: {len(results) - len(bad)}/{len(results)} passed")
            failed += len(bad)
    return failed

def main():
    args = sys.argv[1:]
    selftest = '--selftest' in args
    page_tests = '--no-page-tests' not in args
    args = [a for a in args if a not in ('--selftest', '--no-page-tests')]
    sizes = DEFAULT_SIZES
    profile_root = None
    if '--profile-root' in args:
        i = args.index('--profile-root'); profile_root = args[i + 1]; del args[i:i + 2]
    gl_display = None
    if '--gl' in args:
        i = args.index('--gl'); gl_display = args[i + 1]; del args[i:i + 2]
    if '--sizes' in args:
        i = args.index('--sizes')
        sizes = [tuple(int(v) for v in s.split('x')) for s in args[i + 1].split(',')]
        del args[i:i + 2]
    if not args:
        print(__doc__); return 2
    port = free_port()
    try:
        env = dict(os.environ)
        if profile_root:
            os.makedirs(profile_root, exist_ok=True)
            env['TMPDIR'] = os.path.abspath(profile_root)
        if gl_display:
            env.update({'WAYLAND_DISPLAY': gl_display, 'MOZ_ENABLE_WAYLAND': '1'}); env.pop('DISPLAY', None)
        # a snap-packaged geckodriver / firefox has a private /tmp: a profile root there is invisible to it.
        # Each session still gets its own fresh profile directory (rust_mozprofile*), so runs never share one.
        snap_tmp = bool(profile_root) and os.path.abspath(profile_root).startswith('/tmp/') and \
            (subprocess.run(['which', 'geckodriver'], capture_output=True, text=True).stdout.strip() or '/').startswith('/snap/')
        if snap_tmp:
            print(f'note: geckodriver is a snap - {profile_root} under /tmp is not visible to it; using its private /tmp')
        drv = subprocess.Popen(['geckodriver', '--port', str(port)] + (['--profile-root', os.path.abspath(profile_root)] if profile_root and not snap_tmp else []),
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
    except OSError as e:
        print('browser check could not run:', e); return 2
    base = f'http://127.0.0.1:{port}'
    rc = 0
    try:
        for _ in range(50):
            try:
                call(base, 'GET', '/status'); break
            except Exception:
                time.sleep(0.2)
        sess = call(base, 'POST', '/session', {'capabilities': {'alwaysMatch': {
            'browserName': 'firefox', 'moz:firefoxOptions': {'args': [] if gl_display else ['-headless'],
                                                              'prefs': GL_PREFS if gl_display else {}}}}})
        sid = sess['sessionId']
        call(base, 'POST', f'/session/{sid}/timeouts', {'script': 300000})   # a page selftest part runs about a minute
        for url in args:
            for (w, h) in sizes:
                exact = set_viewport(base, sid, w, h)
                call(base, 'POST', f'/session/{sid}/url', {'url': url})
                call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script': '''
                    window.__rmcErrors = [];
                    const orig = console.error;
                    console.error = function () { window.__rmcErrors.push(Array.from(arguments).join(' ')); orig.apply(console, arguments); };
                    window.addEventListener('error', (e) => window.__rmcErrors.push(String(e.message)));'''})
                time.sleep(2.5)
                for _ in range(30):                   # a cold browser may need longer: wait for the first state frame (<= 15 s more)
                    if call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script':
                            'return !!(window.rmc && window.rmc.store.get().state);'}):
                        break
                    time.sleep(0.5)
                time.sleep(0.5)
                res = call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script': PAGE_PROBE})
                problems = []
                if not exact or res['inner'] != [w, h]: problems.append(f"viewport is {res['inner']}, wanted {[w, h]}")
                if not res['booted']: problems.append(f"did not boot ({res['bootMsg']})")
                if res['seq'] is None: problems.append('no state frame')
                if not res['stopBtn']: problems.append('no STOP button')
                elif res['stopHmm'] < 14.99: problems.append(f"STOP is {res['stopHmm']:.2f} mm high (< 15)")
                elif not res['stopInside']: problems.append('STOP is not completely inside the viewport')
                elif res['stopCovered']: problems.append('something is painted over STOP')
                if res['pageScroll']: problems.append('page-level scrolling')
                if res['clippedTabs']: problems.append(f"clipped tabs: {res['clippedTabs']}")
                if res['errors']: problems.append(f"console errors: {res['errors'][:3]}")
                edge_text = ''
                if res['booted'] and res['seq'] is not None:
                    edge_problems, edge_text = jog_edge_problems(base, sid)
                    problems += edge_problems
                print(f"{'ok  ' if not problems else 'FAIL'} {w}x{h} mm={res['mm']} STOP={res['stopHmm']:.1f}mm "
                      f"state={res['coreState']} conn={res['conn']} {edge_text} {url}")
                for p in problems:
                    print('       ', p); rc = 1
            if selftest:
                set_viewport(base, sid, 1280, 800)
                call(base, 'POST', f'/session/{sid}/url', {'url': url})
                time.sleep(2.5)
                for _ in range(30):
                    if call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script':
                            'return !!(window.rmc && window.rmc.store.get().state && window.rmc.store.get().program);'}):
                        break
                    time.sleep(0.5)
                results = call(base, 'POST', f'/session/{sid}/execute/async', {'args': [], 'script': SELFTEST})
                bad = [r for r in results if not r[1]]
                for name, ok, detail in results:
                    print(f"  {'ok  ' if ok else 'FAIL'} {name}{'  [' + detail + ']' if (detail and not ok) else ''}")
                print(f"selftest: {len(results) - len(bad)}/{len(results)} passed")
                if bad: rc = 1
                # the frames of the backend have exactly the shape docs/API.md prints
                doc_state, doc_hello = doc_examples()
                got = call(base, 'POST', f'/session/{sid}/execute/sync', {'args': [], 'script':
                           'const s = window.rmc.store.get(); return { state: s.state, hello: s.hello };'})
                for name, doc, frame in (('state frame', doc_state, got['state']), ('hello', doc_hello, got['hello'])):
                    if doc is None:
                        print(f'  skip {name}: no example found in docs/API.md'); continue
                    diff = shape_diff(doc, frame)
                    print(f"  {'ok  ' if not diff else 'FAIL'} {name} has the shape of docs/API.md{'' if not diff else ': ' + ', '.join(diff)}")
                    if diff: rc = 1
                # the jog pad at the LEFT screen edge (device setting "jog side"), at every window size
                for (w, h) in sizes:
                    set_viewport(base, sid, w, h)
                    if not load_fresh(base, sid, url):
                        print(f'  FAIL jog side left {w}x{h}: the page did not boot'); rc = 1; continue
                    edge_problems, edge_text = jog_edge_problems(base, sid, 'left')
                    print(f"  {'ok  ' if not edge_problems else 'FAIL'} {w}x{h} {edge_text}")
                    for p in edge_problems:
                        print('       ', p); rc = 1
                if page_tests:
                    print('page selftests (b1_selftest.js / b2_selftest.js):')
                    if run_page_selftests(base, sid, url, sizes): rc = 1
        call(base, 'DELETE', f'/session/{sid}')
    except Exception as e:
        print('browser check could not run:', repr(e)); rc = 2
    finally:
        drv.terminate()
    return rc

if __name__ == '__main__':
    sys.exit(main())
