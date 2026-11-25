// pages/lib/b1_selftest.js - OWNER: UI implementer B1 (written by the webB1 review).
// Regression tests of B1's pages (monitor, jog, io, registers, log, connection), run IN the page against
// the mock backend. NOTHING imports this file: the UI never loads it. It refuses to run without the mock
// (window.rmcMock exists in mock mode only - a real core never serves js/mock/).
//
// How to run (scripts/robot_mitsu_webdev, URL "/?mock=1&mm=5.9", window 1280x800), each part on a FRESHLY
// LOADED page, from the browser console or from a WebDriver script:
//     const results = await (await import('/js/pages/lib/b1_selftest.js')).default('jog');      // then reload
//     const results = await (await import('/js/pages/lib/b1_selftest.js')).default('states');
//     const results = await (await import('/js/pages/lib/b1_selftest.js')).default('layout');    // at EVERY window size
// -> [[name, passed, detail], ...]; a part takes about a minute. Headless Firefox has no WebGL, hence no
// kinematics in the mock: the Cartesian part answers jog.cart.start itself and checks what the page SENT.
//
// 'jog'    every hold goes through the deadman (one start, keepalives, exactly one stop - also on blur, tab
//          change, mode change, a second finger, a refused or a slow start); sign, joint index, units and
//          speed of every command; a tap is one step and never a queue of steps; go-to and bend ask first,
//          show the target and send nothing when the state changed meanwhile; outputs ask first; HTML in
//          names and core texts stays text; download URLs.
// 'states' every page in every core state and role (nothing crashes, nothing is logged, controls are
//          disabled with the reason); register polling rate and pause; the log filters and that a warning
//          seen under a filter is kept; motion log; connection settings through the keypad.
// 'layout' at the window size it is run in (1280x800, 800x1280, 1920x1080, 2560x1440 and a narrow one such as
//          1000x700 or 600x1024, all at their mm): tap targets >= 9 mm (jog >= 12 mm), gaps >= 1.5 mm, text
//          >= 2.2 mm, nothing clipped or overlapping, no sideways scroll, no page scroll, STOP visible.
import { downloadUrl } from './b1_common.js';

function captureConsole() {
  if (window.__rmcErrors) return;
  window.__rmcErrors = [];
  for (const k of ['error', 'warn']) {
    const orig = console[k];
    console[k] = function capture(...args) { window.__rmcErrors.push(`${k}: ${args.join(' ')}`); orig.apply(console, args); };
  }
  window.addEventListener('error', (e) => window.__rmcErrors.push(`uncaught: ${e.message}`));
  window.addEventListener('unhandledrejection', (e) => window.__rmcErrors.push(`unhandled: ${e.reason}`));
}

async function partJog() {
  const out = [];
  let restore = null;
  const check = (name, ok, detail) => out.push([name, !!ok, detail === undefined ? '' : (typeof detail === 'string' ? detail : JSON.stringify(detail))]);
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  try {
    const { ctx, store, api } = window.rmc;
    const mock = window.rmcMock;
    const sent = [];
    const own = Object.prototype.hasOwnProperty.call(api, 'command') ? api.command : null;
    const orig = api.command.bind(api);
    api.command = (cmd, args, opts) => { sent.push({ cmd, args: JSON.parse(JSON.stringify(args || {})) }); return orig(cmd, args, opts); };
    restore = () => { if (own) api.command = own; else delete api.command; };
    const of = (cmd) => sent.filter((c) => c.cmd === cmd);
    const motion = () => sent.filter((c) => /^(jog\.(joint|cart)\.start|move\.|io\.set_output|plc\.|servo|settings\.set|motionlog\.(start|stop))/.test(c.cmd));
    const clear = () => { sent.length = 0; };
    const ui = (patch) => { store.setIn('ui', patch); return sleep(250); };
    const st = () => store.get().state;
    const btn = (text, scope) => [...(scope || document).querySelectorAll('button')].find((b) => b.textContent.trim() === text);
    let pid = 100;
    const down = (el) => { pid += 1; el.dispatchEvent(new PointerEvent('pointerdown', { pointerId: pid, bubbles: true, cancelable: true, button: 0 })); return pid; };
    const up = (el, id) => el.dispatchEvent(new PointerEvent('pointerup', { pointerId: id, bubbles: true, cancelable: true, button: 0 }));
    const tap = async (el, ms = 60) => { const id = down(el); await sleep(ms); up(el, id); el.dispatchEvent(new MouseEvent('click', { bubbles: true })); };
    const dlg = () => document.querySelector('.ui-dialog__body');
    const dlgBtn = (text) => btn(text, dlg());
    const idle = async () => { for (let i = 0; i < 100 && st().core.state !== 'IDLE'; i += 1) await sleep(100); await sleep(150); };
    const root = () => document.querySelector('.pg-jog-root');

    await ctx.cmd('control.take', {}); await sleep(200);
    // ================= joint jog =================
    await ui({ tab: 'jog', jog_mode: 'joint' });
    clear();
    let j0 = st().joints.deg.slice();
    let b = btn('J2 +'); let id = down(b); await sleep(520);
    check('joint: one start with joint 1, dir +1, speed_pct of the action bar', of('jog.joint.start').length === 1 &&
      JSON.stringify(of('jog.joint.start')[0].args) === JSON.stringify({ joint: 1, dir: 1, speed_pct: store.get().ui.speedPct }), of('jog.joint.start'));
    check('joint: keepalives while held', of('jog.keepalive').length >= 3, of('jog.keepalive').length);
    check('joint: state JOG and the button is NOT disabled by its own jog', st().core.state === 'JOG' && b.getAttribute('aria-disabled') === 'false');
    up(b, id); await sleep(300);
    check('joint: exactly one jog.stop with the session', of('jog.stop').length === 1 && of('jog.stop')[0].args.session > 0, of('jog.stop'));
    await idle();
    check('joint: "J2 +" increased J2 only', st().joints.deg[1] > j0[1] + 0.05 && st().joints.deg.every((v, i) => i === 1 || Math.abs(v - j0[i]) < 1e-6), [j0, st().joints.deg]);
    const j1 = st().joints.deg.slice(); await sleep(300);
    check('joint: stands still after the release', Math.abs(st().joints.deg[1] - j1[1]) < 1e-6);
    clear(); j0 = st().joints.deg.slice(); await ui({ speedPct: 55 });
    b = btn('J3 −'); id = down(b); await sleep(350); up(b, id); await idle();
    check('joint: "J3 −" sends joint 2, dir -1, the new speed, and J3 decreases', of('jog.joint.start').length === 1 &&
      JSON.stringify(of('jog.joint.start')[0].args) === JSON.stringify({ joint: 2, dir: -1, speed_pct: 55 }) && st().joints.deg[2] < j0[2] - 0.05, of('jog.joint.start'));
    await ui({ speedPct: 30 });
    // click alone / second pointer / keyboard auto-repeat
    clear(); b = btn('J1 +'); b.dispatchEvent(new MouseEvent('click', { bubbles: true })); b.dispatchEvent(new MouseEvent('dblclick', { bubbles: true })); await sleep(200);
    check('joint: a click / dblclick without a pointer press starts nothing', motion().length === 0, motion());
    clear(); b.focus();
    b.dispatchEvent(new KeyboardEvent('keydown', { code: 'Space', key: ' ', bubbles: true, cancelable: true }));
    for (let i = 0; i < 6; i += 1) { await sleep(40); b.dispatchEvent(new KeyboardEvent('keydown', { code: 'Space', key: ' ', repeat: true, bubbles: true, cancelable: true })); }
    window.dispatchEvent(new KeyboardEvent('keyup', { code: 'Space', key: ' ', bubbles: true })); await sleep(300); await idle();
    check('joint: Space with auto-repeat = one start, one stop', of('jog.joint.start').length === 1 && of('jog.stop').length === 1, [of('jog.joint.start').length, of('jog.stop').length]);
    clear(); b.dispatchEvent(new KeyboardEvent('keydown', { code: 'Enter', key: 'Enter', bubbles: true, cancelable: true })); await sleep(150);
    check('joint: Enter starts nothing', motion().length === 0);
    // two fingers
    clear(); const bA = btn('J1 +'), bB = btn('J4 −'); const idA = down(bA); await sleep(150); const idB = down(bB); await sleep(200);
    check('joint: a second finger on another jog button is ignored', of('jog.joint.start').length === 1, of('jog.joint.start'));
    up(bB, idB); await sleep(100);
    check('joint: lifting the second finger does not end the first hold', of('jog.stop').length === 0 && st().core.state === 'JOG');
    up(bA, idA); await sleep(250); await idle();
    check('joint: first finger up -> stop', of('jog.stop').length === 1);
    // blur ends
    clear(); b = btn('J6 +'); id = down(b); await sleep(250); window.dispatchEvent(new Event('blur')); await sleep(250);
    check('joint: window blur ends the hold with a stop', of('jog.stop').length === 1); up(b, id); await idle();
    // tab change (unmount) ends
    clear(); b = btn('J6 −'); id = down(b); await sleep(250); await ui({ tab: 'monitor' });
    check('joint: leaving the tab ends the hold with a stop', of('jog.stop').length === 1, of('jog.stop')); await idle(); await ui({ tab: 'jog' });
    // mode switch ends
    clear(); b = btn('J6 +'); id = down(b); await sleep(250); await ui({ jog_mode: 'cart' });
    check('joint: switching the jog mode ends the hold with a stop', of('jog.stop').length === 1); await idle(); await ui({ jog_mode: 'joint' });
    // no control -> disabled
    await ctx.cmd('control.release', {}); await sleep(250); clear();
    b = btn('J1 +'); id = down(b); await sleep(200); up(b, id);
    check('joint: without the control token the buttons are disabled and send nothing', b.getAttribute('aria-disabled') === 'true' && motion().length === 0);
    check('joint: the page says why', /Take control first/.test(root().textContent));
    await ctx.cmd('control.take', {}); await sleep(250);
    // start refused -> no stop
    clear(); mock.failNext('jog.joint.start', 'estop'); b = btn('J1 +'); id = down(b); await sleep(300); up(b, id); await sleep(200);
    check('joint: a refused start is not followed by keepalive / stop', of('jog.joint.start').length === 1 && of('jog.keepalive').length === 0 && of('jog.stop').length === 0, sent.map((c) => c.cmd));
    // release while the start is pending
    clear(); mock.latencyMs(300); b = btn('J1 −'); id = down(b); await sleep(80); up(b, id); await sleep(900); mock.latencyMs(0);
    check('joint: released while the start was pending -> exactly one stop afterwards', of('jog.joint.start').length === 1 && of('jog.stop').length === 1, sent.map((c) => c.cmd));
    await idle();

    // ================= Cartesian jog =================
    await ui({ jog_mode: 'cart', cartFrame: 'world', cartStepMm: 1, cartStepDeg: 1, cartSpeedMms: 50 });
    // the mock plans with the viewer's FK, which headless Firefox does not have: answer the start ourselves
    let session = 7000; const cartStarts = [];
    mock.register('jog.cart.start', (a) => { cartStarts.push(a); session += 1; return { session }; });
    clear(); await tap(btn('X +')); await sleep(350);
    check('cart: a tap sends exactly one step (pointer + click + nothing else)', of('jog.cart.start').length === 1 &&
      JSON.stringify(of('jog.cart.start')[0].args) === JSON.stringify({ axis: 'x', dir: 1, frame: 'world', speed_mms: 50, mode: 'step', step: 1 }), of('jog.cart.start'));
    check('cart: a tap sends no keepalive and no stop', of('jog.keepalive').length === 0 && of('jog.stop').length === 0);
    // settings through the page's own controls
    btn('Tool').click(); await sleep(80);
    const segs = [...document.querySelectorAll('.pg-jog-seg')];
    btn('10', segs[2]).click(); btn('5', segs[3]).click(); await sleep(150);
    check('cart: frame / steps are stored in ui', store.get().ui.cartFrame === 'tool' && store.get().ui.cartStepMm === 10 && store.get().ui.cartStepDeg === 5, store.get().ui);
    await ui({ cartSpeedMms: 120 });
    check('cart: paired rotation speed is shown (120/250*15 = 7.2)', /rotation 7\.2/.test(root().textContent), root().textContent.slice(0, 300));
    clear(); await tap(btn('Rz −')); await sleep(250);
    check('cart: rotation tap = step in DEGREES, tool frame, dir -1', JSON.stringify(of('jog.cart.start').map((c) => c.args)) === JSON.stringify([{ axis: 'rz', dir: -1, frame: 'tool', speed_mms: 120, mode: 'step', step: 5 }]), of('jog.cart.start'));
    clear(); await tap(btn('Z −')); await sleep(250);
    check('cart: linear tap = step in MILLIMETRES', JSON.stringify(of('jog.cart.start').map((c) => c.args)) === JSON.stringify([{ axis: 'z', dir: -1, frame: 'tool', speed_mms: 120, mode: 'step', step: 10 }]), of('jog.cart.start'));
    // hold
    clear(); b = btn('Y −'); id = down(b); await sleep(200);
    check('cart: nothing is sent before the hold time', of('jog.cart.start').length === 0);
    await sleep(450);
    check('cart: hold = mode hold WITHOUT a step', JSON.stringify(of('jog.cart.start').map((c) => c.args)) === JSON.stringify([{ axis: 'y', dir: -1, frame: 'tool', speed_mms: 120, mode: 'hold' }]), of('jog.cart.start'));
    up(b, id); b.dispatchEvent(new MouseEvent('click', { bubbles: true })); await sleep(300);
    check('cart: release of a hold = one stop with its session, and no step', of('jog.stop').length === 1 && of('jog.stop')[0].args.session === session && of('jog.cart.start').length === 1, sent.map((c) => c.cmd));
    // key auto-repeat shorter than the hold time = one step
    clear(); b = btn('X −'); b.focus();
    b.dispatchEvent(new KeyboardEvent('keydown', { code: 'Space', key: ' ', bubbles: true, cancelable: true }));
    for (let i = 0; i < 3; i += 1) { await sleep(40); b.dispatchEvent(new KeyboardEvent('keydown', { code: 'Space', key: ' ', repeat: true, bubbles: true, cancelable: true })); }
    window.dispatchEvent(new KeyboardEvent('keyup', { code: 'Space', key: ' ', bubbles: true })); await sleep(300);
    check('cart: Space tap with auto-repeat = one step', of('jog.cart.start').length === 1 && of('jog.cart.start')[0].args.mode === 'step', of('jog.cart.start'));
    // pointercancel / blur before the hold time: neither tap nor hold
    clear(); b = btn('X +'); id = down(b); await sleep(60); b.dispatchEvent(new PointerEvent('pointercancel', { pointerId: id, bubbles: true })); await sleep(400);
    check('cart: pointercancel before the hold time sends nothing', motion().length === 0, motion());
    clear(); id = down(b); await sleep(60); window.dispatchEvent(new Event('blur')); await sleep(400); up(b, id);
    check('cart: blur before the hold time sends nothing', motion().length === 0, motion());
    // double tap while the first reply is on its way
    clear(); mock.latencyMs(400); await tap(btn('X +'), 40); await sleep(60); await tap(btn('X +'), 40); await sleep(60); await tap(btn('X +'), 40); await sleep(900); mock.latencyMs(0);
    check('cart: taps while the first step is still unanswered are dropped (no queue of steps)', of('jog.cart.start').length === 1, of('jog.cart.start').length);
    // a step in flight disables the buttons
    mock.patchState((w) => { w.state = 'JOG'; Object.assign(w.jog, { active: true, session: 9999, kind: 'cart_step', axis: 'x', dir: 1, frame: 'world', phase: 'moving' }); });
    await sleep(250); clear(); b = btn('Y +');
    const stepDisabled = b.getAttribute('aria-disabled'); await tap(b); await sleep(200);
    check('cart: while a step is in flight the buttons are disabled and send nothing', stepDisabled === 'true' && motion().length === 0, [stepDisabled, motion()]);
    mock.patchState((w) => { w.state = 'IDLE'; Object.assign(w.jog, { active: false, session: 0, kind: '', axis: '', dir: 0, frame: '', phase: '' }); });
    await sleep(250);
    // SAF-1: a TAP (one step: no button held, no keepalive, up to 50 s long) is stopped with ITS session when
    // nobody may be looking any more - page hidden, window blur, pagehide, tab / mode left
    {
      const stepOn = (s) => mock.patchState((w) => { Object.assign(w.jog, { active: true, session: s, kind: 'cart_step', axis: 'x', dir: 1, frame: 'world', phase: 'moving' }); });
      const stepOff = () => mock.patchState((w) => { Object.assign(w.jog, { active: false, session: 0, kind: '', axis: '', dir: 0, frame: '', phase: '' }); });
      const hide = () => { Object.defineProperty(document, 'hidden', { configurable: true, get: () => true }); document.dispatchEvent(new Event('visibilitychange')); delete document.hidden; };
      const tapEnds = async (name, cause, after) => {
        stepOff(); await sleep(300); clear();
        await tap(btn('X +')); await sleep(120);
        const s = session;
        stepOn(s); await sleep(200);                       // the state frames show the step in flight
        const before = of('jog.stop').length;
        await cause(); await sleep(350);
        check('cart tap: stopped on ' + name + ' (one jog.stop with the tap\'s session)', of('jog.cart.start').length === 1 && before === 0 && of('jog.stop').length === 1
          && of('jog.stop')[0].args.session === s, [of('jog.cart.start').length, before, of('jog.stop')]);
        stepOff(); if (after) await after(); await sleep(200);
      };
      await tapEnds('window blur', async () => window.dispatchEvent(new Event('blur')));
      await tapEnds('a hidden page', async () => hide());
      await tapEnds('pagehide', async () => window.dispatchEvent(new Event('pagehide')));
      await tapEnds('leaving the tab', () => ui({ tab: 'monitor' }), () => ui({ tab: 'jog' }));
      await tapEnds('leaving the Cartesian mode', () => ui({ jog_mode: 'joint' }), () => ui({ jog_mode: 'cart' }));
      // hidden while the start is still on its way: the stop follows as soon as the session is known
      stepOff(); await sleep(300); clear(); mock.latencyMs(300);
      await tap(btn('X +'), 40); await sleep(60); window.dispatchEvent(new Event('blur')); await sleep(900); mock.latencyMs(0);
      check('cart tap: blur while the start is unanswered -> jog.stop with the session when it arrives', of('jog.cart.start').length === 1 && of('jog.stop').length === 1
        && of('jog.stop')[0].args.session === session, [of('jog.cart.start').length, of('jog.stop')]);
      // a step that has ended is not "stopped" again, and a later tap is not stopped by an old blur
      clear(); await tap(btn('X +')); await sleep(120); stepOn(session); await sleep(200); stepOff(); await sleep(300);
      window.dispatchEvent(new Event('blur')); hide(); await sleep(300);
      check('cart tap: nothing is stopped once the step has ended', of('jog.stop').length === 0, of('jog.stop'));
      clear(); await tap(btn('X +')); await sleep(700); window.dispatchEvent(new Event('blur')); await sleep(300);
      check('cart tap: a step that never showed in a state frame is forgotten (no stop 0.7 s later)', of('jog.cart.start').length === 1 && of('jog.stop').length === 0, of('jog.stop'));
    }
    mock.unregister('jog.cart.start'); await sleep(250);

    // ================= go-to =================
    await ui({ jog_mode: 'goto', jog_goto_kind: 'joints', jog_goto_joints: null });
    check('goto joints: Move is disabled until a target is set', btn('Move joints').disabled === true);
    await ui({ jog_goto_joints: [5, 21, 44, 1, -59, 2] });
    clear(); btn('Move joints').click(); await sleep(250);
    check('goto joints: Move asks first and shows the target', !!dlg() && motion().length === 0 && /\+21\.00/.test(dlg().textContent) && /-59\.00/.test(dlg().textContent) && /30/.test(dlg().textContent), dlg() && dlg().textContent);
    if (dlg()) { dlgBtn('Cancel').click(); await sleep(250); }
    check('goto joints: Cancel sends nothing', motion().length === 0);
    btn('Move joints').click(); await sleep(250);
    if (dlg()) { [...dlg().querySelectorAll('button')].pop().click(); await sleep(300); }
    check('goto joints: confirmed -> move.joints {joints_deg, speed_pct}', JSON.stringify(of('move.joints').map((c) => c.args)) === JSON.stringify([{ joints_deg: [5, 21, 44, 1, -59, 2], speed_pct: 30 }]), of('move.joints'));
    await ctx.actions.stop(); await idle();
    await ui({ jog_goto_kind: 'pose', jog_goto_pose: null, jog_goto_linear: true });
    check('goto pose: Move is disabled until a target is set', btn('Move to pose').disabled === true);
    await ui({ jog_goto_pose: [900, -13, 1600, 0, 5, 10] });
    clear(); btn('Move to pose').click(); await sleep(250);
    check('goto pose: Move asks first and shows the target', !!dlg() && motion().length === 0 && /\+900\.00/.test(dlg().textContent) && /\+1600\.00/.test(dlg().textContent) && /\+10\.00/.test(dlg().textContent), dlg() && dlg().textContent);
    // the state changes while the question is open
    mock.estop(true); await sleep(250);
    if (dlg()) { [...dlg().querySelectorAll('button')].pop().click(); await sleep(300); }
    check('goto pose: confirmed after the core went to FAULT -> nothing is sent', motion().length === 0, motion());
    mock.estop(false); mock.clearFault(); await sleep(250);
    btn('Move to pose').click(); await sleep(250);
    if (dlg()) { [...dlg().querySelectorAll('button')].pop().click(); await sleep(300); }
    check('goto pose: confirmed -> move.pose {pos_mm, rpy_deg, speed_pct, linear}', JSON.stringify(of('move.pose').map((c) => c.args)) === JSON.stringify([{ pos_mm: [900, -13, 1600], rpy_deg: [0, 5, 10], speed_pct: 30, linear: true }]), of('move.pose'));
    await ctx.actions.stop(); await sleep(200); await idle();

    // ================= bend =================
    await ui({ jog_mode: 'bend', jog_bend: { src: '', off: [0, 0, 150], angle: 0, speed: null } });
    check('bend: disabled with angle 0', btn('Bend', document.querySelector('.pg-jog-actions')).disabled === true);
    await ui({ jog_bend: { src: '', off: [0, 0, 150], angle: -20, speed: null } });
    const bendBtn = () => btn('Bend', document.querySelector('.pg-jog-actions'));
    clear(); bendBtn().click(); await sleep(250);
    check('bend: asks first and shows angle, speed and pivot', !!dlg() && motion().length === 0 && /-20\.0/.test(dlg().textContent) && /5\.0/.test(dlg().textContent), dlg() && dlg().textContent);
    if (dlg()) { dlgBtn('Cancel').click(); await sleep(250); }
    check('bend: Cancel sends nothing', motion().length === 0);
    bendBtn().click(); await sleep(250);
    if (dlg()) { [...dlg().querySelectorAll('button')].pop().click(); await sleep(300); }
    check('bend: confirmed -> move.bend {angle_deg, speed_dps, offset_mm}', JSON.stringify(of('move.bend').map((c) => c.args)) === JSON.stringify([{ angle_deg: -20, speed_dps: 5, offset_mm: [0, 0, 150] }]), of('move.bend'));
    await ctx.actions.stop(); await sleep(200); await idle();
    const die = store.get().points.points.find((p) => p.kind === 'die');
    await ui({ jog_bend: { src: die.name, off: [1, 2, 3], angle: 15, speed: 2.5 } });
    clear(); bendBtn().click(); await sleep(250);
    if (dlg()) { check('bend: the question names the die point', dlg().textContent.includes(die.name), dlg().textContent); [...dlg().querySelectorAll('button')].pop().click(); await sleep(300); }
    check('bend by die point -> {angle_deg, speed_dps, point} without offset_mm', JSON.stringify(of('move.bend').map((c) => c.args)) === JSON.stringify([{ angle_deg: 15, speed_dps: 2.5, point: die.name }]), of('move.bend'));
    await ctx.actions.stop(); await sleep(200); await idle();

    // ================= I/O =================
    await ui({ tab: 'io' });
    const ioRoot = () => document.querySelector('.pg-io-root');
    const yBtn = (n) => btn('Y' + n, ioRoot());
    clear(); yBtn(3).click(); await sleep(250);
    check('io: an output asks first', !!dlg() && motion().length === 0 && /Y3/.test(dlg().textContent) && /ON/.test(dlg().textContent), dlg() && dlg().textContent);
    dlgBtn('Cancel').click(); await sleep(250);
    check('io: Cancel sends nothing', motion().length === 0);
    yBtn(3).click(); await sleep(250); [...dlg().querySelectorAll('button')].pop().click(); await sleep(400);
    check('io: confirmed -> io.set_output {index 3, on true} and the level comes from plc.y', JSON.stringify(of('io.set_output').map((c) => c.args)) === JSON.stringify([{ index: 3, on: true }]) &&
      (st().plc.y & 8) === 8 && yBtn(3).getAttribute('aria-checked') === 'true', of('io.set_output'));
    clear(); yBtn(3).click(); await sleep(250); check('io: switching OFF asks too', !!dlg() && /OFF/.test(dlg().textContent)); [...dlg().querySelectorAll('button')].pop().click(); await sleep(400);
    check('io: OFF -> {index 3, on false}', JSON.stringify(of('io.set_output').map((c) => c.args)) === JSON.stringify([{ index: 3, on: false }]) && (st().plc.y & 8) === 0);
    mock.setInput(9, true); await sleep(200);
    check('io: input X9 lights', !![...ioRoot().querySelectorAll('.pg-io-x')].find((e) => e.textContent.trim() === 'X9' && e.querySelector('.ui-led--on')));
    mock.setInput(9, false);
    mock.monitorOnly(true); await sleep(300);
    check('io: MONITOR_ONLY disables the outputs', yBtn(0).disabled === true && /Monitor only/.test(ioRoot().textContent));
    mock.monitorOnly(false); await sleep(300);

    // ================= injection =================
    const evil = '<img src=x onerror="window.__xss=1"><script>window.__xss=2</scr' + 'ipt><b id="xss-b">B</b>';
    mock.emitEvent('error', 'core', 'job_done', evil, null);
    mock.emitEvent('error', 'plc', 'plc_connect', evil, { ok: false, monitor_only: false, sim: false, code: '' });
    mock.emitEvent('error', 'motion', 'motion_log', evil, { active: false, saving: false, ok: false, base: evil, files: [] });
    mock.patchState((w) => { w.points.push({ name: evil, joints_deg: [0, 0, 0, 0, 0, 0], pos_mm: [1, 2, 3], rpy_deg: [0, 0, 0], kind: 'die' }); w.pointsRev += 1;
      w.job.last_ok = false; w.job.last_result = evil; w.jog.last_ok = false; w.jog.last_message = evil; });
    await sleep(500);
    for (const v of [['log', { log_view: 'messages' }], ['log', { log_view: 'motion' }], ['connection', {}], ['monitor', {}], ['registers', {}],
                     ['jog', { jog_mode: 'joint' }], ['jog', { jog_mode: 'goto' }], ['jog', { jog_mode: 'bend', jog_bend: { src: evil, off: [0, 0, 0], angle: 5, speed: null } }]]) {
      await ui(Object.assign({ tab: v[0] }, v[1])); await sleep(150);
    }
    const sel = document.querySelector('.pg-jog-wide button'); if (sel) { sel.click(); await sleep(250); }
    check('injection: HTML in core texts / names is shown as text, never parsed', window.__xss === undefined && !document.getElementById('xss-b') && !document.querySelector('.shell-main img, .ui-dialog__body img'), String(window.__xss));
    if (dlg()) { window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', code: 'Escape', bubbles: true })); await sleep(200); }
    ctx.dialog.closeAll && ctx.dialog.closeAll();
    const refused = ['//evil.example/x.csv', '/\\evil.example/x.csv', '\\\\evil.example/x', 'https://evil.example/x.csv', 'javascript:alert(1)', 'data:text/csv,a', '/\t/evil.example/x', '', null, '/a\\b.csv']
      .filter((u) => downloadUrl(u, 'x.csv') !== false);
    check('download: only a plain same-origin path is followed', refused.length === 0, refused);
    check('console is clean', (window.__rmcErrors || []).length === 0, window.__rmcErrors);
  } catch (e) {
    out.push(['functional test crashed', false, String(e && e.stack ? e.stack : e)]);
  } finally {
    if (restore) restore();
  }
  return out;
}

async function partStates() {
  const out = [];
  let restore = null;
  const check = (name, ok, detail) => out.push([name, !!ok, detail === undefined ? '' : (typeof detail === 'string' ? detail : JSON.stringify(detail))]);
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  try {
    const { ctx, store, api } = window.rmc;
    const mock = window.rmcMock;
    const sent = [];
    const own = Object.prototype.hasOwnProperty.call(api, 'command') ? api.command : null;
    const orig = api.command.bind(api);
    api.command = (cmd, args, opts) => { sent.push({ cmd, args: JSON.parse(JSON.stringify(args || {})) }); return orig(cmd, args, opts); };
    restore = () => { if (own) api.command = own; else delete api.command; };
    const of = (cmd) => sent.filter((c) => c.cmd === cmd);
    const clear = () => { sent.length = 0; };
    const ui = (patch) => { store.setIn('ui', patch); return sleep(250); };
    const st = () => store.get().state;
    const btn = (text, scope) => [...(scope || document).querySelectorAll('button')].find((b) => b.textContent.trim() === text);
    const dlg = () => document.querySelector('.ui-dialog__body');
    const root = (id) => document.querySelector('.pg-' + id + '-root');
    const text = (id) => root(id).textContent;
    const VIEWS = [['monitor', {}], ['jog', { jog_mode: 'joint' }], ['jog', { jog_mode: 'cart' }], ['jog', { jog_mode: 'goto', jog_goto_kind: 'pose' }],
      ['jog', { jog_mode: 'goto', jog_goto_kind: 'joints' }], ['jog', { jog_mode: 'bend' }], ['io', {}], ['registers', {}], ['log', { log_view: 'messages' }],
      ['log', { log_view: 'motion' }], ['connection', {}]];
    const tour = async (label) => {
      const missing = [];
      for (const v of VIEWS) { await ui(Object.assign({ tab: v[0] }, v[1])); if (!root(v[0]) || root(v[0]).textContent.length < 10) missing.push(v[0]); }
      check(label + ': every page renders', missing.length === 0, missing);
      const errs = (window.__rmcErrors || []).splice(0);
      check(label + ': console clean', errs.length === 0, errs);
    };
    const jogDisabled = () => [...root('jog').querySelectorAll('.ui-btn--jog')].every((b) => b.getAttribute('aria-disabled') === 'true');
    const waitOpen = async () => { for (let i = 0; i < 60 && !(store.get().conn.status === 'open' && store.get().state); i += 1) await sleep(100); await sleep(300); };

    // ---- no control (operator sees everything disabled, nothing hidden) ----
    await tour('no control');
    await ui({ tab: 'jog', jog_mode: 'joint' });
    check('no control: jog buttons disabled', jogDisabled());
    await ctx.cmd('control.take', {}); await sleep(250);
    await tour('IDLE with control');

    // ---- registers: polling ----
    await ui({ tab: 'registers', registers_paused: false, registers_group: 'all' }); clear(); await sleep(2000);
    const n = of('monitor.registers').length;
    check('registers: polls at <= 5 Hz', n >= 3 && n <= 10, n);
    check('registers: table has the rows and Last_Reject', root('registers').querySelectorAll('tbody tr').length >= 40 && /accepted/.test(text('registers')), root('registers').querySelectorAll('tbody tr').length);
    btn('CT', root('registers')).click(); await sleep(400);
    check('registers: group filter', [...root('registers').querySelectorAll('tbody tr')].length >= 6 && [...root('registers').querySelectorAll('tbody tr')].length <= 12, root('registers').querySelectorAll('tbody tr').length);
    btn('Pause', root('registers')).click(); await sleep(500); clear(); await sleep(1000);
    check('registers: Pause stops the polling', of('monitor.registers').length === 0 && /Paused/.test(text('registers')));
    btn('Resume', root('registers')).click(); await sleep(300); await ui({ registers_group: 'all' });
    mock.patchState((w) => { w.lastReject = 8; }); await sleep(900);
    check('registers: Last_Reject 8 is decoded', /8/.test(root('registers').querySelector('.pg-registers-reject').textContent) && root('registers').querySelector('.pg-registers-rejtext').textContent.length > 5, root('registers').querySelector('.pg-registers-reject').textContent);
    mock.patchState((w) => { w.lastReject = 0; });
    await ui({ tab: 'monitor' }); clear(); await sleep(1000);
    check('registers: no polling after the tab is left', of('monitor.registers').length === 0);

    // ---- log ----
    mock.emitEvent('warn', 'plc', 'var_mirror_fail', 'W-one', null); mock.emitEvent('error', 'motion', 'move_rejected', 'E-one', null); mock.emitEvent('info', 'seq', 'step_dispatch', 'I-one', null);
    await ui({ tab: 'log', log_view: 'messages', log_level: 'info' });
    const logRoot = () => root('log');
    check('log: all levels, newest first', /I-one/.test(logRoot().textContent) && logRoot().textContent.indexOf('I-one') < logRoot().textContent.indexOf('E-one'));
    clear(); btn('Errors', logRoot()).click(); await sleep(500);
    check('log: Errors filter + log.history {limit 1000, min_level warn}', /E-one/.test(logRoot().textContent) && !/W-one/.test(logRoot().textContent) && !/I-one/.test(logRoot().textContent) &&
      JSON.stringify(of('log.history').map((c) => c.args)) === JSON.stringify([{ limit: 1000, min_level: 'warn' }]), of('log.history'));
    btn('Warnings', logRoot()).click(); await sleep(400);
    check('log: Warnings filter shows warnings and errors', /E-one/.test(logRoot().textContent) && /W-one/.test(logRoot().textContent) && !/I-one/.test(logRoot().textContent));
    // a warning seen under a filter must not scroll away behind 500 newer info events
    btn('Errors', logRoot()).click(); await sleep(400);
    mock.emitEvent('error', 'motion', 'move_rejected', 'E-keep', null); await sleep(150);
    for (let i = 0; i < 620; i += 1) mock.emitEvent('info', 'seq', 'step_dispatch', 'flood ' + i, null);
    await sleep(500);
    check('log: an error seen under the filter stays although 600 newer messages pushed it out of the store',
      !store.get().events.some((e) => e.text === 'E-keep') && /E-keep/.test(logRoot().textContent), logRoot().textContent.slice(0, 200));
    btn('All', logRoot()).click(); await sleep(300);
    check('log: All shows at most 500 rows, newest first', logRoot().querySelectorAll('tbody tr').length <= 500 && /flood 619/.test(logRoot().querySelector('tbody tr').textContent), logRoot().querySelectorAll('tbody tr').length);
    // motion log
    await ui({ log_view: 'motion' }); clear();
    const ml = () => document.querySelector('.pg-log-pane--motion');
    btn('Start', ml()).click(); await sleep(500);
    check('motion log: Start -> motionlog.start {}, recording shown', JSON.stringify(of('motionlog.start').map((c) => c.args)) === '[{}]' && st().motion_log.active && /Recording/.test(ml().textContent));
    check('motion log: Start disabled while recording, Stop enabled', btn('Start', ml()).disabled && !btn('Stop', ml()).disabled);
    await ctx.cmd('move.joints', { joints_deg: [1, 21, 45, 0, -60, 0], speed_pct: 100 }); await sleep(900);
    btn('Stop', ml()).click(); await sleep(1800);
    check('motion log: Stop -> motionlog.stop {}, files listed with a Download each', JSON.stringify(of('motionlog.stop').map((c) => c.args)) === '[{}]' && of('motionlog.list').length >= 1 &&
      ml().querySelectorAll('tbody tr').length >= 1 && !!btn('Download', ml()), ml().textContent.slice(0, 300));
    for (let i = 0; i < 50 && st().core.state !== 'IDLE'; i += 1) await sleep(100);

    // ---- connection ----
    await ui({ tab: 'connection' });
    const cr = () => root('connection');
    check('connection: address in force and statistics', /192\.168\.3\.250 : 502, unit 1/.test(text('connection')) && /Round trip/.test(text('connection')));
    check('connection: Connect disabled while linked, Disconnect enabled', btn('Connect', cr()).disabled && !btn('Disconnect', cr()).disabled);
    // a setting through the keypad
    clear(); const portBtn = [...cr().querySelectorAll('label')].find((l) => /^Port/.test(l.textContent)).querySelector('button'); for (let i = 0; i < 30 && portBtn.disabled; i += 1) await sleep(100); portBtn.click(); await sleep(300);
    for (const k of ['1', '5', '0', '2', 'ok']) { dlg().querySelector('[data-key="' + k + '"]').click(); await sleep(60); }
    await sleep(400);
    check('connection: port through the keypad -> settings.set {plc_port: 1502}', JSON.stringify(of('settings.set').map((c) => c.args)) === JSON.stringify([{ plc_port: 1502 }]) && /1502/.test(portBtn.textContent), of('settings.set'));
    await ctx.cmd('settings.set', { plc_port: 502 }); await sleep(300);
    check('connection: a change by anybody (settings_changed) is shown', /502/.test(portBtn.textContent) && !/1502/.test(portBtn.textContent), portBtn.textContent);
    clear(); const servoBtn = [...cr().querySelectorAll('label')].find((l) => /^Servo maximum/.test(l.textContent)).querySelector('button'); servoBtn.click(); await sleep(300);
    for (const k of ['4', '0', 'ok']) { dlg().querySelector('[data-key="' + k + '"]').click(); await sleep(60); }
    await sleep(300);
    check('connection: servo maximum asks first', !!dlg() && of('settings.set').length === 0 && /33\.333/.test(dlg().textContent) && /40/.test(dlg().textContent), dlg() && dlg().textContent);
    if (dlg()) { btn('Cancel', dlg()).click(); await sleep(250); }
    check('connection: Cancel changes nothing', of('settings.set').length === 0);
    check('connection: engineer sees the configuration table', cr().querySelector('.pg-connection-config table') !== null);
    // disconnect / connect
    clear(); btn('Disconnect', cr()).click(); await sleep(500);
    check('connection: Disconnect in IDLE -> plc.disconnect {} at once', JSON.stringify(of('plc.disconnect').map((c) => c.args)) === '[{}]' && st().core.state === 'DISCONNECTED', sent.map((c) => c.cmd));
    await tour('DISCONNECTED');
    await ui({ tab: 'registers' }); clear(); await sleep(900);
    check('DISCONNECTED: registers do not poll and say why', of('monitor.registers').length === 0 && /PLC not connected/.test(text('registers')), text('registers').slice(0, 200));
    await ui({ tab: 'jog', jog_mode: 'joint' });
    check('DISCONNECTED: jog disabled with the reason', jogDisabled() && /PLC not connected/.test(text('jog')));
    await ui({ tab: 'monitor' });
    check('DISCONNECTED: monitor shows no positions (not zeros)', /no actual positions/.test(text('monitor')), text('monitor').slice(0, 200));
    await ui({ tab: 'io' });
    check('DISCONNECTED: outputs disabled', [...root('io').querySelectorAll('.pg-io-y button')].every((b) => b.disabled));
    await ui({ tab: 'connection' }); clear(); btn('Connect', cr()).click(); await sleep(300);
    check('connection: Connect -> plc.connect {} (stored settings)', JSON.stringify(of('plc.connect').map((c) => c.args)) === '[{}]', of('plc.connect'));
    check('CONNECTING: both buttons state', st().core.state === 'CONNECTING' ? btn('Connect', cr()).disabled : true);
    await tour('CONNECTING');
    for (let i = 0; i < 50 && st().core.state !== 'IDLE'; i += 1) await sleep(100);
    await ui({ tab: 'connection' });
    check('connection: the result of the connect is shown', /PLC connected/.test(text('connection')), text('connection').slice(0, 300));
    // disconnect while moving asks
    await ctx.cmd('move.joints', { joints_deg: [30, 21, 45, 0, -60, 0], speed_pct: 5 }); await sleep(300); clear();
    btn('Disconnect', cr()).click(); await sleep(300);
    check('connection: Disconnect while MOVING asks first', !!dlg() && of('plc.disconnect').length === 0);
    if (dlg()) { btn('Cancel', dlg()).click(); await sleep(200); }
    await tour('MOVING');
    await ui({ tab: 'jog', jog_mode: 'joint' });
    check('MOVING: jog disabled', jogDisabled());
    await ui({ jog_mode: 'goto', jog_goto_kind: 'joints', jog_goto_joints: [0, 0, 0, 0, 0, 0] });
    check('MOVING: go-to disabled, progress shown', btn('Move joints').disabled && /joint move|Moving/.test(text('jog')), text('jog').slice(-200));
    await ctx.actions.stop(); await sleep(300);
    for (let i = 0; i < 50 && st().core.state !== 'IDLE'; i += 1) await sleep(100);

    // ---- faults ----
    mock.estop(true); await sleep(300);
    await tour('FAULT (E-stop)');
    await ui({ tab: 'jog', jog_mode: 'joint' });
    check('FAULT: jog disabled, reason shown', jogDisabled() && /Fault/.test(text('jog')));
    await ui({ tab: 'monitor' });
    check('FAULT: monitor shows the fault text and the E-STOP light', /E-STOP/.test(text('monitor')) && !!root('monitor').querySelector('.pg-monitor-note--error'));
    await ui({ tab: 'io' });
    check('FAULT: outputs stay usable (release a clamp after an E-stop)', [...root('io').querySelectorAll('.pg-io-y button')].every((b) => !b.disabled));
    mock.estop(false); mock.clearFault(); await sleep(300);
    mock.alarm(1234); await sleep(300); await ui({ tab: 'monitor' });
    check('FAULT: alarm code shown', /Alarm 1234/.test(text('monitor')));
    mock.alarm(0); mock.clearFault(); await sleep(300);
    mock.linkLost(true); await sleep(400);
    await tour('FAULT (link lost)');
    mock.linkLost(false); mock.clearFault(); await sleep(400);
    mock.monitorOnly(true); await sleep(300);
    await tour('MONITOR_ONLY');
    await ui({ tab: 'jog', jog_mode: 'cart' });
    check('MONITOR_ONLY: jog disabled with the reason', jogDisabled() && /Monitor only/.test(text('jog')));
    await ui({ tab: 'connection' });
    check('MONITOR_ONLY: connection page says it', /monitor only/.test(text('connection')));
    mock.monitorOnly(false); await sleep(300);
    mock.tcpValid(false); await sleep(300);
    await tour('no tool pose');
    await ui({ tab: 'jog', jog_mode: 'goto', jog_goto_kind: 'pose', jog_goto_pose: null });
    check('no tool pose: go-to pose has no target and says why', btn('Move to pose').disabled && /No tool pose/.test(text('jog')));
    await ui({ jog_mode: 'bend', jog_bend: { src: '', off: [0, 0, 100], angle: 10, speed: null } });
    check('no tool pose: bend by offset is disabled', btn('Bend', root('jog').querySelector('.pg-jog-actions')).disabled && /No tool pose/.test(text('jog')));
    mock.tcpValid(true); mock.moveitReady(false); await sleep(300); await tour('MoveIt not ready'); mock.moveitReady(true);

    // ---- another client takes the control token during a hold ----
    await ui({ tab: 'jog', jog_mode: 'joint' }); clear();
    const b = btn('J1 +'); b.dispatchEvent(new PointerEvent('pointerdown', { pointerId: 900, bubbles: true, cancelable: true, button: 0 })); await sleep(300);
    mock.otherClient({ user: 'boss', role: 'engineer', take: true, force: true }); await sleep(700);
    const j = st().joints.deg[0]; await sleep(300);
    check('takeover during a hold: the jog is over, keepalives stop, buttons disabled', st().core.state !== 'JOG' && Math.abs(st().joints.deg[0] - j) < 1e-6 && jogDisabled(), st().core.state);
    const k = of('jog.keepalive').length; await sleep(400);
    check('takeover during a hold: no keepalive is sent any more', of('jog.keepalive').length === k);
    b.dispatchEvent(new PointerEvent('pointerup', { pointerId: 900, bubbles: true, cancelable: true, button: 0 })); await sleep(300);
    (window.__rmcErrors || []).splice(0);
    await ctx.cmd('control.take', { force: true }); await sleep(300);

    // ---- roles ----
    mock.setRole('viewer'); await sleep(600); await waitOpen();
    await tour('viewer');
    await ui({ tab: 'jog', jog_mode: 'joint' });
    check('viewer: jog disabled, "Operator role required"', jogDisabled() && /Operator role required/.test(text('jog')), text('jog').slice(-120));
    await ui({ tab: 'io' });
    check('viewer: outputs disabled', [...root('io').querySelectorAll('.pg-io-y button')].every((x) => x.disabled));
    await ui({ tab: 'connection' });
    check('viewer: no configuration table, settings disabled', !cr().querySelector('.pg-connection-config table') && [...cr().querySelectorAll('.pg-connection-form button')].every((x) => x.disabled));
    await ui({ tab: 'registers', registers_paused: false }); clear(); await sleep(900);
    check('viewer: registers are readable', of('monitor.registers').length >= 2 && root('registers').querySelectorAll('tbody tr').length > 10);
    mock.setRole('operator'); await sleep(600); await waitOpen();
    await ctx.cmd('control.take', { }); await sleep(300);
    await tour('operator');
    await ui({ tab: 'connection' });
    check('operator: may connect / disconnect, may not change settings', !btn('Disconnect', cr()).disabled && [...cr().querySelectorAll('.pg-connection-form button')].every((x) => x.disabled) && /Engineer role required/.test(text('connection')));
    // ---- connection to the core lost ----
    mock.setRole('engineer'); await sleep(600); await waitOpen();
    mock.dropConnection(); await sleep(150);
    await tour('socket dropped / reconnecting');
    await waitOpen();
    check('after the reconnect the control token is gone and the jog page says so', (await ui({ tab: 'jog', jog_mode: 'joint' }), jogDisabled() && /Take control first/.test(text('jog'))));
  } catch (e) {
    out.push(['sweep crashed', false, String(e && e.stack ? e.stack : e)]);
  } finally {
    if (restore) restore();
  }
  return out;
}

/** The layout rules of ARCHITECTURE 8 measured on the visible page `id` (sizes in mm of the device). */
function measure(id) {
  const mm = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
  const root = document.querySelector('.pg-' + id + '-root');
  const out = { id, problems: [], notes: [] };
  if (!root) { out.problems.push('no root'); return out; }
  const P = (s) => out.problems.push(s);
  const rr = root.getBoundingClientRect();
  out.box = [Math.round(rr.width / mm), Math.round(rr.height / mm)];
  if (document.documentElement.scrollHeight > innerHeight + 1 || document.documentElement.scrollWidth > innerWidth + 1) P('page-level scroll');
  const stop = document.querySelector('.ui-btn--stop'); const sr = stop.getBoundingClientRect();
  if (sr.height / mm < 14.99 || sr.right > innerWidth + 1 || sr.bottom > innerHeight + 1 || sr.top < 0) P('STOP not ok');
  const top = document.elementFromPoint(sr.left + sr.width / 2, sr.top + sr.height / 2);
  if (top !== stop && !stop.contains(top)) P('STOP covered by ' + (top && top.className));
  if (root.scrollWidth > root.clientWidth + 1) P('root scrolls sideways ' + root.scrollWidth + '>' + root.clientWidth);
  if (root.scrollHeight > root.clientHeight + 1) out.notes.push('root scrolls inside itself: ' + Math.round(root.scrollHeight / mm) + ' > ' + Math.round(root.clientHeight / mm) + ' mm');
  const vis = (el) => { const r = el.getBoundingClientRect(); return r.width > 0 && r.height > 0 && getComputedStyle(el).visibility !== 'hidden'; };
  const btns = [...root.querySelectorAll('button')].filter(vis);
  const txt = (b) => (b.textContent || '').trim().slice(0, 18);
  for (const b of btns) {
    const r = b.getBoundingClientRect(); const jog = b.classList.contains('ui-btn--jog'); const min = jog ? 11.99 : 8.99;
    if (r.height / mm < min || r.width / mm < min) P('small ' + (jog ? 'jog ' : '') + 'button "' + txt(b) + '" ' + (r.width / mm).toFixed(1) + 'x' + (r.height / mm).toFixed(1) + ' mm');
    if (b.scrollWidth > b.clientWidth + 1) P('button text clipped "' + txt(b) + '"');
  }
  for (let i = 0; i < btns.length; i++) for (let j = i + 1; j < btns.length; j++) {
    const a = btns[i].getBoundingClientRect(), b = btns[j].getBoundingClientRect();
    const dx = Math.max(0, Math.max(a.left, b.left) - Math.min(a.right, b.right));
    const dy = Math.max(0, Math.max(a.top, b.top) - Math.min(a.bottom, b.bottom));
    const d = Math.hypot(dx, dy) / mm;
    if (d < 1.49) P('gap ' + d.toFixed(2) + ' mm between "' + txt(btns[i]) + '" and "' + txt(btns[j]) + '"');
  }
  const seen = new Set();
  const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT);
  while (walker.nextNode()) {
    const n = walker.currentNode; if (!n.nodeValue.trim()) continue;
    const el = n.parentElement; if (!vis(el)) continue;
    const fs = parseFloat(getComputedStyle(el).fontSize) / mm;
    if (fs < 2.19) { const k = el.className + '|' + fs.toFixed(2); if (!seen.has(k)) { seen.add(k); P('font ' + fs.toFixed(2) + ' mm in .' + el.className + ' "' + n.nodeValue.trim().slice(0, 20) + '"'); } }
  }
  // elements poking out of the root sideways, or text clipped by overflow hidden
  for (const el of root.querySelectorAll('*')) {
    if (!vis(el)) continue; const r = el.getBoundingClientRect();
    if (r.right > rr.right + 1.5 || r.left < rr.left - 1.5) { P('outside root sideways: .' + el.className + ' "' + (el.textContent || '').trim().slice(0, 20) + '"'); break; }
  }
  for (const el of root.querySelectorAll('*')) {
    if (!vis(el)) continue; const cs = getComputedStyle(el);
    if ((cs.overflowX === 'hidden' || cs.overflowX === 'clip') && el.scrollWidth > el.clientWidth + 1 && !el.classList.contains('pg-monitor-bar')) P('clipped content in .' + el.className + ' "' + (el.textContent || '').trim().slice(0, 24) + '"');
  }
  return out;
}

const LAYOUT_VIEWS = [['monitor', {}], ['jog', { jog_mode: 'joint' }], ['jog', { jog_mode: 'cart' }], ['jog', { jog_mode: 'goto', jog_goto_kind: 'pose' }],
  ['jog', { jog_mode: 'goto', jog_goto_kind: 'joints' }], ['jog', { jog_mode: 'bend' }], ['io', {}], ['registers', {}], ['log', { log_view: 'messages' }],
  ['log', { log_view: 'motion' }], ['connection', {}]];

async function partLayout() {
  const out = [];
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  const { ctx, store } = window.rmc;
  await ctx.cmd('control.take', {});
  const monitorOnly = store.get().ui.layout === 'monitor';
  for (const [tab, uiState] of LAYOUT_VIEWS) {
    if (monitorOnly && tab !== 'monitor') continue;               // the monitor layout offers the monitor page only
    store.setIn('ui', { tab, ...uiState });
    await sleep(700);
    const r = measure(tab);
    const name = [tab, ...Object.values(uiState)].join(' ');
    out.push([`layout ${window.innerWidth}x${window.innerHeight}: ${name}`, r.problems.length === 0, [...r.problems, ...r.notes].join('; ')]);
  }
  const errs = (window.__rmcErrors || []).splice(0);
  out.push(['layout: console clean', errs.length === 0, errs.join(' | ')]);
  return out;
}

/** Run one part ('jog' | 'states' | 'layout') on a freshly loaded mock page. -> [[name, passed, detail], ...] */
export default async function b1Selftest(part) {
  if (!window.rmc || !window.rmcMock || !window.rmc.store.get().conn.mock) {
    return [['b1_selftest runs in mock mode only (?mock=1 without a real core)', false, '']];
  }
  captureConsole();
  if (part === 'jog') return partJog();
  if (part === 'states') return partStates();
  if (part === 'layout') return partLayout();
  return [[`unknown part '${part}' (jog | states | layout)`, false, '']];
}
