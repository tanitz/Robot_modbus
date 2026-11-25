// mock/mock_backend.js - OWNER: UI implementer A.
// The MOCK backend (docs/WEB.md section 7): lets the whole UI run from a plain
// static file server, with no core, when the page is opened with ?mock=1 (and
// no real core answers there - main.js checks). It speaks EXACTLY the messages
// of docs/API.md: the same command names, args (unknown keys -> bad_args),
// checks in the same order (command, role, control token, core state,
// freshness, arguments), reply data, error codes, `state` frames at 20 Hz and
// `event` frames. A page cannot tell it from the core except by `conn.mock` /
// `hello.core == "mock"`.
//
// What is simulated (mock_world / mock_motion / mock_seq / mock_commands.js):
// the nine core states incl. FAULT and reset; the control token; a robot whose
// joints move in real time (joint jog with session ids and the 300 ms deadman,
// go-to, bend, Cartesian jog and MOVEL through numeric IK on the viewer's
// model); a program run with all 13 step types, CALL, pause / resume, loop,
// run-to-step; points, calibration, variables, outputs, inputs; a programs
// "directory" in memory; the register table; the motion log (fake files);
// users, login / logout, sessions; clients.list / kick.
//
// FROZEN exports:
//   createMockTransport(options) -> WebSocket-like object for ApiClient
//   mockHttp                     -> { get(path), post(path, body) } for ApiClient
//   mockControl                  -> developer hooks (window.rmcMock)
//   loadFixtures()               -> imports ../pages/lib/mock_fixtures.js and runs it
//
// URL FLAGS (mock mode only; mockControl.applyUrlFlags, called by main.js):
//   role=viewer|operator|engineer|none   role of the client (none -> the login form;
//                                        mock accounts: eng1 / engineer1, op1 / operator1, view1 / viewer123)
//   fault=estop,alarm:1234,watchdog,link one or more fault causes at start (state FAULT)
//   monitor_only=1                       ladder without the protocol marker
//   plc=off                              start with the PLC disconnected
//   latency=<ms>                         slow replies
//   notice=<text>                        a sticky notice
//   insecure=1                           hello.insecure (the NO TLS warning)
//   api=<version>                        e.g. api=2.0 -> version mismatch
//   moveit=0   tcp=0                     MoveIt not ready / no tool pose
//   other=<role>[:take]                  a second client (with :take it holds the control token)
//   autoinput=0                          WAIT_IN is NOT answered by the simulated peripheral
//   run=1 | run=loop                     start the open program by itself once the model is there
//   fixtures=0                           do not load B's js/pages/lib/mock_fixtures*.js
import { COMMANDS, findCommand, STATE_LETTER, URGENT_COMMANDS, FRESH_ONLY_COMMANDS, STALE_MS } from '../command_table.js';
import { world, MockError, mockStep, emitEvent, setCoreState, setControl, stateFrame, now, wall, ROLE_RANK, fkFunction, API, online } from './mock_world.js';
import { checkArgs } from './mock_args.js';
import { tickRobot, killJog } from './mock_motion.js';
import { tickRun, programState, startRun } from './mock_seq.js';
import { handlers, safeStop, refault } from './mock_commands.js';

export { mockStep };

const TICK_MS = 20;
const FRAME_MS = 50;
const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

// ---- the simulation loop: one for the whole mock ------------------------------
let loop = null;
let lastTick = 0;
let lastFrame = 0;
function tick() {
  const t = now();
  const dt = Math.min(0.25, Math.max(0, (t - lastTick) / 1000));
  lastTick = t;
  try {
    tickRobot(dt, t);
    tickRun(dt, t);
  } catch (e) {
    console.error('mock: simulation step failed', e);
  }
  if (t - lastFrame >= FRAME_MS - 2 && !world.framesFrozen) {     // framesFrozen: a core that went silent (socket open)
    lastFrame = t;
    const frame = stateFrame(programState());
    world.lastFrame = frame;
    for (const c of world.clients) c.emit(frame);
  }
}
function ensureLoop() {
  if (loop !== null) return;
  lastTick = now();
  loop = setInterval(tick, TICK_MS);
}

// ---- the checks of docs/API.md section 5, in the core's order, then the handler ----
const err = (code, text) => ({ ok: false, error: { code, text } });
async function execute(client, cmd, args, waitedMs) {
  const spec = findCommand(cmd);
  if (!spec) return err('unknown_command', `unknown command '${cmd}'`);
  if ((ROLE_RANK[client.role] || 0) < ROLE_RANK[spec.role]) {
    return client.role === 'none' ? err('unauthenticated', 'login required') : err('forbidden', `role ${spec.role} required`);
  }
  if (spec.control && !(world.control && world.control.conn === client.conn)) return err('no_control', 'control token required');
  if (!spec.states.includes(STATE_LETTER[world.coreState])) {
    // the core's rule (src/app/core_app_commands.cpp): `fault` / `monitor_only` only for a command that IDLE
    // would accept, `not_connected` without a PLC link for a command that some linked state accepts;
    // everything else is `bad_state`
    const inIdle = spec.states.includes('I');
    const linked = [...'MIJVRPF'].some((l) => spec.states.includes(l));
    const s = world.coreState;
    const code = s === 'FAULT' && inIdle ? 'fault' : s === 'MONITOR_ONLY' && inIdle ? 'monitor_only'
      : (s === 'DISCONNECTED' || s === 'CONNECTING') && linked ? 'not_connected' : 'bad_state';
    return err(code, `'${cmd}' is not possible in state ${s}`);
  }
  if (FRESH_ONLY_COMMANDS.includes(cmd) && waitedMs > STALE_MS) {
    return err('timeout', `'${cmd}' waited ${Math.round(waitedMs)} ms behind another command - nothing was started`);
  }
  if (world.failNext[cmd]) {
    const code = world.failNext[cmd];
    delete world.failNext[cmd];
    return err(code, `mock: forced failure of ${cmd}`);
  }
  try {
    if (cmd !== 'stop') checkArgs(cmd, args);        // `stop` is ALWAYS executed (API.md 5.3): its args are not looked at
    const handler = world.handlers.get(cmd) || handlers[cmd];
    if (!handler) return err('not_implemented', `mock: command '${cmd}' is not implemented`);
    const data = await handler(args, client);
    return { ok: true, data: data && typeof data === 'object' ? data : {} };
  } catch (e) {
    if (e instanceof MockError) return err(e.code, e.text);
    console.error(e);
    return err('internal', String((e && e.message) || e));
  }
}

let nextConn = 1;

/** A WebSocket-like transport backed by the in-page mock. Its identity (user,
 *  role) is fixed when it is created, like a real WebSocket's. */
export function createMockTransport() {
  const t = { readyState: 0, onopen: null, onmessage: null, onclose: null, onerror: null };
  const who = world.session ? { user: world.session.user, role: world.session.role, session: true }
                            : { user: 'local', role: world.role, session: false };
  const client = { conn: nextConn++, ...who, since: wall(), emit: null, close: null, chain: Promise.resolve() };
  client.emit = (obj) => { if (t.readyState === 1 && t.onmessage) t.onmessage({ data: JSON.stringify(obj) }); };
  const shut = (code, reason) => {
    if (t.readyState === 3) return;
    t.readyState = 3;
    world.clients = world.clients.filter((c) => c !== client);
    if (world.control && world.control.conn === client.conn) { killJog('controller disconnected'); setControl(null, 'disconnect'); }
    if (t.onclose) setTimeout(() => { if (t.onclose) t.onclose({ code, reason }); }, 0);
  };
  client.close = shut;
  t.send = (text) => {
    if (t.readyState !== 1) throw new Error('mock transport is not open');
    let msg;
    try { msg = JSON.parse(text); } catch (e) { msg = null; }
    const idOk = msg && (typeof msg.id === 'number' || (typeof msg.id === 'string' && msg.id.length <= 64));
    if (!msg || typeof msg !== 'object' || !idOk || typeof msg.cmd !== 'string' || !/^[a-z0-9_.]{1,64}$/.test(msg.cmd)
        || (msg.args !== undefined && (typeof msg.args !== 'object' || msg.args === null || Array.isArray(msg.args)))) {
      setTimeout(() => client.emit({ type: 'reply', id: idOk ? msg.id : null, ok: false,
                                     error: { code: 'bad_request', text: 'not a command' } }), 0);
      return;
    }
    const arrived = now();
    const run = async () => {
      if (world.latency > 0) await delay(world.latency);
      if (t.readyState !== 1) return;
      const result = await execute(client, msg.cmd, msg.args || {}, now() - arrived - world.latency);
      client.emit({ type: 'reply', id: msg.id, ...result });
    };
    // one connection's commands run one after another - except the urgent ones, which never wait (docs/API.md 3.2)
    if (URGENT_COMMANDS.includes(msg.cmd)) run().catch((e) => console.error(e));
    else client.chain = client.chain.then(run).catch((e) => console.error(e));
  };
  t.close = () => shut(1000, '');
  setTimeout(() => {
    if (t.readyState !== 0) return;
    if (world.role === 'none' && !world.session) { shut(1008, 'unauthenticated'); return; }   // the upgrade would be a 401
    t.readyState = 1;
    world.clients.push(client);
    ensureLoop();
    if (t.onopen) t.onopen({});
  }, 0);
  return t;
}

/** The REST endpoints of docs/API.md section 2, mocked. */
export const mockHttp = {
  async get(path) {
    await delay(world.latency);
    if (path === '/api/version') return { api: world.apiVersion, core: 'mock', ui: world.uiBuild, sim: true, tls: false, mock: true };
    if (path === '/api/session') {
      const s = world.session;
      if (s) return { authenticated: true, user: s.user, role: s.role, loopback: true, login_required: false, sim: true };
      return { authenticated: false, user: world.role === 'none' ? '' : 'local', role: world.role, loopback: true,
               login_required: world.role === 'none', sim: true };
    }
    return { ok: false, error: { code: 'not_found', text: path } };
  },
  async post(path, body) {
    await delay(world.latency);
    if (path === '/api/login') {
      await delay(150);                                    // the password check takes a moment
      const b = body || {};
      if (typeof b.user !== 'string' || typeof b.password !== 'string') return { ok: false, error: { code: 'bad_request', text: 'user and password are required' } };
      const u = world.users.find((x) => x.name === b.user);
      if (!u || u.disabled || u.password !== b.password) {
        emitEvent('warn', 'auth', 'login_failed', 'login refused from 127.0.0.1', { remote: '127.0.0.1' });
        return { ok: false, error: { code: 'unauthenticated', text: 'wrong user or password' } };
      }
      world.session = { user: u.name, role: u.role };
      emitEvent('info', 'auth', 'login', `${u.name} logged in`, { user: u.name, role: u.role, remote: '127.0.0.1' });
      return { ok: true, user: u.name, role: u.role };
    }
    if (path === '/api/logout') {
      const s = world.session;
      if (!s) return { ok: false, error: { code: 'unauthenticated', text: 'login required' } };     // access "session" (API.md 2)
      world.session = null;
      if (s) {
        emitEvent('info', 'auth', 'logout', `${s.user} logged out`, { user: s.user, role: s.role, remote: '127.0.0.1' });
        for (const c of [...world.clients]) if (c.session && c.user === s.user) c.close(1008, 'logged_out');
      }
      return { ok: true };
    }
    if (path === '/api/stop') {
      const role = world.session ? world.session.role : world.role;
      if (!ROLE_RANK[role]) return { ok: false, error: { code: 'unauthenticated', text: 'login required' } };
      return { ok: true, data: handlers.stop() };
    }
    return { ok: false, error: { code: 'not_found', text: path } };
  },
};

function closeAll(code, reason) { for (const c of [...world.clients]) c.close(code, reason); }

/** Developer hooks (also on window.rmcMock) - docs/WEB.md section 7. */
export const mockControl = {
  world,
  /** MockError for handlers: throw mock.error('bad_args', "'index' must be 0..15"). */
  error: (code, text) => new MockError(code, text),
  step: mockStep,
  /** Replace / add the handler of a command: fn(args, client) -> data (or a Promise). The API checks still run first. */
  register(cmd, handler) {
    if (!findCommand(cmd)) throw new Error(`mock.register: '${cmd}' is not a command of docs/API.md`);
    world.handlers.set(cmd, handler);
  },
  /** Give a command back to the mock's own handler. */
  unregister(cmd) { world.handlers.delete(cmd); },
  /** Change the simulated world: fn(world). The next state frame shows it. */
  patchState(fn) { fn(world); },
  emitEvent,
  setCoreState(s) { setCoreState(s); },
  estop(on) { world.estop = !!on; if (on) refault(); },
  /** alarm(code): raise PLC alarm `code` (0 = the cause is gone). sticky: `reset` does not clear it. */
  alarm(code, sticky = false) { world.alarm = code | 0; world.alarmSticky = !!sticky && !!world.alarm; if (code) refault(); },
  watchdog(on) { world.hbTrip = !!on; if (on) refault(); },
  linkLost(on) { world.link = on ? 'lost' : 'online'; if (on) refault(); else emitEvent('info', 'plc', 'link_online', 'PLC link is back'); },
  monitorOnly(on) {
    world.monitorOnly = !!on;
    if (on) safeStop('monitor only');
    if (online()) setCoreState(on ? 'MONITOR_ONLY' : 'IDLE');
    if (on) emitEvent('warn', 'plc', 'monitor_only', 'the PLC program lacks the protocol marker D212.E - monitor only');
  },
  /** Clear a FAULT whose causes are gone (what `reset` does in the core). */
  clearFault() {
    if (world.estop || world.alarm || world.hbTrip || world.link === 'lost') return false;
    world.fault = { active: false, reasons: [], text: '', alarm: 0 };
    setCoreState('IDLE');
    return true;
  },
  setInput(index, on) { world.x = on ? (world.x | (1 << index)) : (world.x & ~(1 << index)); },
  setOutput(index, on) { world.y = on ? (world.y | (1 << index)) : (world.y & ~(1 << index)); },
  tcpValid(on) { world.tcpValid = !!on; },
  moveitReady(on) { world.moveitReady = !!on; },
  notice(text) { world.noticeSeq += 1; world.notice = { id: world.noticeSeq, text: String(text) }; emitEvent('warn', 'core', 'notice', String(text), { id: world.noticeSeq }); },
  /** The role of every client from now on (viewer / operator / engineer / none -> login form):
   *  a login is forgotten, open connections are closed (1008 account_changed) and reconnect with it. */
  setRole(role) { world.role = role; world.session = null; closeAll(1008, 'account_changed'); },
  latencyMs(n) { world.latency = Math.max(0, n | 0); },
  failNext(cmd, code) { world.failNext[cmd] = code; },
  /** Close every connection (the client's reconnect logic takes over; the control token is lost). */
  dropConnection() { closeAll(1006, ''); },
  /** Stop / resume the state frames while the socket stays open (a hung core, a stalled network). */
  freezeFrames(on) { world.framesFrozen = !!on; },
  /** Another client: { user, role, take: true (takes the token; force = engineer takeover) }. -> its conn id. */
  otherClient({ user = 'other', role = 'operator', take = false, force = false } = {}) {
    const conn = nextConn++;
    world.others.push({ conn, user, role, since: wall() });
    if (take && (!world.control || force)) {
      const had = !!world.control;
      if (had) killJog('control taken over');
      setControl({ conn, user, role, since: wall() }, had ? 'takeover' : 'take');
    }
    return conn;
  },
  /** Another client edited the open program: rev changes -> the page's next edit gets stale_rev. */
  remoteEdit() {
    world.program.rev += 1;
    world.program.dirty = true;
    emitEvent('info', 'core', 'program_changed', 'program changed', { rev: world.program.rev, name: world.program.name, dirty: true, reason: 'step.update' });
  },
  /** Put a calibration result of the given quality into the session. */
  calibQuality(kind) {
    const sample = (i) => ({ pos_mm: [1100 + i, 2 * i, 980], rpy_deg: [10 * i, 30, 0] });
    world.calib = {
      samples: [sample(0), sample(1), sample(2)], min_samples: 3, spread_deg: kind === 'degenerate' ? 6.0 : 41.0,
      spread_ok: kind !== 'degenerate',
      solution: { centre_mm: [1105, 0, 980.5], tip_offset_mm: [0, 0, 152.3], tip_offset_len_mm: 152.3,
                  residuals_mm: kind === 'low' ? [2.1, 1.8, 2.4] : [0.21, 0.35, 0.18], rms_mm: kind === 'low' ? 2.11 : 0.26,
                  rank: kind === 'degenerate' ? 5 : 6, degenerate: kind === 'degenerate', low_quality: kind === 'low' },
    };
    world.calibRev += 1;
  },
  commands: COMMANDS.map((c) => c[0]),
  /** Commands of the catalogue the mock answers (its own handler or a registered one) - all of them. */
  implemented: () => COMMANDS.map((c) => c[0]).filter((name) => world.handlers.has(name) || typeof handlers[name] === 'function'),

  // ---- beyond the skeleton ----
  /** WAIT_IN answered by a simulated peripheral after 1.5 s (default on). */
  autoInputs(on) { world.autoInputs = !!on; },
  /** plc.last_reject as the register page shows it (0..8). */
  lastReject(code) { world.lastReject = Math.max(0, Math.min(8, code | 0)); },
  insecure(on) { world.insecure = !!on; },
  /** The API version the mock claims (e.g. '2.0' -> version mismatch); reconnects the clients. */
  apiVersion(text) { world.apiVersion = String(text); closeAll(1006, ''); },
  /** Another build id of the files under web/ -> the "UI was updated" notice after the reconnect. */
  uiBuild(id) { world.uiBuild = String(id); closeAll(1006, ''); },
  /** Put the robot somewhere at once (degrees). */
  setJoints(deg) { if (Array.isArray(deg) && deg.length === 6 && deg.every(Number.isFinite)) world.joints = deg.slice(); },
  /** Start the open program without a controller (demo): 'loop' = endlessly. */
  run(loopMode) {
    if (loopMode === 'loop') world.loop = { enabled: true, count: 0, iter: 0 };
    if (world.coreState === 'IDLE') startRun({});
  },
  /** URL flags of mock mode (see the head of this file). */
  applyUrlFlags(params) {
    const get = (k) => params.get(k);
    const role = get('role');
    if (role && role in ROLE_RANK) world.role = role;
    if (get('latency')) world.latency = Math.max(0, parseInt(get('latency'), 10) || 0);
    if (get('insecure') === '1') world.insecure = true;
    if (get('api')) world.apiVersion = get('api');
    if (get('moveit') === '0') world.moveitReady = false;
    if (get('tcp') === '0') world.tcpValid = false;
    if (get('autoinput') === '0') world.autoInputs = false;
    if (get('notice')) mockControl.notice(get('notice'));
    if (get('monitor_only') === '1') { world.monitorOnly = true; world.coreState = 'MONITOR_ONLY'; }
    if (get('plc') === 'off') { world.link = 'disconnected'; world.coreState = 'DISCONNECTED'; }
    const other = get('other');
    if (other) {
      const [r, take] = other.split(':');
      if (r in ROLE_RANK && r !== 'none') mockControl.otherClient({ user: `${r}2`, role: r, take: take === 'take' });
    }
    for (const f of (get('fault') || '').split(',').filter(Boolean)) {
      const [kind, code] = f.split(':');
      if (kind === 'estop') mockControl.estop(true);
      else if (kind === 'alarm') mockControl.alarm(parseInt(code, 10) || 1234);
      else if (kind === 'watchdog') mockControl.watchdog(true);
      else if (kind === 'link') mockControl.linkLost(true);
    }
    const run = get('run');
    if (run === '1' || run === 'loop') {
      // wait for the model (MOVEL / BEND need its kinematics), at most 10 s
      const started = now();
      const timer = setInterval(() => {
        if (fkFunction() || now() - started > 10000) {
          clearInterval(timer);
          try { mockControl.run(run === 'loop' ? 'loop' : ''); } catch (e) { console.warn('mock: run= could not start the program', e); }
        }
      }, 200);
    }
  },
};

/** Run B's fixtures (js/pages/lib/mock_fixtures.js). Called by main.js in mock mode only.
 *  When the merge file itself cannot be loaded or run, the two owners' files behind it
 *  (mock_fixtures.b1.js / .b2.js) are run one by one, so that one broken file does not
 *  take the other's fixtures away. */
export async function loadFixtures() {
  try {
    if (new URLSearchParams(location.search).get('fixtures') === '0') {
      console.info('mock: fixtures=0 - B\'s fixtures are not loaded, every command runs on the mock\'s own handler');
      return;
    }
  } catch (e) { /* no location: load them */ }
  try {
    const m = await import('../pages/lib/mock_fixtures.js');
    if (m && typeof m.default === 'function') m.default(mockControl);
    return;
  } catch (e) {
    console.warn('mock: pages/lib/mock_fixtures.js could not be loaded or run - trying the owners\' files', e);
  }
  const owners = [() => import('../pages/lib/mock_fixtures.b1.js'), () => import('../pages/lib/mock_fixtures.b2.js')];
  for (const load of owners) {
    try {
      // eslint-disable-next-line no-await-in-loop
      const m = await load();
      if (m && typeof m.default === 'function') m.default(mockControl);
    } catch (e) {
      console.warn('mock: a fixtures file could not be loaded or run', e);
    }
  }
}

export const MOCK_API = API;
