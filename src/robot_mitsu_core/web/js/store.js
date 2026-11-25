// store.js - OWNER: UI implementer A. The client-side state store
// (docs/WEB.md section 5). The store core and EVERY selector of WEB.md 5.2
// are working code with FROZEN signatures: A may replace a body, never a
// name, a parameter list or the meaning of a result (B builds on them).
//
// Shape of store.get():
//   conn    { status, mock, connId, user, role, loopback, session, error, stale }
//           stale: the socket is open but the state frames are overdue (api.stale) - what is shown is old
//   hello   reply data of the `hello` command, or null
//   state   the last `state` frame EXACTLY as received (docs/API.md 4.1), or null
//   events  the last 500 `event` frames, oldest first
//   program { name, rev, dirty, steps: [...], warnings: [...] } - cache of `program.get`, or null
//   points  { rev, points: [...] }             - cache of `points.list`
//   path    { rev, label, joints_deg, times_s } - cache of `path.get`
//   ui      device / view state owned by the UI (never sent to the core)
import { useEffect, useRef, useState } from './lib.js';
import { findCommand, STATE_LETTER } from './command_table.js';

const MAX_EVENTS = 500;

export function createStore() {
  let value = {
    conn: { status: 'connecting', mock: false, connId: 0, user: '', role: 'none', loopback: false, session: false, error: '',
            stale: false },
    hello: null,
    state: null,
    events: [],
    program: null,
    points: { rev: -1, points: [] },
    path: { rev: 0, label: '', joints_deg: [], times_s: [] },
    ui: { mm: 3.78, layout: 'two', tab: '', speedPct: 30, cartSpeedMms: 50, cartStepMm: 1, cartStepDeg: 1,
          cartFrame: 'world', stopFailed: false, selectedRows: [] },
  };
  const listeners = new Set();
  // A listener that throws must not keep the others (the status bar, STOP's
  // banner) from hearing about the change.
  const notify = () => { for (const fn of [...listeners]) { try { fn(value); } catch (e) { console.error(e); } } };

  return {
    get: () => value,
    /** Shallow-merge a patch into the top level and notify. */
    set(patch) { value = { ...value, ...patch }; notify(); },
    /** Shallow-merge into one top-level object (e.g. setIn('ui', { tab: 'jog' })).
     *  Nothing happens (no notification) when the patch changes nothing. */
    setIn(key, patch) {
      const cur = value[key];
      let same = cur !== null && typeof cur === 'object';
      if (same) for (const k of Object.keys(patch)) if (!Object.is(cur[k], patch[k])) { same = false; break; }
      if (same) return;
      value = { ...value, [key]: { ...cur, ...patch } };
      notify();
    },
    pushEvent(frame) {
      const events = value.events.length >= MAX_EVENTS ? value.events.slice(1) : value.events.slice();
      events.push(frame);
      value = { ...value, events };
      notify();
    },
    subscribe(fn) { listeners.add(fn); return () => listeners.delete(fn); },
  };
}

function shallowEqual(a, b) {
  if (Object.is(a, b)) return true;
  if (typeof a !== 'object' || typeof b !== 'object' || a === null || b === null) return false;
  if (Array.isArray(a) !== Array.isArray(b)) return false;
  const ka = Object.keys(a), kb = Object.keys(b);
  if (ka.length !== kb.length) return false;
  for (const k of ka) if (!Object.is(a[k], b[k])) return false;
  return true;
}

/** Hook factory: const useStore = makeUseStore(store); const st = useStore(s => s.state?.core.state);
 *  The component re-renders only when the SELECTED value changes (shallow compare),
 *  which is what keeps 20 Hz state frames cheap. */
export function makeUseStore(store) {
  return function useStore(selector, isEqual = shallowEqual) {
    const [, force] = useState(0);
    const sel = useRef(selector);
    sel.current = selector;
    const last = useRef(undefined);
    const current = selector(store.get());
    last.current = current;
    const eq = useRef(isEqual);
    eq.current = isEqual;
    useEffect(() => {
      const check = (v) => {
        const next = sel.current(v);
        if (!eq.current(last.current, next)) { last.current = next; force((n) => n + 1); }
      };
      const unsubscribe = store.subscribe(check);
      check(store.get());                 // a change between the render and this effect is not lost
      return unsubscribe;
    }, []);
    return current;
  };
}

// ---- selectors (pure functions of store.get(); docs/WEB.md 5.2) ------------
const ROLE_RANK = { none: 0, viewer: 1, operator: 2, engineer: 3 };
const NO_MOTION = ['DISCONNECTED', 'CONNECTING', 'MONITOR_ONLY', 'IDLE', 'FAULT'];
/** Still sent while the state frames are overdue (the same list as STALE_ALLOWED of api.js). */
const STALE_OK = ['stop', 'jog.stop', 'jog.keepalive'];
/** The socket is open but the state frames are overdue: everything on the screen is old. */
export const isStale = (s) => !!s.conn.stale;

/** The core state name; 'DISCONNECTED' before the first state frame. */
export const coreState = (s) => (s.state ? s.state.core.state : 'DISCONNECTED');
export const roleAtLeast = (s, role) => (ROLE_RANK[s.conn.role] || 0) >= ROLE_RANK[role];
/** This connection holds the control token. */
export const hasControl = (s) => !!s.state && s.state.control.held && s.state.control.conn === s.conn.connId;

/** THE rule: would command `cmd` pass the role / control-token / core-state
 *  checks of docs/API.md section 5 right now? A control is enabled exactly
 *  when canSend() of its command is true (plus the page's own argument
 *  checks). False while the connection to the core is not open, with a
 *  version mismatch, for an unknown command, and - except stop / jog.stop /
 *  jog.keepalive - while the state frames are overdue (conn.stale): a
 *  command pressed on an old picture would run late, when the core reads
 *  its socket again. */
export function canSend(s, cmd) {
  const spec = findCommand(cmd);
  if (!spec || s.conn.status !== 'open') return false;
  if (s.conn.stale && !STALE_OK.includes(cmd)) return false;
  if (!roleAtLeast(s, spec.role)) return false;
  if (spec.control && !hasControl(s)) return false;
  return spec.states.includes(STATE_LETTER[coreState(s)] || '?');
}

/** A motion may be started: operator + control token + state IDLE. */
export const canMove = (s) => canSend(s, 'move.joints');
/** A JOG button is usable: like canMove, and ALSO while this connection's own
 *  jog is running (state JOG) - otherwise the held button would be disabled
 *  by the very jog it started. Jog buttons use canJog, never canMove. */
export const canJog = (s) => canMove(s) ||
  (s.conn.status === 'open' && !s.conn.stale && roleAtLeast(s, 'operator') && hasControl(s) && coreState(s) === 'JOG');
/** The open program / the points may be edited: engineer + control + a no-motion state. */
export const canEdit = (s) => canSend(s, 'program.step.update');
/** A PLC link exists (or existed: FAULT). */
export const isLinked = (s) => !['DISCONNECTED', 'CONNECTING'].includes(coreState(s));
export const isFault = (s) => coreState(s) === 'FAULT';
/** A program run is active (RUNNING or PAUSED, also run-to-step). */
export const isRunning = (s) => !!s.state && s.state.program.running;
/** Nothing moves on the core's behalf. */
export const isNoMotion = (s) => NO_MOTION.includes(coreState(s));
/** Actual joints in degrees [6], or null when there are none (no link / no status yet). */
export const jointsDeg = (s) => (s.state && s.state.joints.valid ? s.state.joints.deg : null);
/** { valid, pos_mm, rpy_deg } or null before the first frame. */
export const tcp = (s) => (s.state ? s.state.tcp : null);
/** Decoded D212 flags (docs/API.md plc.flags), or null before the first frame. */
export const flags = (s) => (s.state ? s.state.plc.flags : null);
/** true = the core talks to the simulator (verified), false = real PLC, null = not known yet. */
export const isSim = (s) => (s.state ? s.state.core.sim : null);
