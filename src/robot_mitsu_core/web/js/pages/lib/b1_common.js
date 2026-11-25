// pages/lib/b1_common.js - OWNER: UI implementer B1.
// Helpers shared by B1's pages (monitor, jog, io, registers, log, connection):
// number formatting, the "why is this control disabled" line, a segmented
// selector and a numeric entry built from the shell's primitives, the size of
// a page box in millimetres, and the small pose maths of the bend read-out.
// Everything here is view code: no state is kept outside the store.
import { html, useEffect, useLayoutEffect, useRef, useState } from '../../lib.js';
import { Button } from '../../ui/index.js';
import { canSend, coreState, hasControl, roleAtLeast } from '../../store.js';

export const DASH = '—';
export const DEG2RAD = Math.PI / 180;

/** Fixed-point text of a number ("—" when it is not a finite number). `sign`: always show + / -. */
export function fmt(value, decimals = 0, sign = false) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return DASH;
  const text = value.toFixed(decimals);
  // never "-0.00": a value that rounds to zero is shown without a sign
  const zero = Number(text) === 0;
  if (zero) return (sign ? '+' : '') + Math.abs(value).toFixed(decimals);
  return sign && value > 0 ? `+${text}` : text;
}

/** Round to `decimals` (used in store selectors so that a component re-renders only when the SHOWN value changes). */
export function round(value, decimals) {
  const f = 10 ** decimals;
  return Math.round(value * f) / f;
}

export function clamp(value, lo, hi) { return Math.min(hi, Math.max(lo, value)); }

/** The whole-number speed of the action bar (store.ui.speedPct), always a valid `speed_pct`. */
export function speedPct(ctx) {
  const s = ctx.store.get();
  const range = s.hello ? s.hello.limits.speed_pct : [1, 100];
  const v = Math.round(Number(s.ui.speedPct));
  return clamp(Number.isFinite(v) ? v : range[0], range[0], range[1]);
}

// ---- core state names ---------------------------------------------------------------
const STATES = ['DISCONNECTED', 'CONNECTING', 'MONITOR_ONLY', 'IDLE', 'JOG', 'MOVING', 'RUNNING', 'PAUSED', 'FAULT'];
/** Display text of a core state name (through the strings table, so a translation can rename it). */
export function stateText(t, state) {
  return STATES.includes(state) ? t(`page.b1.state.${state}`) : t('page.b1.state.other', { state });
}

// ---- why a control is disabled -------------------------------------------------
const WHY_STATE = {
  DISCONNECTED: 'page.b1.why.disconnected',
  CONNECTING: 'page.b1.why.connecting',
  MONITOR_ONLY: 'page.b1.why.monitor_only',
  FAULT: 'page.b1.why.fault',
};

/** Why command `cmd` would be refused right now, as a strings key ('' = it would be accepted).
 *  Mirrors the order of the checks of docs/API.md section 5: connection, role, control token, core state.
 *  `role` / `control` are what the command needs (docs/API.md; the page knows its own commands). */
export function refusalKey(s, cmd, role = 'operator', control = true) {
  if (canSend(s, cmd)) return '';
  if (s.conn.status !== 'open') return 'page.b1.why.offline';
  if (s.conn.stale && !['stop', 'jog.stop', 'jog.keepalive'].includes(cmd)) return 'page.b1.why.stale';
  if (!roleAtLeast(s, role)) return `page.b1.why.role_${role}`;
  if (control && !hasControl(s)) return 'page.b1.why.control';
  return WHY_STATE[coreState(s)] || 'page.b1.why.state';
}

/** One line that says why the page's controls are disabled. It always takes its line, so the layout does not jump.
 *  `ok(s)`: an optional selector that overrides the command check (jog buttons: canJog - the state is JOG while held). */
export function Why({ ctx, cmd, role = 'operator', control = true, ok, cls }) {
  const key = ctx.useStore((s) => (ok && ok(s) ? '' : refusalKey(s, cmd, role, control)));
  const state = ctx.useStore(coreState);
  return html`<p class=${cls} role="status">${key ? ctx.t(key, { state: stateText(ctx.t, state) }) : ' '}</p>`;
}

// ---- small controls built from the shell's primitives ------------------------------
/** A row of buttons of which one is selected. options: [{ value, label }]. */
export function Segmented({ options, value, onChange, disabled = false, cls }) {
  return html`<div class=${cls} role="group">
    ${options.map((o) => html`<${Button} key=${String(o.value)} label=${o.label} disabled=${disabled}
        kind=${o.value === value ? 'primary' : ''} onClick=${() => { if (o.value !== value) onChange(o.value); }} />`)}
  </div>`;
}

/** A value that is edited with the on-screen keypad (ctx.keypad.number). `text` overrides the shown text. */
export function NumEntry({ ctx, title, value, onChange, min, max, decimals = 0, unit = '', disabled = false, sign = false, text }) {
  const open = async () => {
    const start = typeof value === 'number' && Number.isFinite(value) ? round(value, decimals) : undefined;
    const v = await ctx.keypad.number({ title, value: start, min, max, decimals, unit });
    if (v !== null && v !== undefined) onChange(v);
  };
  const shown = text !== undefined ? text : ctx.t('page.b1.value_unit', { value: fmt(value, decimals, sign), unit });
  return html`<${Button} label=${shown} title=${title} disabled=${disabled} onClick=${open} />`;
}

// ---- hooks ------------------------------------------------------------------------
function pxPerMm() {
  const v = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm'));
  return v > 0 ? v : 3.78;
}

/** [ref, { w, h }]: the size of the element behind `ref` in whole millimetres of the device
 *  (0 x 0 before it is measured). For the few layout decisions CSS cannot take without container
 *  queries: how many columns a table shows, 8 or 4 I/O points per row. */
export function useBoxMm(ctx) {
  const ref = useRef(null);
  const mm = ctx.useStore((s) => s.ui.mm);
  const [box, setBox] = useState({ w: 0, h: 0 });
  useLayoutEffect(() => {
    const el = ref.current;
    if (!el) return undefined;
    const measure = () => {
      const k = pxPerMm();
      const r = el.getBoundingClientRect();
      const next = { w: Math.round(r.width / k), h: Math.round(r.height / k) };
      setBox((old) => (old.w === next.w && old.h === next.h ? old : next));
    };
    measure();
    if (typeof ResizeObserver === 'undefined') {
      window.addEventListener('resize', measure);
      return () => window.removeEventListener('resize', measure);
    }
    // measured in the next frame, not inside the observer's callback: a re-render that changes the layout there
    // makes the browser log "ResizeObserver loop completed with undelivered notifications"
    let raf = 0;
    const ro = new ResizeObserver(() => { if (!raf) raf = requestAnimationFrame(() => { raf = 0; measure(); }); });
    ro.observe(el);
    return () => { ro.disconnect(); if (raf) cancelAnimationFrame(raf); };
  }, [mm]);
  return [ref, box];
}

/** true while the browser tab / kiosk window is visible. */
export function usePageVisible() {
  const [visible, setVisible] = useState(!document.hidden);
  useEffect(() => {
    const on = () => setVisible(!document.hidden);
    document.addEventListener('visibilitychange', on);
    return () => document.removeEventListener('visibilitychange', on);
  }, []);
  return visible;
}

/** A ref that is true while the component is mounted (to drop the result of a command that outlived its page). */
export function useMounted() {
  const mounted = useRef(true);
  useEffect(() => { mounted.current = true; return () => { mounted.current = false; }; }, []);
  return mounted;
}

/** seq of the newest event with one of `codes` in the store (0 = none): a cheap "something changed" signal. */
export function lastEventSeq(s, codes) {
  for (let i = s.events.length - 1; i >= 0; i -= 1) if (codes.includes(s.events[i].code)) return s.events[i].seq;
  return 0;
}

/** The newest event with code `code`, or null. */
export function lastEvent(s, code) {
  for (let i = s.events.length - 1; i >= 0; i -= 1) if (s.events[i].code === code) return s.events[i];
  return null;
}

// ---- texts ------------------------------------------------------------------------
/** Operator text of a PLC Last_Reject code (plc_v3_4.st, docs/API.md 6.2 plus code 8). */
export function rejectText(t, code) {
  return Number.isInteger(code) && code >= 0 && code <= 8 ? t(`page.b1.reject.${code}`) : t('page.b1.reject.unknown', { code });
}

/** "14:03:22.512" (local time) of a wall-clock stamp in seconds. */
export function clockText(tSeconds) {
  const d = new Date(tSeconds * 1000);
  if (Number.isNaN(d.getTime())) return DASH;
  const p = (n, w = 2) => String(n).padStart(w, '0');
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}.${p(d.getMilliseconds(), 3)}`;
}

/** "2026-11-19 14:03" (local time) of a time stamp in seconds. */
export function dateText(tSeconds) {
  const d = new Date(tSeconds * 1000);
  if (Number.isNaN(d.getTime())) return DASH;
  const p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

// ---- pose maths (the bend read-out) ---------------------------------------------------
/** Rotate vector `v` by the orientation [rx, ry, rz] in degrees, Euler sxyz (docs/API.md 1):
 *  R = Rz(rz) * Ry(ry) * Rx(rx). Used to turn a TOOL-frame offset into world axes. */
export function rotateByRpy(rpyDeg, v) {
  const [a, b, c] = rpyDeg.map((d) => d * DEG2RAD);
  const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b), cc = Math.cos(c), sc = Math.sin(c);
  const m = [
    [cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
    [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
    [-sb, cb * sa, cb * ca],
  ];
  return m.map((row) => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]);
}

/** Start a download of a file the core offers (motion-log CSV). Only same-origin paths are followed;
 *  `allowData` additionally lets the mock backend hand out data: URLs. -> false when the URL was refused.
 *  A browser reads a backslash in a URL as a slash ("/\\host" = "//host" = another site) and drops tabs and
 *  line breaks, so a path with any of those is refused as well. */
export function downloadUrl(url, name, allowData = false) {
  const sameOrigin = typeof url === 'string' && /^\/[^/\\]/.test(url) && !/[\\\u0000-\u001f]/.test(url);
  const data = allowData && typeof url === 'string' && url.startsWith('data:');
  if (!sameOrigin && !data) return false;
  const a = document.createElement('a');
  a.href = url;
  a.download = name || '';
  a.rel = 'noopener';
  a.hidden = true;
  document.body.appendChild(a);
  a.click();
  a.remove();
  return true;
}
