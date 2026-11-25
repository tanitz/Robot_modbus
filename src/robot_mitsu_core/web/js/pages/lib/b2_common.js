// pages/lib/b2_common.js - OWNER: UI implementer B2.
// Helpers shared by B2's pages (program, points, vars, users): a command
// wrapper that reports the error CODE (ctx.cmd only gives null), the name
// rules of docs/API.md checked before a command is sent, number formatting
// and two small hooks.
import { useEffect, useRef, useState } from '../../lib.js';

/** Send a command; never throws.
 *  -> { ok: true, data } | { ok: false, code, text }
 *  A failure is shown as an error toast unless its code is listed in
 *  opts.expect (the caller handles it) or opts.silent is set. */
export async function send(ctx, cmd, args = {}, opts = {}) {
  try {
    const data = await ctx.api.command(cmd, args, opts.timeoutMs ? { timeoutMs: opts.timeoutMs } : {});
    return { ok: true, data: data || {} };
  } catch (e) {
    const code = (e && typeof e.code === 'string' && e.code) || 'internal';
    const text = (e && (e.text || e.message)) || String(e);
    const expected = Array.isArray(opts.expect) && opts.expect.includes(code);
    if (!expected && !opts.silent) ctx.toast.error(text);
    return { ok: false, code, text };
  }
}

const encoder = typeof TextEncoder !== 'undefined' ? new TextEncoder() : null;
/** Length in UTF-8 bytes (the limits of docs/API.md are in bytes). */
export function utf8Length(text) {
  return encoder ? encoder.encode(String(text)).length : unescape(encodeURIComponent(String(text))).length;
}

const CONTROL_CHARS = /[\u0000-\u001f\u007f-\u009f]/;
// Python's str.isprintable() is False for the Unicode categories "Other" (Cc Cf Cs Co Cn) and
// "Separator" (Zl Zp Zs) except the ASCII space - the program-name rule of program_path() /
// store/validate.hpp checkProgramName (zero-width space, no-break space, private use ...).
const NOT_PRINTABLE = /[\p{C}\p{Zl}\p{Zp}]|(?! )\p{Zs}/u;

/** Program / CALL-target name rule of docs/API.md 5.10.
 *  -> '' when the name is allowed, else the strings key that says why not. */
export function programNameProblem(name) {
  if (typeof name !== 'string' || name === '') return 'page.program.name_empty';
  if (name.startsWith('.')) return 'page.program.name_dot';
  if (/[/\\]/.test(name)) return 'page.program.name_slash';
  if (CONTROL_CHARS.test(name) || NOT_PRINTABLE.test(name)) return 'page.program.name_control';
  if (utf8Length(name) > 200) return 'page.program.name_long';
  return '';
}

export const LAST_REF = '<last point>';

/** Point name rule (store/validate.hpp checkPointName). -> '' or a strings key. */
export function pointNameProblem(name) {
  if (typeof name !== 'string' || name.trim() === '') return 'page.points.name_empty';
  if (CONTROL_CHARS.test(name)) return 'page.points.name_control';
  if (utf8Length(name) > 200) return 'page.points.name_long';
  if (name === LAST_REF) return 'page.points.name_reserved';
  return '';
}

/** Account name rule of `users.add`. -> '' or a strings key. */
export function userNameProblem(name) {
  if (typeof name !== 'string' || !/^[A-Za-z0-9_.-]{1,32}$/.test(name)) return 'page.users.name_rule';
  if (name === 'local') return 'page.users.name_local';
  return '';
}

/** Password rule of `users.add` / `users.set_password` (8..128 bytes). -> '' or a strings key. */
export function passwordProblem(password) {
  const n = utf8Length(password || '');
  if (n < 8) return 'page.users.password_short';
  if (n > 128) return 'page.users.password_long';
  return '';
}

/** A number with a fixed count of decimals; '—' when it is not a finite number. */
export function fix(value, decimals = 1) {
  return typeof value === 'number' && Number.isFinite(value) ? value.toFixed(decimals) : '—';
}
/** As fix(), with an explicit sign (joint angles). */
export function signed(value, decimals = 1) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '—';
  const s = value.toFixed(decimals);
  return value >= 0 && !s.startsWith('-') ? `+${s}` : s;
}

/** hh:mm:ss of a wall-clock time in seconds since the epoch. */
export function clock(seconds) {
  if (typeof seconds !== 'number' || !Number.isFinite(seconds) || seconds <= 0) return '';
  const d = new Date(seconds * 1000);
  const p = (n) => String(n).padStart(2, '0');
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

/** The size of an element's box in MILLIMETRES of the device (px / --mm),
 *  re-measured when the box changes. Used to pick a layout variant where CSS
 *  cannot (container queries do not accept var(--mm)). -> { ref, w, h };
 *  w and h are 0 until the first measurement and are rounded to whole mm so
 *  that a jittering box does not re-render the page. */
export function useBoxMm(ctx) {
  const ref = useRef(null);
  const mm = ctx.useStore((s) => s.ui.mm);
  const [box, setBox] = useState({ w: 0, h: 0 });
  useEffect(() => {
    const el = ref.current;
    if (!el) return undefined;
    const measure = () => {
      const css = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm'));
      const pxPerMm = Number.isFinite(css) && css > 0 ? css : (mm > 0 ? mm : 3.78);
      const r = el.getBoundingClientRect();
      const next = { w: Math.round(r.width / pxPerMm), h: Math.round(r.height / pxPerMm) };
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
  return { ref, w: box.w, h: box.h };
}

// Two of B2's pages can be mounted at the same time (three-column layout:
// the program page on the left, the points tab on the right) and both show a
// preview robot. The one that set a preview last owns it; a page only clears
// a preview that is its own.
let previewOwner = null;

/** Keep the 3D view's preview robot at `deg6` (null = none) while the calling
 *  component is mounted. The viewer is created lazily by the shell, so the
 *  value is applied again once it exists. The preview is cleared on unmount
 *  (docs/WEB.md 3.4: a page clears it when it unmounts).
 *  `highlight`: undefined = leave the point highlight alone; a name or null =
 *  also highlight that taught point (the points page).
 *  `nonce`: change it to apply the same value again (after a dialog that
 *  showed a preview of its own has closed). */
export function useViewerPreview(ctx, deg6, highlight, nonce = 0) {
  const me = useRef({});
  const key = deg6 ? deg6.join(',') : '';
  const withHighlight = highlight !== undefined;
  useEffect(() => {
    let timer = null;
    let tries = 0;
    const apply = () => {
      const v = ctx.viewer && ctx.viewer.current;
      if (!v) {
        tries += 1;
        if (tries < 40) timer = setTimeout(apply, 250);     // the viewer module is still loading
        return;
      }
      try {
        if (deg6) { previewOwner = me.current; v.setPreview(deg6); }
        else if (previewOwner === me.current || previewOwner === null) { previewOwner = null; v.setPreview(null); }
        if (withHighlight) v.highlightPoint(highlight || null);
      } catch (e) { console.warn('viewer preview failed', e); }
    };
    apply();
    return () => { if (timer) clearTimeout(timer); };
  }, [key, withHighlight ? highlight : '', nonce]);
  useEffect(() => () => {
    const v = ctx.viewer && ctx.viewer.current;
    const mine = previewOwner === me.current;
    if (mine) previewOwner = null;
    if (!v) return;
    try {
      if (mine) v.setPreview(null);
      if (withHighlight) v.highlightPoint(null);
    } catch (e) { console.warn('viewer preview failed', e); }
  }, []);
}
