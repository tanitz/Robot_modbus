// ui/index.js - OWNER: UI implementer A.
// The shared widget primitives pages (B) build from - docs/WEB.md section 3.3
// lists them with their props. Pages never style a raw <button>.
//
// FROZEN: the exported names and the props of every component below (WEB.md
// 3.3). A may replace bodies and styles, never a name or a prop.
//
// HoldButton / TapHoldButton implement the WHOLE jog deadman of ARCHITECTURE
// 5 layer 1 (WEB.md 3.3) - pages only say how to start and how to stop.
import { html, useEffect, useRef, useState } from '../lib.js';
import { keypad } from '../services/keypad.js';
import { keyboard } from '../services/keyboard.js';
import { dialog } from '../services/dialog.js';

// ---- binding to the API client (main.js calls bindUi once) -----------------
let boundApi = null;
/** main.js: bindUi({ api }) - HoldButton sends jog.keepalive through it. */
export function bindUi({ api }) { boundApi = api; }

const KEEPALIVE_MS = 100;         // hello.limits.jog_keepalive_ms
const KEEPALIVE_REPLY_MS = 250;   // no reply within this = the jog is over (docs/API.md jog.keepalive)
const LEAVE_SLOP_MM = 4;          // a held finger may roll this far off the button before it counts as "left"
const DEFAULT_HOLD_MS = 280;      // hello.limits.cart_hold_ms

const cx = (...parts) => parts.filter(Boolean).join(' ');
const mmPx = () => parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;

/** Button({ label, onClick, disabled, kind: ''|'primary'|'danger'|'jog'|'stop', title }) */
export function Button({ label, onClick, disabled = false, kind = '', title = '', children }) {
  return html`<button class=${cx('ui-btn', kind && `ui-btn--${kind}`)} type="button" title=${title || undefined}
                      disabled=${!!disabled} onClick=${onClick}>${label ?? children}</button>`;
}

// ---- hold-to-run ------------------------------------------------------------
// ONE hold at a time in the whole page: a second pointer on any hold button
// is ignored while one is held or starting.
let activeHold = null;

/** The deadman core shared by HoldButton and TapHoldButton.
 *  onStart(): Promise<session id (number > 0) | falsy>   start the jog
 *  onStop(session)                                       called EXACTLY ONCE for every
 *                                                        onStart that returned a session
 *  onTap() + holdMs > 0: released before holdMs -> onTap(), no start at all.
 *
 *  The hold ends on: pointerup / pointercancel of the pressing pointer (heard
 *  on window too), lostpointercapture, the pointer LEAVING the button (it is
 *  captured, so this is measured: more than LEAVE_SLOP_MM outside its box; a
 *  `pointerleave` that arrives all the same ends it too), the button being
 *  taken out of the document,
 *  window blur, a hidden page, pagehide, unmount, and a keepalive that fails
 *  (reply `active: false`, an error, or no reply within 250 ms).
 *  contextmenu / selectstart / dragstart are suppressed and are NOT a release.
 *  `disabled` is looked at ONLY at the press. */
function useHold({ onStart, onStop, onTap, holdMs = 0, disabled }) {
  const ref = useRef(null);
  const p = useRef({});
  p.current = { onStart, onStop, onTap, holdMs, disabled };
  const h = useRef({ down: false, pointerId: null, key: false, session: 0, starting: false, tapTimer: null, keepTimer: null });
  const [pressed, setPressed] = useState(false);

  // release(up): the button is no longer held. Safe to call any number of
  // times. `up` = true only for a genuine pointerup / keyup: only that can be
  // a TAP; a hold that ends for any other reason (blur, hidden page, lost
  // capture, the pointer leaving, unmount) never fires onTap().
  const release = (up = false) => {
    const s = h.current;
    if (!s.down) return;
    s.down = false;
    // the page-wide lock stays while a start is still on its way: no second
    // jog may begin before this one's session is known (and stopped)
    if (activeHold === s && !s.starting) activeHold = null;
    setPressed(false);
    if (s.pointerId !== null && ref.current) { try { ref.current.releasePointerCapture(s.pointerId); } catch (e) { /* not captured */ } }
    s.pointerId = null;
    s.key = false;
    if (s.tapTimer) {                       // ended before holdMs: a tap, or nothing at all
      clearTimeout(s.tapTimer);
      s.tapTimer = null;
      if (up && p.current.onTap) { try { p.current.onTap(); } catch (e) { console.error(e); } }
      return;
    }
    clearInterval(s.keepTimer);
    s.keepTimer = null;
    if (s.starting) return;                 // onStart still pending: begin() stops the session when it arrives
    const session = s.session;
    s.session = 0;
    if (session) stop(session);
  };

  const stop = (session) => {
    if (!p.current.onStop) return;
    try {
      const r = p.current.onStop(session);
      if (r && typeof r.catch === 'function') r.catch((e) => console.error(e));
    } catch (e) { console.error(e); }
  };

  const begin = async () => {
    const s = h.current;
    s.starting = true;
    let session = 0;
    try { session = await p.current.onStart(); } catch (e) { session = 0; }
    s.starting = false;
    if (!s.down && activeHold === s) activeHold = null;   // released while starting: the lock goes now
    session = typeof session === 'number' && session > 0 ? session : 0;
    if (!session) { if (s.down) { s.session = 0; release(); } return; }
    if (!s.down) { stop(session); return; }             // released while starting
    s.session = session;
    s.keepTimer = setInterval(() => {
      // a button that is no longer in the document cannot be "held" (its release could not be seen)
      if (!boundApi || !ref.current || ref.current.isConnected === false) { release(); return; }
      boundApi.command('jog.keepalive', { session }, { timeoutMs: KEEPALIVE_REPLY_MS })
        .then((d) => { if (s.session === session && (!d || d.active !== true)) release(); })
        .catch(() => { if (s.session === session) release(); });
    }, KEEPALIVE_MS);
  };

  const press = (pointerId, key) => {
    const s = h.current;
    // `disabled` is checked ONLY here: once held, a change of it ends nothing.
    if (p.current.disabled || s.down || s.starting || activeHold) return false;
    s.down = true;
    s.pointerId = pointerId;
    s.key = key;
    s.session = 0;
    activeHold = s;
    setPressed(true);
    if (p.current.holdMs > 0 && p.current.onTap) {
      s.tapTimer = setTimeout(() => { s.tapTimer = null; begin(); }, p.current.holdMs);
    } else {
      begin();
    }
    return true;
  };

  useEffect(() => {
    const el = ref.current;
    const mine = (e) => h.current.down && h.current.pointerId !== null && e.pointerId === h.current.pointerId;
    const onDown = (e) => {
      if (e.button !== undefined && e.button !== 0) return;
      if (press(e.pointerId, false)) { try { el.setPointerCapture(e.pointerId); } catch (err) { /* synthetic event / old browser */ } }
      e.preventDefault();
    };
    const onUp = (e) => { if (mine(e)) release(e.type === 'pointerup'); };
    const onLost = (e) => { if (mine(e)) release(); };
    // With the pointer captured no `pointerleave` arrives while it is down (onMove measures the distance
    // instead). One that does arrive means the capture failed or was taken away: the pointer has left.
    const onLeave = (e) => { if (mine(e)) release(); };
    const onMove = (e) => {
      if (!mine(e)) return;
      const r = el.getBoundingClientRect();
      const slop = LEAVE_SLOP_MM * mmPx();
      if (e.clientX < r.left - slop || e.clientX > r.right + slop || e.clientY < r.top - slop || e.clientY > r.bottom + slop) release();
    };
    const swallow = (e) => e.preventDefault();          // long-press menu, text selection, drag: NOT a release
    const onKeyDown = (e) => {
      const s = h.current;
      if (s.down && s.key) { if (e.code !== 'Space' || e.target !== el) release(); else e.preventDefault(); return; }
      if (e.target === el && e.code === 'Space' && !e.repeat) { press(null, true); e.preventDefault(); }
    };
    const onKeyUp = (e) => { if (h.current.down && h.current.key && e.code === 'Space') { release(true); e.preventDefault(); } };
    const onBlur = () => release();
    const onVisibility = () => { if (document.hidden) release(); };
    const onFocusOut = () => { if (h.current.key) release(); };
    el.addEventListener('pointerdown', onDown);
    el.addEventListener('lostpointercapture', onLost);
    el.addEventListener('pointerleave', onLeave);
    el.addEventListener('contextmenu', swallow);
    el.addEventListener('selectstart', swallow);
    el.addEventListener('dragstart', swallow);
    el.addEventListener('focusout', onFocusOut);
    // the releases are heard on window too: they must arrive whatever happens to the element
    window.addEventListener('pointerup', onUp, true);
    window.addEventListener('pointercancel', onUp, true);
    window.addEventListener('pointermove', onMove, true);
    window.addEventListener('keydown', onKeyDown, true);
    window.addEventListener('keyup', onKeyUp, true);
    window.addEventListener('blur', onBlur);
    window.addEventListener('pagehide', onBlur);
    document.addEventListener('visibilitychange', onVisibility);
    return () => {
      release();                                          // unmount = release
      el.removeEventListener('pointerdown', onDown);
      el.removeEventListener('lostpointercapture', onLost);
      el.removeEventListener('pointerleave', onLeave);
      el.removeEventListener('contextmenu', swallow);
      el.removeEventListener('selectstart', swallow);
      el.removeEventListener('dragstart', swallow);
      el.removeEventListener('focusout', onFocusOut);
      window.removeEventListener('pointerup', onUp, true);
      window.removeEventListener('pointercancel', onUp, true);
      window.removeEventListener('pointermove', onMove, true);
      window.removeEventListener('keydown', onKeyDown, true);
      window.removeEventListener('keyup', onKeyUp, true);
      window.removeEventListener('blur', onBlur);
      window.removeEventListener('pagehide', onBlur);
      document.removeEventListener('visibilitychange', onVisibility);
    };
  }, []);

  return { ref, pressed };
}

function holdMarkup(ref, pressed, { label, disabled, kind, title, children }) {
  // NEVER the native `disabled` attribute: a disabled button may not deliver
  // pointerup, and this button becomes "disabled" by the jog it started.
  const cls = cx('ui-btn', 'ui-btn--jog', kind && kind !== 'jog' && `ui-btn--${kind}`, pressed && 'ui-btn--held', disabled && 'ui-btn--disabled');
  return html`<button ref=${ref} class=${cls} type="button" title=${title || undefined} aria-disabled=${disabled ? 'true' : 'false'}
                      aria-pressed=${pressed ? 'true' : 'false'}>${label ?? children}</button>`;
}

/** HoldButton({ label, onStart(): Promise<session|falsy>, onStop(session), disabled, kind, title }) */
export function HoldButton(props) {
  const { ref, pressed } = useHold({ onStart: props.onStart, onStop: props.onStop, disabled: !!props.disabled });
  return holdMarkup(ref, pressed, props);
}

/** TapHoldButton({ label, onTap(), onHoldStart(): Promise<session|falsy>, onHoldStop(session), holdMs = 280, disabled, title }) */
export function TapHoldButton(props) {
  const limits = boundApi && boundApi.hello && boundApi.hello.limits;
  const holdMs = props.holdMs > 0 ? props.holdMs : (limits && limits.cart_hold_ms > 0 ? limits.cart_hold_ms : DEFAULT_HOLD_MS);
  const { ref, pressed } = useHold({ onStart: props.onHoldStart, onStop: props.onHoldStop, onTap: props.onTap || (() => {}),
                                     holdMs, disabled: !!props.disabled });
  return holdMarkup(ref, pressed, props);
}

// ---- fields -----------------------------------------------------------------
const fmt = (value, decimals) => (typeof value === 'number' && Number.isFinite(value) ? value.toFixed(Math.max(0, decimals || 0)) : '');

/** NumberField({ value, onChange(number), min, max, decimals, unit, label, disabled, step, trim })
 *  `trim`: show at most `decimals` decimals without trailing zeros (33.333333,
 *  30) - for values the core keeps exactly as sent.
 *  Shows the value; a tap opens the on-screen keypad. With the focus on it a
 *  physical keyboard may type: a digit / minus / dot opens the keypad with
 *  that key already typed, ArrowUp / ArrowDown change the value by `step`. */
export function NumberField({ value, onChange, min, max, decimals = 0, unit = '', label = '', disabled = false, step, trim = false }) {
  const open = async (seed) => {
    if (disabled) return;
    const v = await keypad.number({ title: label, value, min, max, decimals, unit, step, _seed: seed });
    if (v !== null && onChange) onChange(v);
  };
  const onKeyDown = (e) => {
    if (disabled || e.ctrlKey || e.metaKey || e.altKey) return;
    if (/^[0-9]$/.test(e.key) || e.key === '-' || ((e.key === '.' || e.key === ',') && decimals > 0)) {
      e.preventDefault();
      open(e.key === ',' ? '0.' : e.key === '.' ? '0.' : e.key);
    } else if ((e.key === 'ArrowUp' || e.key === 'ArrowDown') && typeof step === 'number' && step > 0 && typeof value === 'number') {
      e.preventDefault();
      let v = value + (e.key === 'ArrowUp' ? step : -step);
      if (typeof min === 'number') v = Math.max(min, v);
      if (typeof max === 'number') v = Math.min(max, v);
      v = Number(v.toFixed(Math.max(0, decimals || 0)));
      if (v !== value && onChange) onChange(v);
    }
  };
  const fixed = fmt(value, decimals);
  const shown = trim && fixed !== '' ? String(Number(fixed)) : fixed;
  return html`<label class="ui-field">
    ${label ? html`<span class="ui-field__label">${label}</span>` : null}
    <button type="button" class="ui-btn ui-field__value" disabled=${!!disabled} onClick=${() => open()} onKeyDown=${onKeyDown}>${shown === '' ? '—' : shown}${unit ? html` <span class="ui-small ui-field__unit">${unit}</span>` : null}</button>
  </label>`;
}

/** TextField({ value, onChange(string), label, maxLength, disabled, password }) - a tap opens the keyboard. */
export function TextField({ value, onChange, label = '', maxLength = 200, disabled = false, password = false }) {
  const open = async () => {
    if (disabled) return;
    const v = await keyboard.text({ title: label, value, maxLength, password });
    if (v !== null && onChange) onChange(v);
  };
  const text = value === null || value === undefined ? '' : String(value);
  const shown = password ? '•'.repeat(text.length) : text;
  return html`<label class="ui-field">
    ${label ? html`<span class="ui-field__label">${label}</span>` : null}
    <button type="button" class="ui-btn ui-field__value ui-field__value--text" disabled=${!!disabled} onClick=${open}>${shown || ' '}</button>
  </label>`;
}

function SelectList({ title, options, value, close }) {
  const list = useRef(null);
  useEffect(() => {
    const cur = list.current && list.current.querySelector('.ui-btn--primary');
    if (cur && cur.scrollIntoView) cur.scrollIntoView({ block: 'nearest' });
  }, []);
  return html`<div class="ui-dialog__body">
    ${title ? html`<h3 class="ui-dialog__title">${title}</h3>` : null}
    <div class="ui-scroll ui-select__list" ref=${list} role="listbox">
      ${options.map((o) => html`<button type="button" key=${String(o.value)} role="option" aria-selected=${o.value === value ? 'true' : 'false'}
          class=${cx('ui-btn', 'ui-select__option', o.value === value && 'ui-btn--primary')} autofocus=${o.value === value}
          onClick=${() => close({ value: o.value })}>${o.label}</button>`)}
    </div>
  </div>`;
}

/** Select({ value, options: [{value, label}], onChange, label, disabled }) - an in-page list. */
export function Select({ value, options = [], onChange, label = '', disabled = false }) {
  const current = options.find((o) => o.value === value);
  const open = async () => {
    if (disabled) return;
    const r = await dialog.open(SelectList, { title: label, options, value }, { dismissOnBackdrop: true });
    if (r && onChange && r.value !== value) onChange(r.value);
  };
  return html`<label class="ui-field">
    ${label ? html`<span class="ui-field__label">${label}</span>` : null}
    <button type="button" class="ui-btn ui-field__value ui-field__value--text ui-field__value--select" disabled=${!!disabled}
            aria-haspopup="listbox" onClick=${open}><span>${current ? current.label : ' '}</span><span class="ui-field__caret">▾</span></button>
  </label>`;
}

/** Toggle({ value, onChange(bool), label, disabled }) */
export function Toggle({ value, onChange, label = '', disabled = false }) {
  return html`<button type="button" class=${cx('ui-btn', 'ui-toggle', value && 'ui-toggle--on')} role="switch"
                      aria-checked=${value ? 'true' : 'false'} disabled=${!!disabled}
                      onClick=${() => onChange && onChange(!value)}><span class="ui-toggle__track"><span class="ui-toggle__knob"></span></span>${label ? html`<span>${label}</span>` : null}</button>`;
}

/** Tabs({ tabs: [{id, label}], value, onChange(id) }) - wraps onto further rows, never scrolls sideways. */
export function Tabs({ tabs = [], value, onChange }) {
  const onKeyDown = (e) => {
    if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
    const i = tabs.findIndex((x) => x.id === value);
    if (i < 0 || !tabs.length) return;
    const next = tabs[(i + (e.key === 'ArrowRight' ? 1 : tabs.length - 1)) % tabs.length];
    e.preventDefault();
    if (onChange) onChange(next.id);
  };
  return html`<nav class="ui-tabs" role="tablist" onKeyDown=${onKeyDown}>
    ${tabs.map((tab) => html`<button type="button" key=${tab.id} role="tab" aria-selected=${tab.id === value ? 'true' : 'false'}
        data-tab=${tab.id} class=${cx('ui-btn', 'ui-tab', tab.id === value && 'ui-tab--active')}
        onClick=${() => onChange && onChange(tab.id)}>${tab.label}</button>`)}
  </nav>`;
}

const LONG_PRESS_MS = 550;
const DOUBLE_TAP_MS = 400;

/** Table({ columns: [{key, label, width?, align?, render?(row, index)}], rows, rowKey(row, index) | 'field',
 *          selected: [keys], onSelect(keys), onActivate(row), rowClass?(row), activeKey })
 *  Scrolls inside its own frame (sticky header). `activeKey`: the row that is "current" (the program
 *  step in flight) - it is styled and kept scrolled into view.
 *  Selection: a tap selects that row alone; Ctrl / Cmd + click or a LONG PRESS toggles a row (multi-select on
 *  a touch screen); Shift + click selects the range from the last tapped row. A double tap / double click, or
 *  Enter on the focused table, activates the row. ArrowUp / ArrowDown move the selection. */
export function Table({ columns = [], rows = [], rowKey, selected = [], onSelect, onActivate, rowClass, activeKey }) {
  const keyOf = (row, i) => (typeof rowKey === 'function' ? rowKey(row, i) : rowKey ? row[rowKey] : i);
  const frame = useRef(null);
  const m = useRef({ anchor: null, lastTapKey: null, lastTapT: 0, lastActT: 0, press: null, swallowClick: false });
  useEffect(() => {
    if (activeKey === undefined || activeKey === null || !frame.current) return;
    const el = frame.current.querySelector('tr.ui-row--active');
    if (el && el.scrollIntoView) el.scrollIntoView({ block: 'nearest' });
  }, [activeKey]);
  useEffect(() => () => { if (m.current.press) clearTimeout(m.current.press.timer); }, []);
  const sel = Array.isArray(selected) ? selected : [];
  const keys = rows.map(keyOf);
  const tap = !!(onSelect || onActivate);
  const activate = (row) => {
    const now = Date.now();
    if (!onActivate || now - m.current.lastActT < DOUBLE_TAP_MS) return;      // dblclick + our own double-tap: once
    m.current.lastActT = now;
    onActivate(row);
  };
  const toggle = (key) => onSelect && onSelect(sel.includes(key) ? sel.filter((k) => k !== key) : [...sel, key]);
  const click = (e, row, key) => {
    const s = m.current;
    if (s.swallowClick) { s.swallowClick = false; return; }                   // the click that ends a long press
    const now = Date.now();
    const second = s.lastTapKey === key && now - s.lastTapT < DOUBLE_TAP_MS;
    s.lastTapKey = second ? null : key;
    s.lastTapT = now;
    if (onSelect) {
      if (e.ctrlKey || e.metaKey) { toggle(key); s.anchor = key; }
      else if (e.shiftKey && s.anchor !== null && keys.includes(s.anchor)) {
        const a = keys.indexOf(s.anchor), b = keys.indexOf(key);
        onSelect(keys.slice(Math.min(a, b), Math.max(a, b) + 1));
      } else if (!(second && sel.length === 1 && sel[0] === key)) { onSelect([key]); s.anchor = key; }
    }
    if (second) activate(row);
  };
  // long press = toggle this row (multi-select without a keyboard)
  const pressStart = (e, key) => {
    const s = m.current;
    if (!onSelect || (e.pointerType === 'mouse' && e.button !== 0)) return;
    if (s.press) clearTimeout(s.press.timer);
    s.swallowClick = false;
    s.press = { x: e.clientX, y: e.clientY, timer: setTimeout(() => { s.press = null; s.swallowClick = true; s.anchor = key; toggle(key); }, LONG_PRESS_MS) };
  };
  const pressEnd = () => { const s = m.current; if (s.press) { clearTimeout(s.press.timer); s.press = null; } };
  const pressMove = (e) => {
    const s = m.current;
    if (s.press && Math.hypot(e.clientX - s.press.x, e.clientY - s.press.y) > 2 * mmPx()) pressEnd();     // it is a scroll
  };
  const onKeyDown = (e) => {
    if (e.target !== frame.current || !rows.length) return;
    const cur = sel.length ? keys.indexOf(sel[sel.length - 1]) : -1;
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      if (!onSelect) return;
      e.preventDefault();
      const next = Math.max(0, Math.min(rows.length - 1, cur + (e.key === 'ArrowDown' ? 1 : -1)));
      onSelect([keys[next]]);
      m.current.anchor = keys[next];
      const el = frame.current.querySelectorAll('tbody tr')[next];
      if (el && el.scrollIntoView) el.scrollIntoView({ block: 'nearest' });
    } else if (e.key === 'Enter' && cur >= 0 && onActivate) {
      e.preventDefault();
      onActivate(rows[cur]);
    }
  };
  return html`<div class="ui-table ui-scroll" ref=${frame} tabindex=${tap ? 0 : undefined} onKeyDown=${onKeyDown}>
    <table>
      <thead><tr>${columns.map((c) => html`<th key=${c.key} style=${cx(c.width && `width:${c.width};`, c.align && `text-align:${c.align};`)}>${c.label}</th>`)}</tr></thead>
      <tbody>
        ${rows.map((row, i) => {
          const key = keys[i];
          const extra = rowClass ? rowClass(row) : '';
          const cls = cx('ui-row', tap && 'ui-row--tap', sel.includes(key) && 'ui-row--selected', key === activeKey && activeKey !== undefined && activeKey !== null && 'ui-row--active', extra);
          return html`<tr key=${key} class=${cls} aria-selected=${sel.includes(key) ? 'true' : 'false'}
              onClick=${(e) => click(e, row, key)} onDblClick=${() => activate(row)}
              onPointerDown=${(e) => pressStart(e, key)} onPointerUp=${pressEnd} onPointerCancel=${pressEnd}
              onPointerLeave=${pressEnd} onPointerMove=${pressMove} onContextMenu=${(e) => { if (m.current.swallowClick) e.preventDefault(); }}>
            ${columns.map((c) => html`<td key=${c.key} style=${c.align ? `text-align:${c.align}` : ''}>${c.render ? c.render(row, i) : row[c.key]}</td>`)}
          </tr>`;
        })}
      </tbody>
    </table>
  </div>`;
}

/** Led({ on, label, kind: ''|'out'|'warn'|'error' }) */
export function Led({ on, label = '', kind = '' }) {
  return html`<span class=${cx('ui-led', on && 'ui-led--on', kind && `ui-led--${kind}`)} role="img"
                    aria-label=${label ? undefined : (on ? 'on' : 'off')}><span class="ui-led__dot"></span>${label}</span>`;
}

/** Section({ title, children, actions }) */
export function Section({ title = '', children, actions }) {
  return html`<section class="ui-section">
    <header class="ui-section__head"><h3 class="ui-section__title">${title}</h3>${actions ? html`<div class="ui-section__actions">${actions}</div>` : null}</header>
    <div class="ui-section__body">${children}</div>
  </section>`;
}

/** Row({ gap, wrap = true, children }) - a flex row that WRAPS instead of shrinking its controls. */
export function Row({ gap, wrap = true, children }) {
  return html`<div class=${cx('ui-rowbox', wrap && 'ui-rowbox--wrap')} style=${gap ? `gap:${gap}` : ''}>${children}</div>`;
}
/** Col({ gap, children }) */
export function Col({ gap, children }) {
  return html`<div class="ui-colbox" style=${gap ? `gap:${gap}` : ''}>${children}</div>`;
}

/** Badge({ text, kind: ''|'ok'|'warn'|'error'|'sim'|'real' }) */
export function Badge({ text, kind = '', children }) {
  return html`<span class=${cx('ui-badge', kind && `ui-badge--${kind}`)}>${text ?? children}</span>`;
}

/** Pill({ on, text, title }) - (additive, 2026-11-22) the ON / OFF pill of the approved pendant draft
 *  (I/O, flags): green with dark text when on, grey when off. The caller passes the text (strings table). */
export function Pill({ on, text = '', title = '' }) {
  return html`<span class=${cx('ui-pill', on && 'ui-pill--on')} title=${title || undefined}>${text}</span>`;
}

/** Value({ label, value, unit, zone: 0|1|2 }) - a read-out with limit-zone colouring. */
export function Value({ label = '', value, unit = '', zone = 0 }) {
  return html`<span class=${cx('ui-value', zone ? `ui-value--zone${zone}` : '')}>
    ${label ? html`<span class="ui-value__label">${label}</span>` : null}
    <span class="ui-value__num">${value === null || value === undefined ? '—' : value}</span>${unit ? html`<span class="ui-small"> ${unit}</span>` : null}
  </span>`;
}

// ---- 3D view slot (additive, 2026-11-21 pendant layout) ---------------------
// There is no fixed 3D column any more: a page puts a ViewSlot where it wants the
// 3D view, and the shell lays the ONE viewer (one WebGL context, created once)
// over that box. The newest mounted slot wins; with no slot the view is hidden.
const slotListeners = new Set();
let slotStack = [];
function slotChanged() { for (const fn of slotListeners) fn(slotStack.length ? slotStack[slotStack.length - 1] : null); }
/** Shell only: fn(element | null) whenever the active slot changes. -> unsubscribe(). */
export function watchViewSlot(fn) {
  slotListeners.add(fn);
  fn(slotStack.length ? slotStack[slotStack.length - 1] : null);
  return () => slotListeners.delete(fn);
}
/** ViewSlot({ className }) - the box the 3D view is shown in. Give it a size (flex / grid). */
export function ViewSlot({ className = '' }) {
  const ref = useRef(null);
  useEffect(() => {
    const el = ref.current;
    if (!el) return undefined;
    slotStack = [...slotStack.filter((x) => x !== el), el];
    slotChanged();
    return () => { slotStack = slotStack.filter((x) => x !== el); slotChanged(); };
  }, []);
  return html`<div ref=${ref} class=${cx('ui-viewslot', className)} data-viewslot="1"></div>`;
}

export const ui = { Button, HoldButton, TapHoldButton, NumberField, TextField, Select, Toggle, Tabs, Table, Led, Section,
                    Row, Col, Badge, Value, ViewSlot };
