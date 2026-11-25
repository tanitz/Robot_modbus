// services/toast.js - OWNER: UI implementer A.
// ctx.toast: short non-blocking messages. They are rendered ONCE by the shell
// (<Toasts/>) inside the main area, so they never cover the action bar (STOP
// stays reachable), and they never take the focus. Their place is the TOP OF
// THE 3D COLUMN, under its view buttons (in the monitor-only layout, which has
// no 3D view: the top of the main area) - never over the tabbed panel, whose
// outer edge holds the jog buttons: a refusal often comes exactly while the
// operator is jogging, and a toast under the finger would swallow the press.
// For the same reason a toast is transparent to the pointer; only its small
// close button takes a tap.
//
// FROZEN (docs/WEB.md 3.2): toast.info / warn / error (text, ms?) -> id.
//   * the same text at the same level is not stacked: the existing toast gets
//     a counter and its time starts again (a refusal repeated 10 times a
//     second must not fill the screen);
//   * at most MAX_VISIBLE (2) toasts are shown; the oldest non-error goes first;
//   * the close button dismisses a toast; toast.dismiss(id) does the same from code.
import { html, useEffect, useState } from '../lib.js';
import { t } from '../strings.js';

const MAX_VISIBLE = 2;
const listeners = new Set();
let items = [];                 // [{ id, level, text, count, timer }]
let nextId = 1;

const notify = () => { for (const fn of [...listeners]) fn(items); };

function remove(id) {
  const it = items.find((i) => i.id === id);
  if (!it) return;
  clearTimeout(it.timer);
  items = items.filter((i) => i !== it);
  notify();
}

function arm(item, ms) {
  clearTimeout(item.timer);
  item.timer = setTimeout(() => remove(item.id), Math.max(500, ms));
}

function push(level, text, ms) {
  const str = String(text === undefined || text === null ? '' : text);
  const same = items.find((i) => i.level === level && i.text === str);
  if (same) {
    same.count += 1;
    items = items.slice();            // a new array, so the component re-renders
    arm(same, ms);
    notify();
    return same.id;
  }
  const item = { id: nextId++, level, text: str, count: 1, timer: null };
  items = [...items, item];
  while (items.length > MAX_VISIBLE) {
    const victim = items.find((i) => i.level !== 'error' && i !== item) || items[0];
    clearTimeout(victim.timer);
    items = items.filter((i) => i !== victim);
  }
  arm(item, ms);
  notify();
  return item.id;
}

export const toast = {
  info: (text, ms = 3000) => push('info', text, ms),
  warn: (text, ms = 6000) => push('warn', text, ms),
  error: (text, ms = 10000) => push('error', text, ms),
  dismiss: (id) => remove(id),
  /** For the <Toasts/> component: subscribe to the list of visible items. */
  subscribe(fn) { listeners.add(fn); fn(items); return () => listeners.delete(fn); },
};

/** Rendered ONCE by the shell: under the buttons of the 3D view, or - `main` - at the top of the main area
 *  (the monitor-only layout). The toast itself lets every tap through; only the close button takes one. */
export function Toasts({ main = false } = {}) {
  const [list, setList] = useState(items);
  useEffect(() => toast.subscribe(setList), []);
  if (!list.length) return null;
  return html`<div class=${`ui-toasts${main ? ' ui-toasts--main' : ''}`} aria-live="polite">
    ${list.map((it) => html`<div class=${`ui-toast ui-toast--${it.level}`} key=${it.id} role=${it.level === 'error' ? 'alert' : 'status'}>
      <span class="ui-toast__text">${it.text}</span>${it.count > 1 ? html`<span class="ui-toast__count">×${it.count}</span>` : null}
      <button type="button" class="ui-btn ui-toast__close" aria-label=${t('ui.close')} title=${t('ui.close')}
              onClick=${() => remove(it.id)}>✕</button>
    </div>`)}
  </div>`;
}
