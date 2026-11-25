// services/keypad.js - OWNER: UI implementer A.
// ctx.keypad: the on-screen NUMERIC keypad (an in-page component, not the OS
// keyboard; it is a dialog of the main area, so it never covers the action
// bar and STOP).
//
// FROZEN SIGNATURE (docs/WEB.md 3.2): keypad.number(opts) -> Promise<number|null>
// opts: { title, value, min, max, decimals, unit, step }. null = cancelled.
//   * the first key replaces the shown value (like a calculator); a physical
//     keyboard types into the same field; Enter = OK, Escape = cancel;
//   * the value is checked while typing: OK is only accepted for a number
//     inside min..max with at most `decimals` decimals - the reason is shown;
//   * with `step` the - / + keys change the value by one step, clamped.
import { html, useRef, useState } from '../lib.js';
import { dialog } from './dialog.js';
import { t } from '../strings.js';

/** Parse + validate the typed text. -> { value } or { error }. Exported for tests. */
export function parseNumber(text, { min = -Infinity, max = Infinity, decimals = 0 } = {}) {
  const txt = String(text).trim().replace(',', '.');
  if (!/^[+-]?(\d+\.?\d*|\.\d+)$/.test(txt)) return { error: t('ui.not_a_number') };
  const v = Number(txt);
  if (!Number.isFinite(v)) return { error: t('ui.not_a_number') };
  const frac = (txt.split('.')[1] || '').length;
  if (frac > decimals) return { error: decimals === 0 ? t('ui.whole_number') : t('ui.max_decimals', { n: decimals }) };
  if (v < min) return { error: t('ui.minimum', { v: min }) };
  if (v > max) return { error: t('ui.maximum', { v: max }) };
  return { value: v };
}

/** A number as the keypad shows it: at most `decimals` decimals, no trailing zeros, no float noise. */
export function formatNumber(value, decimals = 0) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '';
  return String(Number(value.toFixed(Math.max(0, Math.min(10, decimals | 0)))));
}

const KEYS = ['7', '8', '9', 'back', '4', '5', '6', 'clear', '1', '2', '3', 'sign', '0', '.', 'cancel', 'ok'];

function Keypad({ title = '', value, min, max, decimals = 0, unit = '', step, _seed, close }) {
  const [text, setText] = useState(typeof _seed === 'string' ? _seed : formatNumber(value, decimals));
  const fresh = useRef(typeof _seed !== 'string');      // the first key replaces the old value
  const input = useRef(null);
  const res = parseNumber(text, { min, max, decimals });
  const signed = min === undefined || min === null || min < 0;
  const type = (fn) => {
    const wasFresh = fresh.current;
    fresh.current = false;
    setText((old) => fn(wasFresh ? '' : old));
  };
  const press = (k) => {
    if (k === 'back') { fresh.current = false; setText((old) => old.slice(0, -1)); return; }
    if (k === 'clear') { fresh.current = false; setText(''); return; }
    if (k === 'sign') { if (signed) { fresh.current = false; setText((old) => (old.startsWith('-') ? old.slice(1) : `-${old}`)); } return; }
    if (k === 'cancel') { close(null); return; }
    if (k === 'ok') { if (res.value !== undefined) close(res.value); return; }
    if (k === '.') { if (decimals > 0) type((cur) => (cur.includes('.') ? cur : `${cur === '' || cur === '-' ? `${cur}0` : cur}.`)); return; }
    type((cur) => (cur === '0' ? k : cur === '-0' ? `-${k}` : cur + k));
  };
  const bump = (dir) => {
    const base = res.value !== undefined ? res.value : (typeof value === 'number' && Number.isFinite(value) ? value : 0);
    let v = base + dir * step;
    if (typeof min === 'number') v = Math.max(min, v);
    if (typeof max === 'number') v = Math.min(max, v);
    fresh.current = false;
    setText(formatNumber(v, decimals));
  };
  const onKeyDown = (e) => {
    if (e.key !== 'Enter') return;
    // Enter on the focused Cancel key is Cancel (the key's own click) - never "OK"
    if (e.target && e.target.dataset && e.target.dataset.key === 'cancel') return;
    e.preventDefault();
    if (res.value !== undefined) close(res.value);
  };
  const label = (k) => (k === 'back' ? '⌫' : k === 'clear' ? 'C' : k === 'sign' ? '±' : k === 'cancel' ? t('ui.cancel') : k === 'ok' ? t('ui.ok') : k);
  const cls = (k) => `ui-btn${k === 'ok' ? ' ui-btn--primary ui-keypad__fn' : k === 'cancel' ? ' ui-keypad__fn' : ''}`;
  const off = (k) => (k === 'ok' && res.value === undefined) || (k === '.' && decimals === 0) || (k === 'sign' && !signed);
  const range = [typeof min === 'number' ? formatNumber(min, 10) : '', typeof max === 'number' ? formatNumber(max, 10) : ''];
  const hint = text === '' ? '' : res.error || '';
  const hasStep = typeof step === 'number' && step > 0;
  return html`<div class="ui-dialog__body ui-keypad" onKeyDown=${onKeyDown}>
    ${title ? html`<h3 class="ui-dialog__title">${title}</h3>` : null}
    <div class="ui-keypad__display">
      ${hasStep ? html`<button type="button" class="ui-btn" onClick=${() => bump(-1)}>−</button>` : null}
      <input ref=${input} class=${`ui-input${hint ? ' ui-input--error' : ''}`} type="text" inputmode="none" autocomplete="off"
             spellcheck=${false} value=${text} autofocus
             onFocus=${(e) => { if (fresh.current) { try { e.target.select(); } catch (err) { /* not selectable */ } } }}
             onInput=${(e) => { fresh.current = false; setText(e.target.value); }} />
      ${unit ? html`<span class="ui-small">${unit}</span>` : null}
      ${hasStep ? html`<button type="button" class="ui-btn" onClick=${() => bump(1)}>+</button>` : null}
    </div>
    <div class=${`ui-small ui-keypad__hint${hint ? ' ui-keypad__hint--error' : ''}`}>${hint || (range[0] !== '' || range[1] !== '' ? `${range[0]} … ${range[1]}${unit ? ` ${unit}` : ''}` : '')}</div>
    <div class="ui-keypad__keys">
      ${KEYS.map((k) => html`<button type="button" class=${cls(k)} key=${k} data-key=${k} aria-disabled=${off(k) ? 'true' : 'false'}
          onClick=${() => { if (!off(k)) press(k); }}>${label(k)}</button>`)}
    </div>
  </div>`;
}

export const keypad = {
  /** -> Promise<number|null>. opts: { title, value, min, max, decimals, unit, step } */
  number(opts) { return dialog.open(Keypad, opts || {}).then((r) => (typeof r === 'number' ? r : null)); },
};
