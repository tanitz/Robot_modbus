// services/keyboard.js - OWNER: UI implementer A.
// ctx.keyboard: the on-screen TEXT keyboard for names (programs, points,
// labels, users) and passwords. An in-page component (a dialog of the main
// area: it never covers the action bar); a physical keyboard types into the
// same field.
//
// FROZEN SIGNATURE (docs/WEB.md 3.2): keyboard.text(opts) -> Promise<string|null>
// opts: { title, value, maxLength, password }. null = cancelled.
//
// Also exported for the shell's own forms (login, change password):
//   KeyRows({ onChar(ch), onBackspace(), onEnter? })   the key rows alone
//   useOsk()                                           -> bool: show the key rows on this device?
// The key rows are shown when the device preference "on-screen keyboard" is
// on (default; the panel has no keyboard). With the preference off the field
// is an ordinary input and the device's own keyboard is used (a phone).
import { html, useEffect, useRef, useState } from '../lib.js';
import { dialog } from './dialog.js';
import { t } from '../strings.js';
import { prefs } from '../shell/device.js';

const LETTERS = ['1234567890', 'qwertyuiop', 'asdfghjkl', 'zxcvbnm'];
const SYMBOLS = ['1234567890', '!@#$%^&*()', '+=/\\:;\'"?', '<>[]{}|~,'];

/** true = render the on-screen key rows (device preference `osk`). */
export function useOsk() {
  const [on, setOn] = useState(prefs.get('osk') !== false);
  useEffect(() => prefs.subscribe((key, value) => { if (key === 'osk') setOn(value !== false); }), []);
  return on;
}

/** The key rows. Keys never take the focus (pointerdown is prevented), so the
 *  text field keeps its caret while the operator types on the glass. */
export function KeyRows({ onChar, onBackspace, onEnter }) {
  const [shift, setShift] = useState(false);
  const [sym, setSym] = useState(false);
  const rows = sym ? SYMBOLS : LETTERS;
  const keep = (e) => e.preventDefault();
  const ch = (c) => {
    onChar(shift && !sym ? c.toUpperCase() : c);
    if (shift) setShift(false);                       // one-shot shift, like a phone
  };
  const key = (c) => html`<button type="button" class="ui-btn ui-kbd__key" key=${c} tabindex="-1" onPointerDown=${keep}
      onClick=${() => ch(c)}>${shift && !sym ? c.toUpperCase() : c}</button>`;
  const fn = (label, cls, on, handler, name) => html`<button type="button" class=${`ui-btn ui-kbd__key ${cls}${on ? ' ui-kbd__key--on' : ''}`}
      tabindex="-1" data-key=${name} aria-pressed=${on ? 'true' : 'false'} onPointerDown=${keep} onClick=${handler}>${label}</button>`;
  return html`<div class="ui-kbd__keys">
    ${rows.slice(0, 3).map((r, i) => html`<div class="ui-kbd__row" key=${i}>${[...r].map(key)}</div>`)}
    <div class="ui-kbd__row">
      ${fn('⇧', 'ui-kbd__key--wide', shift && !sym, () => setShift((s) => !s), 'shift')}
      ${[...rows[3]].map(key)}
      ${fn('⌫', 'ui-kbd__key--wide', false, () => onBackspace(), 'back')}
    </div>
    <div class="ui-kbd__row">
      ${fn(sym ? t('ui.kbd_letters') : t('ui.kbd_symbols'), 'ui-kbd__key--wide', false, () => setSym((s) => !s), 'layer')}
      ${key('-')}${key('_')}
      ${fn(t('ui.kbd_space'), 'ui-kbd__key--space', false, () => onChar(' '), 'space')}
      ${key('.')}
      ${onEnter ? fn('⏎', 'ui-kbd__key--wide', false, () => onEnter(), 'enter') : null}
    </div>
  </div>`;
}

/** Insert `ch` at the caret of `input` (or append); -> { text, caret }. `ch` = null: backspace. */
export function editAtCaret(input, text, ch, maxLength) {
  let a = text.length, b = text.length;
  if (input && typeof input.selectionStart === 'number' && document.activeElement === input) {
    a = Math.min(text.length, input.selectionStart);
    b = Math.min(text.length, input.selectionEnd);
  }
  if (ch === null) {
    if (a === b) { if (a === 0) return { text, caret: 0 }; a -= 1; }
    return { text: text.slice(0, a) + text.slice(b), caret: a };
  }
  const next = text.slice(0, a) + ch + text.slice(b);
  if (maxLength && next.length > maxLength) return { text, caret: a };
  return { text: next, caret: a + ch.length };
}

function Keyboard({ title = '', value = '', maxLength = 200, password = false, close }) {
  const [text, setText] = useState(String(value === null || value === undefined ? '' : value));
  const [show, setShow] = useState(false);
  const input = useRef(null);
  const caret = useRef(null);
  const osk = useOsk();
  // restore the caret after an on-screen key changed the text
  useEffect(() => {
    if (caret.current !== null && input.current) {
      try { input.current.setSelectionRange(caret.current, caret.current); } catch (e) { /* type without a caret */ }
      caret.current = null;
    }
  });
  const edit = (ch) => {
    const r = editAtCaret(input.current, text, ch, maxLength);
    caret.current = r.caret;
    setText(r.text);
  };
  const onKeyDown = (e) => {
    if (e.key !== 'Enter') return;
    // Enter on the focused Cancel button is Cancel (the button's own click) - never "OK"
    if (e.target && e.target.dataset && e.target.dataset.key === 'cancel') return;
    e.preventDefault();
    close(text);
  };
  return html`<div class="ui-dialog__body ui-kbd" onKeyDown=${onKeyDown}>
    ${title ? html`<h3 class="ui-dialog__title">${title}</h3>` : null}
    <div class="ui-keypad__display">
      <input ref=${input} class="ui-input" type=${password && !show ? 'password' : 'text'} value=${text} maxlength=${maxLength} autofocus
             inputmode=${osk ? 'none' : 'text'} autocomplete="off" autocapitalize="off" autocorrect="off" spellcheck=${false}
             onInput=${(e) => setText(e.target.value)} />
      ${password ? html`<button type="button" class=${`ui-btn${show ? ' ui-kbd__key--on' : ''}`} tabindex="-1" aria-pressed=${show ? 'true' : 'false'}
          onPointerDown=${(e) => e.preventDefault()} onClick=${() => setShow((s) => !s)}>${t('ui.show')}</button>` : null}
    </div>
    ${osk ? html`<${KeyRows} onChar=${(c) => edit(c)} onBackspace=${() => edit(null)} />` : null}
    <div class="ui-dialog__actions">
      <button type="button" class="ui-btn" data-key="cancel" onClick=${() => close(null)}>${t('ui.cancel')}</button>
      <button type="button" class="ui-btn ui-btn--primary" onClick=${() => close(text)}>${t('ui.ok')}</button>
    </div>
  </div>`;
}

export const keyboard = {
  /** -> Promise<string|null>. opts: { title, value, maxLength, password } */
  text(opts) { return dialog.open(Keyboard, opts || {}).then((r) => (typeof r === 'string' ? r : null)); },
};
