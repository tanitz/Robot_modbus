// services/dialog.js - OWNER: UI implementer A.
// ctx.dialog: in-page dialogs. RULES (ARCHITECTURE 8): a dialog is rendered
// INSIDE the main area between the status bar and the action bar - it never
// covers STOP, there is no browser alert()/confirm()/prompt() anywhere, and
// a dialog does not block the state updates behind it.
//
// FROZEN SIGNATURES (docs/WEB.md 3.2):
//   dialog.confirm(opts) -> Promise<boolean>   opts: { title, text, okLabel, cancelLabel, danger }
//     additive: opts.focus = 'cancel' (the DEFAULT) | 'ok'. Every confirm starts with the focus on Cancel - also
//     one without the destructive styling of `danger` - so that a stray Enter / Space confirms nothing (a question
//     may start a motion or switch an output: OPEN_ISSUES WB2R-1). Only `focus: 'ok'` (never with `danger`)
//     starts on OK, for a harmless question a page wants answered with Enter.
//   dialog.open(Component, props) -> Promise<result>   the component gets `props` + close(result)
// Additive: dialog.open(Component, props, { dismissOnBackdrop }) - a tap beside
// the dialog closes it with `undefined` (pick lists); dialog.closeAll().
//
// Behaviour:
//   * dialogs stack; only the top one is visible and takes input, the ones
//     below keep their state (the step editor under the keypad it opened);
//   * Escape closes the top dialog with `undefined` (confirm -> false, keypad /
//     keyboard -> null);
//   * the focus goes into a new dialog (the element marked `autofocus`, else
//     the dialog itself) and back to where it was when the dialog closes. The
//     focus is NOT trapped: Tab can always reach STOP;
//   * a confirm starts with the focus on Cancel (see opts.focus above), so
//     that a stray Enter confirms nothing.
// The shell renders <DialogHost/> once, inside the main area.
import { html, useEffect, useLayoutEffect, useRef, useState } from '../lib.js';
import { t } from '../strings.js';

let items = [];                 // [{ id, component, props, resolve, opts }]
let nextId = 1;
const listeners = new Set();
const notify = () => { for (const fn of [...listeners]) fn(items); };

function ConfirmDialog({ title, text, okLabel, cancelLabel, danger = false, focus = 'cancel', close }) {
  const onCancel = danger || focus !== 'ok';
  return html`<div class="ui-dialog__body">
    ${title ? html`<h3 class="ui-dialog__title">${title}</h3>` : null}
    <p class="ui-dialog__text">${text}</p>
    <div class="ui-dialog__actions">
      <button type="button" class="ui-btn" autofocus=${onCancel} onClick=${() => close(false)}>${cancelLabel || t('ui.cancel')}</button>
      <button type="button" class=${`ui-btn ${danger ? 'ui-btn--danger' : 'ui-btn--primary'}`} autofocus=${!onCancel}
              onClick=${() => close(true)}>${okLabel || t('ui.ok')}</button>
    </div>
  </div>`;
}

export const dialog = {
  /** -> Promise<boolean>. opts: { title, text, okLabel, cancelLabel, danger, focus: 'cancel' (default) | 'ok' } */
  confirm(opts) { return dialog.open(ConfirmDialog, opts || {}).then((r) => r === true); },
  /** Show a component as a dialog; it receives `props` + close(result).
   *  -> Promise<result> (undefined when the dialog was dismissed). */
  open(component, props, opts) {
    return new Promise((resolve) => {
      items = [...items, { id: nextId++, component, props: props || {}, resolve, opts: opts || {} }];
      notify();
    });
  },
  /** Close every open dialog with `undefined` (the shell calls it when the identity of this client changes). */
  closeAll() {
    const old = items;
    if (!old.length) return;
    items = [];
    notify();
    for (const it of old) it.resolve(undefined);
  },
  /** Number of open dialogs (the shell uses it to keep keyboard shortcuts away from a dialog). */
  count: () => items.length,
};

function closeItem(id, result) {
  const it = items.find((i) => i.id === id);
  if (!it) return;
  items = items.filter((i) => i.id !== id);
  notify();
  it.resolve(result);
}

function DialogFrame({ item, top }) {
  const ref = useRef(null);
  // focus in, and back out to where it was when this dialog goes away
  useLayoutEffect(() => {
    const before = document.activeElement;
    const el = ref.current;
    if (el) {
      const target = el.querySelector('[autofocus]') || el;
      try { target.focus({ preventScroll: true }); } catch (e) { /* not focusable */ }
    }
    return () => {
      if (before && before !== document.body && document.contains(before) && typeof before.focus === 'function') {
        try { before.focus({ preventScroll: true }); } catch (e) { /* gone */ }
      }
    };
  }, []);
  const C = item.component;
  return html`<div ref=${ref} class=${`ui-dialog${top ? '' : ' ui-dialog--under'}`} role="dialog" aria-modal="false" tabindex="-1"
                   aria-hidden=${top ? 'false' : 'true'}>
    <${C} ...${item.props} close=${(result) => closeItem(item.id, result)} />
  </div>`;
}

/** Rendered ONCE by the shell inside `.shell-main` (never over the action bar). */
export function DialogHost() {
  const [list, setList] = useState(items);
  useEffect(() => { listeners.add(setList); setList(items); return () => listeners.delete(setList); }, []);
  const open = list.length > 0;
  // Escape closes the top dialog wherever the focus is. The dialogs themselves
  // do NOT handle Escape - one key press must close exactly one dialog.
  useEffect(() => {
    if (!open) return undefined;
    const onKey = (e) => {
      if (e.key !== 'Escape' || !items.length) return;
      e.preventDefault();
      closeItem(items[items.length - 1].id, undefined);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [open]);
  if (!open) return null;
  const top = list[list.length - 1];
  const onPointerDown = (e) => {
    if (e.target === e.currentTarget && top.opts.dismissOnBackdrop) closeItem(top.id, undefined);
  };
  return html`<div class="ui-dialog-layer" onPointerDown=${onPointerDown}>
    ${list.map((it) => html`<${DialogFrame} key=${it.id} item=${it} top=${it === top} />`)}
  </div>`;
}
