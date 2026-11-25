// shell/login.js - OWNER: UI implementer A.
// Login, logout and change of password (docs/WEB.md 2, docs/API.md 2):
//   * the login FORM is shown in the main area when the core says
//     `login_required` (a remote client, or `local_role: none`), and as a
//     dialog from the user / role badge - also on the panel, where the
//     unauthenticated `local` operator logs in as an engineer;
//   * identity is fixed per WebSocket: after POST /api/login or /api/logout the
//     shell calls api.reconnect(). That drops the control token and would stop
//     a jog, so both are refused while a jog of this connection is active;
//   * the password never leaves this module except in the POST body / the
//     command, and is never logged or put into the store.
// All forms work with a physical keyboard and with the on-screen key rows.
import { html, useEffect, useRef, useState } from '../lib.js';
import { Button } from '../ui/index.js';
import { KeyRows, editAtCaret, useOsk } from '../services/keyboard.js';
import { hasControl } from '../store.js';

const utf8Length = (s) => new TextEncoder().encode(s).length;
const jogOfThisClient = (s) => !!(s.state && s.state.jog.active && hasControl(s));

/** A small form: fields [{ key, label, password, maxLength }], on-screen keys for the
 *  field that has the focus, Enter submits. onSubmit(values) -> Promise<string | null>
 *  (an error text to show, or null when done). */
function Form({ ctx, title, fields, submitLabel, onSubmit, onCancel, hint }) {
  const { t } = ctx;
  const [values, setValues] = useState(() => Object.fromEntries(fields.map((f) => [f.key, ''])));
  const [active, setActive] = useState(fields[0].key);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const inputs = useRef({});
  const caret = useRef(null);
  const alive = useRef(true);
  const osk = useOsk();
  useEffect(() => () => { alive.current = false; }, []);
  useEffect(() => {
    if (caret.current) {
      const el = inputs.current[caret.current.key];
      if (el) { try { el.setSelectionRange(caret.current.pos, caret.current.pos); } catch (e) { /* no caret */ } }
      caret.current = null;
    }
  });
  const edit = (ch) => {
    const f = fields.find((x) => x.key === active) || fields[0];
    const el = inputs.current[f.key];
    const r = editAtCaret(el, values[f.key], ch, f.maxLength || 128);
    caret.current = { key: f.key, pos: r.caret };
    setValues({ ...values, [f.key]: r.text });
    if (el && document.activeElement !== el) el.focus({ preventScroll: true });
  };
  const submit = async () => {
    if (busy) return;
    setBusy(true);
    setError('');
    let err;
    try { err = await onSubmit(values); } catch (e) { err = (e && (e.text || e.message)) || String(e); }
    if (!alive.current) return;
    setBusy(false);
    if (err) setError(err);
  };
  const next = (i) => {
    if (i + 1 < fields.length) { const el = inputs.current[fields[i + 1].key]; if (el) el.focus(); } else submit();
  };
  return html`<div class="ui-dialog__body ui-kbd">
    ${title ? html`<h3 class="ui-dialog__title">${title}</h3>` : null}
    <div class="ui-form">
      ${fields.map((f, i) => html`<label class="ui-form__row" key=${f.key}>
        <span class="ui-form__label">${f.label}</span>
        <input ref=${(el) => { inputs.current[f.key] = el; }} class=${`ui-input${active === f.key ? ' ui-input--active' : ''}`}
               type=${f.password ? 'password' : 'text'} name=${f.key} value=${values[f.key]} maxlength=${f.maxLength || 128}
               autofocus=${i === 0} disabled=${busy} inputmode=${osk ? 'none' : 'text'}
               autocomplete=${f.autocomplete || 'off'} autocapitalize="off" autocorrect="off" spellcheck=${false}
               onFocus=${() => setActive(f.key)} onInput=${(e) => setValues({ ...values, [f.key]: e.target.value })}
               onKeyDown=${(e) => { if (e.key === 'Enter') { e.preventDefault(); next(i); } }} />
      </label>`)}
    </div>
    <div class="ui-dialog__error" role="alert">${error}</div>
    ${hint ? html`<div class="ui-small">${hint}</div>` : null}
    ${osk ? html`<${KeyRows} onChar=${(c) => edit(c)} onBackspace=${() => edit(null)} onEnter=${() => next(fields.findIndex((f) => f.key === active))} />` : null}
    <div class="ui-dialog__actions">
      ${onCancel ? html`<${Button} label=${t('ui.cancel')} onClick=${onCancel} />` : null}
      <${Button} label=${busy ? t('login.busy') : submitLabel} kind="primary" disabled=${busy} onClick=${submit} />
    </div>
  </div>`;
}

/** The login form. `close` is given when it is shown as a dialog. */
export function LoginForm({ ctx, close }) {
  const { t, api, store } = ctx;
  const mock = ctx.useStore((s) => s.conn.mock);
  const onSubmit = async ({ user, password }) => {
    if (!user || !password) return t('login.need_both');
    if (jogOfThisClient(store.get())) return t('login.jog_active');
    let r;
    try { r = await api.http.post('/api/login', { user, password }); } catch (e) { return t('login.no_answer'); }
    if (!r || r.ok !== true) {
      const err = (r && r.error) || {};
      if (err.code === 'rate_limited' && err.retry_after_s) return t('login.retry_after', { s: Math.ceil(err.retry_after_s) });
      return err.text || t('login.failed');
    }
    ctx.toast.info(t('login.ok', { user: r.user, role: t(`role.${r.role}`) }));
    if (close) close(true);
    api.reconnect();                 // identity is fixed per WebSocket: open a new one as the new user
    return null;
  };
  return html`<${Form} ctx=${ctx} title=${t('login.title')} submitLabel=${t('login.submit')} onSubmit=${onSubmit}
      onCancel=${close ? () => close(false) : null} hint=${mock ? t('login.mock_hint') : ''}
      fields=${[{ key: 'user', label: t('login.user'), maxLength: 32, autocomplete: 'username' },
                { key: 'password', label: t('login.password'), password: true, maxLength: 128, autocomplete: 'current-password' }]} />`;
}

function ChangePasswordForm({ ctx, close }) {
  const { t, api } = ctx;
  const onSubmit = async (v) => {
    const len = utf8Length(v.new_password);
    if (len < 8 || len > 128) return t('account.password_length');
    if (v.new_password !== v.repeat) return t('account.password_mismatch');
    try {
      await api.command('account.set_password', { old_password: v.old_password, new_password: v.new_password });
    } catch (e) { return e.text || String(e); }
    ctx.toast.info(t('account.password_changed'));
    close(true);
    return null;
  };
  return html`<${Form} ctx=${ctx} title=${t('account.change_password')} submitLabel=${t('account.save')} onSubmit=${onSubmit}
      onCancel=${() => close(false)}
      fields=${[{ key: 'old_password', label: t('account.old_password'), password: true, autocomplete: 'current-password' },
                { key: 'new_password', label: t('account.new_password'), password: true, autocomplete: 'new-password' },
                { key: 'repeat', label: t('account.repeat_password'), password: true, autocomplete: 'new-password' }]} />`;
}

/** The dialog behind the user / role badge. */
export function AccountDialog({ ctx, close }) {
  const { t, api, store } = ctx;
  const conn = ctx.useStore((s) => s.conn);
  const [busy, setBusy] = useState(false);
  const login = () => { close(); ctx.dialog.open(LoginForm, { ctx }); };
  const password = () => { close(); ctx.dialog.open(ChangePasswordForm, { ctx }); };
  const logout = async () => {
    if (jogOfThisClient(store.get())) { ctx.toast.warn(t('login.jog_active')); return; }
    setBusy(true);
    let ok = false;
    try { const r = await api.http.post('/api/logout', {}); ok = !!(r && r.ok !== false); } catch (e) { ok = false; }
    if (ok) ctx.toast.info(t('account.logged_out')); else ctx.toast.error(t('account.logout_failed'));
    close();
    api.reconnect();                 // GET /api/session then decides: `local`, or the login form
  };
  const known = conn.role !== 'none' && conn.user;
  return html`<div class="ui-dialog__body">
    <h3 class="ui-dialog__title">${t('account.title')}</h3>
    <div class="shell-account__who">
      <span class="ui-value"><span class="ui-value__label">${t('account.user')}</span><span class="ui-value__num">${known ? conn.user : '—'}</span></span>
      <span class="ui-value"><span class="ui-value__label">${t('account.role')}</span><span class="ui-value__num">${t(`role.${conn.role || 'none'}`)}</span></span>
      ${known ? html`<span class="ui-badge">${conn.session ? t('account.session') : t('account.local')}</span>` : null}
    </div>
    <div class="ui-dialog__actions">
      <${Button} label=${t('account.login_other')} kind=${conn.session ? '' : 'primary'} disabled=${busy} onClick=${login} />
      <${Button} label=${t('account.change_password')} disabled=${busy || !conn.session || conn.status !== 'open'} onClick=${password} />
      <${Button} label=${t('account.logout')} disabled=${busy || !conn.session} onClick=${logout} />
      <${Button} label=${t('account.close')} disabled=${busy} onClick=${() => close()} />
    </div>
  </div>`;
}

/** Full main-area login screen for `login_required` (never over the two bars). */
export function LoginScreen({ ctx }) {
  return html`<div class="shell-login"><div class="shell-login__box"><${LoginForm} ctx=${ctx} /></div></div>`;
}
