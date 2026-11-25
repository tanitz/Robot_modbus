// pages/users.js - OWNER: UI implementer B2.
// The users page (engineers only; docs/API.md 5.13):
//   Accounts     users.list - add, change role, reset password, disable /
//                enable, delete. A change of an account revokes its sessions
//                (the server closes their WebSockets); the last enabled
//                engineer cannot be removed, demoted or disabled.
//   Connections  clients.list - who is connected, from where, who holds the
//                control token; Kick closes a connection (it may reconnect -
//                to keep an account out, disable it).
// Passwords are typed on the in-page keyboard, held only in the dialog that
// asks for them and never stored.
import { html, useEffect, useState } from '../lib.js';
import { canSend } from '../store.js';
import { send, clock, userNameProblem, passwordProblem } from './lib/b2_common.js';

const ROLES = ['viewer', 'operator', 'engineer'];

/** New account: -> { name, role, password } or undefined. */
function AccountForm({ ctx, taken = [], close }) {
  const { Button, TextField, Select } = ctx.ui;
  const t = ctx.t;
  const [name, setName] = useState('');
  const [role, setRole] = useState('operator');
  const [password, setPassword] = useState('');
  const [repeat, setRepeat] = useState('');
  const problems = [];
  const np = userNameProblem(name);
  if (np) problems.push(t(np));
  else if (taken.includes(name)) problems.push(t('page.users.name_taken', { name }));
  const pp = passwordProblem(password);
  if (pp) problems.push(t(pp));
  else if (password !== repeat) problems.push(t('page.users.password_mismatch'));
  return html`<div class="pg-users-form">
    <div class="pg-users-form-title">${t('page.users.add_title')}</div>
    <div class="pg-users-form-body">
      <${TextField} label=${t('page.users.f_name')} value=${name} maxLength=${32} onChange=${(v) => setName(v.trim())} />
      <${Select} label=${t('page.users.f_role')} value=${role} options=${ROLES.map((r) => ({ value: r, label: t(`page.users.role_${r}`) }))}
          onChange=${setRole} />
      <${TextField} label=${t('page.users.f_password')} value=${password} maxLength=${128} password=${true} onChange=${setPassword} />
      <${TextField} label=${t('page.users.f_repeat')} value=${repeat} maxLength=${128} password=${true} onChange=${setRepeat} />
    </div>
    <div class="pg-users-form-msg">${problems.length ? problems[0] : t('page.users.add_hint')}</div>
    <div class="pg-users-form-foot">
      <${Button} label=${t('page.users.cancel')} onClick=${() => close(undefined)} />
      <${Button} label=${t('page.users.add')} kind="primary" disabled=${problems.length > 0}
          onClick=${() => { if (!problems.length) close({ name, role, password }); }} />
    </div>
  </div>`;
}

/** New password for an account: -> { password } or undefined. */
function PasswordForm({ ctx, name, close }) {
  const { Button, TextField } = ctx.ui;
  const t = ctx.t;
  const [password, setPassword] = useState('');
  const [repeat, setRepeat] = useState('');
  const pp = passwordProblem(password);
  const problem = pp ? t(pp) : password !== repeat ? t('page.users.password_mismatch') : '';
  return html`<div class="pg-users-form">
    <div class="pg-users-form-title">${t('page.users.password_title', { name })}</div>
    <div class="pg-users-form-body">
      <${TextField} label=${t('page.users.f_password')} value=${password} maxLength=${128} password=${true} onChange=${setPassword} />
      <${TextField} label=${t('page.users.f_repeat')} value=${repeat} maxLength=${128} password=${true} onChange=${setRepeat} />
    </div>
    <div class="pg-users-form-msg">${problem || t('page.users.password_hint')}</div>
    <div class="pg-users-form-foot">
      <${Button} label=${t('page.users.cancel')} onClick=${() => close(undefined)} />
      <${Button} label=${t('page.users.set_password')} kind="primary" disabled=${!!problem}
          onClick=${() => { if (!problem) close({ password }); }} />
    </div>
  </div>`;
}

/** Pick a role: -> { role } or undefined. */
function RoleForm({ ctx, name, role, close }) {
  const { Button } = ctx.ui;
  const t = ctx.t;
  return html`<div class="pg-users-form">
    <div class="pg-users-form-title">${t('page.users.role_title', { name })}</div>
    <div class="pg-users-form-roles">
      ${ROLES.map((r) => html`<div class="pg-users-form-role" key=${r} data-role=${r}>
        <${Button} label=${t(`page.users.role_${r}`)} kind=${r === role ? 'primary' : ''} onClick=${() => close({ role: r })} />
        <span class="pg-users-form-msg">${t(`page.users.role_${r}_tip`)}</span>
      </div>`)}
    </div>
    <div class="pg-users-form-foot"><${Button} label=${t('page.users.cancel')} onClick=${() => close(undefined)} /></div>
  </div>`;
}

function UsersPage({ ctx }) {
  const { Button, Table, Tabs, Badge } = ctx.ui;
  const t = ctx.t;
  const tab = ctx.useStore((s) => s.ui.users_tab || 'accounts');
  const me = ctx.useStore((s) => ({ conn: s.conn.connId, user: s.conn.user, session: s.conn.session }));
  const connected = ctx.useStore((s) => s.conn.status === 'open');
  const clientCount = ctx.useStore((s) => (s.state ? s.state.clients : 0));
  const holder = ctx.useStore((s) => (s.state && s.state.control.held ? s.state.control.conn : 0));
  const can = ctx.useStore((s) => ({
    list: canSend(s, 'users.list'), add: canSend(s, 'users.add'), remove: canSend(s, 'users.remove'),
    password: canSend(s, 'users.set_password'), role: canSend(s, 'users.set_role'), disable: canSend(s, 'users.set_disabled'),
    clients: canSend(s, 'clients.list'), kick: canSend(s, 'clients.kick'),
  }));
  const [users, setUsers] = useState(null);
  const [usersError, setUsersError] = useState('');
  const [clients, setClients] = useState(null);
  const [clientsError, setClientsError] = useState('');
  const [selUser, setSelUser] = useState('');
  const [selConn, setSelConn] = useState(0);
  const [busy, setBusy] = useState(false);
  const [reload, setReload] = useState(0);

  useEffect(() => {
    if (!connected || !can.list) { setUsers(null); return undefined; }
    let gone = false;
    send(ctx, 'users.list', {}, { silent: true }).then((r) => {
      if (gone) return;
      if (r.ok) { setUsers(Array.isArray(r.data.users) ? r.data.users : []); setUsersError(''); }
      else { setUsers([]); setUsersError(r.text); }
    });
    return () => { gone = true; };
  }, [connected, can.list, reload]);
  useEffect(() => {
    if (!connected || !can.clients) { setClients(null); return undefined; }
    let gone = false;
    send(ctx, 'clients.list', {}, { silent: true }).then((r) => {
      if (gone) return;
      if (r.ok) { setClients(Array.isArray(r.data.clients) ? r.data.clients : []); setClientsError(''); }
      else { setClients([]); setClientsError(r.text); }
    });
    return () => { gone = true; };
  }, [connected, can.clients, clientCount, holder, reload]);

  const refresh = () => setReload((n) => n + 1);
  const user = (users || []).find((u) => u.name === selUser) || null;
  const client = (clients || []).find((c) => c.conn === selConn) || null;
  const own = !!user && me.session && user.name === me.user;

  /** Run one account command; the list is refetched afterwards in every case. */
  const change = async (cmd, args, doneText) => {
    if (busy) return false;
    setBusy(true);
    try {
      const r = await send(ctx, cmd, args);
      if (r.ok && doneText) ctx.toast.info(doneText);
      return r.ok;
    } finally { setBusy(false); refresh(); }
  };
  const add = async () => {
    const res = await ctx.dialog.open(AccountForm, { ctx, taken: (users || []).map((u) => u.name) });
    if (!res || !res.name) return;
    if (await change('users.add', { name: res.name, password: res.password, role: res.role }, t('page.users.added', { name: res.name }))) {
      setSelUser(res.name);
    }
  };
  const setRole = async () => {
    if (!user) return;
    const res = await ctx.dialog.open(RoleForm, { ctx, name: user.name, role: user.role });
    if (!res || !res.role || res.role === user.role) return;
    if (own && !(await ctx.dialog.confirm({ title: t('page.users.own_title'), text: t('page.users.own_text'), okLabel: t('page.users.own_ok'),
                                            danger: true }))) return;
    await change('users.set_role', { name: user.name, role: res.role },
                 t('page.users.role_done', { name: user.name, role: t(`page.users.role_${res.role}`) }));
  };
  const setPassword = async () => {
    if (!user) return;
    const res = await ctx.dialog.open(PasswordForm, { ctx, name: user.name });
    if (!res || !res.password) return;
    await change('users.set_password', { name: user.name, password: res.password }, t('page.users.password_done', { name: user.name }));
  };
  const toggleDisabled = async () => {
    if (!user) return;
    const disable = !user.disabled;
    if (disable && !(await ctx.dialog.confirm({
      title: t('page.users.disable_title'),
      text: own ? t('page.users.own_text') : t('page.users.disable_text', { name: user.name }),
      okLabel: t('page.users.disable'), danger: true }))) return;
    await change('users.set_disabled', { name: user.name, disabled: disable },
                 disable ? t('page.users.disabled_done', { name: user.name }) : t('page.users.enabled_done', { name: user.name }));
  };
  const remove = async () => {
    if (!user) return;
    const yes = await ctx.dialog.confirm({ title: t('page.users.remove_title'),
                                           text: own ? t('page.users.remove_text_own', { name: user.name }) : t('page.users.remove_text', { name: user.name }),
                                           okLabel: t('page.users.remove'), danger: true });
    if (!yes) return;
    if (await change('users.remove', { name: user.name }, t('page.users.removed', { name: user.name }))) setSelUser('');
  };
  const kick = async () => {
    if (!client || client.conn === me.conn) return;
    const yes = await ctx.dialog.confirm({
      title: t('page.users.kick_title'),
      text: client.holds_control ? t('page.users.kick_text_control', { user: client.user, conn: client.conn })
                                 : t('page.users.kick_text', { user: client.user, conn: client.conn }),
      okLabel: t('page.users.kick'), danger: true });
    if (!yes) return;
    if (await change('clients.kick', { conn: client.conn }, t('page.users.kicked', { user: client.user, conn: client.conn }))) setSelConn(0);
  };

  const roleText = (r) => (ROLES.includes(r) ? t(`page.users.role_${r}`) : String(r || ''));
  const accountColumns = [
    { key: 'name', label: t('page.users.col_name'), render: (u) => html`<span class="pg-users-name">${u.name}</span>
        ${me.session && u.name === me.user ? html` <${Badge} text=${t('page.users.you')} kind="ok" />` : null}` },
    { key: 'role', label: t('page.users.col_role'), render: (u) => roleText(u.role) },
    { key: 'disabled', label: t('page.users.col_state'),
      render: (u) => (u.disabled ? html`<${Badge} text=${t('page.users.state_disabled')} kind="warn" />` : t('page.users.state_enabled')) },
  ];
  const clientColumns = [
    { key: 'conn', label: t('page.users.col_conn'), align: 'right', render: (c) => c.conn },
    { key: 'user', label: t('page.users.col_user'), render: (c) => html`<span class="pg-users-name">${c.user}</span>
        ${c.conn === me.conn ? html` <${Badge} text=${t('page.users.you')} kind="ok" />` : null}` },
    { key: 'role', label: t('page.users.col_role'), render: (c) => roleText(c.role) },
    { key: 'remote', label: t('page.users.col_remote'),
      render: (c) => (c.loopback ? t('page.users.remote_local', { remote: c.remote || '' }) : (c.remote || '')) },
    { key: 'since', label: t('page.users.col_since'), render: (c) => clock(c.since) },
    { key: 'control', label: t('page.users.col_control'),
      render: (c) => (c.holds_control ? html`<${Badge} text=${t('page.users.control_yes')} kind="warn" />` : '') },
  ];

  const accounts = tab !== 'clients';
  const note = !can.list ? t('page.users.need_engineer')
    : accounts ? (usersError || (users === null ? t('page.users.loading') : t('page.users.accounts_note')))
               : (clientsError || (clients === null ? t('page.users.loading') : t('page.users.clients_note')));
  return html`<div class="pg-users-root ui-scroll">
    <div class="pg-users-page">
      <div class="pg-users-tabs">
        <${Tabs} tabs=${[{ id: 'accounts', label: t('page.users.tab_accounts') }, { id: 'clients', label: t('page.users.tab_clients') }]}
            value=${accounts ? 'accounts' : 'clients'} onChange=${(id) => ctx.store.setIn('ui', { users_tab: id })} />
      </div>
      ${accounts ? html`
        <div class="pg-users-buttons">
          <${Button} label=${t('page.users.add')} title=${t('page.users.add_tip')} disabled=${!can.add || busy || users === null} onClick=${add} />
          <${Button} label=${t('page.users.role')} title=${t('page.users.role_tip')} disabled=${!can.role || !user || busy} onClick=${setRole} />
          <${Button} label=${t('page.users.password')} title=${t('page.users.password_tip')} disabled=${!can.password || !user || busy}
              onClick=${setPassword} />
          <${Button} label=${user && user.disabled ? t('page.users.enable') : t('page.users.disable')} title=${t('page.users.disable_tip')}
              disabled=${!can.disable || !user || busy} onClick=${toggleDisabled} />
          <${Button} label=${t('page.users.remove')} title=${t('page.users.remove_tip')} kind="danger" disabled=${!can.remove || !user || busy}
              onClick=${remove} />
          <${Button} label=${t('page.users.refresh')} disabled=${!can.list || busy} onClick=${refresh} />
        </div>
        <div class="pg-users-table">
          <${Table} columns=${accountColumns} rows=${users || []} rowKey="name" selected=${user ? [user.name] : []}
              onSelect=${(keys) => setSelUser(keys.length ? keys[keys.length - 1] : '')} />
        </div>` : html`
        <div class="pg-users-buttons">
          <${Button} label=${t('page.users.kick')} title=${t('page.users.kick_tip')} kind="danger"
              disabled=${!can.kick || !client || client.conn === me.conn || busy} onClick=${kick} />
          <${Button} label=${t('page.users.refresh')} disabled=${!can.clients || busy} onClick=${refresh} />
        </div>
        <div class="pg-users-table">
          <${Table} columns=${clientColumns} rows=${clients || []} rowKey="conn" selected=${client ? [client.conn] : []}
              onSelect=${(keys) => setSelConn(keys.length ? keys[keys.length - 1] : 0)} />
        </div>`}
      <div class="pg-users-note">${note}</div>
    </div>
  </div>`;
}

export default {
  id: 'users',
  title: 'page.users.title',
  order: 100,
  minRole: 'engineer',
  dock: 'panel',
  monitor: false,
  component: UsersPage,
};
