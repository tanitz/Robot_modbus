// strings.js - OWNER: UI implementer A.
// The ONE table of user-visible text (ARCHITECTURE 2.10): English now, a Thai
// table can be added later as a second object with the same keys. Pages (B)
// keep their strings in pages/strings.pages.js, which is merged in here by
// loadPageStrings() - main.js awaits it before the first render. It is a
// dynamic import on purpose: a broken page-strings file must not keep the
// shell (and STOP) from starting; the page keys then show as their key names.
// Rule: no user-visible literal anywhere else in js/ - always t('key').
// Keys: '<area>.<name>' ; '{name}' placeholders are replaced from params.
// Text that comes from the core (error.text, event.text, fault.text ...) is
// shown as it is.

const shellStrings = {
  'app.title': 'Robot Mitsu',
  'app.loading': 'Loading…',
  'app.reload': 'The UI was updated - reload the page',
  'app.reload_now': 'Reload',
  'app.pages_failed': 'The pages could not be loaded: {error}',
  'app.page_failed': 'This page stopped with an error: {error}',
  'app.page_retry': 'Show the page again',
  'app.no_pages': 'No page is available for this role.',

  'conn.connecting': 'Connecting to the core…',
  'conn.open': 'Connected',
  'conn.closed': 'Connection to the core lost - retrying…',
  'conn.login_required': 'Login required',
  'conn.stale': 'No data from the core for {s} s - the values shown are old',
  'conn.version_mismatch': 'UI and core versions do not match - reload',
  'conn.reason.session_expired': 'The session has expired',
  'conn.reason.logged_out': 'Logged out',
  'conn.reason.account_changed': 'The account was changed',
  'conn.reason.kicked': 'An engineer closed this connection',
  'conn.reason.slow_consumer': 'The connection was too slow',
  'conn.reason.rate_limited': 'Too many commands - the connection was closed',

  'mode.sim': 'SIM',
  'mode.real': '99IS',                 // company name in the corner (2026-11-23); SIM / MOCK still show as such
  'mode.mock': 'MOCK',
  'mode.unknown': '– – –',
  'mode.sim_title': 'Simulator: the core talks to the PLC simulator, no machine moves',
  'mode.real_title': 'REAL machine: commands move the robot',
  'mode.mock_title': 'Mock backend in this browser: there is no core and no machine',
  'mode.unknown_title': 'Not connected to the core',

  'state.DISCONNECTED': 'DISCONNECTED',
  'state.CONNECTING': 'CONNECTING',
  'state.MONITOR_ONLY': 'MONITOR ONLY',
  'state.IDLE': 'IDLE',
  'state.JOG': 'JOG',
  'state.MOVING': 'MOVING',
  'state.RUNNING': 'RUNNING',
  'state.PAUSED': 'PAUSED',
  'state.FAULT': 'FAULT',
  'state.offline': 'NO CORE',

  'status.plc': 'PLC',
  'status.servo': 'SERVO',
  'status.estop': 'E-STOP',
  'status.stopping': 'STOPPING',
  'status.watchdog': 'WDG',
  'status.pause': 'PAUSE',
  'status.insecure': 'NO TLS',
  'status.insecure_title': 'The core listens on the network without TLS: passwords and sessions are not encrypted',
  'status.monitor_only': 'The PLC program lacks the protocol marker - monitor only, no motion',
  'status.plc_off': 'PLC not connected',
  'status.control': 'Control: {user}',
  'status.control_none': 'Control: nobody',
  'status.account': 'Account',
  'status.settings': 'Device settings',
  'status.login': 'Log in',

  'action.stop': 'STOP',
  'action.stop_failed': 'STOP NOT SENT - use the E-stop',
  'action.stop_sent': 'STOP sent',
  'action.take': 'Take control',
  'action.takeover': 'Take over',
  'action.release': 'Release control',
  'action.takeover_title': 'Take over control?',
  'action.takeover_text': '{user} holds the control token. Taking it over stops a jog of {user}; a running program keeps running.',
  'action.control': 'Control',
  'action.control_none': 'nobody',
  'action.control_you': 'you ({user})',
  'action.run': 'Run',
  'action.pause': 'Pause',
  'action.resume': 'Resume',
  'action.pausing': 'Pausing…',
  'action.speed': 'Speed',
  'action.servo_on': 'Servo on',
  'action.servo_off': 'Servo off',
  'action.reset': 'Reset',
  'action.control_short': 'Control: {user}',

  'nav.teach': 'TEACH',
  'nav.run': 'RUN',
  'nav.points': 'POINTS',
  'nav.io': 'I/O',
  'nav.vars': 'VARS',
  'nav.log': 'LOG',
  'nav.monitor': 'MONITOR',
  'nav.settings': 'SETTINGS',
  'nav.no_page': 'Not available for this role',

  'notice.dismiss': 'Dismiss',

  'login.title': 'Log in',
  'login.user': 'User',
  'login.password': 'Password',
  'login.submit': 'Log in',
  'login.busy': 'Checking…',
  'login.failed': 'Login failed',
  'login.no_answer': 'The core did not answer',
  'login.retry_after': 'Too many attempts - try again in {s} s',
  'login.ok': 'Logged in as {user} ({role})',
  'login.jog_active': 'Release the jog first',
  'login.mock_hint': 'Mock users: eng1 / engineer1 · op1 / operator1 · view1 / viewer123',
  'login.need_both': 'Enter user and password',

  'account.title': 'Account',
  'account.user': 'User',
  'account.role': 'Role',
  'account.local': 'local access (no login)',
  'account.session': 'logged in',
  'account.login_other': 'Log in as…',
  'account.logout': 'Log out',
  'account.logged_out': 'Logged out',
  'account.logout_failed': 'Logout failed',
  'account.change_password': 'Change password',
  'account.close': 'Close',
  'account.old_password': 'Current password',
  'account.new_password': 'New password',
  'account.repeat_password': 'Repeat new password',
  'account.password_length': 'The new password needs 8 to 128 characters',
  'account.password_mismatch': 'The two new passwords are not the same',
  'account.password_changed': 'Password changed',
  'account.save': 'Change',

  'role.none': 'not logged in',
  'role.viewer': 'viewer',
  'role.operator': 'operator',
  'role.engineer': 'engineer',

  'settings.title': 'Device settings',
  'settings.scale': 'Screen scale',
  'settings.scale_now': '{mm} px per mm',
  'settings.preset_fit': 'Fit to screen',
  'settings.preset_panel': '10.1" panel (5.9)',
  'settings.preset_desktop': 'Monitor 96 dpi (3.78)',
  'settings.scale_value': 'px per mm',
  'settings.ruler': 'Hold a ruler to the bar: it must measure {len} mm. Adjust until it does.',
  'settings.theme': 'Theme',
  'settings.theme_dark': 'Dark',
  'settings.theme_light': 'Light',
  'settings.osk': 'On-screen keyboard',
  'settings.view': '3D view',
  'settings.axes_world': 'World axes',
  'settings.axes_tool': 'Tool axes',
  'settings.trail': 'Tip trail',
  'settings.jog_side': 'Jog buttons',
  'settings.jog_side_left': 'Left edge',
  'settings.jog_side_right': 'Right edge',
  'settings.jog_side_hint': 'the screen edge the hold-to-jog buttons stand at',
  'settings.view_fps': 'Frames per second',
  'settings.view_aa': 'Smooth edges',
  'settings.about': 'UI {ui} · API {api} · core {core}',
  'settings.about_none': 'Not connected to the core',
  'settings.close': 'Close',

  'viewer.iso': 'Iso',
  'viewer.front': 'Front',
  'viewer.side': 'Side',
  'viewer.top': 'Top',
  'viewer.fit': 'Fit',
  'viewer.trail': 'Trail',
  'viewer.clear_trail': 'Clear',
  'viewer.no_model': 'Robot model not available',
  'viewer.no_webgl': '3D view not available on this device (no WebGL)',
  'viewer.loading': 'Loading the robot model…',
  'viewer.load_failed': 'The 3D view could not be started: {error}',
  'viewer.stale': 'No actual positions',
  'viewer.key_goal': 'goal',
  'viewer.key_preview': 'preview',
  'viewer.key_path': 'planned',
  'viewer.key_trail': 'trail',

  'ui.ok': 'OK',
  'ui.cancel': 'Cancel',
  'ui.close': 'Close',
  'ui.show': 'Show',
  'ui.kbd_symbols': '#+=',
  'ui.kbd_letters': 'abc',
  'ui.kbd_space': 'space',
  'ui.not_a_number': 'not a number',
  'ui.whole_number': 'whole number only',
  'ui.max_decimals': 'at most {n} decimals',
  'ui.minimum': 'minimum {v}',
  'ui.maximum': 'maximum {v}',
  'mock.ignored': 'mock=1 ignored: a real core answers on this address',
};

const tables = { en: { ...shellStrings } };
let lang = 'en';

/** Translate a key; unknown keys are returned as-is (and logged once). */
export function t(key, params) {
  let s = tables[lang][key];
  if (s === undefined) s = tables.en[key];
  if (s === undefined) {
    if (!t._missing.has(key)) { t._missing.add(key); console.warn(`strings: missing key "${key}"`); }
    s = String(key);
  }
  if (params) for (const [k, v] of Object.entries(params)) s = s.split(`{${k}}`).join(String(v));
  return s;
}
t._missing = new Set();

/** Merge the page strings (js/pages/strings.pages.js, owned by B) into the
 *  English table. Shell keys win over a page key of the same name.
 *  -> null, or the error when the file could not be loaded. */
export async function loadPageStrings() {
  try {
    const m = await import('./pages/strings.pages.js');
    if (m && m.pageStrings && typeof m.pageStrings === 'object') tables.en = { ...m.pageStrings, ...shellStrings };
    return null;
  } catch (e) {
    console.error('strings: pages/strings.pages.js could not be loaded', e);
    return e;
  }
}

/** Add / replace a language table (a later Thai table: addLanguage('th', {...})). */
export function addLanguage(code, table) { tables[code] = { ...(tables[code] || {}), ...table }; }
export function setLanguage(code) { if (tables[code]) lang = code; }
export function language() { return lang; }
