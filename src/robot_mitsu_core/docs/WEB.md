# robot_mitsu_core — web UI contract

Binding for the two UI implementers, who work in parallel and cannot talk to
each other:

* **A — shell**: page frame and layouts, theme, sizing, API client, state
  store, shared widgets and services, 3D viewer, mock backend.
* **B — pages**: every page / panel of the feature list (ARCHITECTURE 7).

The network side is `docs/API.md`; the layout rules are ARCHITECTURE
section 8. No build step, no npm, no CDN: static ES modules served from
`web/` (by the core, by `scripts/robot_mitsu_webdev`, or by any static file
server).

## 1. Directory layout and ownership (exclusive)

```
web/
  index.html                         A
  css/tokens.css                     A   sizes (--mm), colours
  css/ui.css                         A   shared widgets
  css/shell.css                      A   status bar, action bar, columns, tabs
  css/pages.css                      B   page styles (class prefix pg-<page id>-)
  js/lib.js                          architect (frozen)  the one Preact + htm import
  js/command_table.js                architect (frozen)  the command catalogue as data (mirror of
                                         app/command_table.hpp, kept identical by a unit test)
  js/main.js                         A   boot
  js/api.js                          A   ApiClient
  js/store.js                        A   state store, selectors
  js/strings.js                      A   shell strings + t()
  js/shell/*.js                      A   App, StatusBar, ActionBar, actions (run / pause / resume / stop),
                                         layout, login, settings of the device
  js/services/{toast,dialog,keypad,keyboard}.js   A
  js/ui/*.js                         A   widget primitives (ui/index.js exports them all)
  js/viewer/*.js                     A   3D view
  js/mock/*.js                       A   mock backend
  js/pages/index.js                  B   page registry
  js/pages/strings.pages.js          B   page strings
  js/pages/*.js                      B   one module per page (+ helpers in js/pages/lib/)
  js/pages/lib/mock_fixtures.js      B   B's own stubs for the mock backend (section 7)
  vendor/                            architect (frozen)  see vendor/VERSIONS.md
```

Rules:

* A never edits a file under `js/pages/` or `css/pages.css`; B never edits
  anything else. A need for a change on the other side goes to
  `docs/OPEN_ISSUES.md`.
* The shell imports from `js/pages/` only `index.js` (the registry) and
  `strings.pages.js` (through `strings.js`). Pages import only: `../lib.js`,
  `../ui/index.js`, `../store.js` (selectors), `../api.js` (the `ApiError`
  class), and their own files. Pages never import `vendor/`, `viewer/`,
  `mock/`, `shell/`, `services/` - they get those through `ctx`.
* No global CSS selectors on tags from B; no `!important`.
* No `alert()`, `confirm()`, `prompt()`, no `window.open`, no inline event
  handler attributes, no inline `<script>`, no `eval`.
* All user-visible text goes through `t('key')` (section 8).
* Skeleton files exist for everything above; replace their bodies, keep
  their exports.
* **What is frozen on A's side, so that B can work from the first minute**
  (A and B cannot talk): every export B may import or reach through `ctx`
  already EXISTS and WORKS in the skeleton as a minimal implementation -
  all fifteen widgets of 3.3 with their final props, every selector of 5.2,
  `dialog.confirm` / `dialog.open`, `keypad.number`, `keyboard.text`,
  `ctx.cmd`, `ctx.actions`, the store caches (`program`, `points`, `path`)
  and the mock's `register` / `patchState`. **A may replace any body and any
  style, but never a name, a prop, a parameter or the meaning of a result.**
  `scripts/check_web_browser.py --selftest` exercises these contracts; it
  must keep passing.

## 2. Boot sequence (`js/main.js`, A)

1. Read URL parameters: `mock=1` (use the mock backend), `mm=<px per mm>`
   (device scale, 2..12, stored), `theme=light|dark`, `jogside=right|left`
   (the device setting "jog side" of section 6, stored).
   **`mock=1` is honoured only where no real core answers**: `GET
   /api/version` fails (a plain static server) or returns `"mock": true`
   (`robot_mitsu_webdev`). When a real core answers, the parameter is
   ignored and a warning toast says so - a panel must never show a simulated
   robot and a STOP that reaches nobody because of a bookmark or a typo.
   (The core additionally never serves `js/mock/*`.)
2. Set `--mm` on `<html>`: URL parameter > `localStorage["rmc.mm"]` > the
   CSS default (3.78 px = 96 dpi). Preset for the 10.1" panel: **5.9**. The
   device-settings page (A, in the shell) lets the operator pick a preset or
   calibrate (show a ruler, adjust until it measures 100 mm). The other
   per-device settings live there too (all in `localStorage["rmc.<key>"]`,
   `js/shell/device.js`): theme, on-screen keyboard, **jog side**
   (`jogSide`: `right` default | `left`, section 6), and what the 3D view
   may cost - frame cap `viewFps` (15 / 20 / 30) and antialiasing `viewAA`.
   Not chosen on a device, the last two follow the scale preset
   (`viewerQuality()`): the 10.1" panel preset (5.9) means **15 fps, no
   antialiasing, pixel ratio 1**; every other scale 30 fps, antialiasing,
   the screen's pixel ratio up to 2. Pressing a scale preset makes them
   follow the preset again.
3. Create the store and the `ApiClient`; in mock mode
   `import('./mock/mock_backend.js')` dynamically - the mock is never loaded
   in real mode - and run B's `mock_fixtures.js`.
4. Build `ctx` (section 3.2), render `App`, `api.connect()`.
5. `api.connect()` asks `GET /api/session` **before every connection
   attempt** (the first one and every reconnect - a browser cannot see why a
   WebSocket upgrade failed): `login_required` → status `login_required`,
   the shell shows the login form (A) and the client stops retrying; after a
   successful `POST /api/login` the shell calls `api.reconnect()`.
6. Wire frames: `state` → `store.set({state})`; `event` →
   `store.pushEvent`; `hello` → `store.set({hello})` + `conn` + `log.history`
   into `store.events`; on `state.program.rev` ≠ cached → `program.get`; on
   `state.points_rev` ≠ cached → `points.list`; on `state.path_rev` ≠ cached
   → `path.get` → `viewer.setPlannedPath`; on reconnect refetch all three.
   The shell alone feeds the viewer's live robot, ghost and limit colours
   (3.4). **The planned path is drawn only while the motion it belongs to is
   under way** - `job.active`, `program.running` (also paused) or a
   Cartesian jog, and only the plan of the current `path_rev`; after a STOP,
   at the end of the motion and while the core is away it is cleared (the
   `path` cache itself is emptied when the connection is lost) - an old plan
   must not look like a current one.
   **Stale** (`api.on('stale')` → `store.conn.stale`, section 4): when the
   state frames are overdue the shell greys the robot (`setLive(false)`) and
   every control except STOP is disabled through `canSend` (5.2).
7. Check `hello.api`: another MAJOR than `API_MAJOR` → status
   `version_mismatch`, a full-width notice, no commands except `stop` /
   `jog.stop`. Check `hello.ui`: when a `hello` after a reconnect carries
   another build id than the first one, the files under `web/` changed -
   show "The UI was updated - reload the page".

**Login, logout, change of role** (A): the user / role badge in the status
bar opens Login, Logout and Change password (`account.set_password`) - also
on the panel, where the unauthenticated `local` operator must be able to log
in as an engineer to edit programs. Identity is fixed per WebSocket
(API.md 2), so after `POST /api/login` or `POST /api/logout` the shell calls
`api.reconnect()`. That drops the control token (it must be taken again) and
would stop a jog: while `jog.active` of this connection, login / logout are
refused with a toast. After a close with code 1008 (`api.closeReason`:
`session_expired`, `logged_out`, `account_changed`, `kicked` ...) the
normal reconnect - with its `/api/session` question - decides whether the
login form appears.

**On the panel the minimum role is `server.local_role`** (API.md 2): the
badge of a client on the core's own machine shows `local` with that role
whenever nobody is logged in, and logging OUT of an account with a lower
role gives the rights of `local_role` back. Where operators must log in on
the panel the core runs with `local_role: "viewer"`. A login may take up to
about 4 s longer than usual (1 s on the panel) after wrong passwords from
the same network - the form simply waits for the answer.

**Final integration round (2026-11-20), small additions:**
* Connection page: `servo_max_dps` is limited to 1..100 (as the core) and is
  shown / re-entered with up to 6 decimals without trailing zeros
  (`NumberField` prop `trim`): the core keeps the value exactly as sent,
  a re-entered 33.333333 is no longer rounded to 33.333.
* Jog page, Go to pose with "Straight line": the confirmation names the
  tool-speed limit (`hello.limits.cart_speed_mms[1]`), and the status line
  shows the speed the line runs at (`job.text` of the core, or
  `job.tip_speed_mms`) and keeps it beside the result ("done · tool speed up
  to 250 mm/s") until the next job starts.
* Mock: `job.tip_speed_mms` in the state frame; `move.pose` with `linear`
  answers `{linear, tip_speed_max_mms}`; `settings.set` takes
  `servo_max_dps` 1..100.
* `scripts/robot_mitsu_ui` tries `https://` FIRST for an `http://` URL and
  falls back to `http://` only when https does not answer; `--tls` (or an
  `https://` URL) never falls back (SEC-5).

`window.rmc = { api, store, ctx, selectors, lib }` stays for debugging and
for `scripts/check_web_browser.py`.

## 3. Interfaces between A and B

### 3.1 Page module (B exports, A consumes)

Each page is one ES module with a default export:

```js
export default {
  id: 'jog',                  // unique, /^[a-z][a-z0-9_]*$/ ; also the tab id and the CSS prefix pg-jog-
  title: 'page.jog.title',    // strings key of the tab label
  order: 20,                  // tabs are sorted by this (ascending)
  minRole: 'viewer',          // 'viewer' | 'operator' | 'engineer' : the tab is hidden below this role
  dock: 'panel',              // 'panel'   = a tab of the right-hand panel
                              // 'program' = the program page: left column in the three-column
                              //             layout (>= 1600 px), an ordinary tab otherwise
  monitor: false,             // true = also offered in the < 600 px monitor-only layout (read-only pages)
  component: JogPage,         // Preact function component, called as <JogPage ctx=${ctx} />
};
```

`js/pages/index.js` exports `pages` (array of these). Exactly one page has
`dock: 'program'`.

A page component

* is mounted while its tab is visible and unmounted when it is not - keep
  nothing but view state in it; everything else is in the store or the core;
* gets its data with `ctx.useStore(selector)` and sends commands with
  `ctx.cmd(...)` / `ctx.api.command(...)`;
* must render usefully in every core state and role: controls that the
  current role / control-token / core state does not allow are shown
  **disabled** (never hidden, so the layout does not jump) - use
  `canSend(s, '<command>')` and the other selectors of section 5.2. Jog
  buttons use `canJog`, **not** `canMove`: the state is `JOG` while the
  button is held, and the button must not be disabled by its own jog;
* fills the box it is given (`height: 100%`), never causes page-level
  scrolling; long content scrolls inside a `.ui-scroll` element;
* must work at every width ≥ 320 px of its box (the one-column layout).

Since 2026-11-21 there are also `teach` and `run` (integrator; section 6, teach-pendant layout).
Pages B delivers (ids, in tab order): `monitor` (joints with limit zones,
TCP pose, flags; `monitor: true`), `jog` (joint jog, Cartesian jog World /
Tool with tap steps and hold and its mm/s speed, go-to-pose, bend),
`program` (`dock: 'program'`: file open / save / delete, step table with
add / edit / delete / reorder / duplicate / record, **run-to-step**, loop
on / off / count, current-step highlight - **Run, Pause and Resume are NOT
on this page: they exist once, in the action bar (A)**; a page that needs
one calls `ctx.actions`), `points` (teach / update / rename / delete / go to,
die-centre calibration), `vars`, `io` (X0-15, Y0-15 with confirm),
`registers` (live table, Last_Reject), `log` (message log, motion log
start / stop / download), `connection` (IP / port / unit, connect /
disconnect, auto-connect, settings), `users` (engineer). The status bar,
the action bar and the login / device-scale screens belong to A.

**A Cartesian tap is not left alone** (binding, `pages/jog.js`): a tap is one
step - no button is held and no keepalive is sent, and 50 mm at 1 mm/s runs
for 50 s. The page remembers the session of the step it started (from the
`jog.cart.start` reply, until a state frame shows that it ended) and sends
`jog.stop {session}` when the page is hidden (`visibilitychange`), the
window loses the focus (`blur`), on `pagehide`, and when the Cartesian view
is unmounted (another tab, another jog mode) - also when one of those
happens while the start is still unanswered (the stop follows as soon as
the session is known). A browser keeps the WebSocket of a hidden tab open,
so the core's own stop for a closed connection does not cover this.

### 3.2 The context object `ctx` (A builds, B uses)

| Member | Type | Purpose |
|---|---|---|
| `ctx.api` | `ApiClient` (section 4) | raw access; `api.command(cmd, args, opts)` rejects with `ApiError` |
| `ctx.cmd(cmd, args?, opts?)` | `Promise<data \| null>` | command with the standard error handling: on failure a toast with `error.text` (unless `opts.silent`) and `null`. Use this for buttons. |
| `ctx.store` | store (section 5) | `get()`, `subscribe(fn)`, `setIn('ui', patch)` |
| `ctx.useStore(selector, isEqual?)` | hook | re-renders the component only when the selected value changes (shallow compare). Select the smallest thing you need - the state frame arrives 20 times a second. |
| `ctx.t(key, params?)` | string | strings table |
| `ctx.toast` | `{info, warn, error}(text, ms?)` | non-blocking messages. Shown at the top of the 3D column under its view buttons (monitor-only layout: top of the main area) - never over the tabbed panel and its jog edge; at most two at a time; a toast lets every tap through, only its close button (9 mm) is a tap target |
| `ctx.dialog.confirm(opts)` | `Promise<boolean>` | `{title, text, okLabel?, cancelLabel?, danger?, focus?}`; in-page, never covers the action bar; starts with the focus on Cancel (a stray Enter confirms nothing) unless `focus: 'ok'` |
| `ctx.dialog.open(Component, props?)` | `Promise<any>` | show a component as an in-page dialog (step editor, file picker); it receives `props` + `close(result)` |
| `ctx.keypad.number(opts)` | `Promise<number \| null>` | on-screen numeric keypad: `{title, value, min, max, decimals, unit, step?}`; `null` = cancelled |
| `ctx.keyboard.text(opts)` | `Promise<string \| null>` | on-screen text keyboard: `{title, value, maxLength?, password?}` |
| `ctx.actions` | `{run(), pause(), resume(), stop()}` | THE one implementation of these four (A, `js/shell/actions.js`); each returns a Promise that never rejects. `run()` runs the open program as it is (saved or not, no confirmation). `stop()` is the STOP of section 6. |
| `ctx.ui` | object | the widget primitives (3.3) |
| `ctx.viewer.current` | `ViewerHandle \| null` | the 3D view (3.4); `null` while it is not up - always check |

### 3.3 Widget primitives `js/ui/index.js` (A implements, B uses)

All are Preact function components; all sizes come from the tokens.

| Component | Props | Notes |
|---|---|---|
| `Button` | `label, onClick, disabled, kind ('' \| 'primary' \| 'danger' \| 'jog' \| 'stop'), title` | ≥ 9 mm |
| `HoldButton` | `label, onStart(): Promise<session \| falsy>, onStop(session), disabled, kind, title` | hold-to-run, ≥ 12 mm. Implements the WHOLE deadman of ARCHITECTURE 5 layer 1 so that pages cannot get it wrong - see "Hold buttons" below. |
| `TapHoldButton` | `label, onTap(), onHoldStart(): Promise<session \| falsy>, onHoldStop(session), holdMs (default hello.limits.cart_hold_ms = 280), disabled, title` | Cartesian jog: a genuine release before `holdMs` → `onTap()` (nothing was started); still held → hold behaviour exactly as `HoldButton`. A press that ends before `holdMs` for any other reason (blur, hidden page) is neither. |
| `NumberField` | `value, onChange(number), min, max, decimals, unit, label, disabled, step` | shows the value; a tap opens `keypad.number`; a physical keyboard may type |
| `TextField` | `value, onChange(string), label, maxLength, disabled, password?` | a tap opens `keyboard.text` |
| `Select` | `value, options [{value, label}], onChange, label, disabled` | in-page list, ≥ 9 mm rows |
| `Toggle` | `value, onChange(bool), label, disabled` | |
| `Tabs` | `tabs [{id, label}], value, onChange` | |
| `Table` | `columns [{key, label, width?, align?, render?}], rows, rowKey, selected (keys), onSelect(keys), onActivate(row), rowClass?(row), activeKey?` | scrolls inside its own frame; row height ≥ 9 mm when rows are tap targets. `activeKey` = the key of the "current" row (the program step in flight): it is styled as current and kept scrolled into view. |
| `Led` | `on, label, kind ('' \| 'out' \| 'warn' \| 'error')` | X / Y / flag lights |
| `Section` | `title, children, actions?` | titled group |
| `Row` / `Col` | `gap?, wrap?, children` | flex helpers that wrap instead of shrinking controls |
| `Badge` | `text, kind` | |
| `Value` | `label, value, unit, zone? (0 \| 1 \| 2)` | read-out with limit-zone colouring |
| `ViewSlot` | `className?` | (additive, 2026-11-21) the box the shell lays the 3D view over; give it a size. The newest mounted slot wins; none = no 3D view. |

**Hold buttons** (binding; implemented once, in `js/ui/index.js`):

* `onStart()` starts the jog and resolves with the **session id** of the
  `jog.*.start` reply (a number > 0), or with something falsy when the start
  failed. Typical page code:
  `onStart=${() => ctx.cmd('jog.joint.start', {...}).then((d) => d && d.session)}`
  and `onStop=${(session) => ctx.cmd('jog.stop', { session }, { silent: true })}`.
* While held, the button itself sends `jog.keepalive {session}` every
  100 ms. A reply `active: false`, an error, or **no reply within 250 ms**
  ends the hold.
* `onStop(session)` is called **exactly once for every `onStart` that
  returned a session** - also when the button was released while the start
  was still on its way (the stop then follows as soon as the session id
  arrives). It is never called for a start that failed.
* The hold ends on: `pointerup` / `pointercancel` of the pressing pointer
  (heard on `window` as well as on the element, so the release arrives
  whatever happens to the button), `lostpointercapture`, the pointer
  **leaving the button** - more than 4 mm (`LEAVE_SLOP_MM`) outside its box
  (the pointer is captured, so this is measured on `pointermove`; a
  `pointerleave` that arrives all the same ends it too; decided by the
  integrator 2026-11-19, OPEN_ISSUES WA1: a finger sliding off a jog button
  stops the jog), `pagehide`, window `blur`, `visibilitychange` (hidden),
  unmount, and the keepalive failures above. A move within the 4 mm, or a
  second finger on the same button, ends nothing.
* The button **never sets the native `disabled` attribute** (a natively
  disabled control may not deliver `pointerup`): it shows `aria-disabled`
  and a class, and ignores a press while disabled. `disabled` is looked at
  ONLY at the press: a change during a hold - the page disabling the button
  because the state became `JOG` - ends nothing.
* `contextmenu` (the long-press menu of a touch screen, after about half a
  second), `selectstart` and `dragstart` are suppressed with
  `preventDefault()` and are **not** a release. `.ui-btn--jog` has
  `touch-action: none`, `-webkit-touch-callout: none` and `user-select:
  none`, so a drifting finger does not become a pan (`pointercancel`).
* One hold at a time in the whole page: a second pointer on any hold button
  is ignored while one is held or starting.
* Keyboard: `Space` on the focused button - `keydown` (not a repeat)
  presses, and `keyup` on `window`, `focusout` of the button, any other
  `keydown`, window `blur` or a hidden page release. `Enter` does nothing
  (it confirms dialogs).
* There is deliberately no maximum hold time: a slow jog over a long travel
  is legitimate, and layer 2 (the core's 300 ms deadman) and layer 3 (the
  PLC watchdog) cover a browser that stops delivering events.

### 3.4 `ViewerHandle` (A implements; the shell feeds it; pages may use it)

```
setLive(bool)                     SHELL ONLY  false = no actual positions (joints.valid): robot greyed out
setJoints(deg[6])                 SHELL ONLY  live robot                (every state frame)
setGhost(deg[6] | null)           SHELL ONLY  ghost robot where the motion in flight ENDS (joints.goal_deg)
setPreview(deg[6] | null)         PAGES       preview of a point / step, in a third colour; the shell never
                                              touches it; a page clears it (null) when it unmounts
setPlannedPath(jointsDeg[][])     SHELL ONLY  tip path of the planned block, FK done by the viewer
                                              (path.get, fetched when state.path_rev changes); drawn DASHED in
                                              --c-path, a colour no other mark of the view has. The shell shows
                                              it only while its motion is under way (section 2 step 6)
clearPath()
setTrailEnabled(bool), clearTrail()   actual tip trail
setPoints([{name, pos_mm, kind}])     taught points          (shell: store.points)
highlightPoint(name | null)
setLimitZones(zone[6])            limit colouring of links   (shell: joints.zone)
setAxes({world: bool, tool: bool})
fk(deg[6]) -> {pos_mm, rpy_deg} | null   forward kinematics on the loaded model (null until loaded)
resize(), dispose()
additive, shell only: setModel(hello.robot), setView('iso'|'front'|'side'|'top'), refreshTheme(), stats(),
setQuality({maxFps, pixelRatio})  device settings that need no new WebGL context
```

`createViewer(container, { hello, quality, topInset })`: `quality` =
`{maxFps, antialias, pixelRatio}` from the device settings (section 2 step
2; antialiasing belongs to the WebGL context, so the shell creates the view
anew when that setting changes); `topInset()` = the height the shell's view
buttons cover at the top of the view. The camera presets fit the robot into
the area **below** those buttons, and no point label is placed under them.
**Point labels never lie on one another**: they are placed greedily (the
highlighted point first, then nearest first) above, below, right or left of
their point; a label that fits nowhere is not shown; the highlighted point's
label always is.

The viewer loads the model with the vendored URDFLoader:
`loader.packages = hello.robot.packages; loader.load(hello.robot.urdf_url, ...)`
(API.md section 7). The URDF is Z-up, metres. If the model cannot be loaded
(plain static server without `/robot/*`), the viewer shows a grid, the
world axes and a "robot model not available" note, and every method keeps
working (`fk` returns `null`). WebGL not available → the same note; the rest
of the UI must keep working. The render loop stops while the page is hidden.

## 4. API client `js/api.js` (A)

```js
const api = new ApiClient({ transportFactory, http });
api.connect();                      // open and keep open: reconnect back-off 0.5, 1, 2, 5 s
api.reconnect();                    // drop the socket and open a new one NOW (after login / logout)
api.close();
api.status                          // 'connecting' | 'open' | 'closed' | 'login_required' | 'version_mismatch'
api.closeReason                     // close-reason string of the last 1008 close, '' otherwise
api.hello                           // data of the last `hello`, or null
api.command(cmd, args = {}, { timeoutMs = 5000 } = {})   // -> Promise<data>
api.stop()                          // -> Promise<{stop_sent, text}>   THE stop (section 6)
api.on('state' | 'event' | 'status' | 'hello' | 'stale', fn)   // -> unsubscribe()
api.stale                           // true while the socket is open but the state frames are overdue
api.staleAgeMs()                    // ms since the last state frame while stale, else 0
api.http.get(path), api.http.post(path, body)            // REST (session / login / logout / stop), JSON in and out
```

* `command` resolves with the reply's `data` object, or rejects with
  `ApiError { code, text, cmd }`. Besides the server codes (API.md 6) the
  client itself produces `code: 'disconnected'` (no open connection, or it
  closed before the reply), `code: 'timeout'` (no reply in `timeoutMs`),
  `code: 'version_mismatch'` and `code: 'stale'` (below). Replies are matched by `id`, never by their
  order (the reply of `stop` / `jog.stop` may overtake, API.md 3.2).
* Before every connection attempt the client asks `GET /api/session`
  (section 2 step 5).
* After every (re)open the client sends `hello` itself and emits `'hello'`.
* Commands are NOT queued while disconnected and never re-sent after a
  reconnect - a motion command must not fire late. (The core also refuses a
  motion command that waited more than 500 ms on its side.)
* **Stale**: the core sends 20 state frames a second. When none arrived
  for `STALE_STATE_MS` = 600 ms while the socket is open and the page is
  visible (a frozen core, a stalled network - the socket itself is given up
  only after about 4 s), `api.stale` becomes true (`'stale'` event; the
  shell copies it to `store.conn.stale`) and `command()` **refuses every
  command except `stop`, `jog.stop` and `jog.keepalive`** (and the client's
  own `hello`) with `code: 'stale'` - nothing is written into a socket the
  core is not reading, so nothing can run late when it reads again. The
  staleness is measured at the moment of the call, not taken from a flag.
  The next state frame ends it at once.
* `reset` may take 1 s to answer: call it with `timeoutMs: 3000`.
* `api.stop()` sends the WebSocket command `stop` when the socket is open
  and **always also** `POST /api/stop` when the socket is not open or the
  reply is not there within 300 ms. It rejects only when neither way got an
  answer.
* `transportFactory()` returns a WebSocket-like object (`send(text)`,
  `close()`, `readyState`, `onopen`, `onmessage({data})`,
  `onclose({code, reason})`, `onerror`): `new WebSocket(ws[s]://<host>/ws)`
  by default, the mock's transport in mock mode. `http` likewise (`fetch`
  by default).

## 5. State store `js/store.js` (A)

### 5.1 Shape (`store.get()`)

```js
{
  conn:   { status, mock, connId, user, role, loopback, session, error,     // from api status + hello.you
            stale },                 // true while the state frames are overdue (api.stale): what is shown is old
  hello:  { ... } | null,            // API.md `hello` data
  state:  { ... } | null,            // the last `state` frame, EXACTLY as received (API.md 4.1)
  events: [ ... ],                   // the last 500 `event` frames, oldest first (seeded by log.history)
  program:{ name, rev, dirty, steps: [...], warnings: [...] } | null,   // cache of program.get, kept current by the shell
  points: { rev, points: [...] },                      // cache of points.list, kept current by the shell
  path:   { rev, label, joints_deg, times_s },         // cache of path.get, kept current by the shell
  ui: {                              // device / view state; never sent to the core
    mm, layout,                      // layout: 'three' | 'two' | 'one' | 'monitor'
    tab,                             // id of the visible page
    speedPct,                        // THE speed of the action bar, 1..100 %: joint jog, go-to, go-to-point.
                                     // Pages read it; only the action bar sets it. NOT the speed of a
                                     // recorded step: that is ui.program_rec_speed (program page, default 50 %)
    jogSide,                         // 'right' | 'left': the screen edge of the jog buttons (device setting)
    cartSpeedMms, cartStepMm, cartStepDeg, cartFrame,   // Cartesian jog settings (set on the jog page)
    stopFailed,                      // true after a STOP that reached nobody (section 6)
    selectedRows,                    // selected step indices of the program table
    vars_sel,                        // Vars page: the selected variable 0..15 (default 0)
    ...                              // pages may add keys prefixed with their page id: ui.jog_xyz
  },
}
```

**Variable metadata** (names / kinds / targets / show-on-Run of D0-D15,
API.md 5.9) is NOT a store cache: a page that shows it uses
`js/pages/lib/vars_meta.js` - `useVarsMeta(ctx)` → `{rev, meta: [16]}` or
`null`, fetched with `vars.meta.list` on mount, whenever
`state.vars_meta_rev` changes and after every reconnect (`hello`), silent on
failure; `metaOf(meta, i)` → a complete object (defaults when unknown);
`runVarIndex(meta)` → the show-on-Run variable or -1. The Vars page and the
Run page both use it; keep those names and shapes.

The store is immutable-by-convention: `set` / `setIn` replace objects, so
`===` comparison detects changes. `state` is replaced as a whole 20 times a
second; nested objects are new each time - select primitives or use the
shallow compare of `useStore`.

### 5.2 Selectors (exported by `store.js`, used by A and B)

All exist and work in the skeleton; the signatures are frozen. Each takes
the store value `s`.

| Selector | Result |
|---|---|
| `coreState(s)` | the core state name (`'DISCONNECTED'` before the first frame) |
| `roleAtLeast(s, role)` | bool |
| `hasControl(s)` | this connection holds the control token |
| `canSend(s, cmd)` | **the rule**: would command `cmd` pass the role / control-token / core-state checks of API.md section 5 right now (from `js/command_table.js`)? False while not connected, and - for every command except `stop`, `jog.stop`, `jog.keepalive` - while `conn.stale`. A control is enabled exactly when `canSend` of its command is true (plus the page's own argument checks). |
| `canMove(s)` | operator + control + state `IDLE` (= `canSend(s, 'move.joints')`) |
| `canJog(s)` | `canMove`, or this connection's own jog is running (state `JOG` with the control token); false while `conn.stale`. **Jog buttons use this.** |
| `isStale(s)` | `conn.stale`: the socket is open but the state frames are overdue (additive) |
| `canEdit(s)` | engineer + control + a no-motion state |
| `isLinked(s)` `isFault(s)` `isRunning(s)` `isNoMotion(s)` | bool |
| `jointsDeg(s)` | number[6], or `null` when there are no actual positions (`joints.valid` false) |
| `tcp(s)` `flags(s)` | the `tcp` / `plc.flags` object of the frame, `null` before the first one |
| `isSim(s)` | `core.sim` (verified by the core), `null` before the first frame |

## 6. Sizing and layout (ARCHITECTURE 8)

**Teach-pendant layout (2026-11-21, the user's choice of design 4 - supersedes the
column layout described further down where they differ):**

* **Status bar** (top): as before, plus the **quick buttons** Pause / Resume (only
  while a program runs), Servo on / off, Reset (enabled in FAULT) and the control
  take / release / take-over button with the holder's name. Of the flags only PLC
  is always shown; E-stop, stopping, watchdog and pause latch appear when they are on.
* **Navigation bar** (bottom, `shell/actionbar.js`): the eight keys **F1 TEACH, F2
  RUN, F3 POINTS, F4 I/O, F5 VARS, F6 LOG, F7 MONITOR, F8 SETTINGS** (also the
  keyboard keys F1-F8) and **STOP at the right end** (unchanged: pointerdown, never
  disabled, never covered). The active key is amber (`--c-nav-on`) with dark text.
  In the one-column layout the keys take two rows of four, STOP spans both. In
  the monitor-only layout the bar is the holder's name and STOP, as before.
* **Navigation groups** (`NAV` in `shell/actionbar.js`): TEACH = `teach`, `jog`,
  `program`; RUN = `run`; MONITOR = `monitor`, `registers`; SETTINGS =
  `connection`, `users`; the others one page each. A group with several pages the
  role may see shows a row of compact sub-tabs above the page (`.shell-tabs`).
  The device settings stay behind the gear of the status bar.
* **One full-width panel**: there is no fixed 3D column any more. A page puts a
  **`ViewSlot`** (`ctx.ui.ViewSlot`, 3.3) where it wants the 3D view and the shell
  lays the ONE viewer (one WebGL context) over that box, following it when it
  moves or resizes; with no slot on the visible page the view is hidden.
  TEACH: "3D: off / split / full" below or instead of the step table; RUN and
  POINTS: a 3D button; MONITOR: beside the read-outs.
* **Run** is on the RUN page; **Pause / Resume** on the RUN page and in the status
  bar on every page - all through `ctx.actions`, still the ONE implementation.
  The manual speed `ui.speedPct` (joint jog, go-to) is set on TEACH and on the jog
  page (`SpeedControl` of `pages/jog.js`), no longer in the bottom bar.
* **Toasts**: top of the main area on the side AWAY from the jog edge (left for
  `jogSide: right`), at most two, transparent to taps except their close button.
* **TEACH** (`pages/teach.js`): `[program: file row, step table and/or 3D | tools 40 mm
  | read-out 15 + J- 19 + J+ 19 mm]` - the hold buttons at the screen edge with the
  same rule as the jog page (outer column <= 5 mm, inner <= 25 mm; `jogSide: left`
  mirrors the row). JOINT / XYZ / TOOL over the pad; TEACH (= Rec L), Teach J
  (= Rec J), Add, Edit, Dup, Up, Down, Go to step (= run-to-step, asks first),
  Delete, record speed. The page renders from `useProgramEditor` (program.js) and
  `JointPad` / `CartPad` / `useCartJog` (jog.js), so an edit or a jog behaves exactly
  as on those pages. `scripts/check_web_browser.py` measures its pads too.
* **RUN** (`pages/run.js`): the open program read-only with the step in flight, the
  production counter (the variable with `show_on_run`, `vars.meta.list`), what the
  run is doing, loop on / count, Run / Pause / Resume and "Run selected step".

Tokens (`css/tokens.css`; never write a raw px / rem size):

| Token | Value | Use |
|---|---|---|
| `--mm` | px per mm of the device (default 3.78, panel 5.9) | the base of everything |
| `--btn-min` | 9 mm | minimum width AND height of a normal button / tap target |
| `--jog-btn-min` | 12 mm | hold-to-jog buttons |
| `--stop-min` | 15 mm | STOP height (width ≥ 2 ×) |
| `--gap` | 1.5 mm | minimum gap between tap targets |
| `--font-body` | 2.7 mm | body text |
| `--font-small` | 2.2 mm | secondary text - nothing smaller anywhere |
| `--font-large`, `--font-huge` | 3.6 mm, 5 mm | read-outs, STOP |
| `--statusbar-h`, `--actionbar-h` | 9 mm; STOP + 2 gaps = 18 mm (one row), 2 buttons + 3 gaps = 22.5 mm in the one-column layout (two rows) | the two fixed bars |
| `--c-*` | colours | dark theme default; `:root[data-theme="light"]` overrides |

Layout (A, `css/shell.css` + `js/shell/`), by the width of the window in
CSS px:

| Width | Layout | `ui.layout` |
|---|---|---|
| ≥ 1600 | three columns: program page \| 3D \| tabbed panel | `three` |
| 1000 - 1599 | two columns: 3D \| tabbed panel (program is a tab) - the 1280×800 panel | `two` |
| 600 - 999 | one column: 3D on top (≈ 40 % height), tabs below | `one` |
| < 600 | monitor-only: status, joints, STOP; only pages with `monitor: true`; no motion controls | `monitor` |

**Size budget of the binding case, 1280×800 at 5.9 px/mm = 217 × 135.6 mm**
(the layout must fit it without shrinking a control and without scrolling
the page; A keeps this table true):

| Part | Budget |
|---|---|
| status bar | 9 mm |
| action bar, ONE row | 18 mm (STOP 15 mm + 2 gaps of 1.5 mm) |
| main area | 135.6 − 9 − 18 = 108.6 mm high, minus its own padding (2 × 1.5) = **105.6 mm** |
| columns | 3D : tabbed panel = **40 : 60** → 3D ≈ 84 mm, panel ≈ 127 mm wide |
| tab bar | the ten tabs of an engineer do not fit one row of 124.5 mm (≈ 130 mm with text labels and the full 1.5 mm gap between tap targets): the bar **wraps to at most TWO rows** of 9 mm (9 + 1.5 + 9 = 19.5 mm). The nine tabs of an operator fit one row. It never scrolls sideways - a tab off-screen on a touch panel is a hidden feature. Labels stay ≤ 10 characters. |
| page box | 105.6 − 19.5 − gaps (3 × 1.5) ≈ **81.6 mm high**, ≈ 124 mm wide |
| jog page | six rows of 12 mm buttons + five gaps = 79.5 mm → the pad takes the height. **The hold buttons stand at the screen edge**: `[mode / speed / step controls │ read-out 15+ mm │ − 19 mm │ + 19 mm]` - with the 3 mm of padding around the panel the outer (+) column ends 3 mm from the screen edge and the inner (−) column 23.5 mm (binding: ≤ 5 mm and ≤ 25 mm at all four sizes; hold buttons ≥ 12 mm) |
| action bar content, one row | control + holder (≈ 40) + Run / Pause / Resume (3 × 15) + speed (≈ 28) + STOP (≥ 30) + gaps ≈ 155 mm ≤ 217 mm |

**Jog side** (user feedback: jog buttons in the middle of the screen are
hard to press). The hold-to-jog buttons - joint `J− / J+` and the Cartesian
`− / +` pad - stand at the outer edge of the tabbed panel, which is the
screen edge in every layout; read-outs, the Joint / Cart / Go to / Bend
selector, speed, steps and hints are toward the middle. The device setting
`jogSide` (`right` default | `left`; `data-jogside` on `.app-root`,
`store.ui.jogSide`) mirrors it for the other hand: with `left` the tabbed
panel is the LEFT column (3D view, and in the three-column layout the
program page, to its right) and the pad stands at the left screen edge as
`[− │ + │ read-out │ controls]` - `−` stays left of `+` on both sides, so
a direction never changes its place relative to its partner. In the
one-column layout the panel (below the 3D view) keeps at least 104 mm of
height, so that the pad needs no scroll bar there (a scroll bar would push
it off the edge). `scripts/check_web_browser.py` measures the edge
distances at every size (and with `--selftest` also for `left`).

At **800×1280** (135.6 mm wide, layout `one`) that content does not fit one
row: there the action bar has **two rows** (`--actionbar-h` = 2 × 9 + 3 × 1.5
= 22.5 mm) with STOP spanning both at the right end (19.5 mm high). In the
`monitor` layout (< 600 px) the action bar holds only the holder's name and
STOP. `css/shell.css` / `css/tokens.css` of the skeleton already implement
these three cases.

Binding rules:

* The status bar (top) and the action bar (bottom, **STOP at the right
  end**) are always visible. Nothing ever covers STOP: dialogs, the keypad,
  the keyboard, toasts and drawers are rendered inside the main area
  between the two bars.
* **STOP** fires on `pointerdown` (not on click), is never disabled and
  works for every role, with or without the control token, in every state,
  also while a dialog is open. It calls `ctx.actions.stop()` → `api.stop()`:
  the WebSocket command when the socket is open, **and `POST /api/stop`
  whenever the socket is not open or the reply is not there within
  300 ms** (a reconnecting panel, or one that got no WebSocket slot, can
  still stop). When neither way got an answer, a full-width banner **"STOP
  NOT SENT - use the E-stop"** stays above the action bar until a later STOP
  succeeds (`ui.stopFailed`).
* No page-level scrolling (`html, body { overflow: hidden }`); long tables
  scroll in their own frame.
* Controls never shrink below their minimum when the window shrinks; rows
  wrap and panels scroll instead.
* The action bar holds (left to right): control take / release with the
  holder's name, **Run / Pause / Resume** (the ONLY place they exist; the
  program page has run-to-step and loop), the **speed** control =
  `ui.speedPct` (1..100 %, used by joint jog, go-to and go-to-point; the
  Cartesian mm/s speed is on the jog page; the speed stamped onto a recorded
  or added step is the program page's own **record speed**,
  `ui.program_rec_speed`, default 50 %, shown beside Rec J / Rec L), …, STOP.
  **Run** is enabled only when the open program has at least one step. Servo and Reset (enabled
  only in FAULT) are there too when the row has room, else in the status
  bar. Pages do not add to it; they call `ctx.actions`.
* The status bar shows: SIM / REAL from `core.sim` (large, coloured, cannot
  be missed - and MOCK in mock mode), core state, fault text, PLC link,
  flags (servo, E-stop, stopping, watchdog, pause), the controller's name,
  the user / role badge (which opens Login / Logout / Change password, see
  section 2), the connection state to the core, and a permanent warning when
  `hello.insecure`. `core.notice` (`{id, text}`) is shown as a banner with a
  Dismiss button that sends `notice.dismiss {id}` (operators; it then
  disappears for every client).
* Verified at 1280×800 (mm 5.9), 1920×1080, 2560×1440 and 800×1280:
  `scripts/check_web_browser.py` sets the **viewport** (not the outer
  window) to each size and checks the STOP button (≥ 15 mm, inside the
  viewport), page-level scrolling, clipped or scrolled-away tabs, the
  distance of the jog buttons from the screen edge and console errors.
* **Stale**: while `conn.stale` (state frames overdue, section 4) the status
  bar says "No data from the core for N s", the 3D robot is greyed out and
  every control that sends a command is disabled - STOP is not; local
  controls (tabs, view buttons, device settings, the speed value) stay.
* **Contrast** (WCAG AA, 4.5 : 1 for body text): a colour that carries white
  text is a dark fill (`--c-accent`, `--c-ok-fill`, `--c-error-fill`,
  `--c-sim`, `--c-real`); the same hue used as TEXT on a surface is a
  lighter token (`--c-accent-fg`, `--c-ok`, `--c-error`).

## 7. Mock backend `js/mock/` (A)

Purpose: B (and A) develop against a simulated core in the browser:
`python3 -m http.server` in `web/`, or better `scripts/robot_mitsu_webdev`
(which also serves `/robot/urdf` and `/robot/meshes/*`, so the 3D view has
its model), then open `http://127.0.0.1:8099/?mock=1`.

Contract:

* `mock_backend.js` exports `createMockTransport()` (WebSocket-like, see 4),
  `mockHttp` (`get` / `post` for `/api/version`, `/api/session`,
  `/api/login`, `/api/logout`, `/api/stop`), `mockControl` (developer hooks,
  also at `window.rmcMock`) and `loadFixtures()`.
* It speaks **exactly API.md**: the same command names and args (unknown
  keys → `bad_args`), the same checks in the same order (role, control
  token, core state - taken from `js/command_table.js`, the same data the
  selectors use), the same reply data, the same error codes, `state` frames
  at 20 Hz with the full fixed shape, and the `event` frames with their
  `data`. A page must not be able to tell the mock from the core, except by
  `conn.mock` / `hello.core == "mock"`.
* **In the skeleton already** (so that B is not blocked): the checks for
  every command; working `hello`, `ping`, `control.take` / `release`,
  `stop`, `program.get`, `programs.list`, `programs.read`, `points.list`,
  `settings.get`, `path.get`, `calib.get`, `log.history`, `notice.dismiss`,
  `program.set_loop`, `vars.set`, `vars.reset`, `jog.keepalive`, `jog.stop`;
  seed data (three global points, one of kind `die`; non-zero variables; two
  stored programs, one open, with ten steps of nine types). Every other
  command answers `not_implemented` until A implements it.
* **B's fixtures**: `js/pages/lib/mock_fixtures.js` (owned by B) exports
  `default function (mock) {}`; the mock runs it once at start. With
  `mock.register(cmd, (args, client) => data)` B stubs the commands of the
  page under work (the API checks still run first; throw
  `mock.error(code, text)` for a refusal), and with
  `mock.patchState((world) => { ... })` puts the simulated core into any
  state. A handler registered by B replaces the mock's own for that command,
  so B's pages keep working while A's mock grows.
* A's full mock simulates: the nine core states incl. FAULT and `reset`; the
  control token; a robot whose joints move in real time (joint jog with
  deadman 300 ms and session ids, go-to, a program run with all 13 step
  types incl. CALL into its own stored programs, pause / resume, loop);
  Cartesian jog and MOVEL through numeric IK on `ctx.viewer.current.fk`
  (when the viewer has no model: `planner_unavailable`); points, variables,
  outputs, inputs; a programs "directory" (in memory, lost on reload); the
  register table; the motion log (fake files); users; `clients.list`.
* `mockControl` offers at least (all exist in the skeleton):

  | Hook | Effect |
  |---|---|
  | `register(cmd, handler)`, `patchState(fn)`, `error(code, text)`, `step(partial)`, `emitEvent(level, source, code, text, data)` | the fixture tools above (`step` completes a partial step object) |
  | `estop(on)`, `alarm(code)`, `watchdog(on)`, `linkLost(on)` | raise a fault cause (state → FAULT, jog stopped); `clearFault()` leaves FAULT when every cause is gone |
  | `monitorOnly(on)`, `setCoreState(name)` | ladder without the marker; force a state |
  | `setInput(index, on)` | X input |
  | `tcpValid(on)`, `moveitReady(on)` | no tool pose / MoveIt not ready |
  | `notice(text)` | a sticky notice with a new id |
  | `setRole(role)` | reconnects every client with that role (`viewer`, `operator`, `engineer`, `none` → login form) |
  | `otherClient({user, role, take, force})` | a second client; with `take` it takes the control token (`force`: engineer takeover - also during a jog of this client) |
  | `remoteEdit()` | another client edited the open program: `rev` changes, the page's next edit gets `stale_rev` |
  | `dropConnection()` | closes the WebSocket; the client reconnects (and has lost the control token) |
  | `calibQuality('ok' \| 'low' \| 'degenerate')` | puts a calibration result of that quality into the session |
  | `latencyMs(n)`, `failNext(cmd, code)` | slow replies; the next `cmd` fails with `code` |

  so that every error path of a page can be exercised.
* The mock keeps all its state in the module; nothing is written to
  `localStorage` except what the real UI writes too.

## 8. Strings

`t('page.jog.title')`, `t('jog.limit', { joint: 'J3' })` (placeholders in
braces). Shell keys live in `js/strings.js` (A), page keys in
`js/pages/strings.pages.js` (B, prefix `page.<page id>.`); `strings.js`
merges them. English only for now; a second table with the same keys adds
Thai later, so: no string concatenation that depends on English word order,
no text in CSS (`content:`), units and numbers formatted in code.
Messages that come from the core (`error.text`, `event.text`,
`program.text`, `fault.text`) are shown as they are.

## 9. Checks before handing over

```
scripts/robot_mitsu_webdev --port 8099 &
scripts/check_web.py http://127.0.0.1:8099                          # every referenced file loads, no bare / external import
scripts/check_web_browser.py --selftest "http://127.0.0.1:8099/?mock=1&mm=5.9"
        # headless Firefox at the four window sizes: boots, STOP >= 15 mm and visible, no page scroll,
        # no clipped tab, jog buttons at the screen edge (outer column <= 5 mm, inner <= 25 mm, >= 12 mm),
        # no console error; --selftest: the frozen A/B contracts (selectors, control token, dialogs, the
        # HoldButton deadman, STOP over WebSocket and over HTTP, faults), stale frames, toasts, device
        # settings, contrast, planned path, point labels, the jog pad at the LEFT edge, then the pages'
        # own tests (b1_selftest.js / b2_selftest.js)
```

plus, by hand or scripted: no console errors or warnings after exercising
every page in mock mode at the four sizes of section 6.
