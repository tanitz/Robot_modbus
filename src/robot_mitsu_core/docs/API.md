# robot_mitsu_core — network API (version 1.0)

This is the complete contract between the core and every client (the web UI,
the mock backend in `web/js/mock/`, test tools). It is binding for the
server+app implementer and for the UI implementers. The command catalogue is
also in code: `include/robot_mitsu_core/app/command_table.hpp` (a unit test
keeps the two in step - every `#### \`name\`` heading below is a command).

Contents: 1 conventions · 2 HTTP endpoints · 3 WebSocket · 4 server frames
(state, event) · 5 commands · 6 error codes · 7 robot model files ·
8 versioning.

## 1. Conventions

| Quantity | Unit / form in the API |
|---|---|
| joint angles | degrees, MODEL (URDF) frame, array of 6 in order J1..J6 |
| positions | millimetres, base frame `world`, `[x, y, z]` |
| orientation | `[rx, ry, rz]` degrees, Euler sxyz (roll about fixed X, pitch about fixed Y, yaw about fixed Z) - the old GUI convention |
| speed | `speed_pct` whole number 1..100 (% of the servo maximum), `speed_mms` mm/s (TCP), `speed_dps` deg/s |
| times | `*_ms` milliseconds, `*_s` seconds; `t` = wall clock, seconds since the Unix epoch (float) |
| indices | 0-based everywhere (`joint` 0..5, step `index`, X / Y `index` 0..15, variable `index` 0..15). The UI shows 1-based step numbers and J1..J6. |
| names | UTF-8 strings. Program names follow the rule of `program_path()` (section 5.10). |

All JSON is UTF-8. Numbers are never NaN / Infinity. Unknown keys in `args`
are an error (`bad_args`) so that a typo is noticed; unknown keys in frames
the client receives must be ignored by the client (forward compatibility).

Files keep their own units (radians, metres); the conversion happens once,
in `store/json_api.hpp`.

## 2. HTTP endpoints

**Every request is checked before it is routed** (`server/http_server.hpp`):

1. HTTP/1.1 with a `Host` header, header block ≤ 8 KiB, received within 5 s
   (else 400 / 431 / the connection is closed).
2. **Host allow-list** (the defence against DNS rebinding): the `Host` header
   must be `<host>[:port]` with the port the core listens on and a host that
   is (a) the IP address this connection was accepted on, as a literal, or
   (b) `localhost` on a loopback connection, or (c) one of the DNS names in
   the config key `server.hostnames`. Anything else is answered **421**.
   The UI is therefore opened as `http://127.0.0.1:8080/`,
   `http://<the panel's IP>:8080/` or under a configured name - never under
   an arbitrary name that merely resolves to the machine.

**Identity of a request** (also of the WebSocket upgrade), in this order: a
valid session cookie → that account; else a loopback peer → user `local`
with the configured `local_role` (default `operator`; `none` = loopback
clients must log in too); else role `none`.

* "Loopback" is decided from the **TCP peer address only** (127.0.0.0/8,
  ::1). `X-Forwarded-For`, `Forwarded` and `X-Real-IP` are never used to
  grant a role. On the contrary: a request that carries one of them, or
  `Via`, came through a proxy and is treated as **not** loopback.
* Consequence: behind a reverse proxy on the same host, an SSH `-L` forward
  or a container port map, every remote client arrives from 127.0.0.1. Such a
  set-up must run with `server.local_role: "none"`. The core logs a warning
  at start-up when it listens beyond loopback with another `local_role`.
* **On the panel the minimum role is `local_role`** (SEC-4). A loopback
  client that presents no cookie - or logs out - is `local` with
  `local_role` again, so an account with a LOWER role gives fewer rights
  than no login at all (a logged-in viewer becomes operator by logging out).
  Roles below `local_role` do not exist on the panel itself. Where operators
  must log in before they may move the robot, set `server.local_role:
  "viewer"` (or `"none"`). Loopback login failures are slowed down
  (0.25 s per failure, at most 1 s), never locked.
* **Several session cookies** (SEC-6): every `rmc_session` cookie of every
  `Cookie` header is looked at. Values that are no live session are
  ignored. More than one DISTINCT live session, or more than 8 cookies of
  that name, means that NO session is accepted (a loopback client then gets
  `local_role`, a remote client 401). A UI that gets 401 right after a
  successful login is in that state: clear the cookies of this site.

| Method + path | Access | Purpose |
|---|---|---|
| `GET /` and static files | public | the UI from `web/` (`/` → `index.html`); `/js/mock/*` is never served by the core (404) |
| `GET /api/version` | public | `{"api":"1.0","core":"0.1.0","ui":"<build id>","sim":false,"tls":false}` - `sim` is the CONFIGURED mode; `ui` changes whenever a file under `web/` changes |
| `GET /api/session` | public | who am I (below) |
| `POST /api/login` | public | log in (below) |
| `POST /api/logout` | session | log out: cookie cleared, session revoked, its WebSockets closed (1008 `logged_out`) |
| `POST /api/stop` | role ≥ viewer | STOP without a WebSocket (below) |
| `GET /ws` | role ≥ viewer | WebSocket upgrade (section 3) |
| `GET /robot/urdf` | role ≥ viewer | the URDF (`application/xml`), section 7 |
| `GET /robot/meshes/<file>` | role ≥ viewer | mesh files (`model/stl`), section 7 |
| `GET /api/motion_logs/<file>` | role ≥ viewer | download a saved motion-log CSV (`Content-Disposition: attachment`) |

Other paths → 404; other methods → 405 (also `OPTIONS`: there is no CORS and
no `Access-Control-Allow-*` header is ever sent). A protected route answers
401 (role `none`) or 403 (role too low) with the JSON error body below.

Error body of every `/api/*` and protected route:
`{"ok":false,"error":{"code":"unauthenticated","text":"login required"}}`.

Every `POST` needs `Content-Type: application/json`, a body of at most
4 KiB (413), and passes the **Origin check**: the `Origin` header must be
`http(s)://<host>[:port]` with a host and port from the Host allow-list
above (it is compared with the allow-list, **never with the request's own
`Host`**), or be listed in `server.extra_origins`. `Origin: null` is
refused. A missing `Origin` is accepted only from a loopback peer (curl).
Failure → 403.

Limits and time-outs (defaults of `server::ServerConfig`):

| Limit | Value |
|---|---|
| header block / POST body / WebSocket frame | 8 KiB / 4 KiB / 64 KiB |
| time to send the headers / the body / to finish the TLS handshake | 5 s each |
| idle keep-alive connection | closed after 15 s |
| connections in total (HTTP + WebSocket) | 64, of which 8 are reserved for loopback peers |
| connections per remote address (IPv6: per /64; loopback exempt) | 8 |
| WebSockets | 16 in total, 4 of them reserved for loopback peers; 4 per account |
| commands per WebSocket | 50 / s, burst 100 (more closes the socket, 1008 `rate_limited`) |
| pending logins | 8 (more → 429) |

Headers on every response: `X-Content-Type-Options: nosniff`,
`X-Frame-Options: DENY`, `Referrer-Policy: no-referrer`,
`Cross-Origin-Opener-Policy: same-origin`,
`Cross-Origin-Resource-Policy: same-origin`; on `.html` also a
`Content-Security-Policy` with `frame-ancestors 'none'`, `object-src
'none'`, `base-uri 'none'`, `form-action 'self'` and `connect-src 'self'`
plus the WebSocket origin of this server only. With TLS every response
(also the WebSocket 101 and the 503 of a refused upgrade) carries
`Strict-Transport-Security: max-age=31536000` - never without TLS. Note:
browsers apply it per host NAME on all ports and ignore it for IP-address
URLs; after one https visit by name that browser no longer opens plain-http
services under the same name. Caching: everything under
`web/` except `vendor/` is sent with `Cache-Control: no-cache` and an
`ETag` (so an updated UI is never mixed with cached modules); `vendor/`
with `max-age=86400`; `/api/*` with `no-store`.

### GET /api/session

```json
{"authenticated": true, "user": "eng1", "role": "engineer", "loopback": false,
 "login_required": false, "sim": false}
```

`authenticated` is true only with a valid session cookie. A loopback client
without a session gets `{"authenticated":false,"user":"local","role":"operator","loopback":true,"login_required":false}`.
`login_required` is true when the role is `none` (a remote client without a
session, or any client when `local_role` is `none`) - the UI then shows the
login form instead of opening the WebSocket. The UI asks this endpoint
before every WebSocket (re)connect attempt: a failed upgrade does not tell a
browser why it failed.

### POST /api/login

Request: `{"user":"eng1","password":"..."}`.

| Status | Body | Notes |
|---|---|---|
| 200 | `{"ok":true,"user":"eng1","role":"engineer"}` | `Set-Cookie: rmc_session=<token>; HttpOnly; SameSite=Strict; Path=/; Max-Age=<server.session_ttl_s>`; with TLS the cookie is named `__Host-rmc_session` and carries `Secure` |
| 400 | error `bad_request` | not JSON / missing field / body too large |
| 401 | error `unauthenticated`, text "wrong user or password" | same answer and same duration for unknown user, wrong password, disabled account, invalid name |
| 403 | error `forbidden` | Origin check failed |
| 429 | error `rate_limited`, header `Retry-After: <s>` | see below |

Passwords: PBKDF2-HMAC-SHA256, per-user 16-byte salt, 600 000 iterations for
new hashes (entries with ≥ 200 000 still load and are re-hashed at the next
successful login), constant-time compare. The check runs on one dedicated
thread, never on a thread that serves other clients.

Rate limit: 5 wrong passwords within 60 s **lock the pair *account + source
address*** (IPv4: the address; IPv6: its /64) for 30 s, doubling up to
15 min; while locked, that account answers 429 to that address only. Nothing
else is ever locked - not the account as a whole and not the source network -
so no device on the network can keep an account locked for the panel or for
another host, and a correct password from another host is always accepted.
The **source network** (IPv4 /24, IPv6 /64) is only *throttled*: from its 5th
failure within 60 s on, every further login from that network is answered
0.5 s later per failure (at most 4 s) - delayed, not refused. **Loopback
peers are never locked**; after 5 loopback failures within 60 s further
loopback logins are delayed by 0.25 s per failure (at most 1 s). A successful
login clears the lock key of its own pair only. Independently, more than
20 attempts per second in total, or more than 8 waiting for the check, are
answered 429 at once. Note that on the panel itself a login is not what
grants access: every loopback client has `server.local_role` without one
(set `local_role` to `viewer` where operators must log in on the panel).

Sessions: at most 4 per account (the oldest of that account is replaced). A
login that presents a still valid cookie revokes that old session. A session
ends after `server.session_ttl_s` (12 h), or after `server.session_idle_s`
(30 min) **without user activity** - only executed, audited commands count;
an open tab, state frames, `ping`, keepalives and read-only commands do not.
Its WebSockets are then closed with 1008 `session_expired`.

A loopback client may log in too (to act as an engineer on the panel); its
session then takes precedence over `local_role`. **Identity is fixed per
WebSocket**: after a login or logout the client must open a new WebSocket
(the control token is not carried over, a jog of the old socket stops).

### POST /api/stop

`{}` → `{"ok":true,"data":{"stop_sent":true,"text":"..."}}`. Exactly the
`stop` command (5.3) - same effect, same audit line - for a client whose
WebSocket is not open: no free slot (503 on the upgrade), a reconnect in
progress, a reply that does not come. Role ≥ viewer (cookie or loopback),
Host and Origin checks as for every POST. It needs no WebSocket slot and is
executed on the same urgent lane as the WebSocket `stop`.

### Listen rule

Default listen address `127.0.0.1:8080`. "Loopback" here means: the
configured address parses as an IP in 127.0.0.0/8 or `::1`. `0.0.0.0`, `::`,
any other address and every host name are **non-loopback**, and for those
the core refuses to start unless

* the users file holds at least one enabled account
  (`robot_mitsu_passwd`), **and**
* TLS is on (`server.tls`, minimum TLS 1.2) - or
  `server.allow_insecure_remote` is set explicitly; passwords and cookies
  then cross the network in clear text and `hello.insecure` is true (the UI
  shows a permanent warning).

## 3. WebSocket

`GET /ws` (`ws://` or `wss://`), text frames, one JSON object per frame.
`permessage-deflate` is not used.

Upgrade checks (HTTP status when refused): the Host allow-list (421); role ≥
viewer (401); the Origin check of section 2 (403); a free slot (503, error
code `busy`, text says which limit: 16 in total, the last 4 of them only for
loopback clients, 4 per account). A client that cannot get a slot can still
STOP with `POST /api/stop`.

After the upgrade the server immediately starts sending `state` frames
(20 Hz) and `event` frames. The client should send `hello` first.

Frame limits (a frame that breaks one is answered `bad_request` and reaches
no command handler): at most 64 KiB (larger: close 1009); valid JSON, one
object, nested at most 8 levels deep; `id` a number or a string of at most
64 bytes; `cmd` 1..64 characters of `a-z 0-9 _ .`; `args` an object or
absent. At most 50 commands per second (burst 100) per connection.

Keep-alive: the server pings every 10 s and closes a connection that shows no
traffic for 30 s. Close codes used by the server: 1000 normal, 1001 server
shutting down, 1009 frame too large, 1011 internal error, and 1008 (policy)
with one of these **close-reason strings**:

| Reason | Meaning | What the client does |
|---|---|---|
| `session_expired` | session TTL / idle time-out, or evicted by a newer login | `GET /api/session`; log in again or continue as `local` |
| `logged_out` | `POST /api/logout` | as above |
| `account_changed` | role / password changed, account disabled or removed | as above |
| `kicked` | an engineer closed this connection (`clients.kick`) | reconnect normally |
| `slow_consumer` | the client did not read its frames | reconnect normally |
| `rate_limited` | more than 50 commands / s | reconnect normally |

The client reconnects with back-off 0.5 s, 1 s, 2 s, max 5 s. Before every
attempt it asks `GET /api/session`; `login_required` → it shows the login
form and stops retrying. After a reconnect it re-sends `hello` and
re-fetches what it caches (`program.get`, `points.list`, `path.get`). **A
reconnect never restores the control token** - it must be taken again.

### 3.1 Client → server: command

```json
{"id": 17, "cmd": "jog.joint.start", "args": {"joint": 2, "dir": 1, "speed_pct": 20}}
```

`id`: number or string chosen by the client, unique among its pending
commands, echoed in the reply. `args`: object, may be omitted when empty.

### 3.2 Server → client: reply

```json
{"type": "reply", "id": 17, "ok": true, "data": {}}
{"type": "reply", "id": 17, "ok": false, "error": {"code": "no_control", "text": "control token required"}}
```

Exactly one reply per command. `data` is always an object on success
(possibly empty). A frame that is not a valid command is answered with
`{"type":"reply","id":null,"ok":false,"error":{"code":"bad_request",...}}`
(`id` is echoed when it was readable).

**Order and latency.** One connection's commands are executed one after
another in the order they arrived, and their replies come back in that
order - with one exception: the **urgent commands `stop` and `jog.stop`**
are executed the moment they are read, on a lane of their own, even while
an earlier command of the same connection is still running; their reply may
therefore overtake the reply of that earlier command. Clients match replies
by `id`, never by position. Commands of different connections never wait
for each other.

**No late motion.** These commands make the machine act on an operator's
press: `jog.joint.start`, `jog.cart.start`, `move.joints`, `move.pose`,
`move.point`, `move.bend`, `program.run`, `program.run_to`,
`program.resume`, `io.set_output`, `servo.set`, `reset`, `plc.connect`. If
one of them could not be started within 500 ms of its arrival (it waited
behind a slow command of the same connection), it is refused with `timeout`
and nothing happens (`hello.limits.stale_ms`).

**STOP against a start.** A `stop` that arrives while a start command is
still being checked wins: the start is answered `aborted`, or its job ends
at once with "stopped", without moving.

A reply means "accepted and started" for motion commands, not "finished":
the progress and the result come through `state` and `event` frames
(`job_done`, `program_finish`, `jog_done`).

## 4. Server → client frames

### 4.1 `state` (20 Hz)

Sent to every connection, identical for all. **Every key is always present**
(fixed shape; "no value" is `null`, `""`, `-1` or `[]` as stated). A slow
client only ever gets the newest frame (older unsent ones are dropped), so
`seq` may skip.

Full example:

```json
{
  "type": "state", "v": 1, "seq": 18234, "t": 1763535802.512,
  "core": {
    "state": "RUNNING",
    "sim": true,
    "fault": {"active": false, "reasons": [], "text": "", "alarm": 0},
    "notice": {"id": 0, "text": ""}
  },
  "plc": {
    "link": "online", "ip": "127.0.0.1", "port": 1502, "unit": 1, "auto_connect": false,
    "valid": true, "age_ms": 4.1, "monitor_only": false,
    "status_word": 24591, "alarm": 0, "cmd_ack": 41, "scan": 88231,
    "last_reject": 0, "last_ack_ms": 3.2,
    "flags": {
      "module_ready": true, "servo_on": true, "forced_stop_released": true, "manual_mode": true,
      "start_request": false, "stop_request": false, "reset_request": false, "jog_active": false,
      "pause_latched": false, "pause_ready": false,
      "estop": false, "stopping": false, "hb_trip": false, "proto34": true, "any_busy": true
    },
    "d124": 81, "d126": 0, "ct_owner": true, "ct_active": true, "heartbeat_ok": true,
    "x": 1, "y": 0, "io_valid": true, "io_age_ms": 40.0,
    "io": {"status_period_ms": 10.4, "status_rtt_ms": 2.1, "max_cycle_ms": 31.0,
           "errors": 0, "queue_depth": 1, "reconnects": 0}
  },
  "joints": {
    "valid": true,
    "deg": [0.01, 34.72, 86.63, -0.12, -93.90, 16.36],
    "zone": [0, 0, 0, 0, 0, 0],
    "target_deg": [0.0, 35.0, 87.0, 0.0, -94.0, 16.4],
    "goal_deg": [0.0, 35.0, 90.0, 0.0, -95.0, 16.4]
  },
  "tcp": {"valid": true, "pos_mm": [902.83, -13.18, 1363.02], "rpy_deg": [0.41, 0.14, 16.36]},
  "control": {"held": true, "conn": 3, "user": "op1", "role": "operator", "since": 1763535700.0},
  "clients": 2,
  "jog": {"active": false, "session": 0, "kind": "", "joint": -1, "axis": "", "dir": 0, "frame": "", "phase": "",
          "limit_joint": -1, "last_ok": true, "last_message": ""},
  "job": {"active": false, "kind": "", "phase": "", "text": "", "tip_speed_mms": 0.0, "last_ok": true, "last_result": ""},
  "program": {
    "name": "A3", "rev": 7, "dirty": false, "steps": 12,
    "running": true, "single": false, "state": "movel",
    "index": 4, "label": "5:L005", "step_type": "MOVEL", "step_name": "L005",
    "depth": 0, "frame": "A3", "call_pass": 0, "call_repeat": 0,
    "stack": [{"program": "A3", "index": 4, "pass": 0, "repeat": 0}],
    "loop": {"enabled": true, "count": 0, "iter": 3},
    "retry": {"ct": 0, "plan": 0},
    "text": "5: MOVEL L005",
    "pause": {"requested": false, "phase": "", "hardware": false, "note": ""},
    "last_ok": true, "last_result": "", "elapsed_s": 42.7
  },
  "vars": [9230, 18463, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  "vars_meta_rev": 3,
  "points_rev": 12,
  "path_rev": 57,
  "calib_rev": 0,
  "motion_log": {"active": false, "saving": false, "rows": 0},
  "moveit": {"ready": true, "conflict": false}
}
```

Field reference:

| Path | Type | Meaning |
|---|---|---|
| `v` | int | API major version (1) |
| `seq` | int | frame counter since core start |
| `core.state` | string | `DISCONNECTED` `CONNECTING` `MONITOR_ONLY` `IDLE` `JOG` `MOVING` `RUNNING` `PAUSED` `FAULT` (ARCHITECTURE 4) |
| `core.sim` | bool | true = the core talks to the simulator - **verified on the wire** after every (re)connect (the simulator answers a magic register, the FX5U does not); while not connected: the configured mode. The UI must show SIM / REAL from THIS value, where it cannot be missed. A core started in SIM mode refuses a peer that is not the simulator; a core in REAL mode that finds the simulator shows SIM and raises a notice. |
| `core.fault.active` | bool | `core.state == "FAULT"` |
| `core.fault.reasons` | string[] | any of `alarm` `estop` `watchdog` `plc_lost` `plc_frozen` `internal` (`plc_frozen` always comes with `plc_lost`: the PLC answered but its scan counter D220 stood still for `plc.scan_frozen_ms`) |
| `core.fault.text` | string | operator text, e.g. `"E-STOP active; PLC alarm 1234"` |
| `core.fault.alarm` | int | alarm code latched with the fault (0 = none) |
| `core.notice` | object | sticky notice (corrupt data file warnings at start-up, "REAL mode but the peer is the simulator"): `{"id": int, "text": string}`; `id` 0 / `text` `""` = none. The UI shows it as a banner; `notice.dismiss` with that `id` removes it for every client - it does not come back on a reload. A new notice has a new `id`. |
| `plc.link` | string | `disconnected` `connecting` `online` `lost` |
| `plc.ip` `port` `unit` `auto_connect` | | the connection settings in force |
| `plc.valid` | bool | a status read succeeded on this connection; when false the PLC values below are stale / zero |
| `plc.age_ms` | number | age of the status read behind this frame |
| `plc.monitor_only` | bool | ladder without D212.E: every motion / output command is refused |
| `plc.status_word` | int | D212 raw |
| `plc.alarm` | int | D214 `Alarm_Code` |
| `plc.cmd_ack` `scan` | int | D216, D220 |
| `plc.last_reject` | int | Last_Reject (D184) seen by the last handshake / reject check: 0 ok, 1..8 see section 6.2 |
| `plc.last_ack_ms` | number | latency of the last CT handshake |
| `plc.flags.*` | bool | decoded D212 bits 0-14 (names as in `plc_types.hpp StatusFlags`); `any_busy` = D212.D, any axis BUSY - believed only with `proto34` (always false without the marker) |
| `plc.d124` `d126` | int | the core's shadow of the command / jog words |
| `plc.ct_owner` `ct_active` `heartbeat_ok` | bool | CT ownership claimed; a CT block is under way; heartbeat is being written |
| `plc.x` `plc.y` | int | 16-bit masks, bit i = X / Y index i |
| `plc.io_valid` `io_age_ms` | | freshness of `x` / `y` (polled at 10 Hz) |
| `plc.io` | object | link diagnostics: measured mean period and round trip of the status read (ms), worst period since connect, failed transactions, commands waiting right now, reconnects |
| `joints.valid` | bool | false = there are NO actual positions (no PLC link, or no status read yet): `deg` is then the last known value or zeros and the 3D view must show the robot greyed out, not "at home" |
| `joints.deg` | number[6] | actual position (PLC actuals; simulator actuals in SIM) |
| `joints.zone` | int[6] | limit zone per joint: 0 inside, 1 within 5° of a limit, 2 within 1° (on the stop) |
| `joints.target_deg` | number[6] \| null | the most recent target sent to the servo - during a CT block the newest waypoint loaded, i.e. just ahead of the robot (register page, motion log). `null` whenever `core.state` is not `JOG` / `MOVING` / `RUNNING` / `PAUSED`. |
| `joints.goal_deg` | number[6] \| null | where the motion in flight will END: the target of the joint move, or the last point of the block being run. `null` when nothing moves, for a joint jog, and after a stop. **This is the ghost robot of the 3D view.** |
| `tcp.valid` | bool | false until TF world→link6 exists |
| `tcp.pos_mm` `tcp.rpy_deg` | number[3] | tool-tip pose (zeros when invalid) |
| `control.held` | bool | someone holds the control token |
| `control.conn` `user` `role` `since` | | the holder (`conn` = its connection id; compare with `you.conn` from `hello`); 0 / `""` / 0 when not held |
| `clients` | int | open WebSocket connections |
| `jog.active` | bool | a jog session is active |
| `jog.session` | int | id of the active session (as returned by `jog.*.start`), 0 when none |
| `jog.kind` | string | `""` `joint` `cart_step` `cart_hold` |
| `jog.joint` | int | 0..5 for a joint jog, else -1 |
| `jog.axis` `dir` `frame` | | Cartesian: `x y z rx ry rz`, +1 / -1, `world` / `tool` |
| `jog.phase` | string | `""` `planning` `moving` `extending` `stopping` |
| `jog.limit_joint` | int | joint parked on its limit during this hold, else -1 |
| `jog.last_ok` `last_message` | | result of the last finished jog session |
| `job.active` | bool | a manual motion (go-to / bend) is running (`core.state == "MOVING"`) |
| `job.kind` | string | `""` `move.joints` `move.pose` `move.point` `move.bend` `busy_recovery` (the core's own zero-travel move that clears a BUSY bit left by a stop, event `busy_recovery`) |
| `job.phase` | string | `""` `planning` `moving` `backoff` `settle` `rehome` |
| `job.text` | string | progress line (a manual straight line: "tool speed limited to 250 mm/s (100 % would be up to 543 mm/s)") |
| `job.tip_speed_mms` | number | peak tool speed of the running job when it is paced under the manual tool-speed cap (`move.pose` with `linear: true`); 0 = no cap applies |
| `job.last_ok` `last_result` | | result of the last finished job |
| `program.name` | string | name of the open program, `""` = unsaved |
| `program.rev` | int | revision of the open program; changes with every edit / open / new. Refetch with `program.get` when it differs from the cached one. |
| `program.dirty` | bool | edited since open / save |
| `program.steps` | int | number of steps |
| `program.running` | bool | a run is active (`RUNNING` or `PAUSED`; also for run-to-step) |
| `program.single` | bool | the run is a run-to-step |
| `program.state` | string | `idle` `next` `movej` `movel` `bend` `backoff` `settle` `rehome` `delay` `wait_in` |
| `program.index` | int | 0-based index, in the OPEN program, of the step in flight (inside a CALL: the CALL line); -1 when idle → the row to highlight |
| `program.label` | string | `"<row>:<name>"` with the CALL path, e.g. `"3:CALL2 > 2:L002"` |
| `program.step_type` `step_name` | string | the step really executing (may be inside a sub-program) |
| `program.depth` `frame` | | CALL depth (0 = open program) and the program name of the current frame |
| `program.stack` | object[] | the CALL path, outermost first, `[]` when idle: `{"program": name ("" = unsaved), "index": 0-based row in THAT program, "pass": CALL repeat pass (1-based, 0 for the open program), "repeat": total passes}`. Use this (not `label`, which is display text) to highlight the row of a sub-program shown with `programs.read`. |
| `program.call_pass` `call_repeat` | int | CALL repeat progress (0 / 0 outside a CALL) |
| `program.loop` | object | `enabled`, `count` (0 = infinite), `iter` (completed passes) |
| `program.retry` | object | `ct` (CT-timeout retries used for this step, max 2), `plan` (plan retries, max 4) |
| `program.text` | string | status line of the sequencer (`"5: MOVEL L005"`, `"Loop 4..."`, `"CALL sub 2/3..."`) |
| `program.pause` | object | `requested`; `phase` `""` `pausing` `paused` `resuming`; `hardware` (the PLC holds the axes); `note` |
| `program.last_ok` `last_result` | | how the last run ended (`"done"`, `"stopped"`, `"MOVEL failed: ..."`) |
| `program.elapsed_s` | number | run time so far |
| `vars` | int[16] | D0..D15 |
| `vars_meta_rev` | int | revision of the variable metadata (names, kinds, targets, show-on-run; 5.9): 1 at start-up, +1 with every change; refetch `vars.meta.list` when it changes |
| `points_rev` | int | revision of the global points; refetch `points.list` when it changes |
| `path_rev` | int | changes with every planned block (0 = none since start); fetch `path.get` when it changes to draw the planned tip path |
| `calib_rev` | int | changes with every change of the die-centre calibration session; fetch `calib.get` when it changes |
| `motion_log.active` `saving` `rows` | | a motion log is recording; its files are being written after `motionlog.stop`; rows buffered |
| `moveit.ready` | bool | the MoveIt planning services are available |
| `moveit.conflict` | bool | another ROS node also publishes `/joint_states` (e.g. the old GUI is running): the tool pose cannot be trusted, commands that need it are refused with `no_pose` |

### 4.2 `event`

```json
{"type": "event", "v": 1, "seq": 911, "t": 1763535802.6, "level": "info",
 "source": "seq", "code": "step_dispatch", "text": "MOVEL L005", "data": null}
```

`level`: `info` `warn` `error` (debug events are not sent; they only go to
the motion log). `source`: `core` `plc` `motion` `seq` `store` `auth`.
`text` is always a human-readable line for the message log. `data` is `null`
or an object, defined for these codes:

| `code` | level | `data` | When |
|---|---|---|---|
| `control` | info | `{"holder": {"conn":3,"user":"op1","role":"operator"} \| null, "previous": {...} \| null, "reason": "take" \| "release" \| "takeover" \| "disconnect"}` | the control token changed hands |
| `core_state` | info / error | `{"from":"IDLE","to":"FAULT","reasons":["estop"]}` | every state transition (error level into FAULT) |
| `plc_connect` | info / error | `{"ok":true,"monitor_only":false,"sim":false,"code":""}` | result of `plc.connect` / auto-connect / background reconnect (`code` e.g. `sim_only` when a SIM-mode core refused a peer that is not the simulator) |
| `job_done` | info / error | `{"kind":"move.point","ok":true,"code":"","text":"..."}` | a manual motion ended |
| `jog_done` | info / warn | `{"session":12,"ok":true,"text":"released"}` | a jog session ended |
| `program_finish` | info / error | `{"ok":true,"code":"","text":"done"}` | a run ended (emitted by the core once per run, from the run's result) |
| `program_changed` | info | `{"rev":8,"name":"A3","dirty":true,"reason":"step.update"}` | the open program changed (`reason`: the command, e.g. `step.add`, `open`, `save`, `points.rename`, `programs.delete`) |
| `programs_changed` | info | `{}` | the list of saved programs changed (save / delete) |
| `points_changed` | info | `{"rev":13}` | global points changed |
| `vars_meta_changed` | info | `{"rev":4,"index":0}` | the metadata of variable D`index` changed (`vars.meta.set`, 5.9) |
| `settings_changed` | info | `{"settings":{...}}` | run-time settings changed |
| `motion_log` | info / error | `{"active":false,"saving":false,"ok":true,"base":"motion_20261119_140322","files":[{"name":"..._path.csv","rows":120,"url":"/api/motion_logs/..._path.csv"}]}` | motion log started (`active` true, `files` `[]`) / saved or failed to save (`ok`, `text` says why) |
| `notice` | warn | `{"id":4}` | sticky notice set (text = the notice); `{"id":4,"dismissed":true}` (level info) when it was dismissed |
| `login` `logout` | info | `{"user":"eng1","role":"engineer","remote":"192.168.3.20"}` | a session began / ended. **Sent to engineers only.** |
| `login_failed` | warn | `{"remote":"192.168.3.20"}` | a login was refused. **Sent to engineers only**; text and data carry the remote address only - the attempted name (which may be a mistyped password) goes to the audit log, nowhere else. |

Other codes carry `data: null` and exist for the message log, e.g.
`step_dispatch`, `call_enter`, `call_return`, `loop_restart`, `set_var`,
`pause`, `resume`, `pause_local`, `pause_late`, `resume_not_ready`,
`movel_retry`, `movel_plan_fail`, `movel_rehome`, `movel_continue` (warn; a MOVEL the operator paused while its CT block was armed ended short of the target - it continues from the stop point instead of rehoming; a PLC stop latch never continues, 2026-11-23), `movel_downsample`,
`jog_limit`, `jog_deadman`, `target_refused`, `start_refused`,
`move_rejected`, `safe_stop`, `link_lost`, `link_online`, `monitor_only`,
`var_mirror_fail`, `joint_states_conflict`. Clients must tolerate unknown
codes.

There is **no `path` event**: a planned block (60-130 waypoints) is fetched
with `path.get` when `path_rev` of the state frame changes, so a client that
connects in the middle of a block gets it too and the history is not filled
with waypoints.

History: the core keeps the last 500 events of level `warn` / `error` and,
separately, the last 500 of level `info` - a looping program cannot push
the reason of a stop out. A late client fetches them with `log.history`
(events of source `auth` only when the caller is an engineer).

## 5. Commands

Checks applied to every command, in this order (first failure wins):
1 command exists (`unknown_command`) · 2 role (`forbidden`; `unauthenticated`
for role none) · 3 control token when required (`no_control`) · 4 core state
(`bad_state`, or the more specific `fault` / `monitor_only` /
`not_connected`) · 5 freshness of the commands listed in 3.2 under "No late
motion" (`timeout`) · 6 arguments (`bad_args`) and the command's own checks.

In the headers below: **Role** = minimum role; **Control** = the caller must
hold the control token; **States** = core states in which the command is
accepted (`any` = all nine; "no motion" = `DISCONNECTED CONNECTING
MONITOR_ONLY IDLE FAULT`). Roles: `viewer` < `operator` < `engineer`.
Commands marked *not audited* do not write a line to the audit log when they
succeed (refusals are always audited). Audit files
(`<logs_dir>/audit-YYYYMMDD.jsonl`): identical refusals - same connection,
command and error code - within one second are one line with `repeats`.
A connection that produces more than 256 DISTINCT refusals in that window
gets ONE summary line per second instead:
`{"cmd":"*","ok":false,"error":"merged","args":{"merged":{"<cmd>|<code>":n, ...},"others":n}}`
(at most 16 keys in `merged`). A script that reads audit files must expect
`cmd: "*"`. When an audit line cannot be written the core raises the error
event `audit_log` and the notice "audit log not written: ..." (1 Hz poll).

### 5.1 Session

#### `hello`
Role viewer · Control no · States any · not audited

Args: `{}`. First command after (re)connecting.

Data:

```json
{
  "api": "1.0", "core": "0.1.0", "ui": "9f3a2c1e", "sim": true, "insecure": false,
  "time": 1763535802.5, "state_rate_hz": 20,
  "you": {"conn": 3, "user": "local", "role": "operator", "loopback": true, "session": false},
  "robot": {
    "joint_names": ["joint1","joint2","joint3","joint4","joint5","joint6"],
    "labels": ["J1","J2","J3","J4","J5","J6"],
    "limits_deg": [[-185.0,185.0],[-76.0,60.0],[-220.0,150.0],[-360.0,360.0],[-125.0,125.0],[-360.0,360.0]],
    "limit_warn_deg": 5.0, "limit_hit_deg": 1.0,
    "base_frame": "world", "tip_link": "link6",
    "urdf_url": "/robot/urdf",
    "packages": {"robot_mitsu_description": "/robot"},
    "servo_max_dps": 33.33
  },
  "limits": {
    "speed_pct": [1, 100], "cart_speed_mms": [1, 250], "bend_speed_dps": [0.1, 15],
    "cart_steps_mm": [0.1, 1, 10, 50], "cart_steps_deg": [0.1, 1, 5],
    "cart_step_max_mm": 50, "cart_step_max_deg": 5, "cart_rot_dps": [0.05, 15],
    "cart_hold_ms": 280, "jog_keepalive_ms": 100, "jog_timeout_ms": 300, "stale_ms": 500,
    "io_count": 16, "var_count": 16, "var_range": [-32768, 32767], "var_plc_base": 1000,
    "call_max_depth": 5
  },
  "defaults": {"speed_pct": 30, "cart_speed_mms": 50, "bend_speed_dps": 5},
  "step_types": ["MOVEJ","MOVEL","HOME","DELAY","COMMENT","LABEL","JUMP","IF","SET_OUT","WAIT_IN","BEND","CALL","SET_VAR"]
}
```

`limits_deg` are the exact values of `common/limits.hpp` (rad → deg), not
rounded. `sim` is the configured mode (the verified one is `core.sim` of the
state frame). `ui` is the build id of the files under `web/`: when a later
`hello` shows another value than the one the page was loaded with, the UI
tells the user to reload. `insecure` is true when the core listens beyond
loopback without TLS. `you.session` is true when the identity comes from a
login (then Logout / Change password apply). `limits.var_plc_base`:
variable n is mirrored to PLC register D(1000+n). `limits.cart_rot_dps`:
the range of the rotation speed that is paired with `speed_mms`
(`speed_mms / 250 * 15`, never below 0.05 deg/s).

#### `ping`
Role viewer · Control no · States any · not audited

Args: `{}` or `{"t": <any number>}`. Data: `{"t": <echo or null>, "time": <server wall clock>}`.

#### `account.set_password`
Role viewer · Control no · States any

Change the caller's own password. Not available to user `local` (`forbidden`).
Args: `{"old_password": string, "new_password": string (8..128 bytes)}`.
Data: `{}`. Every OTHER session of the account is revoked and its WebSockets
are closed (1008 `account_changed`); the caller's own session and socket
stay. Errors: `forbidden` (wrong old password, counts for the rate limit),
`bad_args`.

### 5.2 Control token

Exactly one connection holds the token. Every command that can move the
robot or change shared data requires it. It is released by `control.release`,
when the holder's WebSocket closes, or when an engineer takes it over. It is
never granted automatically.

#### `control.take`
Role operator · Control no · States any

Args: `{"force": bool}` (optional, default false). Free token → granted.
Already held by the caller → ok, nothing changes and no event is sent.
Held by another connection → `control_held` (text names the holder), unless
`force` is true **and** the caller is an engineer: the token moves, a jog of
the previous holder is stopped, a running program / go-to keeps running.
Data: `{"held": true, "conn": 3}`. Event `control`.

#### `control.release`
Role operator · Control yes · States any

Args: `{}`. A jog session is stopped (deadman layer 2). A running program or
go-to is NOT stopped - it continues without a controller; anyone can `stop`.
Data: `{}`. Event `control`.

### 5.3 Safety

#### `stop`
Role viewer · Control no · States any

Args: `{}`. Always executed, from every authenticated client: the running
job's abort flag is set, every jog is forgotten (no auto-extend, no
re-plan), a pending pause is dropped, and `PlcDriver::safeStop()` is sent
(STOP pulse D124.2 + D126 := 0). A program run ends with `"stopped"`.
Data: `{"stop_sent": bool, "text": string}` - `stop_sent` false means the
PLC write was not confirmed (not connected, or "STOP WRITE FAILED - check
the PLC link / use the E-stop"). The reply is `ok: true` in both cases: the
command itself was carried out. `stop` is an urgent command (3.2): it never
waits behind another command, and it is also available as `POST /api/stop`
for a client without an open WebSocket. It is never refused for being late.

#### `reset`
Role operator · Control yes · States FAULT, IDLE

Args: `{}`. The explicit acknowledge of ARCHITECTURE 4. With the PLC link
online it pulses Reset Alarm (D124.3, which the ladder also takes as the
watchdog-trip acknowledge), waits up to 1 s for the status to clear, then
leaves FAULT only if every cause is gone: link online, no E-stop, alarm 0,
no watchdog trip. Otherwise the state stays FAULT and the error names the
cause still present: `estop` ("E-STOP active - release it first"), `alarm`
("PLC alarm N is still present"), `watchdog`, `plc_lost` ("PLC link is down
- reconnecting"). Nothing restarts by itself after a reset; the servo stays
off until the next jog / move / run requests it. In IDLE it only pulses
Reset Alarm. Data: `{"state": "IDLE"}`. The reply may take up to 1 s; in
that time later commands of the same connection wait - except `stop` and
`jog.stop`, which overtake it.

#### `servo.set`
Role operator · Control yes · States IDLE

Args: `{"on": bool}`. `on: true` runs the positioning gate (jog bits cleared,
Manual Mode on, Servo ON; refused with `estop` / `alarm` / `watchdog` /
`stopping` / `pause_latched`). `on: false` withdraws the Servo ON request.
Data: `{}`. The result shows in `plc.flags.servo_on`.

### 5.4 Connection

#### `plc.connect`
Role operator · Control yes · States DISCONNECTED

Args (all optional): `{"ip": string, "port": int 1..65535, "unit_id": int 0..255}`.
Given values replace the stored connection settings (persisted) before
connecting - **only an engineer may give them** (`forbidden` otherwise,
exactly as for `settings.set`); an operator connects with the stored
settings by sending `{}`. In SIM mode they are ignored and the simulator
address is used. The reply comes at once (`{"connecting": true}`); the
state goes `CONNECTING` → `IDLE` / `MONITOR_ONLY` / back to `DISCONNECTED`,
and the result arrives as event `plc_connect`. After the link is up the
core (1) checks whether the peer is the simulator (`core.sim`; a SIM-mode
core disconnects from anything else with code `sim_only`), (2) mirrors all
variables to D1000+ in one write and, (3) when the ladder holds a watchdog
trip from the time without a PC, acknowledges it (connect grace, see
`core_state.hpp` R4).

#### `plc.disconnect`
Role operator · Control yes · States any except DISCONNECTED

Args: `{}`. Safe stop first (as `stop`), then the link is closed. Clears a
latched FAULT. Data: `{}`.

### 5.5 Jog

Deadman (ARCHITECTURE 5): while a jog button / key is held the UI sends
`jog.keepalive` every 100 ms and `jog.stop` on release, pointer-cancel,
blur and visibility change. The core stops a held session when the newest
keepalive is older than 300 ms (the start command counts as the first one),
when the controlling WebSocket closes and when control is released. A
keepalive counts with the time the core **received** it.

**Sessions.** Every accepted start returns a session id (`"session"`, an
integer > 0, unique for the life of the core). `jog.keepalive` and
`jog.stop` name the session they mean, so a stale timer of one button can
neither keep another button's jog alive nor end it. The active one is
`jog.session` in the state frame.

Tap versus hold on the Cartesian buttons is decided by the UI, as in the old
GUI: on pointer-down wait 280 ms (`limits.cart_hold_ms`); released earlier →
send one `jog.cart.start` with `mode: "step"`; still held → send
`mode: "hold"` and start the keepalives.

#### `jog.joint.start`
Role operator · Control yes · States IDLE

Args: `{"joint": int 0..5, "dir": 1 | -1, "speed_pct": int 1..100}`.
`dir` is in the model frame (+ = increasing joint angle). Hold-to-run: the
axis accelerates, cruises and decelerates in the servo; it runs until
`jog.stop`, the deadman, a limit (event `jog_limit`, `jog.limit_joint`) or a
fault. State → `JOG`. Data: `{"session": int}`. Errors: `estop` `alarm`
`watchdog` `stopping` `pause_latched` `plc_io` `busy`, `aborted` (a `stop`
arrived while the start was in progress), `timeout` (3.2).

#### `jog.cart.start`
Role operator · Control yes · States IDLE

Args:

| Key | Type | Meaning |
|---|---|---|
| `axis` | `"x" "y" "z" "rx" "ry" "rz"` | translation along / rotation about that axis through the tip |
| `dir` | 1 \| -1 | |
| `frame` | `"world" \| "tool"` | base axes, or the tool's own axes as they are now |
| `mode` | `"step" \| "hold"` | one step, or a continuous line with auto-extend |
| `step` | number | **required in step mode, `bad_args` in hold mode.** mm for x/y/z (0 < step ≤ 50, `limits.cart_step_max_mm`), deg for rx/ry/rz (0 < step ≤ 5, `limits.cart_step_max_deg`). The UI offers 0.1 / 1 / 10 / 50 mm and 0.1 / 1 / 5 deg. |
| `speed_mms` | number 1..250 | TCP speed; rotation uses the paired speed `speed_mms / 250 * 15` deg/s (at least 0.05) |

The line is planned with MoveIt (`compute_cartesian_path`) and runs as one
CT block; near a singularity the tip slows down instead of a joint
over-speeding. A step completes by itself (no keepalive needed, which is
why it is limited to the largest step the UI offers; `jog.stop` ends it
early). A hold needs keepalives; when its planned line (600 mm / 90°) ends
while still held, a fresh line is planned from the current pose - it only
truly ends at reach / collision limits. State → `JOG`. The reply comes when
the session is accepted; planning errors arrive as `jog_done` with
`ok: false`. Data: `{"session": int}`. Errors: as `jog.joint.start`, plus
`no_pose`, `planner_unavailable`.

#### `jog.keepalive`
Role operator · Control yes · States any · not audited

Args: `{"session": int}`. Refreshes the deadman of THAT held session. Data:
`{"active": bool}` - true only while that session is a live held session
(joint jog or Cartesian hold). False - and nothing is refreshed - when it
has ended, when another session is active, and for a step session (a step
needs no keepalive). The UI treats `active: false`, an error, or no reply
within 250 ms as "the jog is over" and sends `jog.stop`.

#### `jog.stop`
Role operator · Control yes · States any

Args: `{"session": int}` (optional). With `session`: ends that session and
is a no-op (ok) when it is not the active one - a late stop of an old
button cannot end a newer jog. Without it: ends whatever session is active.
Joint jog → the jog bit is cleared (one retry, then a full safe stop);
Cartesian → STOP first, then the worker quits. Idempotent. Urgent (3.2).
Data: `{}`. Event `jog_done`.

### 5.6 Manual motion

All four start a job on the motion worker, set the state to `MOVING` and
reply at once with `{}`. Progress: `job.*` in the state frame; result: event
`job_done`. They are abortable with `stop`. Start errors: `estop` `alarm`
`watchdog` `stopping` `pause_latched` `busy` `target_limit`, `timeout`
(3.2). A `stop` that races the start ends the job at once with `job_done`
"stopped".

#### `move.joints`
Role operator · Control yes · States IDLE

Args: `{"joints_deg": number[6], "speed_pct": int 1..100}`. Classic joint
move (the servo interpolates). The target must be inside the joint limits
(`target_limit`, message names the joint). Home = all zeros.

#### `move.pose`
Role operator · Control yes · States IDLE

Args: `{"pos_mm": number[3], "rpy_deg": number[3], "speed_pct": int 1..100, "linear": bool (optional, default false)}`.
`linear: false`: IK (seeded at the current joints, collision-checked goal)
then a joint move - the path between is joint-interpolated and not
collision-checked. `linear: true`: a straight tool-tip line (as a MOVEL
step, without retries); fails with `plan_failed` when the line cannot be
completed. The tool speed of this MANUAL line is capped at
`hello.limits.cart_speed_mms[1]` (`motion.cart_speed_mms_max`, 250 mm/s):
`speed_pct` applies below the cap, segments it would run faster are
stretched (a program MOVEL is not capped). Data of the linear form:
`{"linear": true, "tip_speed_max_mms": number}`; the speed the line really
runs at follows in `job.tip_speed_mms` / `job.text` and the event
`tip_speed`. Errors also: `no_pose`, `planner_unavailable`, `plan_failed`
("IK failed (code N) - target unreachable").

#### `move.point`
Role operator · Control yes · States IDLE

Args: `{"name": string, "speed_pct": int 1..100}`. Joint move to the stored
joints of a global point ("Go to"). Errors: `not_found`, `target_limit` (a
point taught past a soft limit).

#### `move.bend`
Role operator · Control yes · States IDLE

Args: `{"angle_deg": number (-180..180, not 0; a manual single shot is limited to half a turn on purpose - a BEND program step may go to ±360), "speed_dps": number 0.1..15, "point": string}`
or `{"angle_deg", "speed_dps", "offset_mm": number[3]}` - exactly one of
`point` / `offset_mm`. Orbits link6 about World-Y through the pivot by the
angle (sign = direction): `point` = a calibrated die-centre point (kind
`die`; error `bad_args` otherwise), `offset_mm` = link6 → die in the TOOL
frame, the pivot being snapshotted from the current pose. Single shot; a
partial arc is executed as far as it could be planned (reported in
`job_done.text`).

### 5.7 Points

Point object: `{"name": string, "joints_deg": number[6], "pos_mm": number[3], "rpy_deg": number[3], "kind": "" | "die"}`.
For kind `die`, `pos_mm` is the computed centre while `joints_deg` /
`rpy_deg` are the last touch pose.

#### `points.list`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: `{"rev": int, "points": [point, ...]}` in file order.

#### `points.teach`
Role operator · Control yes · States MONITOR_ONLY, IDLE, PAUSED, FAULT

Args: `{"name": string, "overwrite": bool (optional, default false)}`. Saves
the current pose (PLC actual joints + the tool pose, which is accepted only
when it agrees with the forward kinematics of those joints - `no_pose`
otherwise, also while `moveit.conflict`) as a point of kind `""`.
Teach (new name) and Update (`overwrite: true` on an existing name) are the
same command. Data: `{"point": point}`. Errors: `no_pose`, `bad_name`,
`exists`, `io_error` (the point is then in memory only - the text says so),
`planner_unavailable` (the pose cannot be verified without MoveIt).
Event `points_changed`.

#### `points.rename`
Role engineer · Control yes · States no motion

Args: `{"name": string, "new_name": string}`. Also rewrites the references
in the OPEN program (other files on disk are not touched): when at least
one reference changed, the program's `rev` increments, `dirty` becomes true
and `program_changed` (reason `points.rename`) is sent. Data:
`{"renamed_refs": int}`. Errors: `not_found`, `exists`, `bad_name`.
Event `points_changed`.

#### `points.delete`
Role engineer · Control yes · States no motion

Args: `{"name": string}`. Data: `{"used_by": int}` - steps of the open
program that still reference it (they will fail at run time). The UI asks
for confirmation before sending. Errors: `not_found`. Event `points_changed`.

### 5.8 Die-centre calibration

One calibration session lives in the core (shared, like the open program).
Every change of it (sample added / removed, cleared, saved) increments
`calib_rev` in the state frame; a client that shows the session refetches
`calib.get` when it changes.
Touch the same physical point with a pointer tip in 3-4 different tool
orientations (re-orient with J4 / J5, not just J6), add a sample each time,
then save.

Session object (returned by all `calib.*` commands):

```json
{"samples": [{"pos_mm": [..3], "rpy_deg": [..3]}, ...],
 "min_samples": 3, "spread_deg": 41.0, "spread_ok": true,
 "solution": null}
```

`solution` is `null` with fewer than 3 samples, else

```json
{"centre_mm": [..3], "tip_offset_mm": [..3], "tip_offset_len_mm": 152.3,
 "residuals_mm": [0.21, 0.35, 0.18], "rms_mm": 0.26, "rank": 6,
 "degenerate": false, "low_quality": false}
```

`degenerate` (rank < 6 or spread < 15°) blocks saving; `low_quality` (rms >
1.5 mm) needs `accept_low_quality`.

#### `calib.get`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: session object.

#### `calib.add_sample`
Role operator · Control yes · States MONITOR_ONLY, IDLE, FAULT

Args: `{}`. Adds the current pose (verified like `points.teach`). Data:
session object. Errors: `no_pose`, `planner_unavailable`.

#### `calib.remove_last`
Role operator · Control yes · States any

Args: `{}`. Data: session object.

#### `calib.clear`
Role operator · Control yes · States any

Args: `{}`. Data: session object (empty).

#### `calib.save`
Role operator · Control yes · States no motion

Args: `{"name": string, "overwrite": bool (optional), "accept_low_quality": bool (optional)}`.
Saves a point of kind `die`: `pos` = the computed centre, joints / rpy = the
LAST sample's pose. Data: `{"point": point, "rms_mm": number}`. Errors:
`calibration` (fewer than 3 samples; degenerate - "orientation spread is
only N° (need ≥ 15°)"; low quality without `accept_low_quality`), `exists`,
`bad_name`, `io_error`.

### 5.9 Variables and outputs

#### `vars.set`
Role operator · Control yes · States no motion, PAUSED

Args: `{"index": int 0..15, "value": int -32768..32767}`. Stored, saved and
mirrored to PLC D(1000+index) (best effort: a failed mirror is an event, not
an error). Data: `{"index": int, "value": int}`.

#### `vars.reset`
Role operator · Control yes · States no motion, PAUSED

Args: `{}`. All 16 variables := 0. Data: `{}`.

**Variable metadata.** Each variable may carry operator metadata (it never
changes what a program does): `{"name": string, "kind": string, "target":
int, "show_on_run": bool}`.

| Key | Rule |
|---|---|
| `name` | 0..32 characters (Unicode code points) after trimming surrounding white space; valid UTF-8, no control characters (U+0000-U+001F, U+007F-U+009F); `""` = no name |
| `kind` | `"value"` (default) · `"counter"` (production counter with a target) · `"pallet"` (position in a pallet of `target` places) |
| `target` | int 0..32767; meaningful for `counter` / `pallet`, 0 = none (kept, not cleared, when the kind becomes `value`) |
| `show_on_run` | at most ONE variable has it: setting it on one clears it on all others. The Run page shows that variable as the production counter. |

Stored in `<variable_dir>/variables_meta.json` (next to `variables.json`,
whose format is unchanged - the old GUI rewrites that file and would drop
unknown keys):
`{"version": 1, "meta": [16 × {"name", "kind", "target", "show_on_run"}]}`,
written atomically. Read strictly at start-up: exactly these keys, version
1, 16 entries, every rule above (a name with surrounding white space and a
second `show_on_run` are refused too). A file that breaks any rule is kept
as `variables_meta.json.corrupt-<n>`, ALL variables get the default metadata
(the values are not affected) and the core raises a sticky notice, as for
the other data files. Missing file = defaults, no notice. The revision is
`vars_meta_rev` of the state frame (1 at start-up, +1 with every change); a
change also emits the info event `vars_meta_changed` `{"rev", "index"}`.

#### `vars.meta.list`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: `{"rev": int, "meta": [16 objects as above]}` (index = Dn).

#### `vars.meta.set`
Role engineer · Control yes · States no motion, RUNNING, PAUSED

Args: `{"index": int 0..15, "name"?: string, "kind"?: string, "target"?:
int, "show_on_run"?: bool}` - an omitted key keeps its value. Moves nothing,
so it is allowed while a program runs (unlike `vars.set`). Data:
`{"index": int, "meta": {...}, "rev": int}` (the stored metadata of that
variable and the new revision). Errors: `bad_args` (any key out of range or
unknown - nothing is changed), `io_error` (the file could not be written:
the change IS made in memory and counted in `vars_meta_rev`, but will be
lost on a restart - as `vars.set` does for values). A set that changes
nothing does not raise the revision.

#### `io.set_output`
Role operator · Control yes · States IDLE, PAUSED, FAULT

Args: `{"index": int 0..15, "on": bool}`. Writes one Y coil. The UI asks for
confirmation before sending. Data: `{"index": int, "on": bool}`. The new
level shows in `plc.y` within 100 ms. Errors: `plc_io`, `bad_args`,
`plc_lost` / `not_connected` (FAULT because the link is down), `timeout`
(3.2). Allowed in FAULT on purpose, as in the old GUI: after an E-stop or an
alarm the operator must still be able to release a gripper or a clamp (the
ladder, not the core, owns the safety of the outputs). Refused in
`MONITOR_ONLY` (the core writes nothing to a ladder it does not know) and
while a program runs or anything moves (`RUNNING`, `JOG`, `MOVING`: the
program owns the outputs then).

### 5.10 Programs

**Program names** (also CALL targets): not empty, at most 200 bytes, must not
start with `.`, no `/`, no `\`, no control characters; the resolved file must
lie directly inside the programs directory. Anything else is `bad_name`.

**Step object** (API units; every key is always present in data the server
sends; in data the client sends `type` is required and a missing key takes
the default - except the pose of a motion step, see "Validation" below):

| Key | Type | Default | Used by |
|---|---|---|---|
| `type` | one of `step_types` | - | all |
| `name` | string | `""` | all (COMMENT: the text) |
| `joints_deg` | number[6] | zeros | MOVEJ, HOME target; MOVEL: joints at teach time |
| `pos_mm` | number[3] | zeros | MOVEL target position |
| `rpy_deg` | number[3] | zeros | MOVEL target orientation |
| `speed_pct` | int 1..100 | 50 | MOVEJ, MOVEL, HOME, BEND |
| `delay_ms` | int 0..86400000 | 1000 | DELAY |
| `target` | string | `""` | LABEL: its name; JUMP / IF: label to jump to; CALL: program name |
| `io_index` | int 0..15 | 0 | IF (input), WAIT_IN: X index; SET_OUT: Y index |
| `io_state` | bool | true | wanted / written level |
| `timeout_ms` | int 0..86400000 | 5000 | WAIT_IN |
| `offset_mm` | number[3] | zeros | BEND: link6 → die, tool frame (when no `point_ref`) |
| `bend_angle_deg` | number, \|v\| ≤ 360 | 0 | BEND |
| `point_ref` | string | `""` | MOVEJ / MOVEL: global point name, or `"<last point>"` (MOVEL: base on the current pose); BEND: die point |
| `off_pos_mm` | number[3] | zeros | MOVEL pose offset |
| `off_rot_deg` | number[3] | zeros | MOVEL pose offset |
| `off_frame` | `"world" \| "tool"` | `"world"` | MOVEL offset frame |
| `repeat` | int 1..9999 | 1 | CALL |
| `var_index` | int 0..15 | 0 | SET_VAR, IF (var) |
| `var_op` | `"=" "+=" "-="` | `"="` | SET_VAR |
| `var_value` | int -32768..32767 | 0 | SET_VAR operand, IF (var) right-hand side |
| `if_src` | `"input" \| "var"` | `"input"` | IF |
| `cmp_op` | `">" "<" ">=" "<=" "==" "!="` | `">"` | IF (var) |

Validation is that of the file loader (`store/validate.hpp`): MOVEJ / HOME
need `joints_deg` (inside the limits unless bound to a point), MOVEL needs
`pos_mm` and `rpy_deg` - **whenever `point_ref` is empty these keys must be
sent** (`program.step.add`, `program.step.update`; `bad_args` naming the key:
a default would be a move to the all-zero pose). With `merge: true` a pose
the row already holds counts (MOVEJ / HOME / MOVEL rows not bound to a point
hold joints, MOVEL rows also `pos_mm` / `rpy_deg`). `{"type": "MOVEJ",
"point_ref": "P1"}` is a complete step. Every edit answers `stale_rev` before
any other check of its `step` / `index` / `indices`. Two further keys are **read-only** - the server
sends them, and ignores them when a client sends them back:

* `summary`: string, the old table's "Data" column;
* `extra`: object, `{}` normally. A program file written by a NEWER version
  of the old GUI may hold step fields the core does not know. They are kept
  with their row (through update, move and duplicate) and written back on
  save, never interpreted. The same holds for unknown top-level keys and for
  a file `version` above 21, which is kept. `program.open` /
  `programs.read` / `program.get` report this in `warnings`.

**The open program** is one server-side document shared by all clients (the
old GUI's step table). Editing model:

* `program.get` returns the document with its `rev`.
* Every edit command carries the `rev` the client last saw. A different
  current `rev` → `stale_rev`: refetch and retry. A successful edit returns
  the new `rev` and emits `program_changed`.
* Edits are refused while a program runs or anything moves (states: no
  motion only).
* `dirty` is set by an edit and cleared by `program.save` / `program.open` /
  `program.new`.

#### `programs.list`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: `{"programs": [{"name": "A3", "mtime": 1761600000, "size": 2822}, ...]}` sorted by name.

#### `programs.read`
Role viewer · Control no · States any · not audited

Args: `{"name": string}`. Reads a saved program without opening it (CALL
preview). Data: `{"name": string, "steps": [step + "summary", ...], "warnings": string[]}`
(the same step objects as `program.get`). Errors: `bad_name`, `not_found`,
`invalid_file` (text names file, step and field).

#### `programs.delete`
Role engineer · Control yes · States no motion

Args: `{"name": string}`. Deletes the file. If it is the open program, the
document stays open as unsaved: `name` becomes `""`, `dirty` true, `rev`
increments and `program_changed` (reason `programs.delete`) is sent. Data:
`{}`. Errors: `bad_name`, `not_found`, `io_error`. Event `programs_changed`.

#### `program.get`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: `{"name": string, "rev": int, "dirty": bool, "steps": [step + "summary", ...], "warnings": string[]}`
(`warnings`: remarks of the loader, e.g. `"file version 22 is newer than 21 - unknown fields are kept but not understood"`,
`"step 3 (MOVEL 'L003'): unknown field 'blend' kept"`; `[]` normally).

#### `program.open`
Role operator · Control yes · States no motion

Args: `{"name": string, "discard": bool (optional, default false)}`. Loads a
saved program as the open program (validated as a whole: it loads completely
or not at all). Unsaved edits → `unsaved_changes` unless `discard`. Data: as
`program.get`. Errors: `bad_name`, `not_found`, `invalid_file`.

#### `program.new`
Role engineer · Control yes · States no motion

Args: `{"discard": bool (optional)}`. Empty unsaved program. Data: as
`program.get`. Errors: `unsaved_changes`.

#### `program.save`
Role engineer · Control yes · States no motion

Args: `{"name": string (optional: default = current name), "overwrite": bool (optional, default false)}`.
Validates with the loader's rules and writes atomically. Saving under the
current name needs no `overwrite`; another existing name does (`exists`).
Data: `{"name": string, "rev": int}`. Errors: `bad_name` (also: unsaved and
no name given), `invalid_file` ("Not saved: step 3 ..."), `exists`,
`io_error`. Events `program_changed`, `programs_changed`.

#### `program.step.add`
Role engineer · Control yes · States no motion

Args: `{"rev": int, "step": step, "index": int 0..len (optional, default len)}`.
Inserts the step so that it becomes row `index`. Data: `{"rev": int, "index": int}`.
Errors: `stale_rev`, `bad_args` (text names the field).

#### `program.step.record`
Role engineer · Control yes · States MONITOR_ONLY, IDLE, FAULT

Args: `{"rev": int, "kind": "MOVEJ" | "MOVEL", "index": int (optional, default len), "speed_pct": int (optional, default 50), "name": string (optional)}`.
Records the current pose as a new step (the old "Rec J" / "Rec L"): MOVEJ
takes the actual joints (refused with `target_limit` outside the limits),
MOVEL the joints and the tip pose. Default name `P%03d` / `L%03d` with the
number of steps + 1 (as the old GUI, wherever the row is inserted), counted
on until no step of the program has that name. Data: `{"rev": int, "index": int, "step": step}`. Errors:
`no_pose`, `stale_rev`.

#### `program.step.update`
Role engineer · Control yes · States no motion

Args: `{"rev": int, "index": int, "step": step, "merge": bool (optional, default false)}`.
Without `merge` the row is REPLACED: the client sends the complete step
object it got from `program.get`, with its changes - a key that is missing
takes the DEFAULT of the table above, not the previous value. With
`merge: true` only the keys present in `step` change and every other field
keeps its value (`type` may then be omitted). Changing `type` is allowed
and resets nothing. The row's `extra` fields stay with it in both cases.
Data: `{"rev": int}`. Errors: `stale_rev`, `bad_args` (text names the field).

#### `program.step.delete`
Role engineer · Control yes · States no motion

Args: `{"rev": int, "indices": int[] (non-empty, unique)}`. Data: `{"rev": int}`.

#### `program.step.move`
Role engineer · Control yes · States no motion

Args: `{"rev": int, "indices": int[], "delta": -1 | 1}`. Moves the selected
rows up / down by one, keeping their order (the old ▲ / ▼). At the border →
`bad_args`. Data: `{"rev": int, "indices": int[]}` (the rows' new indices).

#### `program.step.duplicate`
Role engineer · Control yes · States no motion

Args: `{"rev": int, "indices": int[]}`. Copies are inserted right after the
last selected row; names get the next free `<base>_<n>` suffix. Data:
`{"rev": int, "indices": int[]}` (indices of the copies).

### 5.11 Run

#### `program.run`
Role operator · Control yes · States IDLE

Args: `{"loop": bool, "loop_count": int 0..9999}` (both optional; default =
the current loop setting; `loop_count` 0 = infinite). Runs the open program
from step 0. Before anything moves the whole CALL tree is loaded and
validated. State → `RUNNING`. Data: `{}`. Errors: `program_error` ("CALL
'x': recursive call (A → B → A)", "... nested deeper than 5 levels", "...
cannot load (...)", empty program), `pause_latched` ("PLC still holds a
paused move (D212.8) - press Stop, then Run again"), start refusals as in
5.6. Result: event `program_finish`.

#### `program.run_to`
Role operator · Control yes · States IDLE

Args: `{"index": int}`. Executes ONLY that step of the open program (the old
"▷ To"), then ends with `"done"`; a CALL counts as one step. Useful to move
to a taught step. State → `RUNNING` with `program.single` true. Data: `{}`.
Errors: `bad_args` (index out of range), `program_error`, `pause_latched`
and the start refusals of `program.run`. Result: event `program_finish`.

#### `program.pause`
Role operator · Control yes · States RUNNING

Args: `{}`. State → `PAUSED` at once. A move in flight is frozen in the PLC
(D124.7; `program.pause.phase` goes `pausing` → `paused`, `hardware` true);
between steps, in DELAY / WAIT_IN and while planning the sequencer just
holds (`hardware` false) and its deadlines shift by the pause time. Data: `{}`.

#### `program.resume`
Role operator · Control yes · States PAUSED

Args: `{}`. With a hardware pause the core waits for "paused and ready"
(D212.9) and sends one resume request; if that does not come within 5 s the
state stays `PAUSED` with `pause.note` "restart not ready - press Resume
again" (or `stop`). State → `RUNNING` when the resume completes. A pause the
PLC cancelled (any stop) ends the run - it is never restarted. Data: `{}`.

#### `program.set_loop`
Role operator · Control yes · States any

Args: `{"loop": bool, "loop_count": int 0..9999}`. Takes effect at the end
of the current pass. Data: `{}`.

### 5.12 Monitor and logs

#### `monitor.registers`
Role viewer · Control no · States all with a PLC link (not DISCONNECTED, CONNECTING) · not audited

Args: `{}`. The live register table; the UI polls it at ≤ 5 Hz while the
table is visible. The command never talks to the PLC itself: the core
refreshes the blocks behind it in the background at ≤ 5 Hz (≤ 2 Hz while a
motion is in progress, so that a watched table does not slow a CT
handshake) and only while somebody polls; `age_ms` says how old the
D100-D126 / D150-D185 values are. Data:

```json
{"t": 1763535802.5, "age_ms": 120.0,
 "rows": [
   {"key": "t.j1", "name": "J1 target", "dir": "W", "address": "D100-101", "type": "FLOAT32", "unit": "deg",
    "raw": "34.7200", "value": "+34.720° (×1)"},
   {"key": "s.status", "name": "Status word", "dir": "R", "address": "D212-213", "type": "DINT", "unit": "bits",
    "raw": "16399", "value": "0b100000000001111"},
   {"key": "b.0", "name": "Servo ON", "dir": "W", "address": "D124.0", "type": "BIT", "unit": "", "raw": "1", "value": "ON"}
 ],
 "last_reject": {"code": 0, "text": "accepted"}}
```

Rows, in this order (the old `PlcRegisterTable` plus the CT block):
targets `t.j1`..`t.j6`, `t.speed`, `t.accel`, `t.decel`, `t.move_type`,
`t.cmd_seq`, `t.heartbeat` (D100-D123); status `s.j1`..`s.j6`, `s.status`,
`s.alarm`, `s.cmd_ack`, `s.hb_echo`, `s.scan` (D200-D221); `j.word` (D126)
and `j.0`..`j.11` (J1+ .. J6−); `b.0`..`b.8` (D124 bits: Servo ON, Start
Move, Stop, Reset Alarm, Manual Mode, Reserved (M211), CT owner (M212),
Pause Req, Resume Req); CT block `c.cmd`, `c.seq`, `c.slot`, `c.ack`,
`c.start_ok`, `c.last_reject` (D150-D155, D180-D185). `raw` and `value` are
display strings formatted by the core; `"—"` when a block could not be read.
Joint rows show the wire value in `raw` and the model value with the
direction factor in `value`.

#### `path.get`
Role viewer · Control no · States any · not audited

Args: `{}`. The most recently planned block (the planned tip path of the 3D
view): Data `{"rev": 57, "label": "5:L005", "joints_deg": [[6], ...], "times_s": [...]}`
- first point = start, `times_s[i]` = planned duration of the SEGMENT that
ends at point i (not cumulative; `times_s[0]` = 0); for a joint move two
points (start, target) with times `[0, 0]`. `{"rev": 0, "label": "", "joints_deg": [], "times_s": []}` when
nothing was planned since the core started. The UI fetches it when
`path_rev` of the state frame changes and draws the tip path by running FK
on its own URDF model.

#### `log.history`
Role viewer · Control no · States any · not audited

Args: `{"limit": int 1..1000 (optional, default 200), "min_level": "info" | "warn" (optional, default "info")}`.
Data: `{"events": [event frame, ...]}` oldest first - the newest `limit`
events of the two history rings (4.2) merged by `seq`; with `min_level:
"warn"` only warnings and errors. Events of source `auth` are included only
for an engineer.

#### `notice.dismiss`
Role operator · Control no · States any

Args: `{"id": int}`. Removes the sticky notice with that id for every
client (`core.notice` goes back to id 0). A stale id (another notice is
showing by now) is ok and changes nothing. Data: `{}`. Event `notice`.

#### `motionlog.start`
Role operator · Control yes · States any

Args: `{}`. Starts recording the three CSV pages (path, track, events).
Data: `{}`. Errors: `busy` (already recording).

#### `motionlog.stop`
Role operator · Control yes · States any

Args: `{}`. Stops recording at once and replies at once; the files (up to
millions of rows) are written in the background: `motion_log.saving` is true
meanwhile and the result arrives as event `motion_log` with
`{"active": false, "saving": false, "ok": bool, "base": ..., "files": [{"name": "motion_20261119_140322_path.csv", "rows": 120, "url": "/api/motion_logs/motion_20261119_140322_path.csv"}, ...]}`
(pages without rows are left out; `ok: false` with the reason in `text`
when writing failed). Data: `{"saving": true, "base": "motion_20261119_140322"}`.
Errors: `bad_state` (not recording), `busy` (the previous log is still
being written). Only the newest 100 sessions are kept on disk
(`motion.motion_log_keep`).

#### `motionlog.list`
Role viewer · Control no · States any · not audited

Args: `{}`. Data: `{"files": [{"name": string, "size": int, "mtime": int, "url": string}, ...]}` newest first.

### 5.13 Settings and users

#### `settings.get`
Role viewer · Control no · States any · not audited

Args: `{}`. Data:

```json
{"settings": {"plc_ip": "192.168.3.250", "plc_port": 502, "plc_unit_id": 1, "plc_auto_connect": false,
              "servo_max_dps": 33.333, "default_speed_pct": 30, "cart_speed_mms_default": 50.0},
 "config": { "...": "the complete effective configuration, read-only (config/core.example.json keys)" }}
```

`config` (file-system paths, key and users file locations, PLC timing) is
returned **only to an engineer**; for every other role it is `{}`.

#### `settings.set`
Role engineer · Control yes · States no motion

Args: any subset of the `settings` keys above (ranges: `plc_port` 1..65535,
`plc_unit_id` 0..255, `servo_max_dps` 1..100, `default_speed_pct` 1..100,
`cart_speed_mms_default` 1..250). All-or-nothing; persisted in
`<data_dir>/settings.json`. Connection settings take effect at the next
connect; the others at once. Data: `{"settings": {...}}`. Event
`settings_changed`.

#### `users.list`
Role engineer · Control no · States any · not audited

Args: `{}`. Data: `{"users": [{"name": "eng1", "role": "engineer", "disabled": false}, ...]}`.

#### `users.add`
Role engineer · Control no · States any

Args: `{"name": string (1..32 of A-Z a-z 0-9 _ . -, not "local"), "password": string (8..128 bytes), "role": "viewer" | "operator" | "engineer"}`.
Data: `{}`. Errors: `exists`, `bad_args`, `io_error`.

#### `users.remove`
Role engineer · Control no · States any

Args: `{"name": string}`. The account's sessions are revoked and its
WebSockets closed. The last enabled engineer cannot be removed
(`last_engineer`). Data: `{}`.

#### `users.set_password`
Role engineer · Control no · States any

Args: `{"name": string, "password": string}`. Sessions of that account are
revoked. Data: `{}`.

#### `users.set_role`
Role engineer · Control no · States any

Args: `{"name": string, "role": string}`. Sessions revoked. `last_engineer`
when it would leave no enabled engineer. Data: `{}`.

#### `users.set_disabled`
Role engineer · Control no · States any

Args: `{"name": string, "disabled": bool}`. Sessions revoked when disabling.
`last_engineer` as above. Data: `{}`.

#### `clients.list`
Role engineer · Control no · States any · not audited

Args: `{}`. Who is connected. Data:
`{"clients": [{"conn": 3, "user": "op1", "role": "operator", "remote": "192.168.3.20:51234", "loopback": false, "since": 1763535700.0, "holds_control": true}, ...]}`.

#### `clients.kick`
Role engineer · Control no · States any

Args: `{"conn": int}`. Closes that WebSocket (close code 1008, reason
`kicked`); if it held the control token, the token is freed and its jog
stopped, exactly as when it disconnects by itself. The client may
reconnect - to keep an account out, disable it. Data: `{}`. Errors:
`not_found`, `bad_args` (the caller's own connection).

## 6. Error codes

### 6.1 `error.code`

| Code | Meaning |
|---|---|
| `bad_request` | (server) frame is not a valid command object / HTTP body invalid |
| `unknown_command` | no such command |
| `unauthenticated` | not logged in (role none) |
| `forbidden` | role too low / operation not allowed for this account |
| `rate_limited` | too many login attempts / too many commands |
| `no_control` | the control token is required |
| `control_held` | another client holds the control token |
| `bad_state` | not possible in the current core state (text names the state) |
| `not_connected` | no PLC link |
| `monitor_only` | the PLC program lacks the protocol marker D212.E: motion and outputs are refused |
| `fault` | the core is in FAULT - `reset` first |
| `bad_args` | missing / unknown key, wrong type, out of range (text names the key) |
| `busy` | another job / session is active; no free WebSocket slot |
| `timeout` | an operation did not finish in time; a motion-starting command waited more than 500 ms before it could run (3.2) |
| `aborted` | stopped by STOP (also: a `stop` arrived while this start was in progress) |
| `plc_lost` | PLC link lost |
| `plc_io` | a Modbus transaction failed |
| `plc_timeout` | no acknowledge from the PLC |
| `plc_rejected` | the PLC refused the command (text carries the Last_Reject code) |
| `estop` | E-stop active |
| `alarm` | PLC alarm present |
| `watchdog` | PLC heartbeat watchdog tripped, not acknowledged |
| `stopping` | PLC stop latch still active |
| `pause_latched` | the PLC holds a paused move |
| `target_limit` | target outside the joint limits or not a finite number (text names the joint) |
| `no_pose` | no joint state / tool pose available yet |
| `planner_unavailable` | MoveIt services not available |
| `plan_failed` | no path / path incomplete / IK failed |
| `motion_timeout` | the servo never reached the target |
| `motion_failed` | CT start refused or block stopped |
| `jog_deadman` | jog ended because keepalives stopped |
| `not_found` | program / point / user / file does not exist |
| `exists` | name already taken (pass `overwrite`) |
| `bad_name` | name not allowed |
| `invalid_file` | file content refused (text names file, entry, field) |
| `io_error` | file system error |
| `stale_rev` | the open program changed since `rev` - refetch |
| `unsaved_changes` | open / new would discard edits - pass `discard` |
| `program_error` | program cannot run (CALL tree, missing label, ...) |
| `calibration` | calibration cannot be computed / saved |
| `last_engineer` | would leave no enabled engineer account |
| `sim_only` | SIM mode is configured but the PLC that answered is not the simulator |
| `not_implemented` | skeleton stub (must not appear in a release) |
| `internal` | unexpected error (a bug) |

`error.text` is always present, in English, written for the operator.

### 6.2 PLC Last_Reject codes (`plc.last_reject`)

0 accepted · 1 Ct_Slot out of range · 2 Ct_Pattern is not 0 or 3 · 3
Ct_Speed below 1 · 4 CT target invalid / outside the axis range · 5 CT arm
refused by the start gate (gate closed, or an axis is still BUSY - D212.D) ·
6 unknown Ct_Cmd · 7 point_move target invalid / outside the axis range ·
8 classic point_move refused: gate closed (manual mode off, module not
ready, forced stop or servo OFF) or a JOG bit / D124.5 is set.

## 7. Robot model files

* `GET /robot/urdf` returns the plain URDF of `robot_mitsu_description`
  (`urdf/robot_mitsu_szgh_2.urdf`; frames `world` → `base_link` → `link1` ..
  `link6`, joints `joint1`..`joint6`).
* Its meshes are referenced as
  `package://robot_mitsu_description/meshes/<name>.STL`. The server exposes
  the mesh directory as `GET /robot/meshes/<name>.STL` (file names are case
  sensitive).
* Resolution rule for the UI: `package://<pkg>/<rest>` → `<packages[pkg]>/<rest>`
  with `packages` from `hello.robot.packages`, i.e.
  `package://robot_mitsu_description/meshes/link1.STL` → `/robot/meshes/link1.STL`.
  With the vendored URDFLoader: `loader.packages = hello.robot.packages`.
* Both routes need role ≥ viewer (cookie or loopback). They are plain GETs:
  the browser sends the session cookie by itself.
* The model frame of the URDF is the frame of every joint value in this API;
  no direction signs are applied on the UI side.

## 8. Versioning

* `v` in every server frame and `api` in `hello` / `/api/version` carry the
  API version: major `1` in `v`, `"1.0"` as text.
* Additive changes (new commands, new keys in `data`, new event codes, new
  keys in the state frame) raise the minor version; clients ignore unknown
  keys and codes.
* Removing or renaming a command or key, or changing a unit, raises the
  major version. A client that sees another major version shows "UI and core
  versions do not match - reload" and does not send motion commands.
