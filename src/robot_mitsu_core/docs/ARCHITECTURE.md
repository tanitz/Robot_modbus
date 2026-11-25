# robot_mitsu_core — architecture and binding decisions

New control system for the Mitsubishi 6-axis cell. Replaces the PyQt GUI
(`gui/gui_main_v1.py`) with a headless C++ core plus a web UI that runs in a
browser, as a desktop app window, and on the 10.1" touch panel.

This file is the contract for everyone working on the system. If something
here is wrong or impossible, write it down in `docs/OPEN_ISSUES.md` — do not
silently deviate.

## 1. What already exists (read before writing code)

| Thing | Where | Role |
|---|---|---|
| PLC program | `plc_v3_4.st` (repo root) | THE ladder. Register map + semantics in its header. Not edited by this project. |
| Reference PLC client | `gui/PLC.py` class `PlcServo` | Proven behaviour (gate sequences, CT engine, handshakes, shadows, heartbeat). Port its semantics. |
| Reference sequencer | `gui/program_ui.py` | 13 step types, retries, pause/resume, validators, file formats. |
| Reference jog / MoveIt use | `gui/Jog_controll.py`, `gui/gui_main.py` | Joint jog, Cartesian jog, go-to-pose, bend, plan handling. |
| Points / variables | `gui/points.py`, `gui/variables.py` | File formats, die-pivot calibration, D1000+ mirror. |
| MoveIt config | `src/robot_mitsu_moveit_config` | group `arm_group`, base frame `world`, pick_ik. |
| Robot model | `src/robot_mitsu_description` | URDF + STL meshes (joint1..joint6). |
| Machine test list | `plc_v3_4_checklist.md` | What the operator verifies on the real cell. |

The old GUI keeps working and is the fallback (how to go back, step by step,
and how the old system's login autostart is switched over:
`docs/HANDOVER_TH.md` sections 7 and 9). Data files stay format-compatible
with it (`programs/*.json`, `variable/global_points.json`,
`variable/variables.json`).

## 2. Decisions (binding)

1. **No PLC changes.** The core speaks the `plc_v3_4.st` register map as is.
   It requires the protocol marker `D212.E`; without it the core connects in
   MONITOR-ONLY mode (reads status, refuses every motion command, says why).
2. **Speed comes from the I/O design, not from new registers:**
   one I/O thread owns the socket; cyclic status read `D200-D221` (22 regs, one
   FC03) and heartbeat; a CT point is 2 writes (`D100-D111`, then `D150-D179`
   in ONE FC16 with Ct_Cmd/Ct_Seq/Ct_Slot/patterns/speeds) + one poll read of
   `D180-D185`; `TCP_NODELAY`; no sleeps longer than 1 ms in handshakes.
3. **One process, C++17, ROS 2 Humble (`rclcpp`)**: package
   `robot_mitsu_core`. HTTP + WebSocket by Boost.Beast (system Boost 1.74),
   JSON by vendored `nlohmann/json.hpp`, crypto by OpenSSL. No other
   third-party dependency. Own minimal Modbus TCP client (FC 01, 02, 03, 05,
   06, 16) — no libmodbus.
4. **MoveIt is a planning service only.** The core calls
   `compute_cartesian_path`, `compute_ik`, `compute_fk` on `move_group` and
   publishes `/joint_states` itself (PLC actuals; simulator actuals in SIM).
   No ros2_control, no mock controller, no trajectory execution through
   MoveIt, no RViz in the default launch. Nothing a third party publishes on a
   ROS topic may move the robot.
5. **PLC simulator** `robot_mitsu_plcsim`: separate package, separate
   executable, a Modbus TCP server that emulates `plc_v3_4.st` (stop latch,
   E-stop input, alarm, heartbeat watchdog, validation + Last_Reject,
   pause/resume, classic point_move, CT table execution in real time, JOG).
   Written from the ST file, NOT from the core's driver, so that it is an
   independent reading of the ladder. Used for automated tests and for the
   operator-facing SIM mode.
6. **Web UI without a build step**: static ES modules served by the core from
   `web/`. Preact + htm (vendored standalone module), three.js + URDFLoader +
   STLLoader + OrbitControls (vendored). No npm, no bundler, no CDN at runtime.
7. **"Desktop app"** = a launcher that opens the UI in a browser app/kiosk
   window (`scripts/robot_mitsu_ui`). No Tauri/Electron.
8. **Safety layering** (each layer must hold on its own):
   PLC (stop latch, watchdog, validation — already there) → core (state
   machine, limit checks, deadman, single controller) → UI (never trusted).
9. **Units at the API boundary**: joints in degrees (model/URDF frame),
   positions in millimetres, orientations as roll/pitch/yaw degrees (sxyz, same
   convention as the old GUI), speed in % (1-100) or mm/s where stated.
   Files keep their existing units (rad, m).
10. **UI language**: English labels (as the current GUI); all text in one
    `web/js/strings.js` table so a Thai table can be added later.

## 3. Process layout

```
browser / kiosk / desktop window
        │  HTTP(S) + WebSocket (JSON)
        ▼
┌──────────────────────── robot_mitsu_core (one process) ────────────────────────┐
│ server/   HTTP static + REST login + WebSocket hub, auth, roles, control token │
│ app/      wiring, config, audit log                                            │
│ seq/      program sequencer (13 step types, pause/resume, CALL, variables)     │
│ motion/   jog (joint, Cartesian), go-to, bend, MOVEL planning via MoveIt       │
│ store/    programs / points / variables: validate, atomic save                 │
│ plc/      Modbus client, I/O thread, PlcDriver (port of PlcServo), heartbeat   │
└───────────────┬───────────────────────────────────────────────┬────────────────┘
                │ Modbus TCP                                    │ rclcpp
                ▼                                               ▼
        FX5U (plc_v3_4.st)  or  robot_mitsu_plcsim       move_group, robot_state_publisher
```

Threads: (1) PLC I/O thread — the only code touching the socket; (2) rclcpp
executor thread; (3) Boost.Asio server thread(s); (4) one worker for the
running motion job (sequencer / CT stream / go-to). Shared state crosses
threads only through the snapshot + command-queue interfaces in the headers.

## 4. Core state machine (authoritative, in `plc/` + `app/`)

```
DISCONNECTED → CONNECTING → MONITOR_ONLY (no D212.E)
                          → IDLE ⇄ JOG
                             IDLE ⇄ MOVING   (go-to, bend, single step)
                             IDLE ⇄ RUNNING ⇄ PAUSED
                          any → FAULT (alarm, E-stop, watchdog trip, PLC lost)
                          FAULT → IDLE only by an explicit Reset / acknowledge command
```

- A command that does not fit the current state is rejected with an error
  code and text; nothing is queued for later.
- `stop` is accepted in every state from every authenticated client (also
  viewers) and always results in `PlcDriver::safeStop()` + job abort.
- PLC lost = no successful status read for 300 ms → FAULT, motion job aborted,
  reconnect in the background. The PLC watchdog stops the axes on its own.
- After E-stop / alarm / watchdog trip nothing restarts by itself.

## 5. Jog deadman (three layers)

1. UI sends `jog.keepalive` every 100 ms while the button/key is held and
   `jog.stop` on release, pointer-cancel, blur, visibility change.
2. Core stops the jog when the keepalive is older than 300 ms, when the
   controlling WebSocket closes, or when control is released.
3. PLC watchdog (heartbeat) stops everything if the core dies.

A jog ALWAYS ends with the control (layer 2). What a running program or
go-to does when the controlling client is lost is the config key
`app.on_control_lost` (`continue` - the default, anyone can still STOP -
`pause` or `stop`; OPEN_ISSUES B3 / FC5, a user decision).

The core's heartbeat thread only beats while the core's main loop is alive
(same idea as `ui_alive()` in `gui/PLC.py`).

## 6. Network API (summary — the full message catalogue is `docs/API.md`)

- `GET /` and static files from `web/`; `GET /robot/urdf`, `GET /robot/meshes/*`
  from `robot_mitsu_description`.
- `POST /api/login {user, password}` → session cookie (`HttpOnly`,
  `SameSite=Strict`, `Secure` when TLS). `POST /api/logout`. `GET /api/session`.
- `GET /ws` WebSocket, JSON text frames:
  - server → client `state` at 20 Hz (joints, tcp pose, PLC flags, core state,
    job/program progress, controller identity) and `event` (log lines, alarms);
  - client → server `{id, cmd, args}`; server replies `{id, ok, error?, data?}`.
- Roles: `viewer` (watch, STOP), `operator` (take control, jog, run, teach,
  outputs), `engineer` (also edit/delete programs and points, settings, users).
- Exactly one client holds the **control token**. Motion commands without it
  are rejected. Token is released on request, on disconnect, or taken over by
  an engineer.
- Loopback clients get the role from config `local_role` (default `operator`)
  without logging in, so the kiosk works after boot. Non-loopback clients must
  log in. The core REFUSES to listen on a non-loopback address unless a users
  file with at least one account exists. Default listen `127.0.0.1:8080`.
- Checks on every WebSocket upgrade: session, `Origin` must match the Host.
  Login is rate-limited. Passwords: PBKDF2-HMAC-SHA256, per-user salt,
  ≥ 200 000 iterations, constant-time compare. TLS optional (cert + key in
  config).
- Every accepted command and every refusal goes to the audit log
  (`<data_dir>/logs/audit-YYYYMMDD.jsonl`: time, user, role, remote address,
  command, result).
- File names from clients (program names, CALL targets) are validated like
  `program_path()` in `gui/program_ui.py` and must resolve inside the programs
  directory.

### 6.1 What this does NOT protect: the PLC network (SEC-3, deployment rule)

Authentication, roles, the control token and the audit log guard the core's
HTTP port only. **The FX5U answers unauthenticated Modbus TCP on port 502**:
any host that reaches the PLC network can write D100-D179 / D122 / D124 or
the outputs directly and bypass all of it (start CT tables, feed the
heartbeat, toggle Y). Therefore, for every installation:

- the PLC network (192.168.3.0/24) is a **separate segment** that only the
  cell PC (and the servo amplifiers) are on - no uplink to the plant network
  or to Wi-Fi;
- the cell PC is dual-homed (PLC segment + Wi-Fi on the development PC): it
  must **not forward** between its interfaces (`net.ipv4.ip_forward = 0`, no
  bridge, no connection sharing, no VPN that routes into the PLC segment);
- the core's port is reachable from another machine only with TLS
  (`server.tls`; the core refuses a non-loopback listen address without it
  unless `allow_insecure_remote` is set) and at least one account;
- on the panel itself the minimum role is `local_role` (API.md 2): roles
  below it do not exist for loopback clients;
- if the FX5U offers an IP filter / remote password for its Ethernet port,
  restrict Modbus clients to the cell PC's address (to be checked in GX
  Works3 - not verified for this CPU).

The operator's version of these rules: `docs/HANDOVER_TH.md` section 12; the
pre-test items: `plc_v3_4_checklist.md` section 0.

## 7. Feature parity with the old GUI (all required)

- Connection: IP / port / unit id, connect / disconnect, auto-connect option,
  SIM / REAL indicator that cannot be missed.
- Monitor: J1-J6 with limit zones, TCP pose, servo / alarm / E-stop / stopping
  / watchdog / pause flags, digital inputs X0-X15, outputs Y0-Y15 (toggle with
  confirm), live register table (targets, status, D124 / D126 bits,
  Last_Reject), message log.
- Joint jog (hold-to-run, speed %), Cartesian jog World / Tool (tap = step
  0.1 / 1 / 10 / 50 mm and 0.1 / 1 / 5 deg; hold = continuous line, auto-extend,
  TCP speed in mm/s), go-to-pose, bend (pivot orbit), go-to-point.
- Points: teach, rename, delete, die-centre pivot calibration.
- Variables D0-D15 with the D1000+ mirror.
- Programs: list / load / save / delete; step table with add / edit / delete /
  reorder; step types MOVEJ, MOVEL, HOME, DELAY, COMMENT, LABEL, JUMP, IF,
  SET_OUT, WAIT_IN, BEND, CALL, SET_VAR; run, run-to-step, loop N / infinite,
  pause / resume, stop; current-step highlight; retries exactly as the
  reference sequencer.
- Motion log (CSV pages as today) on request.
- Stop / Reset alarm.

New in this system: 3D view (live robot from actuals, ghost at target, planned
tip path, actual tip trail, taught points, limit colouring, World / Tool axes),
SIM mode with real-time motion, users / roles / control token, audit log.

## 8. UI layout rules (binding)

- Primary target: 10.1" panel, 1280×800, 16:10, ≈ 5.9 px/mm.
- Sizes are derived from a CSS variable `--mm` (px per millimetre, default from
  a per-device setting stored in `localStorage`, preset 5.9 for the panel):
  normal buttons ≥ 9 mm, hold-to-jog buttons ≥ 12 mm, STOP ≥ 15 mm, gaps
  ≥ 1.5 mm, body text ≥ 2.7 mm, secondary text ≥ 2.2 mm. Controls never shrink
  below these when the window shrinks; the layout re-flows instead.
- Layouts: ≥ 1600 px wide → three columns (program | 3D | panel);
  1000-1599 px → two columns (3D | tabbed panel) — this is the 1280×800 case;
  < 1000 px → one column (3D on top, tabs below); < 600 px → monitor-only.
- A status bar (top) and an action bar (bottom, with STOP at the right end)
  are always visible; STOP is never covered by a dialog, drawer or keyboard.
  No page-level scrolling; long tables scroll inside their own frame.
- No modal that blocks STOP. On-screen numeric keypad / keyboard are in-page
  components.
- Must be verified at 1280×800, 1920×1080, 2560×1440 and 800×1280.

## 9. Repository layout

```
src/robot_mitsu_core/
  CMakeLists.txt  package.xml
  docs/           ARCHITECTURE.md  API.md  OPEN_ISSUES.md
  include/robot_mitsu_core/<module>/*.hpp     public headers = module contracts
  src/<module>/*.cpp                          one static library per module
  test/<module>/*.cpp                         gtest per module
  third_party/nlohmann/json.hpp
  web/            index.html  css/  js/  vendor/
  launch/         robot_mitsu_core.launch.py (args: sim, use_rviz, config)
  config/         core.example.yaml
  scripts/        robot_mitsu_ui (launcher)  robot_mitsu_passwd (user tool)
src/robot_mitsu_plcsim/                       independent simulator package
```

Module ownership is exclusive: an implementer edits only its own module's
`src/`, `test/` and (additively) its own headers. Cross-module requests go to
`docs/OPEN_ISSUES.md`.
