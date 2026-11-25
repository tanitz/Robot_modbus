# Open issues, decisions and deviations

Maintained by everybody: a request that crosses a module boundary, a doubt
about the contract, or anything in `ARCHITECTURE.md` that turns out wrong or
impossible is written here - nobody deviates silently.

Format of a new entry: `### <id> <title>` with **Who / Module / What /
Proposed**. The architect's entries of the skeleton phase follow.

---

## A. Things in ARCHITECTURE.md that are wrong or were changed

### A1 Config file is JSON, not YAML
ARCHITECTURE 9 names `config/core.example.yaml`. The file is
`config/core.example.json` (JSON with `//` comments, parsed by the vendored
nlohmann/json). yaml-cpp is present on the machine through ROS
(`yaml_cpp_vendor`), but ARCHITECTURE 2.3 says "no other third-party
dependency", so JSON was chosen. **User:** say so if YAML is preferred.

### A2 `robot_mitsu_passwd` is a C++ executable, not a script
ARCHITECTURE 9 lists it under `scripts/`. It is built from
`src/server/passwd_main.cpp` and linked against `rmc_server`, so the users
file is written by the same PBKDF2 code that checks it
(`ros2 run robot_mitsu_core robot_mitsu_passwd ...`).

### A3 Eigen is used (privately) by motion/
The die-centre calibration needs a rank-revealing least-squares solve
(SVD). Eigen 3 is a system library that ROS 2 itself depends on; it is used
only inside `src/motion/*.cpp`, never in a public header. Strictly this is
a "third-party dependency" beyond the list of ARCHITECTURE 2.3. Alternative:
a hand-written 6×6 Jacobi solver.

### A4 Additions to the repository layout
Not in ARCHITECTURE 9: `include/robot_mitsu_core/common/` (header-only
shared types, limits, geometry, error codes - complete and unit-tested),
`docs/WEB.md`, `docs/BUILD.md`, `scripts/robot_mitsu_webdev` (static dev
server with the `/robot/*` routes), `scripts/check_headers.sh`,
`scripts/check_web.py`, `scripts/check_web_browser.py`,
`third_party/nlohmann/json_fwd.hpp`.

### A5 The colcon command of the task brief does not run as written
`--log-base` is a global colcon option and must come before the verb:
`colcon --log-base <dir> build --packages-select ... --build-base ... --install-base ...`
(`docs/BUILD.md`).

### A6 "single step" runs as RUNNING, not MOVING
ARCHITECTURE 4 lists "single step" under MOVING. Run-to-step (`program.run_to`,
the old "▷ To") goes through the sequencer exactly like the reference (a
CALL is one step, it can be paused), so the core state is RUNNING / PAUSED
with `program.single = true`. MOVING is used for go-to and bend only.

### A7 A fresh connect would always land in FAULT
While no PC is connected the ladder latches the heartbeat trip (D212.C). By
the letter of ARCHITECTURE 4 every connect would therefore start in FAULT
and need a Reset. Decision (as the reference `_hb_ack_connect`): on an
**operator-initiated** connect (and auto-connect at boot) the driver
acknowledges that trip once the heartbeat runs; the state machine waits in
CONNECTING for up to 2 s meanwhile. A **background re-connect** after a link
loss never acknowledges anything: the state stays FAULT until `reset`.
Switch: `plc.ack_trip_on_connect`.

### A8 `lost_after_ms` equals the Modbus response time-out
"PLC lost = no status for 300 ms" and the reference's 300 ms transaction
time-out mean that ONE lost TCP segment (retransmission ≥ 200 ms) can
already cause FAULT. To be tuned on the machine; the plc implementer may
give the cyclic status read a shorter time-out than commands.

### A9 10 ms status cycle versus the FX5U's Modbus throughput
The FX5U answers one Modbus transaction per END processing (several ms
each). A 10 ms status read plus the 50 ms heartbeat can take a large share
of the link away from a CT handshake (2 writes + ≥ 1 poll per point). The
driver therefore reads the status at most every `status_period_busy_ms`
(20 ms) while commands are queued, and reports the measured periods in
`IoStats`. The real numbers need a measurement on the PLC.

### A10 ONE write for a CT command relies on ladder VERIFY item 13
ARCHITECTURE 2.2 puts Ct_Cmd, Ct_Seq, Ct_Slot, patterns and speeds in one
FC16 (D150-D179). That is only safe if the PLC applies a multi-register
write within one scan (item 13 of the ladder's own VERIFY list - not yet
verified on the machine). Fallback switch `plc.ct_single_write: false` =
the reference's order (Ct_Seq last, own write).

### A11 "Origin must match the Host" is not enough (ARCHITECTURE 6)
With DNS rebinding both headers carry the attacker's name, the check passes
and a hostile page in a browser on the core host is a loopback operator.
Replaced by a **Host allow-list** applied to every request (IP literal of
the accepted connection, `localhost` on loopback, names from
`server.hostnames`; else 421) and an Origin check against that list
(`server/static_files.hpp hostAllowed / originAllowed`, API.md 2).

### A12 Loopback trust needs an off switch (ARCHITECTURE 6)
"Loopback clients get `local_role`" is wrong behind a same-host reverse
proxy, an SSH forward or a container port map: every remote client is then
a loopback peer. `local_role` accepts `none`; a request with a proxy header
is never treated as loopback; forwarded-for headers are never trusted.

### A13 Commands do not run on the server's I/O threads (ARCHITECTURE 3)
"Boost.Asio server thread(s)" execute no command: there is a command pool,
an urgent lane for `stop` / `jog.stop` / `POST /api/stop`, one auth thread
for password hashing, and an app "connector" thread (PLC connect, motion-log
files). Otherwise one slow command delays everybody's STOP
(`server/command_handler.hpp`, `app/core_app.hpp`).

### A14 ROS traffic is restricted to the machine
ARCHITECTURE 2.4 ("nothing a third party publishes may move the robot")
cannot hold on an open DDS domain: TF feeds the start pose of jog / bend /
teach and the planning services return the path that is executed. The
launch file sets `ROS_LOCALHOST_ONLY=1` (argument `ros_localhost_only`), the
tool pose is cross-checked against FK of the PLC joints
(`motion::verifiedTipPose`), a planned path must start at the PLC actuals
(`runCtPath` plan-start guard) and a second `/joint_states` publisher blocks
pose-dependent commands (`moveit.conflict`).

### A15 The fast core meets ladder windows the 100 ms GUI never saw
From the simulator implementer's reading of the ST file (section "From
plcsim", P2.1 / P2.3 / P2.4 / P2.5), now part of the contract:
* 80 ms CT-release hold without a status bit → `Plc::startBlocked()` reports
  `stopping` for `reg::kCtReleaseSettleMs` after `ctOwner(false)`;
* a start while an axis is still BUSY is acknowledged and lost / partial →
  "start only from rest" (`kPreStartSteadyMs`, motion_jobs.hpp);
* an unacknowledged point_move stays queued in the ladder → `moveJoints`
  sends `Plc::stop()` when it gives up.
The other P2 items are open for the plc / motion implementers (E2 below).

---

## B. Decisions taken where the documents left a choice

### B1 Go-to-pose no longer plans a collision-checked joint path
The old GUI sent a MoveGroup goal (planned, collision-checked joint
trajectory) and replayed the plan as a CT block. MoveIt is now a planning
*service* only (ARCHITECTURE 2.4), so `move.pose` is: IK (collision-checked
goal state) + a classic joint move - the path between is the servo's joint
interpolation and is **not** collision-checked - or, with `linear: true`, a
straight line through `compute_cartesian_path` (collision-checked along the
line). The old "Plan + Execute in RViz → auto-run on the robot" path is
gone by design. **User:** confirm that this is acceptable.

### B2 AUTO / MANUAL mode is gone
The old GUI's Mode button (CT ownership held while in AUTO) is replaced by
the core state machine: CT ownership is taken per motion and released after
it; jog and run exclude each other through the states.

### B3 What a lost controller means for a running program
Jog stops when the controlling WebSocket closes or control is released
(ARCHITECTURE 5). A running **program or go-to keeps running** without a
controller; anyone can STOP, an operator can take the free token to pause /
resume. Alternative: pause or stop the run on disconnect. **User:** choose.
**Update (final round, SAF-6 / FC5):** the choice is now a config key,
`app.on_control_lost: "continue" | "pause" | "stop"` (default `continue` =
the behaviour described here). All three were run end to end against the
simulator (INTEGRATION.md 8, scenarios s20). Measured for `continue`: a
`move.joints` kept moving after the holder's socket had closed; a STOP frame
sent on that socket AFTER its close frame is discarded (SV4), so only
another client or `POST /api/stop` stops it - the UI falls back to the POST
by itself. The DEFAULT is still the user's decision (HANDOVER_TH.md 14);
the panel test is `plc_v3_4_checklist.md` N21.

### B4 Cartesian tap has no deadman
A tap (`mode: "step"`) completes its step size by itself, as in the
reference - up to 50 mm / 5° continue after the finger is lifted. The API
now ENFORCES that bound (`step` ≤ 50 mm / 5°, `kCartStepMaxM/Rad`); the
first draft accepted up to 600 mm / 90° without a deadman. It is
ended early by `jog.stop`, STOP, a control release or the WebSocket closing.
The deadman (keepalive 100 ms / 300 ms) applies to joint jog and Cartesian
hold. Alternative: require the button to stay pressed for a step too.

### B5 Role assignment per command
Derived from ARCHITECTURE 6, with these readings: *teach* a point (new or
update) = operator; rename / delete a point = engineer; *open* a program
and run it = operator; edit / record steps, save, delete programs, new =
engineer; variables and outputs = operator; `reset` = operator with the
control token; user management = engineer, no control token needed; `stop`
= everyone. With the default `local_role: operator` the panel cannot edit
programs without logging in as an engineer (the user badge of the status
bar opens the login also on the panel). `plc.connect` with a new ip / port /
unit id needs an engineer, like `settings.set`; an operator connects with
the stored settings. Full table: `app/command_table.hpp` (mirrored for the
UI in `web/js/command_table.js`, kept identical by a unit test).

### B6 MONITOR-ONLY writes nothing
Without D212.E the driver only reads: no heartbeat, no variable mirror, no
outputs, no reset. The one exception is STOP (never refused). Alarm /
E-stop are shown as flags but the state stays MONITOR_ONLY (there is
nothing the core could stop or reset).

### B7 Not ported from the reference
* the old-ladder pause protocol (D124.7 / .8 held for 100 ms) - without the
  marker the core is monitor-only;
* the SIM loopback inside `PlcServo` - SIM is the separate simulator;
* Follow mode remains removed; `ct_run_trajectory` is in the `Plc`
  interface (ported) but no command uses it (go-to uses point_move or the
  CT stream);
* the RViz goal-marker read-out and the plan capture from
  `display_planned_path`.

### B8 Sequencer is blocking code on the worker, not a 100 ms tick
Same semantics, messages and retry ladder as `program_ui.py`, but polls
are 10-20 ms. Pause is handled by `motion::PauseCoordinator` on the worker
thread (the race "pause click while the CT block arms" of the reference
cannot occur). `vars.set` is refused while RUNNING (the reference allowed a
manual edit during a run); allowed while PAUSED.

### B9 The open program is one shared server-side document
Step edits are commands with an optimistic revision (`rev`, `stale_rev`).
There is no per-client draft and no merge. Loop settings live in the core
and are not persisted.

### B10 Data directory shared with the old GUI
Default `paths.data_dir` is `~/Robot_mitsu`, so the core reads and writes
the same `programs/`, `variable/global_points.json` and
`variable/variables.json` as the old GUI. The two must not run at the same
time (each caches points / variables in memory and would overwrite the
other's changes; both would also publish `/joint_states` and talk to the
PLC).

### B11 Program-name rule is an approximation of `str.isprintable()`
The C++ rule refuses ASCII control characters, DEL and the C1 controls; the
Python rule also refuses every other non-printable Unicode code point
(zero-width space, private use ...). A name with such a character would be
accepted by the core and refused by the old GUI.

### B12 Audit exceptions
Successful `jog.keepalive` (10 Hz) and read-only commands are not written
to the audit log; everything else and every refusal is - identical refusals
(same connection, command, error code) at most once per second, with a
`repeats` counter, so that a viewer cannot fill the disk. Jog start / stop
are audited (one line per button press). The newest 90 daily files are
kept (`server.audit_keep_days`).

### B13 Web
* three.js 0.160.0 (the last release line that still falls back to
  WebGL 1) because the panel's GPU / browser is unknown.
* The vendored URDFLoader has the Collada branch removed (STL only).
* `/robot/urdf` and `/robot/meshes/*` need role ≥ viewer; `web/` itself is
  public (the login page must load).
* Tap-versus-hold (280 ms) is decided in the UI, as in the old GUI.

### B14 Simulator test hooks
`robot_mitsu_plcsim` exposes test registers D9000-D9023 (state mirror) and
D9100-D9126 (hooks) that do not exist on the real PLC. Tests use them. The
core reads exactly ONE of them, once after every (re)connect: the magic
D9000 (`Plc::isSimulator()`), to show SIM / REAL from what is really on the
wire instead of from a config flag. A SIM-mode core refuses a peer without
the magic; a REAL-mode core that finds it shows SIM and raises a notice. The
FX5U answers such a read with a Modbus exception or with whatever its D9000
holds (**C7**: confirm on the machine that it is not 0x5349).

### B15 Digital outputs: allowed in FAULT, not while something moves
`io.set_output` is accepted in IDLE, PAUSED and **FAULT** (old GUI parity:
after an E-stop or alarm a gripper / clamp must still be releasable; the
ladder owns output safety). It stays refused in MONITOR_ONLY (B6) and in
JOG / MOVING / RUNNING - the old GUI allowed a manual toggle during a run,
here the program owns the outputs while it runs. **User:** say so if manual
outputs during a run are needed.

### B16 `reset` stays a synchronous command
A review asked for "reply at once, result as an event". Kept as it is (the
reply names the cause still present, which is what the operator needs):
with the command pool and the urgent lane a `reset` that waits up to 1 s
delays only later ordinary commands of its own connection, never a STOP.
`plc.connect` and `motionlog.stop` (which can take much longer) do reply at
once and finish in the background.

### B17 A newer program file is kept, not downgraded
Unknown step fields, unknown top-level keys and a `version` above 21 (a
file written by a later old GUI) survive open / edit / save
(`Step::extra_json`, `Program::extra_json`, `Program::version`); the UI
gets `warnings`. A review also asked for an explicit `overwrite` before
saving such a file - not done: nothing is lost by the save.

### B18 No maximum hold time for a jog button
A review asked to stop keepalives after 60 s without a pointer event. Not
done: a slow jog over a long travel is legitimate and a mouse held still
produces no events. The release is heard on `window` as well as on the
button, the button is never natively disabled, and layers 2 and 3 of the
deadman cover a browser that stops delivering events.

### B19 Password hashing cost
New hashes use 600 000 PBKDF2-HMAC-SHA256 iterations (the first draft said
210 000, which is the figure for SHA-512); entries with ≥ 200 000 still
load and are re-hashed at the next login. A login then costs a few hundred
ms on the panel PC - on a thread of its own.

---

## C. To verify on the real machine / with the user

### C1 X / Y numbering
The API and the UI use indices 0..15 = Modbus address 0..15, labelled
X0..X15 / Y0..Y15 like the old GUI. FX5 X / Y devices are numbered in
OCTAL (X0-X7, X10-X17): index 8 is device X10. Should the UI show the
device names (X10..X17) instead?

### C2 TLS when listening beyond loopback
With `listen_address` not loopback and `tls: false`, passwords and the
session cookie cross the network in clear text. DECIDED (safe default): the
core refuses that combination unless `server.allow_insecure_remote` is set;
with it the UI shows a permanent warning (`hello.insecure`). **User:** set
the flag if a plain-HTTP panel on the plant network is wanted.

### C3 move_group without controllers
The launch file starts move_group from `robot_mitsu_moveit_config` with no
ros2_control node. `moveit_simple_controller_manager` may log that its
controllers are missing; planning services do not need them. To be checked
by the server+app implementer when the launch is first run
(`use_rviz:=true` helps).

### C4 TF latency of the tool pose
`tcp` comes from TF (robot_state_publisher fed by the core's own
`/joint_states` at 50 Hz), as in the old GUI: 20-40 ms behind the joints.
Teach / record take joints from the PLC snapshot and the pose from TF at
the same moment - at rest this is exact. RESOLVED differently: every pose
that is stored or moved to goes through `motion::verifiedTipPose()`, which
accepts the TF pose only when it agrees with `compute_fk` of the PLC joints
(2 mm / 0.2°, re-checked for 300 ms). Teach therefore needs move_group to
be up (`planner_unavailable` otherwise). The tolerances are a first guess:
to be confirmed on the machine.

### C5 Jog buttons and the panel browser
The deadman relies on pointer events, pointer capture and
`visibilitychange` in the kiosk browser. To be tested on the real 10.1"
panel (multi-touch, palm, screen blanking). Test list for the panel:
* a hold of 10 s with one finger: no long-press menu, no text selection, no
  pan (`contextmenu` is suppressed and is NOT a release; `touch-action:
  none`);
* a second finger on another jog button while one is held: ignored;
* the finger slides off the button while held: the jog STOPS once the
  finger is more than 4 mm outside the button; within 4 mm it continues
  (decided by the integrator 2026-11-19, see WA1 / WEB.md 3.3);
* screen blanking / app switch during a hold: the jog stops;
* keyboard `Space` hold on a focused jog button and focus change (Tab):
  the jog stops;
* STOP while the WebSocket is down (pull the network of a remote panel):
  the HTTP fallback or the "STOP NOT SENT" banner appears within 1 s.

### C6 Units of the speed word for a Cartesian jog
As in the reference, D112 is set to the block's peak joint speed in % so
that the register stays consistent; the CT segments carry their own speeds.

### C7 D9000 on the real FX5U
`Plc::isSimulator()` reads D9000 once per connect (B14). Confirm on the
machine that the FX5U answers with an exception or a value other than
0x5349, and that an exception response does not disturb its Modbus server.

### C8 Tolerances introduced without a machine measurement
`kPoseAgreeM/Rad` (2 mm / 0.2°), `kPreStartSteadyMs` (40 ms),
`reg::kCtReleaseSettleMs` (120 ms), `kMoveJDropCheckS` (2 s),
`kStaleCommandMs` (500 ms), the keepalive reply time-out of the UI
(250 ms). All are constants in one place each; tune on the cell.

---

## D. Requests from implementers

### D1 To the simulator implementer: three contract additions (review round 2)
Added to `src/robot_mitsu_plcsim/README.md` after the first hand-out; the
implementation that existed then did not have them:
* `reboot` (stdin) / D9113: PLC power cycle - section "Power cycle";
* D9114-D9125 + D9126: the Modbus form of `pos` (teleport), so that a test in
  another package needs nothing but a socket;
* D9000 must answer from the first scan on, also with `--old-ladder` and
  while frozen (the core's SIM / REAL check).
Already matching: the stroke limit (assumption M9) and its `EVT`. The note
on `--time-scale` versus the heartbeat watchdog is documentation only.
`--no-stroke-limit` (proposed by a review) was NOT added: the limit equals
the ladder's own target limits, so no valid target lies beyond it.

---

## From plcsim

Notes of the `robot_mitsu_plcsim` implementer (independent reading of
`plc_v3_4.st`; nothing under `src/robot_mitsu_core/` except this file and
ARCHITECTURE 2.5 was read). Every "trait" below is pinned by a test named
`Trait...` in `src/robot_mitsu_plcsim/test/`; the module assumptions are in
the simulator's README, section "Model assumptions".

### P1 Where the simulator README and the ST file disagree (the ST file won)

* **Classic point_move is not synchronised.** README: "the axis with the
  longest travel runs at Common_Speed, the others scaled to arrive
  together". Section 15 writes the SAME `Common_Speed_Cmd` into
  positioning data No.2 of every axis and starts six independent 1-axis
  positionings (identifier `H0100` = ABS Linear 1). The simulator does that:
  short axes arrive first, the path in joint space is not a straight line.
* **No JOG lock-out during CT.** README lists "lock-out during pause / CT /
  inhibit". `M500` has no term for D124.6; `(NOT M_MoveJ_Busy OR
  M_JOG_Active)` is TRUE whenever a JOG bit is set. A JOG bit written while
  a CT block runs is accepted; only the module refuses it, and only on axes
  that are operating - an axis the block does not move is jogged.
* **Heartbeat limit.** The trip comes after 126 stale scans plus one scan
  (`HB_Stale_Count > 125`, evaluated one scan later in section 3.5), and
  D212.C one scan after `M_HB_Alive` fell (section 17 runs before 20).

### P2 Ladder behaviour the core should know (not simulator choices)

* **P2.1 Section 24 takes "BUSY" for "accepted my start".** (a) An arm
  while all six axes are still BUSY (previous block, or a classic move)
  drops `Ct_Start_Hold` on the arm scan: no start bit is ever raised,
  `Ct_Start_OK = 1`, the block never runs. (b) An arm while ONE axis is
  still BUSY from the previous block: one scan later the other five are
  BUSY from the new start, the hold sees six BUSY bits and ends, the
  straggler never starts the new block (partial-axis block, the v2.8
  symptom). The note C3 "consecutive blocks arm while BUSY of the previous
  block is still settling" describes exactly this situation. The core should
  arm only when its own view says all axes are at rest (D200-D211 steady),
  and treat "Ct_Start_OK = 1 but nothing moves" as possible.
* **P2.2 Section 24 raises a start bit again.** While the hold waits for a
  straggler (an axis that never shows BUSY - zero travel, note C4), an axis
  that has already FINISHED gets `IF NOT BUSY THEN start := TRUE` again: a
  new rising edge, the table runs a second time from No.1. Happens when the
  block is shorter than the hold (50 scans = 200 ms). Reproduced with
  `PLCSIM_ZERO_TRAVEL_BUSY=0`.
* **P2.3 point_move inside the CT release hold is lost.** For 20 scans
  after D124.6 fell, section 23 holds `[Cd.180]`. Section 15 does not look
  at `Ct_Cleanup_Cnt`: a point_move in that window is acknowledged
  (`Cmd_Ack`, D124.1 cleared, `Last_Reject = 0`) and its one-scan start
  pulse is refused by the module. Wait >= 20 scans (80 ms) after releasing
  CT ownership before a point_move or a JOG.
* **P2.4 point_move while the axes are BUSY is acknowledged and ignored.**
  `M501` has no BUSY term. The module ignores a start on an operating axis;
  idle axes do start. The acknowledge does not mean the move runs.
* **P2.5 A point_move the second gate holds back stays queued.** With servo
  OFF, manual mode off or module not ready (and also while a JOG bit is
  set, D124.5 = 1 or D124.6 = 1) the request is neither refused nor
  dropped: D124.1 and the unacknowledged `Cmd_Seq` stay, D212.4 shows it,
  and the move starts on the scan the gate opens - e.g. on Servo ON. The
  core must clear D124.1 itself when it gives up on a request, or send STOP.
* **P2.6 E-stop: PLC READY drops at once.** `U1\G5950.0 := X0` is
  unconditional, while sections 3.5 / 6 keep the servo ON for a controlled
  stop. What the real module does on PLC READY OFF during operation (its
  own stop, possibly an axis error) decides the real sequence. The
  simulator: same deceleration, no error, and READY (D212.0) is 0 while the
  E-stop is pressed.
* **P2.7 Negative Common_Speed becomes 0**, not 10 (the default applies
  only to exactly 0): JOG speed and No.2 command speed are then written as
  0. The simulator answers with an axis error (1A40H) -> alarm stop.
* **P2.8 `M_Pause_Allow` survives "servo OFF while paused".** Section 13.5
  drops the latch but not the allow bit. A later JOG can then be paused and
  its Resume writes `[Cd.6]` to all six axes; whether the axes of the old
  paused move restart depends on the module forgetting "Stopped" at servo
  OFF (the simulator forgets it).
* **P2.9 A pause on a JOG latches** (when the last positioning ended
  normally) and stays until Resume or STOP; its Resume writes `[Cd.6]`
  although nothing is restartable (VERIFY 8 applies on every such resume).
* **P2.10 Power-up** always shows one stop-latch trigger and D212.C / D212.B
  (the heartbeat is stale at scan 1). While the heartbeat is stale every
  new `Cmd_Seq` is acknowledged at once (cancel block).
* **P2.11 Alarm_Code** is read from a 16-bit word; a code >= 8000H reads as
  a negative DINT in D214-D215 if GX Works3 sign-extends.
* **P2.12 Text of the ST header still says** `Ct_Pattern: 3 = 'H C001',
  0 = 'H 0001'` (register map, D156); the code writes `H0103` / `H0100`.

### P3 Module behaviour the simulator had to assume (verify on the machine)

BUSY after `[Cd.180]` inside a continuous-path table (three selectable
readings, `PLCSIM_CT_STOP_BUSY`); BUSY of a zero-travel start
(`PLCSIM_ZERO_TRAVEL_BUSY`); `[Cd.6]` cleared by the module and harmless on
an axis with nothing to restart; a start while `[Cd.180]` is ON refused
without an axis error; "Stopped" kept through a second `[Cd.180]`; READY
following PLC READY. With `PLCSIM_CT_STOP_BUSY=until_abort` (BUSY stuck ON
after a STOP inside a CT block) P2.1(a) makes the NEXT CT arm a silent
no-op until a point_move or JOG has cleared BUSY - worth a test of the
core's CT time-out handling.

---

## E. Review round 2 (architect's successor)

Two independent reviews of the skeleton produced 48 findings; all but the
parts listed under E1 were taken into the contract (headers, API.md, WEB.md,
the web skeleton, CMake, the simulator README).

### E1 Review proposals that were NOT adopted (and why)
* `reset` as "reply at once + event" - B16.
* `overwrite` to save a newer-version program file - B17.
* 60 s limit for a held jog button - B18.
* `server.local_plain_port` (plain HTTP next to TLS for the kiosk) - not
  needed: `robot_mitsu_ui` probes `https://` when `http://` does not answer.
* excluding `web/js/mock` from the install - `robot_mitsu_webdev` must work
  from an installed tree; instead the UI honours `mock=1` only where no real
  core answers, and the core never serves `js/mock/*`.
* "`joint_states_conflict` also for a second TF publisher" - tf2 cannot name
  the publisher of a transform; the FK cross-check covers a foreign TF.
* `--no-stroke-limit` for the simulator - D1.
* `RMC_LOWER_REAL` defaulting to OFF - the default is ON (an unflagged build
  must test against the real lower modules); parallel implementers pass
  `-DRMC_LOWER_REAL=OFF` (BUILD.md 2).

### E2 Open points for the implementers
* **plc**: `IoStats` are now part of the state frame (`plc.io`) - measure
  A8 / A9 with them. `Plc::monitor()` replaces the blocking `readMonitor()`.
  P2.2, P2.6 - P2.12 of "From plcsim" are not reflected in any header: read
  them before writing the CT stream and the gate sequences.
* **motion**: REQUIRED TESTS in `job_runner.hpp` and `jog_controller.hpp`
  (STOP against a start); `verifiedTipPose`; the plan-start guard; "start
  only from rest"; the drop check after a pause (`kMoveJDropCheckS`).
* **seq**: built ONLY on `SequencerDeps` (fixture in
  `test/seq/test_seams.cpp`); result precedence through
  `motion::abortCause`.
* **server**: the command pool / urgent lane / auth thread; the Host
  allow-list; slot and connection limits; depth-limited parsing; the
  session life-cycle (`alive`, `touch`, `revokeUserExcept`).
* **app**: STOP SEQUENCE and CONNECT SEQUENCE of `core_app.hpp`; the two
  event rings; `path.get`; `notice.dismiss`; `clients.*`; staleness check;
  REQUIRED TEST there. An end-to-end test `program.run` with a MOVEL
  against `robot_mitsu_plcsim` is possible with
  `test/support/toy_kinematics.hpp` and `CoreAppOptions::planner / pose`.
* **web A**: everything of WEB.md 6 beyond the skeleton frame (login /
  logout / change-password UI, notice banner, device scale, the real mock).
* **web B**: `canSend` / `canJog` for every control; `ctx.actions`; the
  fixtures file.

### E3 Not verified in this round
* The launch file was checked for syntax, its arguments
  (`--show-args`) and the `ROS_LOCALHOST_ONLY` expression only; nothing was
  launched (no implementation exists to launch).
* `scripts/robot_mitsu_ui` was syntax-checked; its `https://` probe and the
  Chromium flags need a real kiosk.
* The CSP `connect-src` with explicit `ws://<host>` / `wss://<host>` is
  specified, not tested (there is no server yet).

---

## plcsim (follow-up)

Notes of the second `robot_mitsu_plcsim` implementer, 2026-11-19. Same
independence rule as "From plcsim": only the ST file, the simulator README
and the docs were read. Tests named below are in
`src/robot_mitsu_plcsim/test/`.

### PF1 D1 is implemented (2026-11-19)
`reboot` / D9113, D9114-D9125 + D9126, D9000 from the first scan on (also
`--old-ladder`, also frozen). Details the README left open are in its
section "Model assumptions"; three of them matter to a client:
* **Stop latch after a power cycle.** README "Power cycle" says "no stop
  latch". The restarted ladder does what every fresh start of
  `plc_v3_4.st` does (P2.10): the stale heartbeat of scan 1 triggers the
  latch, D212.B reads 1 for the first 10 scans (40 ms), then 0. The ST file
  won. D212.C stays until STOP / Reset with the heartbeat alive.
* **The first scan runs inside the reboot**, before the connections are
  closed: the first read after a re-connect already shows D212.E.
* **Teleport bound.** `pos`, D9126 and `--start` refuse |position| > 21474
  deg (the module's DINT feed value) besides NaN / INF: D9126 = 2.

### PF2 Correction of P2.5 and P2.7 (2026-11-19, ST file of 02:34)
* **P2.7 no longer holds.** Section 4 now reads `IF Common_Speed < 1 THEN
  Common_Speed := 10`: a negative value moves at 10 % like a 0. The old
  test was replaced by `PointMove.NegativeCommonSpeedMovesAtTheDefault...`.
* **P2.5 no longer holds for the second gate.** A point_move that finds
  manual mode off, the module not ready, the forced stop active or the
  servo OFF is REFUSED: `Last_Reject = 8`, D124.1 cleared, `Cmd_Ack` not
  advanced, the sequence remembered; nothing starts on Servo ON
  (`PointMove.GateClosedIsCode8...`, `PointMoveGate.*`). The sentence in
  brackets of P2.5 is still true: while a JOG bit, D124.5 or D124.6 is set
  the request is neither refused nor dropped (first gate, `M501`).
* The two stale-code clean-ups (start inhibit, pause) clear 7 or 8.
* `robot_mitsu_plcsim/README.md`, "What must be emulated": "default 10" for
  section 4 and "refusal with `Last_Reject = 7`" for section 15 are now
  incomplete; the additions are under "Model assumptions / Ladder revision"
  (that part of the README is not mine to rewrite).

### PF3 Ladder behaviour around code 8 the core should know
* **PF3.1 The target check comes first.** Invalid target AND closed gate =
  code 7, not 8.
* **PF3.2 "Keeps code 8" depends on D184 itself.** A re-submitted refused
  sequence reads 8 only while `Last_Reject` still holds 8 and the target is
  valid. After any CT command in between (it writes its own code, 0 when
  accepted) the same sequence is refused with **7** although target and
  gate are fine (`PointMove.TraitResubmittedCode8SequenceReads7...`). Take
  7 / 8 on a re-submitted sequence as "refused", nothing more.
* **PF3.3 D212.4 shows a refused request for one scan** (it is `M126`, the
  copy decoded in section 1), then 0.
* **PF3.4 A STOP "acknowledges" a refused sequence.** The cancel block
  writes `Cmd_Ack := Cmd_Seq` on every scan of a start inhibit, with or
  without D124.1. After a refusal (7 or 8) any later STOP / E-stop /
  heartbeat trip makes `Cmd_Ack = Cmd_Seq` while D184 still reads the code
  (`StopLatch.DropClearsAnOldCode8`). Read `Last_Reject` before taking the
  acknowledge for "started".
* **PF3.5 A request held by the CT owner bit is lost on release.** A
  point_move sent while D124.6 = 1 waits; on the scan D124.6 falls section
  15 starts it and section 23 raises the stop bits for its 20-scan hold:
  acknowledged, `Last_Reject = 0`, the module refuses the start
  (`PointMove.TraitRequestHeldByTheCtOwnerBit...`). Same family as P2.3.
* **PF3.6 Speed 0 is still reachable.** `Speed_Per_Pct := Max_Speed_Reg /
  100` is an integer division: D132 = 1..99 gives factor 0, every JOG and
  No.2 speed becomes 0 (simulator: axis error 1A40H -> alarm stop). A
  client that writes D132 must write 0 or >= 100.

### PF4 Text of the ST file (for its author)
* Register map, D184-D185: lists the codes up to 7; code 8 is only in the
  set C notes at the top.
* Set C notes and the section 13 comment still say a drop "clears a code
  7"; the code clears 7 or 8.
* `PLC_Scan_Counter` is declared `VAR_GLOBAL_RETAIN` (header and section
  19): on the real PLC D220 may go on counting over a power cycle, and
  which D devices survive at all is a CPU parameter (device latch range).
  **To verify on the machine**, next to C7. The simulator clears D0-D8999
  as its README says (`PLCSIM_RETAIN_SCAN_COUNTER=1` keeps D220-D221). The
  core must not use "D220 jumped back" to detect a PLC power cycle.

### PF5 SIM-mode motion: what was measured and changed
Position / speed traces, one sample per module cycle (4 ms), default 400
deg/s^2, pinned by `test_motion_profile.cpp` (also at 100 and 2000):
* JOG 1 / 10 / 25 / 50 / 100 %: cruise 0.333 / 3.333 / 8.333 / 16.667 /
  33.333 deg/s exactly, ramps of 1.6 deg/s per cycle, 1 s hold = 1 s x
  speed of travel. Classic 60 deg at 100 %: 1.876 s (d/v + v/a = 1.883).
* CT, 40 x 150 ms straight joint line: constant speed through all 39 slot
  boundaries, 6.020 s for a 6.000 s plan. 60 x 100 ms curved: 6.020 s, at
  most 0.1 deg off the time plan. 99 x 20 ms: 2.09 s for 1.98 s. No speed
  jump above one ramp step except the cycle an axis arrives (it reports
  speed 0 at once).
* Over Modbus in real time (10 ms polls of D200-D211, drip-fed 40 x 100 ms
  block): 4.03 s for 4.00 s, no poll without movement inside the block.
  A speed computed from two 10 ms polls ripples by +-20 % (2 or 3 scans
  per poll) - the scan raster, the same on the real CPU; smooth it in the
  UI if a speed is ever shown.
* **Changed:** a JOG into a stroke limit used to hit it at full speed and
  stop dead; it now decelerates onto the limit (assumption M9).
* **Model trait for motion / plc (to verify on the machine):** nothing
  synchronises the six 1-axis tables, so a CT point with ZERO travel for
  one axis takes that axis no time. An axis that rests for some segments
  in the middle of a block runs ahead: in the 60-segment test path an axis
  with an 18-segment rest finished 1.8 s before the others
  (`CtProfile.ModelTraitAxisWithZeroTravelSegmentsRunsAhead`). The end
  point is right, the joint path between is not the planned one. A CT
  stream should not contain a segment in which an axis that moves again
  later has exactly zero travel (e.g. give it its share of the dwell by
  splitting the block there).
* **New option `--accel X`** (deg/s^2, wins over `PLCSIM_ACCEL_DEG_S2`); not
  in the contract table of the simulator README. If SIM mode should ramp
  like the machine, the launch file can pass it once the real value is
  known - nobody has measured the cell's acceleration yet.

### PF6 Simulator stdout / state file no longer written by the scan thread (2026-11-19)
Addition to PF5 ("no poll without movement" was one quiet run). With nine
builds running on the machine and `--state-file ... --state-ms 10` one
real-time trace showed 25 consecutive 10 ms polls without movement (250 ms)
followed by a jump: the scan thread wrote the state file and the `EVT`
lines itself and stood still with the disk / the pipe. An output thread
does that now (`runtime.cpp`); a parent that never reads stdout no longer
stops the simulated PLC (`Process.UnreadStdoutDoesNotStallTheScan`). In six
runs afterwards (load 7) the longest gap was 40 ms, each together with a
late poll of the measuring client - host scheduling, not the simulator.
Visible to whoever parses the simulator's stdout: lines are in PLC order
(a command's reply comes after the events of earlier scans, before the
events the command causes), and `EVT <ms> events_lost n=<count>` appears
when more than 4096 event lines were waiting for a reader.

### PF7 Drip-fed CT block: an axis that rests is ahead of the feed (2026-11-19)
Found by a real-time wire trace of the simulator (second follow-up
session; tests `CtProfile.ModelTraitRestingAxis...` and
`CtProfile.RollingTerminatorWrittenFirstIsSafeForARestingAxis`). Each axis
runs its own table (P1, PF5): a point with zero travel takes that axis no
time. In the simulator a resting axis passes every fed point in ONE cycle;
the real FX5-80SSC-G processes positioning data per operation cycle
(0.888 / 1.777 ms), i.e. no slower than the PC feeds - **to verify on the
machine**, but plan for it:
* **Write order of the rolling terminator.** Overwriting the old
  terminator (slot k+1) with a pattern-3 point BEFORE writing the new
  terminator (slot k+2) leaves one handshake in which an axis resting at
  slot k+1 flows straight into slot k+2: empty -> axis error 1B24H, alarm
  stop; a slot left from an earlier block (ring reuse) -> the axis moves to
  that OLD target. Write the new terminator first, then the point.
* **A resting axis completes on the first terminator it meets.** An axis
  whose remaining fed points all have zero travel reaches the current
  terminator at once and its operation ENDS there; a later drip-fed point
  that moves it is never executed on that axis (no error; it ends short of
  its target while the others go on). For **motion / plc**: a block in
  which an axis rests for a stretch and moves again later should be
  loaded whole before the arm (or that axis given a non-zero share of
  every segment), not drip-fed with a rolling terminator.

---

## seq

Notes of the seq implementer, 2026-11-19 (deviations from the reference /
the header wording; nothing here changes an existing declaration).

### S1 Additive header items
`kDelayPollMs` (10), `kWaitInPollMs` (20), `kLoopMinPeriodMs` (20),
`SequencerClock` + a second `Sequencer` constructor (injected clock for
tests; production uses the one-argument constructor), and
`callTargetName()` in `call_resolver.hpp`.

### S2 Loop pacing (new behaviour)
A BACKWARD transfer of control (JUMP / IF to a label at or above the row, a
loop restart, the next CALL repeat pass) is made at most once per 20 ms.
The reference's 100 ms tick could not spin; blocking code would, on
`LABEL a / JUMP a` or an IF polling an input. A pass that contains a motion
or a DELAY never waits. The wait is pausable and abortable.

### S3 Small differences to `program_ui.py`
* CALL repeat text: "CALL sub 2/3..." names the pass that starts; the
  reference printed one too many (3/3 for the second pass).
* Run-to-step on a JUMP / an IF that jumps ends "done" at once; the
  reference also dispatched the (no-op) LABEL row it jumped to.
* `prepare()` refuses unwired `SequencerDeps` (an empty `ops.*`, `point`,
  `var_get`, `var_apply`) with `internal`; an exception thrown by any
  callback ends the run `internal` and sends `Plc::stop()` once.
* `Sequencer::pause()` / `resume()` call `PauseGate::requestPause /
  requestResume` (and `run()` calls `reset()`) while holding a private
  control mutex, so a pause can neither be lost by the reset at the start
  nor outlive the reset at the end. `progress()`, `currentStepLabel()` and
  `running()` never take that mutex, so an event sink may still call them;
  a sink must not call `pause()` / `resume()` of the same sequencer from
  inside `PauseGate::reset()` (PauseCoordinator emits nothing there).
* `program.text` carries no pause suffix ("⏸ PAUSED" of the reference); the
  pause state is `program.pause` (phase / note), shown by the UI.

---

## seq review

Notes of the independent seq reviewer, 2026-11-19.

### SR1 For **app**: `program.run` must call `sm.begin()` BEFORE `seq->prepare()`
`CoreApp::Impl::startRun` (src/app/core_app_data.cpp) does
`prepare()` -> `sm.begin(Running)` -> `startJob()`, unserialised. By contract
`prepare()` REPLACES a staged run until `run()` has taken it and
`discardPrepared()` withdraws whatever is staged. Two `program.run` /
`program.run_to` commands close together (double tap, two pool threads):
A prepares, begins, starts its job; before A's worker reaches `run()`, B
prepares (replaces A's staged run), fails `sm.begin()`, calls
`discardPrepared()`. A's worker then either finds nothing staged (the run
ends `bad_state` "no program run is prepared") or - when it comes between
B's prepare and B's discard - executes B's request (other start row / single
flag / loop setting / a newer copy of the document) under A's job.
`prepare()` of B also overwrites the loop setting that A's run reads at the
end of its pass. The sequencer cannot tell the two callers apart through the
frozen interface. Fix on the app side: take the state first
(`sm.begin()` -> `prepare()` -> on failure `sm.end()`), or hold one mutex
from `prepare()` until the job function has entered `seq->run()`.

### SR2 Changes made by the review (seq only)
* `resolveCalls()` remembers a sub-tree that was walked without a problem
  (its height and the names it reaches) and does not walk it again where it
  is sound too; answers and texts are unchanged (checked against the plain
  walk on random trees). Before, the work was rows^depth - a handful of
  saved files with a few hundred CALL rows each blocked `prepare()` (a
  command thread) for hours.
* New `seq::kInstantRowBurst` (500, additive): after that many rows without
  any wait the worker waits `kLoopMinPeriodMs` once (pausable, abortable).
  S2 paces only backward jumps; CALLs fanning out over long sub-programs
  are a forward-only burst of up to rows^6 instant rows.
* `run()` drops its call stack / staged job before it publishes "not
  running" (they were cleared afterwards, outside every lock - a race with
  the next `prepare()` + `run()` on another thread).

### SR3 For the **integrator / operators**: rows no longer cost 100 ms
The reference executed one row per 100 ms tick, so `SET_OUT Y ON` directly
followed by `SET_OUT Y OFF` was a 100 ms pulse and an `IF input` loop
sampled at 10 Hz. Here instant rows follow each other within one Modbus
round trip (B8). None of the programs in `programs/` depends on it (no
SET_OUT / WAIT_IN / IF rows at all), but a program that does needs an
explicit DELAY between the two rows.

### SR4 Unchanged, by contract - verify at integration
* A run that is PAUSED at a local stall point does not watch the PLC
  (`PauseGate::stall(Local)`); an E-stop / alarm / link loss ends it only
  through the abort flag app sets on FAULT entry. Needs the end-to-end test
  "fault while paused between steps / in a DELAY" with the real
  PauseCoordinator.
* An endless `LABEL / JUMP` loop emits about 100 `step_dispatch` events per
  second (2 rows per 20 ms; the reference: 10 per second) - the event ring
  of app should not let them push out error lines.

---

## webB1 (pages monitor, jog, io, registers, log, connection)

### WB1-1 Frozen `pages/lib/mock_fixtures.js` does not import B1's file (2026-11-19)
**Who:** webB1 · **Module:** web, integrator file · **What:** the line
`import fixturesB1 from './mock_fixtures.b1.js';` sits inside the comment
block, so `fixturesB1(mock)` throws a ReferenceError; `mock_backend.js
loadFixtures()` catches it, logs a `console.warn` and runs the owners' files
one by one, so nothing is lost but every mock-mode load prints that warning.
**Proposed:** un-comment the import (integrator). B1's fixtures file
registers nothing (A's mock implements every command B1's pages send).

### WB1-2 HoldButton ends a hold when the finger slides off the button (2026-11-19)
**Who:** webB1 · **Module:** web A (`ui/index.js`) · **What:** `useHold`
releases when a captured pointer moves more than 4 mm outside the button;
C5 says "the finger slides off the button while held: the jog continues
until the finger is lifted". The safer behaviour is A's; one of the two
texts should change. B1's pages only use the primitive and follow it.

### WB1-3 Browser checks cannot use a profile under the scratch directory
**Who:** webB1 · **What:** Firefox and geckodriver are snaps (private
`/tmp`): `-profile <scratch dir>` fails with "Failed to set preferences".
B1's checks, like `check_web_browser.py`, use geckodriver's throw-away
profile inside the snap's private temp directory (never the user's).

---

## motion

Notes of the motion implementer, 2026-11-19.

### M1 Additive header changes (no existing declaration changed)
* `JobRunner::setEventSink()` (header-only, with a private `SinkBox` member):
  where the "internal" event of an exception escaping a job goes. app/ should
  call it; without it the text goes to stderr.
* `LadderOptions::plan_backoff_s` (last member, default `kPlanBackoffS`) and
  `JogDeps::now_s` (last member, default = `steadyNowS`) - test seams only.
* `jog_controller.hpp` got a "NOTES OF THE IMPLEMENTATION" block (abortAll
  never calls the done callback - the next `tick()` delivers it for a joint
  session; a fault in `tick()` also releases the jog bit; a Cartesian line is
  planned only after the stop latch cleared and the arm is at rest).

### M2 For app (wiring)
* The `JobRunner` must outlive the `JogController` (its destructor ends a
  running Cartesian session and waits for the job).
* `MoveItClient` / `verifiedTipPose` block: never call them on the executor
  thread or the main loop (header contract; a call from the executor waits
  for itself and ends as `timeout`).
* A Cartesian jog line runs with an internal stop-epoch guard: an epoch bump
  alone (before `abortAll()`) already ends the line at its next stall point,
  so a block is never armed behind a STOP.

### M3 Deviations from the reference texts (header wins)
* BEND failures read "BEND failed: ..." / "BEND rehome ..." (reference:
  "MOVEL failed" for both); Cartesian jog results use the runCtPath texts
  ("CT start refused (...)", "CT block stopped (...)") instead of the
  reference's "start refused: ..." / "CT block stopped: ...".
* The retry ladder snapshots the step start ("home") after a rest wait
  (START ONLY FROM REST) instead of at the dispatch tick.

### M4 Real MoveIt smoke (to repeat on the cell PC)
`MoveItSmoke.*` in `rmc_test_motion` (skipped unless `RMC_MOVEIT_SMOKE=1`; how
to start rsp + move_group is in `test/motion/test_ros_nodes.cpp`). Measured on
the dev PC against the installed robot_mitsu_moveit_config: compute_fk 1.3 ms,
compute_ik 1.5 ms, compute_cartesian_path 50 mm 5.7 ms (7 points, 100 %),
verifiedTipPose (TF from robot_state_publisher fed by our /joint_states vs.
FK) agrees. From the stretched-up pose J = (0, -10, 20, 0, 45, 0) deg the same
50 mm line returned fraction 0 ("workspace edge/obstacle - path too short") -
expected near that configuration, not investigated further.

---

## plc

Notes of the plc implementer (2026-11-19).

### PL1 Zero-travel shaping of CT blocks (new `PlcConfig::ct_shape_zero_travel`, default true)
**What:** with the simulator's model M16 / PF5 (a zero-travel CT point takes
an axis no time) an axis that does not move in a block - e.g. J2-J6 of a
J1-only line - ran through the prefilled slots into slots the drip feed had
not written yet: axis error 1B24H, alarm, block dead (reproduced by
`SimDriver.CtStreamAbortStopsMidBlock` before the fix). On the real module
the same would execute STALE slot data. **Done (plc):** `ctStream()` and
`ctRunTrajectory()` shape every block: an axis stops (pattern 0) at its own
last moving point; a zero-travel point inside its moving range gets a
0.001-0.01 deg dither (floor speed x segment time, away from the next point);
an axis that never moves dithers out in point 1 and stops back in point 2
(guard slot for a one-point block). Final targets are never changed; the
dither is far inside the 0.1 deg done tolerance. `false` = the reference's
shape. **To verify on the machine:** what the FX5-80SSC-G really does with a
zero-travel continuous point (P3), and that a 0.001 deg dither at 0.01 deg/s
is executed cleanly. **app:** the switch is not in `app/config.hpp` yet
(only `ct_single_write` is) - add `plc.ct_shape_zero_travel` if it should be
configurable.

### PL2 Driver choices beyond the reference
* `startBlocked()` / `waitStopped()` also report `stopping` for 50 ms after
  the driver's own STOP (STOP_SETTLE_S) and for `kCtReleaseSettleMs` after a
  CT release (A15).
* `ctArm()` waits up to 400 ms for 30 ms of rest (D200-D211 steady) and
  returns `busy` otherwise (P2.1, "arm only from rest").
* `pointMove()` returns `busy` while a JOG bit (D126) or CT ownership
  (D124.6) is set: the ladder would hold the request and start it later by
  itself (P2.5 first gate, PF3.5).
* `waitCmdAck()` withdraws D124.1 on time-out; `pointMoveRejected()` treats
  codes 7 AND 8 as a refusal of the point_move (only with D124.1 consumed).
* `ctStream()` "done" = at the final target AND at rest for 20 ms AND not
  before min(plan, 1 s) + 60 ms after the arm (a path that returns to its
  start is done only after it has left it). Acked-but-nothing-moves ends as
  Timeout with "no axis moved" in the message.
* `jogBit(off)` / `jogStop()` verify D212.7 within 150 ms; a release write
  that fails twice, or an unconfirmed release, sends a full STOP.
* `pauseRequest()` is refused (`bad_state`) while a JOG bit is set (P2.9).
* The cyclic status read runs every `status_period_busy_ms` (20 ms) while
  commands are queued or were run in the last 40 ms (A9).

### PL3 Measurements against robot_mitsu_plcsim (loopback, 12-core PC, other builds running)
Status period idle: mean 10.03 ms, sd 0.6, p99 10.2, max 20 ms. During CT
loads: 20.0 ms (busy period by design). CT point (D100-D111 FC16 +
D150-D179 FC16 + D180-D185 polls): Ct_Seq->Ct_Ack mean 3.7 ms (p99 4.6),
whole ctPoint() mean 4.0 ms (p99 4.8, max 16 ms under load) = about one 4 ms
simulator scan; status read round trip 0.09-0.16 ms. 60-point stream: start
latency (6 prefill + guard + arm) 32 ms; block 0.70 s for a 0.60 s plan.
The numbers on the FX5U (one transaction per END scan) remain to be measured
(A8 / A9); `IoStats` reports them live.

---

## webB2

Notes of UI implementer B2 (pages program, points, vars, users), 2026-11-19.

### WB2-1 Frozen `js/pages/lib/mock_fixtures.js` never imports `fixturesB1`
Its import line `import fixturesB1 from './mock_fixtures.b1.js';` sits inside
the comment block, so `fixtures()` throws a ReferenceError before
`fixturesB2` runs. The shell's `loadFixtures()` catches that (console.warn)
and runs the two owners' files one by one, so nothing is lost today - but a
mock-mode boot logs a warning. **Integrator:** move the import out of the
comment.

### WB2-2 No B2 command stubs in the mock
The shell's mock implements every command B2's pages send; a handler
registered by B would REPLACE it. `mock_fixtures.b2.js` therefore only adds
two stored programs (`AllSteps`: every step type and editor variant;
`NewerFile`: rows with unknown fields in `extra`). The mock's
`program.open` / `programs.read` always answer `warnings: []`, so the page's
loader-remarks button (⚠ n) was not exercised in mock mode.

### WB2-3 Editor ranges follow API.md, not the old dialog
DELAY / WAIT_IN accept 0..86 400 000 ms (old dialog: 50..600 000 /
100..600 000) and BEND ±360° (old dialog ±180°), because those are the
ranges of the step object in API.md 5.10 and of `store/validate.hpp`. MOVEL
pose ±2000 mm / ±180°, offsets ±2000 mm / ±180° and joints inside the
`hello.robot.limits_deg` (rounded inward) are as in the old dialog. **User:**
say so if the old, narrower editor ranges are wanted.

---

## plcsim review

Independent reviewer-fixer of `robot_mitsu_plcsim`, 2026-11-19. Read: the ST
file, the simulator package, the docs. Not read: `robot_mitsu_core/src`,
`include`. Regression tests: `src/robot_mitsu_plcsim/test/test_review.cpp`
(suites `Review...`).

### PR1 Result of the statement-by-statement comparison (2026-11-19)
`src/ladder.cpp` against `plc_v3_4.st` sections 1-24 (the revision with
`Last_Reject = 8` and `Common_Speed < 1 -> 10`): order of statements,
conditions, assignments, counter loads (10 / 750 / 1000 / 125 / 50 / 20),
and every "last scan's value" (`Alarm_Code`, `M_HB_Alive`, `M_Pause_Latch`
in section 8, `Ct_Start_Hold` and `Ct_Cleanup_Cnt` and `M213` in 13.5,
`M_SrvOff_Pend` in 6) agree. **No behavioural difference found.** One
arithmetic fix: `PLC_Scan_Counter + 1` now wraps like a DINT when a client
has written 7FFFFFFFH to D220 (was a signed overflow in the simulator).
The register contract (D100-D221, D9000-D9126) is unchanged.

### PR2 Changes of the simulator a client / launcher can see (2026-11-19)
* **Exit no longer hangs behind an unread stdout.** With the stdout pipe
  full and nobody reading, SIGTERM / SIGINT / `quit` never ended the process
  (the exit joined the output thread, which sat in `write()`). Now it ends
  within about 2 s, exit code 0, WITHOUT the remaining lines and without
  `PLCSIM EXIT`. For **app / launch / tests**: `PLCSIM EXIT` is guaranteed
  only to a parent that reads the pipe; do not wait for that line without
  a time-out, wait for the process.
* **Catch-up after a host stall is bounded to 60 scans** (and 250 ms as
  before). Before, at `--time-scale 3` a stall of 170-250 ms of the
  simulator process was caught up with up to 187 back-to-back scans and
  tripped the heartbeat watchdog (D212.C, stop latch) of a client that had
  never stopped beating - reproduced with SIGSTOP / SIGCONT. At scale 1 the
  burst was at most 62 scans, i.e. SIM mode at real time was not affected.
  A core test at `--time-scale` > 1 that saw a sporadic `plc.heartbeat` /
  D212.C on a loaded machine has probably seen this.
* **D9022 / `client ... n=`** could stay too high after several clients left
  at the same moment (count read outside the PLC lock); fixed by reading it
  inside. Found by reading, not reproduced by a test.
* stdin: `get <address> <count>` with a huge count read outside the device
  memory (crash); an endless line was collected for ever (now `ERR line too
  long` after 65536 bytes). Options: an integer beyond the int range was
  accepted after wrapping (`--port 4294968798` = 1502).
* `[Md.22]` feedrate saturates at 2147483647 instead of wrapping when the
  speed hook (D9110) drives an axis beyond the DINT range.

### PR3 Open / to verify on the machine (not changed)
* **Start while `[Cd.180]` is ON** (model M6: refused silently, taken from
  the section 23 comment "acknowledged but refused by the module"). If the
  real module raises an axis error for it, P2.3 / PF3.5 (point_move inside
  the 20-scan CT release hold) end in an ALARM STOP on the machine, not in
  a silently lost move. Worth one bench test together with VERIFY 14 / 15.
* **BUSY of an axis stopped inside a CT table** (M5): the default (ON while
  the stop signal is ON, OFF after it) is the only one of the three
  readings that fits BOTH ladder comments - the v3.2 field note (BUSY never
  dropped while the stop bits were held) and section 23 (b) (a bounded stop
  hold "forces the module back to idle"). `until_abort` contradicts 23 (b),
  `at_rest` contradicts v3.2. Still an assumption.
* `PLC_Scan_Counter` RETAIN (PF4) is left as the implementer decided:
  cleared by `reboot` unless `PLCSIM_RETAIN_SCAN_COUNTER=1`.
* Not tested: the accept loop under descriptor exhaustion (it now waits
  20 ms instead of spinning on a pending connection); the simulator against
  the real PLC; the simulator with `robot_mitsu_core` connected.

---

## store

Notes of the store implementer, 2026-11-19.

### ST1 B11 no longer applies
`checkProgramName` refuses exactly what `program_path()` refuses: every code
point for which Python 3.10's `str.isprintable()` is False (table generated
from Python 3.10.12 / Unicode 13.0.0, `store/py_compat.hpp`), plus text that
is not UTF-8. Pinned against the interpreter by `CrossCheck.*`
(`test/store/data/crosscheck.json`, regenerated / verified with
`test/store/tools/crosscheck_python.py gen|verify`; run `live` against the
fresh corpus after any change of `gui/*.py`).

### ST2 Where the core is stricter than the old GUI (by the headers' contract)
Each is a named rule in `crosscheck_python.py DIVERGENCES`; everything else
gives the identical verdict and message (853 fixture files, 2 x 10 000 live
fuzz files and the real files: no mismatch):
* a `version` that is present must be a whole number 1..2147483647 (the GUI
  never looks at it);
* the JSON reader refuses numbers that overflow a double (`1e999`, 400 digits),
  lone surrogate escapes (`"\ud800"`), nesting deeper than 200, a UTF-8 BOM
  and NUL bytes - also inside unknown fields, where the GUI would load the
  file (and then fail to save it, `allow_nan=False`);
* program names longer than 200 bytes; a self-referencing link `x.json` is
  refused as a name (the GUI's realpath gives up silently);
* whole numbers beyond 64 bits are floats for nlohmann/json: same accept /
  reject, but written back as `1e+30` instead of digit by digit.

### ST3 Unknown fields (B17) and API
Unknown step / top-level fields are kept and written back in file order; a
core-saved file is byte-identical to what the old GUI writes when there are
none (7 of the 9 real programs byte-identical after load + save; the other 2
are older files that gain the missing default fields, as the GUI's own save
does). API conversion is the only unit conversion (`store/json_api.hpp`).

---

## server

Notes of the `server/` implementer, 2026-11-19 (second attempt; the first
was interrupted - its code was reviewed, kept and completed).

### S1 Additions to the server headers (additive only)
* `HttpServer::postUrgent(task)` - **for app/**: run "the jog stop of a
  closed connection" (core_app.hpp onDisconnect) on the urgent lane; false
  once the server is stopped.
* `ServerConfig::ws_ping_interval_ms / ws_idle_timeout_ms /
  ws_session_check_ms / ws_close_grace_ms` (defaults = the documented 10 s /
  30 s / 5 s / 1 s; tests shorten them).
* `SessionStore::advanceClock`, `LoginRateLimiter::advanceClock` (tests).
* auth.hpp "NOTES OF THE IMPLEMENTATION": the UserDb follows the users file
  (the passwd tool takes effect without a restart; sessions of an account
  that is gone / disabled / has another role are closed within the 5 s
  check, `account_changed`); unknown keys refused; fail closed.

### S2 Choices where the documents left the detail open
* Audit `cmd` names written by the server itself: `ws.connect` (refused
  upgrades: `unauthenticated`, `forbidden`, `busy`), `ws.close` (server-side
  closes; `error` = `rate_limited`, `slow_consumer`, `session_expired`,
  `logged_out`, `account_changed`, `kicked`, `frame_too_large`,
  `idle_timeout`), `http.request` (Host refused, 421, error `forbidden`),
  `<invalid>` (a frame whose `cmd` is unreadable). Refusals of plain HTTP
  requests are de-duplicated per (address, cmd, code) like WebSocket ones.
* A POST whose Content-Type is not `application/json` -> **415** (API.md
  says only that the header is required). A POST /api/stop refused by the
  handler: 401 / 403 / 429 / 400 / 500 by error code, 409 otherwise.
* Per WebSocket at most 64 ordinary commands may wait (more -> `busy`
  reply) and 8 urgent ones (more -> `rate_limited` reply); commands still
  waiting when the socket closes are NOT executed (reply `aborted`, one
  audit line) - a motion start never fires after its connection is gone.
  An urgent command already read IS executed even if the socket closes.
* The session check before a command is not applied to urgent commands: a
  STOP of a connection that was authenticated at upgrade time is carried
  out; the 5 s check closes an expired session's socket.
* Downloads: write deadline = `write_timeout_ms` + 1 s per 32 KiB.
* TLS: TLS 1.2 suites restricted to ECDHE/DHE + AES-GCM / ChaCha20; TLS 1.3
  default suites.

### S3 Not verified
* The per-address HTTP connection limit and the remote share of
  `max_http_connections` need a non-loopback peer; the tests cover them only
  through the hub (a proxy header makes a loopback peer "remote") - the TCP
  connection tracker itself was tested only for the total limit.
* PBKDF2 at 600 000 iterations: 0.55 s per check on the development PC (one
  login, one `verify`); the panel PC is probably slower (B19).

---

## plc review

Notes of the independent plc reviewer, 2026-11-19 (files touched: `src/plc/*`,
`test/plc/*`, comments in `plc/plc_driver.hpp`; no declaration changed).

### PLR1 For **app** / **motion**: a (re)connect can now begin with a STOP
* A **background re-connect** always starts with STOP (D124.2) + D126 := 0,
  written before the first heartbeat of the new connection (so it never
  acknowledges a watchdog trip). Reason: a link that came back before the
  ladder watchdog (~500 ms) had tripped left a held JOG bit / a CT block /
  a classic move running while the driver had forgotten its shadows and the
  motion job had ended (reproduced on `robot_mitsu_plcsim`:
  `SimDriver.ReconnectStopsAHeldJog`). After a re-connect `startBlocked()`
  therefore says `stopping` for a moment even when no trip is latched.
* An **operator `connect()`** does the same only when D124 / D126 still hold
  leftovers of an earlier session (JOG bit, CT owner, Start / Pause / Resume,
  D124.5) - e.g. a core that crashed and restarted within the watchdog time,
  or the old GUI left in AUTO. Servo ON / Manual Mode are kept as before.
* New event code `link_stop` (Warn) for both. Not done in MONITOR-ONLY (B6).
* `ctStream()` / `ctRunTrajectory()` end with `plc_lost` when the link was
  lost AND re-connected while they were blocked (e.g. inside a pause stall
  hook): they no longer carry on on the new connection.

### PLR2 For **motion**: `waitCmdAck()` after a STOP
A point_move that this driver stopped before its acknowledge was read is now
always reported `Acked` + `dropped` + code `stopping`, also when the caller
looks only after the stop latch has released (before: a clean "started" from
the later snapshot). Nothing to change in a caller that already honours
`dropped`.

### PLR3 Zero-travel shaping (PL1) - reviewed, default stays ON
What `gui/PLC.py` does in the same situation: nothing - every axis gets
pattern 3 up to the last point and pattern 0 there (plus the guard slot); it
relies on the module giving a zero-travel continuous point its segment time.
The ladder itself says an axis with zero travel "may legitimately never show
BUSY" (section 24, C4) and the stale-slot runs of the 2026-07-11 motion log
began behind the prefilled range - both fit the simulator's model, so the
shaping is the safer default. Checked: Ct_Pattern is per axis in section 22
(`Ct_Ident_n := H0100 + Ct_Pattern_n`), so "stop for one axis, flow for the
others" is a valid slot; a dither is always relative to the last SENT value
and is followed by a real target, so it cannot accumulate; at a joint limit
it turns inward; the guard slot still holds the unmodified final target for
all six axes; a never-moving axis shows BUSY at the start, which also avoids
the second start of P2.2. **Fixed:** the point an axis stops at is now its
true final target (it was the axis' last "moving" point - up to
n x 1e-4 deg short when later points still crept below the threshold);
a dither of an axis resting at or outside a joint end (inside the 0.05 deg
tolerance of the target check) now always goes inward (below the LOWER end
it stepped further out and the point failed the target check).
**Still to verify on the machine** (unchanged from PL1): what the
FX5-80SSC-G does with a 0.001-0.01 deg reversal inside a continuous path
(a deceleration stop is expected and harmless at 0.01 deg/s), and with
`[Cd.6]` Restart on an axis that already finished its own table when the
others are paused (expected: warning, no error - the same case exists for
every axis that never moves in the reference shape). If either misbehaves:
`plc.ct_shape_zero_travel = false` restores the reference shape; **app**
should expose that switch in the config (not there yet).
PF7 (rolling terminator order) does not apply to `ctStream()`: it never
overwrites a terminator - points behind the prefill are written once, in
order, and the only terminators are slot n (or an axis' own stop point) and
the guard n+1, all written before the arm or as the last drip point.

### PLR4 Not changed - known limits of the plc module
* **Feed under-run.** Like the reference, a drip-fed block is not protected
  against the axes catching up with the feed (segments shorter than one
  handshake, ~40 ms per point on the FX5U): slot k+1 then still holds an
  old point. Only `prefill` and the guard slot stand against it. A cheap
  guard would be "STOP when the plan time of the loaded points has elapsed
  before the next point is written"; it needs the real handshake time
  (A9) to choose its margin. **motion** should keep segment times well
  above the handshake time and use `prefill` generously for short blocks.
* **STOP latency** = the queue item in flight (at most 4 transactions with
  `ct_single_write`, 6 without; typically one CT point = 3) - STOP never
  waits for a queued command or for a handshake poll loop.
* A host NAME as PLC address makes `connect()` depend on the resolver
  (`getaddrinfo` is not bounded by `connect_timeout_ms`; `connect()` itself
  returns after its bound, the I/O thread follows when the resolver does).
  Configure the PLC by IP address.
* No JOG lock-out while CT owns the axes (P1) is enforced by the driver
  either; the core state machine keeps jog and CT apart.

---

## webA (UI implementer A: shell, 3D view, mock)

Notes of 2026-11-19.

### WA1 Hold buttons end on the pointer LEAVING the button (differs from C5)
C5 lists "the finger slides off the button while held: the jog continues
until the finger is lifted". The task brief of part webA lists "pointer
leaving" as a release, and that is what `js/ui/index.js` does: a held
pointer that moves more than 4 mm (`LEAVE_SLOP_MM`) outside the button's box
ends the hold (jog.stop). It is the safe side of the deadman; a drifting
finger within 4 mm does not stop. **User / architect:** decide; it is one
constant / one branch (`onMove` in `useHold`) to change.

### WA2 The frozen `js/pages/lib/mock_fixtures.js` cannot run (integrator)
Its `import fixturesB1 ...` line sits inside the comment block, so the
default export throws `ReferenceError: fixturesB1 is not defined`. The mock
(`loadFixtures`) catches that, logs ONE console.warn per boot in mock mode
and runs `mock_fixtures.b1.js` / `.b2.js` itself, so nothing is lost - but
"no console warning" (WEB.md 9) cannot hold until the integrator uncomments
that line.

### WA3 The mock has its own kinematics when there is no 3D view
WEB.md 7 says Cartesian jog / MOVEL in the mock use `ctx.viewer.current.fk`.
In the monitor-only layout (< 600 px) there is no 3D view, so the mock
would report no tool pose. `mock_world.js fkFunction()` now falls back to
its own copy of `/robot/urdf` (same `viewer/kinematics.js`). Without
`/robot/urdf` (plain static server) it is still `planner_unavailable`.
URL flag `fixtures=0` skips B's fixture files (all commands then run on the
mock's own handlers).

### WA4 check_web_browser.py: the not_implemented check was replaced
The skeleton selftest expected `move.joints` -> `not_implemented`; the full
mock implements every command, so that check became "the mock implements
every command of the catalogue" plus a real move.joints / target_limit /
bad_state / STOP check. 28 further checks were added (multi-touch,
pointercancel, hidden page, unmount, pending-start lock, the mock's 300 ms
deadman, run / pause / resume / stop, reset causes, notice dismiss, STOP on
pointerdown under a dialog, login / logout). New options: `--profile-root`
(note: the snap geckodriver cannot see a directory under /tmp), and
`--gl <wayland display>` = Firefox not headless on e.g. a `gnome-shell
--headless --virtual-monitor 2900x1800 --wayland-display wayland-9`
compositor, so that WebGL really renders (headless Firefox on this machine
has no WebGL). In that mode the pref `widget.wayland.vsync.enabled=false`
is needed, else the page counts as hidden and its timers run at 1 Hz.

---

## app

Notes of the app implementer (2026-11-19).

### AP1 Seams to the lower modules (`app/core_ports.hpp`, additive)
CoreApp talks to store / motion / seq / the account side of server through
four small port interfaces (`DataPort`, `MotionPort`, `SequencerPort`,
`AccountsPort`). The production adapters (`src/app/core_ports_real.cpp`)
only forward to `ProgramStore` / `PointStore` / `VariableStore` /
`store::json_api`, `JobRunner` / `JogController` / `PauseCoordinator` /
`motion_jobs`, `Sequencer`, `UserDb` / `SessionStore` / `LoginRateLimiter`.
`CoreAppOptions::ports` injects fakes (`test/app/fakes.hpp`); that is how the
whole command layer is tested with `-DRMC_LOWER_REAL=OFF`. **Integrator:**
nothing of the adapters has run against the real lower modules yet - the
first `-DRMC_LOWER_REAL=ON` build + a `program.run` against
`robot_mitsu_plcsim` is the integration check still to do.

### AP2 Done from other notes
* seq review **SR1**: `program.run` / `run_to` now claim RUNNING
  (`CoreStateMachine::begin`) BEFORE `Sequencer::prepare()`, and the loop
  arguments of `program.run` are applied only after that claim; test
  `CoreAppCommands.TwoRacingRunsStartExactlyOne`.
* **SR4**: the history has two rings (info / warn+error, 500 each, as
  core_app.hpp says); a flood of `step_dispatch` cannot push out a FAULT -
  `CoreAppCommands.InfoFloodKeepsTheErrorsInTheHistory`. The live `event`
  frames of such a loop are NOT rate-limited by app (the hub drops slow
  clients); say so if a limit is wanted.
* plc **PL1**: `plc.ct_shape_zero_travel` (config key, default true) ->
  `PlcConfig::ct_shape_zero_travel`.
* move_group is started with `allow_trajectory_execution:=false` (planning
  services only) - this should remove the controller warnings of **C3**
  (not run yet, see AP4).
* The simulator is started by the launch file with `ExecuteProcess`, not a
  `launch_ros` Node (a Node appends `--ros-args`, which plcsim refuses).

### AP3 Decisions inside app
* **Staleness:** besides the driver's own `Lost`, app treats a snapshot
  that is `Online` + `valid` but older than `plc.lost_after_ms + 100 ms` as
  a lost link (FAULT `plc_lost`) - a hung driver I/O thread must not keep
  the core in IDLE / RUNNING on a frozen picture.
* The jog stop of a closed / kicked / taken-over holder runs on an app-owned
  stop thread (not `HttpServer::postUrgent`, which the frozen server stub
  lacks) and stops only the session that was active at that moment, so the
  new holder's jog is never ended by it.
* `settings.set` / `plc.connect` with an address write only the run-time
  fields of the configuration; every other key is immutable after `init()`.
* Shutdown waits until the `on_done` of a running job has RETURNED (JobRunner
  reports idle before it calls `on_done`), then destroys the owned motion
  port first - before this, a job finishing during shutdown could touch a
  destroyed CoreApp (seen as a hang in a repeated test run).

### AP4 Not verified
* The launch file was checked with `--show-args` only; the full system
  (`sim:=true`) was not launched (no whole build of all modules exists yet).
* `scripts/robot_mitsu_ui` was smoke-tested against a fake `/api/version`
  with `--browser echo`; the Chromium kiosk flags still need the panel.

---

## motion review

Notes of the independent motion reviewer, 2026-11-19. Regression tests:
`test/motion/test_review_fixes.cpp` (R1-R6 there).

### MR1 Changes made by the review (motion only, nothing existing re-declared)
* `moveJoints`: a STOP / fault that arrives while the gate is written no
  longer lets the start bit (D124.1) be written; an abort while Cmd_Ack is
  awaited now WITHDRAWS the written request with `Plc::stop()` - except
  behind a PLC fault (the ladder dropped it; a STOP pulse would acknowledge a
  watchdog trip). **app**: on `stop` the worker may therefore send one
  `stop()` of its own next to your `safeStop()`.
* Retry ladder (MOVEL / BEND): after the rehome the retry is planned only
  when the arm is at rest (the rehome counts as done 0.3 deg early; the
  re-plan and a BEND pivot were taken from a pose still moving).
* `JogController::stop(reason, 0)` ("whatever is active") now also cancels a
  start that is still in progress on another thread (it returns `aborted`).
  Before, it was a no-op and the start went on - a Cartesian tap has no
  deadman. A stop that NAMES a session never cancels a start in progress.
* An exception out of a Cartesian jog job (sink, planner, driver) ends the
  session (`jog_done` ok = false, "internal error in the jog job: ...",
  STOP + CT release); before, the slot stayed Active and every later jog was
  `busy`.
* `bendManual` caps its speed at `kCartMaxRotDps` itself.
* START ONLY FROM REST: new header-only `motion::RestDetector`
  (motion_jobs.hpp) + `kRestQuietDeg` (0.005 deg) / `kRestSlowWindowMs`
  (200 ms), used by moveJoints / runCtPath / the ladder / the Cartesian jog.
  The old test (two reads 40 ms apart closer than 0.05 deg = 1.25 deg/s)
  took an axis finishing a move at 1-3 % speed for an arm at rest: the next
  point_move went out while it was BUSY and was lost on it (P2.4) - a
  program tried out at 3 % ended in "MOVEJ timeout" after 120 s. At true
  rest nothing is slower; with position jitter between 0.005 and 0.05 deg a
  start costs 200 ms instead of 40. **Machine (C8):** check the jitter of
  D200-D211 at standstill against `kRestQuietDeg`.

### MR2 For **app**
* A session-less `jog.stop` that is handled completely BEFORE the
  `jog.*.start` it belongs to (the urgent lane overtakes the pool) still
  finds nothing to stop: a joint jog / hold then ends by the deadman after
  300 ms, a tap runs its whole step (up to 50 mm / 5 deg). MR1 only closes
  the overlap. If the UI can send `jog.stop` before the start was answered,
  remember it per connection and refuse / stop the start that follows.
* ~~The planner calls take no abort flag: a `stop` during planning leaves
  the job "running" until MoveIt answers or its time-out.~~ **Out of date
  (SAF-5, final review, measured):** a STOP during planning ends the job AT
  ONCE. With move_group frozen (`SIGSTOP`) a MOVEL, a go-to-pose (IK) and a
  bend each ended "stopped" and the core was IDLE while move_group was still
  frozen; the late answer is dropped (after `SIGCONT`: 0 point_move starts,
  0 CT arms, no motion). Nobody has to expect a MOVING state stuck for 10 s.
* A classic move that is already acknowledged and in flight is NOT stopped
  by the job when its abort flag is set (contract of JobRunner::abort: the
  caller sends `safeStop()`); every abort source - also shutdown - must send
  it, and report when that write fails.

### MR3 For **plc** (PF7, the implementer's "also check")
The motion side never extends a block that is running: runCtPath hands the
WHOLE path to ONE `Plc::ctStream` call, and the auto-extend of a held jog is
a fresh block, planned after the previous one ended, the stop latch / CT
release hold cleared and the arm at rest. The write order of the drip feed
and the handling of a resting axis are entirely inside `ctStream`
(`ct_shape_zero_travel`); motion does not pre-shape zero-travel segments and
passes prefill 6 (jog, manual bend) / 12 (MOVEL, BEND).

### MR4 Still limited by the missing BUSY bit (no PLC change allowed)
Rest is judged from positions only. A block whose fastest axis ends below
about 0.13 deg/s (a Cartesian jog at a few mm/s) is "done" at 0.1 deg while
its axes are BUSY for up to seconds more and looks at rest; the next arm can
then be the partial-axis start of P2.1(b): the block runs without the
straggling axis and ends as a CT time-out (the ladder settles, rehomes and
retries a MOVEL; a jog reports it).

### MR5 Reference behaviour kept, worth knowing
`bendManual` (as `_bend_begin`) paces `step_deg / speed_dps` per PATH POINT;
MoveIt subdivides every 2 deg chord of a wide orbit to 10 mm, so the bend
runs slower than the speed asked for (radius 0.5 m: about half).

---

## webB1 review (pages monitor, jog, io, registers, log, connection)

### WB1R-1 Go-to and bend now ask before they move (2026-11-19)
**Who:** webB1 review · **What:** `Move to pose`, `Move joints` and `Bend`
keep their target in `store.ui` (it survives a change of tab), so one press
could send a target entered minutes ago; the bend is relative and repeats
with every press. The page now shows a confirmation with the target, the
speed and the path, starts with the focus on Cancel, and sends nothing when
the command is no longer allowed once the answer comes (as `io.set_output`
already did). The old GUI moved on one press - say so if the operators want
that back for go-to.

### WB1R-2 A Cartesian STEP has no deadman - by the API (2026-11-19)
**Who:** webB1 review · **For:** architect / panel test list C5 · **What:**
a tap sends one `jog.cart.start {mode: "step"}`; nothing is held, so blur,
a hidden page or a change of tab do not end it (API.md 5.5: "a step
completes by itself"). At the slowest speed (1 mm/s) the largest step
(50 mm) runs 50 s; only STOP ends it. The page disables every jog button
while a step is in flight, shows it in the status line, and drops a tap
while the previous step command is unanswered. Decide whether a hidden page
should send `jog.stop` for a step as well (a page change only - the core
needs nothing new).

### WB1R-3 Last_Reject code 8 is missing in API.md 6.2 (2026-11-19)
**Who:** webB1 review · **For:** architect / app · **What:** section 6.2
lists codes 0..7; plc_v3_4.st has code 8 (classic point_move refused: gate
closed). The pages decode 8 themselves (`page.b1.reject.8`) when
`monitor.registers` sends no `last_reject.text`; the core's text for code 8
and the document should follow.

### WB1R-4 `web/js/pages/lib/b1_selftest.js` (2026-11-19)
**Who:** webB1 review · **For:** integrator / A · **What:** the regression
tests of B1's pages live in this module because the scratch area does not
survive a reboot and `scripts/check_web_browser.py` is not B1's file. It is
imported by nothing, runs only with the mock (`window.rmcMock`), and is
started from a WebDriver script or the console: `(await
import('/js/pages/lib/b1_selftest.js')).default('jog' | 'states' |
'layout')`, each part on a freshly loaded `?mock=1` page (`layout` once per
window size). Proposed: `check_web_browser.py --selftest` calls the three
parts; the install step may leave the file out of a release.

### WB1R-5 Tab-bar / box height at extreme scales (2026-11-19)
**Who:** webB1 review · **For:** A · **What:** at 620x1000 with `mm=9` the
one-column layout leaves the page box 0 mm high (the 3D view, the tab rows
and the two bars take everything). Not one of the four binding sizes; the
pages themselves reflow without sideways scrolling down to a 63 mm box.

---

## webB2 review

Notes of the reviewer of UI part B2 (pages program, points, vars, users), 2026-11-19.

### WB2R-1 `ctx.dialog.confirm` without `danger` starts with the focus on OK
**For:** A / B1 · **What:** a stray Enter / Space confirms a non-`danger`
question. B2's two motion questions (run-to-step, go-to-point) now pass
`danger: true` (focus on Cancel). Any other question that starts a motion or
switches an output should do the same, or the dialog service should offer a
"focus on Cancel" option that is not styled as destructive.

### WB2R-2 `web/js/pages/lib/b2_selftest.js`
**For:** integrator / A · **What:** regression tests of B2's pages (step
model, HTML injection, run-to-step, stale delete, go-to-point, long point
name). Imported by nothing, refuses to run unless `conn.mock`; start it on a
freshly loaded `?mock=1` page:
`(await import('/js/pages/lib/b2_selftest.js')).default()` -> `[[name, ok, detail]]`
(31 checks). Proposed: `check_web_browser.py --selftest` calls it; the
install step may leave the file out of a release.

### WB2R-3 What the pages need from the real core (verified against the mock only)
**For:** app / store · `program.step.update` with `merge: true` and a `step`
without `type`; `program.get` returning the same step objects for an
unchanged row (the page compares them after a `stale_rev` and before a
run-to-step is sent); `summary` filled for every row (it is the Data column
and the text of the run-to-step question - for COMMENT the old "// text");
`stale_rev` checked before anything else of an edit.

### WB2R-4 Deviations from the old GUI left as they are (user to decide)
* The point picker of a MOVEJ / MOVEL / BEND step is a list of the existing
  points (the old one was an editable combo: a name that does not exist yet
  could be typed). A missing reference of an old file is kept and shown.
* Run-to-step needs exactly ONE selected row and a confirmation; Go to asks
  and shows the target joints (the old GUI did neither).
* WB2-3 (editor ranges of API.md) stands.

## integrator (2026-11-19)
### I1 New status bit D212.D (bit 13) = ANY AXIS BUSY
`plc_v3_4.st` section 17 now sets D212.D while `M_Any_Busy` (any of U1\G31501 bits 0-5). No new label, no behaviour change in the ladder.
**For plcsim:** bring `ladder.cpp` in line (section 17) and add a test. **For plc:** decode it into the status snapshot (e.g. `any_busy`; only meaningful with the protocol marker D212.E). **For motion:** "start only from rest" (review R6 / MR notes) should require `any_busy == false` in addition to the position-based RestDetector when the marker is present; keep the position test as the fallback. **For app / web:** expose it in the state frame (`plc.flags`) and show it on the monitor page. To be done in the integration round.

---

## store review

Notes of the independent store reviewer, 2026-11-19.

### SR1 Fixed in store (for information)
* **Reader: object member limit.** `loadJsonStrict` / `loadJsonStrictOrdered`
  now refuse an object with more than `kJsonMaxObjectKeys` = 256 members
  (`invalid_file` "not valid JSON (an object with more than 256 members)").
  The order-preserving document looks keys up linearly: a program file with
  one step of 300 000 unknown fields kept the loader - and the ProgramStore
  lock - busy for minutes (hours at the 32 MiB size limit). One more entry
  for the ST2 list "stricter than the old GUI"; rule `keys` in
  `crosscheck_python.py`.
* **API numbers are always finite.** A file value that is finite in m / rad
  but not after x1000 / x180/pi (the old GUI accepts `"pos": [1e308, 0, 0]`)
  went out as `inf`, i.e. JSON `null`, in `program.get` / `points.list`. It
  is now sent as +-DBL_MAX; sent back unchanged the row keeps its file value.

### SR2 For app / the architect: a step added without its pose
`stepFromApiJson({"type":"MOVEJ"})` (also HOME, and MOVEL without `pos_mm` /
`rpy_deg`) is accepted and gives a move to all-zero joints / the zero pose.
API.md 5.10 says both "only `type` is required, a missing key takes the
default" and "MOVEJ / HOME need `joints_deg` ..., MOVEL needs `pos_mm` and
`rpy_deg`"; the file loader refuses such a step ("a default would be a
pose"). Left as it is because `test/app/test_core_app.cpp` adds
`{"type":"MOVEJ","point_ref":"P1"}` and the mock does the same; the web UI
always sends the pose keys. Decide: require the pose keys in the API at
least when `point_ref` is empty (one check in `store/json_api.cpp`).

### SR3 Known limits, not changed
* Peak memory of the reader on a hostile 30 MiB file (10 million empty
  containers, or 200 000 steps) is 1.5 - 1.8 GB measured under
  AddressSanitizer (less in a release build); bounded by `kJsonMaxBytes`.
* A points file may hold a name of any length (as in the old GUI); the name
  rule (200 bytes, no control characters) applies only to names created
  through `PointStore::set / rename`. Such a name then travels in every
  points list.
* `checkTargetDeg` (common/limits.hpp) formats into a 160 byte buffer: for
  absurd joint values (1e300 deg) the message is cut short where Python
  prints all digits. No overflow (snprintf).

---

## server review

Notes of the independent security / concurrency review of `server/`,
2026-11-20. Regression tests: `test/server/test_review.cpp`.

### SV1 Changes made by the review (server only, headers additive)
* **A password changed with `robot_mitsu_passwd` did not end the account's
  sessions** (the tool said it would; only removal / disable / role change
  did). New `UserDb::takeCredentialChanges()` reports accounts whose salt /
  hash was changed by ANOTHER process; the HTTP server ends their sessions
  and WebSockets (`account_changed`) on any request with a cookie, on the
  per-socket check and on its 1 s sweep. A change through the core's own
  `UserDb` (`account.set_password`, `users.set_password`, the re-hash at
  login) is NOT reported - **app** keeps deciding which sessions end there,
  exactly as before.
* **Parallel password guesses got more than `max_failures` checks**: every
  login in flight had passed `retryAfter()` before the first failure was
  recorded (up to 1 + `login_queue` = 9 checks instead of 5 per lock). New
  `LoginRateLimiter::lockedFor()`; the auth worker asks again right before
  `UserDb::verify` and records failure / success there.
* **Commands still queued when the server closed a connection were
  executed** during the closing handshake (up to `ws_close_grace_ms`, 1 s,
  after a kick, a logout, an expired session, a rate-limit close) - e.g. a
  queued `program.run` of a client that had just been kicked. They are now
  dropped at the moment the server decides to close (reply `aborted`, one
  audit line), and a queued ordinary command whose session ended meanwhile
  is not executed either (socket closed with `session_expired`). Urgent
  commands (STOP) are unchanged: always carried out.

### SV2 For everybody who builds: `http_server.cpp` needs ~5 GB of RAM
One compile of `src/server/http_server.cpp` (Beast, both stream types, `-g`)
was measured at 4.9 GB resident. Several agents compiling it at the same
time can exhaust the 16 GB of the PC (the PC rebooted three times during
this review while several of them ran; the cause of the reboots was NOT
established). Do not run more than two such compiles at once
(`MAKEFLAGS=-j2`, no parallel sanitizer builds).

---

## app review

Notes of the independent app reviewer, 2026-11-20. Regression tests:
`test/app/test_review.cpp` (R1-R8 there).

### AR1 Changes made by the review (app only; `core_state.hpp` additive)
* **STOP against a QUEUED start (R1).** A `stop` runs on the urgent lane and
  may finish before a start of the same connection that was received
  earlier but still waited behind a slow command; the start sampled the stop
  epoch only when its handler began and then moved. `stop` now records its
  receive time first; jog / move / program run / run_to / resume /
  `servo.set` received at or before it answer `aborted`.
* **MR2, session-less `jog.stop` overtaking its start (R2).** Remembered per
  connection (receive time); a jog start of that connection received earlier
  is refused, or stopped right after it began (`aborted`). A `jog.stop` that
  names a session does not touch a later start.
* **Shutdown (R3):** between the shutdown STOP and the end of `shutdown()`
  the command pool still ran commands (the main loop - deadman, FAULT
  watch - was already gone). Every command but `stop` is now `bad_state`.
* **io.set_output in FAULT (R4)** wrote to a ladder WITHOUT D212.E when the
  link came back monitor-only behind a latched FAULT; now `monitor_only`.
* **stale_rev first (R5, WB2R-3):** step.add parsed the step, step.delete /
  move / duplicate checked the row numbers against the CURRENT document
  before the revision - a stale client got `bad_args`.
* **store review SR2 (R6):** step.add / step.update refuse MOVEJ / HOME
  without `joints_deg` and MOVEL without `pos_mm` / `rpy_deg` when
  `point_ref` is empty (merge: a pose the row already holds counts).
  `{"type":"MOVEJ","point_ref":"P1"}` stays valid. API.md 5.10 rewritten
  accordingly (the contradictory sentence is gone).
* **Main loop vs file I/O (R7):** `program.open` / `program.save` held the
  document mutex across the file read / write, `calib.save` the calibration
  mutex across the point write; the main loop takes both for every state
  frame, so a big file or a slow disk stalled the loop that feeds the PLC
  heartbeat. The program file I/O now runs outside the document mutex
  (open / save / new / programs.delete serialised by a mutex of their own);
  the loop reads `calib_rev` atomically instead of taking the calibration
  mutex.
* **Activity generations (R8):** `CoreStateMachine::begin(activity,
  generation&)` / `end(activity, generation)` (additive). The late `on_done`
  of a job that outlived a FAULT + reset, or the late `jog_done` of an old
  session, ended the activity of a NEWER job / session (state IDLE while it
  moved, a jog could start next to it).
* `move.pose` is refused with `no_pose` while `moveit.conflict` (it was the
  only pose-dependent command without the check; no unit test - the
  conflict needs a ROS node).
* **Shutdown use-after-free (ThreadSanitizer):** `jobEnded()` notified the
  condition variable AFTER unlocking; `shutdown()` could return and the core
  object be destroyed while the worker was still inside `notify_all()`. Now
  notified under the lock.
* API.md 6.2 / 4.1: Last_Reject code 8 (WB1R-3; the core already sent its text).

### AR1b ThreadSanitizer on this PC - read before trusting a TSan run
GCC 11's libtsan does not intercept `pthread_cond_clockwait`, which
libstdc++ 11 uses for every steady-clock `wait_for` / `wait_until`: TSan
misses the unlock inside the wait and floods the log with false "double
lock" and data-race reports (392 in rmc_test_app). Preload a shim that maps
it onto the intercepted `pthread_cond_timedwait`:

```c
#define _GNU_SOURCE
#include <pthread.h>
#include <time.h>
int pthread_cond_clockwait(pthread_cond_t* c, pthread_mutex_t* m, clockid_t clk, const struct timespec* abs) {
  struct timespec nc, nr, rt; clock_gettime(clk, &nc); clock_gettime(CLOCK_REALTIME, &nr);
  long long d = (abs->tv_sec - nc.tv_sec) * 1000000000LL + (abs->tv_nsec - nc.tv_nsec); if (d < 0) d = 0;
  long long t = nr.tv_sec * 1000000000LL + nr.tv_nsec + d; rt.tv_sec = t / 1000000000LL; rt.tv_nsec = t % 1000000000LL;
  return pthread_cond_timedwait(c, m, &rt);
}
```
`gcc -shared -fPIC -o libclockwait.so clockwait.c`, then
`LD_PRELOAD=.../libclockwait.so ./rmc_test_app`. With it rmc_test_app
(110 tests, -DRMC_LOWER_REAL=OFF) runs clean, three runs in a row.

### AR2 For **webA / webB2** (mock)
The mock should answer `bad_args` for a step without its pose (AR1 SR2) and
`stale_rev` before checking rows, as the core now does.

### AR3 Open - integration round
* I1 `any_busy`: plc decodes it, the app does NOT put it in `plc.flags` yet:
  `scripts/check_web_browser.py` compares the MOCK's frame with the API.md
  example, so the frame, the API.md example / field table, the mock and
  `test_frames_and_log.cpp` (flags count 14 -> 15) must change together.
  App side: one line in `state_frame.cpp`.
* Not verified against the real lower modules (`RMC_LOWER_REAL=ON`) or
  robot_mitsu_plcsim, nor the launch file beyond reading it (AP4 stands).
* Live `event` frames are still not rate-limited (SR4 / AP2).

---

## webA review

Notes of the reviewer of UI part A (shell, widgets, services, 3D view, mock), 2026-11-20.

### WAR1 Done for the page reviews (WB1R-4/-5, WB2R-1/-2, WA1)
* **WB2R-1:** `ctx.dialog.confirm` now starts with the focus on **Cancel by
  default** (also without `danger`, which keeps only the red styling);
  `focus: 'ok'` opts out for a harmless question. This also covers the io
  page's "switch OFF" question (`danger: on`) and the stale re-apply
  questions. WEB.md 3.2 row updated.
* **WB1R-4 / WB2R-2:** `check_web_browser.py --selftest` now runs
  `b1_selftest.js` `jog`, `states`, `b2_selftest.js` and `b1_selftest.js`
  `layout` (at every window size), each on a freshly loaded page;
  `--no-page-tests` skips them. Currently 58 + 75 + 31 + 4 x 12, all pass.
* **WB1R-5:** at 620x1000 with mm=9 (a 69 x 111 mm screen) buttons of the
  action bar were painted OVER STOP. Fixed: the left part of the action bar
  is clipped at its column, STOP sits above it, and STOP is at most 35vw
  wide (never less than one 15 mm square). The page box at that scale is
  still ~2 mm high (status bar 3 rows, tabs 3 rows, action bar 4 rows) -
  not one of the binding sizes; not changed further.
* **WA1:** kept (finger more than 4 mm off the button ends the jog); WEB.md
  3.3 and the C5 panel test list now say so.

### WAR2 For everybody
* `mockControl.freezeFrames(on)` (additive): state frames stop while the
  socket stays open. The status bar now shows "No data from the core for
  N s" (red, LED amber, `data-stale` on `.shell-status`) once frames are
  600 ms overdue - before, nothing was shown until the ApiClient gave the
  socket up after 3 s.
* The browser check now also fails when anything is painted over STOP
  (7 x 7 hit-test grid) at every window size.
* `disabled` of a HoldButton still ends nothing by itself (frozen contract);
  a takeover / FAULT during a hold ends it through the keepalive within
  ~0.4 s - now tested.

## plc review (continued, 2026-11-20)

### PLR5 D212.D = ANY AXIS BUSY (integrator I1) - done in plc
* `StatusFlags::any_busy` (additive, `plc_types.hpp`; `reg::st::kAnyBusy = 13`
  in `register_map.hpp`). Believed only with the protocol marker D212.E; a
  ladder with the marker but without the bit simply reads false.
* The driver itself now uses it: `ctArm()` ("arm only from rest", P2.1) and
  the end-of-block rest test of `ctStream()` count the arm as moving while
  the bit is set (the position test stays as the fallback). A bit that stays
  ON (machine item 14 of `plc_v3_4.st`: does BUSY really drop after a STOP
  inside a continuous-path table?) makes `ctArm()` refuse with `busy` after
  its bounded rest wait, and a block's end would be reported as a CT time-out
  instead of done - the safe side, but **verify on the machine**.
* **For plcsim:** the fake-server test `ReviewDriver.AnyBusyBitIsDecodedAndGatesTheCtArm`
  covers the driver; once `ladder.cpp` sets bit 13 the sim-backed tests run
  with it automatically. **motion / app / web:** read `snapshot().flags.any_busy`
  as I1 says.

### PLR6 Fixed: a re-connect showed `Online` with empty D124 shadows
`openLink()` set the link `Online` before the seeded D124 / D126 shadows were
in the snapshot: for a moment an `Online` snapshot showed Servo ON / Manual
Mode as off (found by a TSan run of the simulator re-connect test). The
shadows are now published before the link turns Online. Regression test
`ReviewDriver.ReconnectNeverShowsOnlineWithEmptyShadows`. Nothing to change
elsewhere; consumers should still ignore a snapshot with `valid == false`.

## server review 2 (2026-11-20)

Second reviewer of `server/` (took over from "server review" above, whose
SV1 changes were verified and kept). Regression tests in
`test/server/test_review.cpp`.

### SV3 Changes (server only; no public header changed)
* **`http_server.cpp` is split into five translation units** plus the
  PRIVATE header `src/server/http_server_detail.hpp` (not installed, not a
  contract): `http_server.cpp` (HttpServer: listen / accept / stop),
  `http_session_plain.cpp`, `http_session_tls.cpp`, `ws_session_plain.cpp`,
  `ws_session_tls.cpp`. No behaviour change. Measured (RelWithDebInfo,
  `/usr/bin/time` as compiler launcher): the biggest unit
  (`ws_session_tls.cpp`) needs 2.9 GB / 85 s, the others 0.8-2.3 GB; the
  whole server library + tests build in 6.5 min wall with `-j2` (before: one
  unit of 4.9 GB, 5-26 min). SV2's advice "at most two server compiles at
  once" still holds (`test/server/test_tls.cpp` alone needs 3.2 GB).
* **A STOP frame over the WebSocket rate limit was dropped**: the frame that
  found the token bucket empty closed the socket (`rate_limited`) without
  being looked at - also when it was `stop` / `jog.stop` (e.g. somebody
  hammering the STOP button). Such a frame is now still handed to the urgent
  lane (the socket is closed all the same, no reply); the same holds for a
  frame that is read after the server decided to close the socket.
* **A protected mount / file route inside the web root was reachable without
  its role check**: routing compares the RAW path with the mount prefixes,
  so `/%70rivate/x` (or the directory's own name, if it differs from the
  URL prefix) fell through to the UI branch and served the file to anybody.
  Not reachable with today's defaults (meshes / motion logs / URDF lie
  outside `web_root`), but one config change away. The UI branch now refuses
  every file inside a mount with a role or equal to a file route with a role.
* Tests added: `ReviewUrgent.StopOverTheRateLimitIsStillCarriedOut`,
  `ReviewHttp.MountInsideTheWebRootIsNotServedAsAUiFile`,
  `ReviewLimits.PerAddressAndRemoteConnectionLimits` (the per-address and
  remote/reserved connection limits, which the implementer could not test:
  the server listens on this PC's LAN IPv4 address for ~2 s; skipped when
  there is none).
* Runs: ASan+UBSan and TSan builds of `rmc_test_server` are clean (no
  report); RelWithDebInfo 55/55 incl. `PasswdTool.RoundTrip`.

### SV4 Known limits, not changed (for web / app / the integrator)
* **web:** a frame that arrives AFTER the server sent its close frame is
  discarded by Beast itself (it suspends the read and drains until the
  peer's close) - also a `stop`. The window is about one round trip after a
  kick / logout / session end / rate limit / shutdown. If the socket closes
  while a STOP is unanswered, send it again with `POST /api/stop`.
* Bytes a client sends right after the upgrade request, before the 101
  arrived, are lost (browsers never do that).
* `robot_mitsu_passwd verify` on an account stored with fewer than 600 000
  PBKDF2 iterations re-hashes it; the core sees a foreign credential change
  and ends that account's sessions (`account_changed`). Only old files.
* Loopback peers are not counted per address: a local process can use every
  HTTP / WebSocket slot (loopback is trusted by design).
* Not verified: a real browser, a reverse proxy, the real CoreApp, TLS
  against a real client other than the test's Beast/OpenSSL client.

## integration round (w3, 2026-11-20)

Everything that was run, the measurements and the defects with their fixes
are in `docs/INTEGRATION.md`. Entries here are what changes the contract or
stays open.

### IR1 I1 is done end to end
plcsim sets D212.D (section 17, not with `--old-ladder`); the state frame
carries `plc.flags.any_busy` (15 flags; API.md example and table, mock,
monitor LED "Axis busy"); motion's START ONLY FROM REST
(`RestDetector::feed(StatusSnapshot)`, additive) is never "at rest" while the
bit is set with the marker - positions stay the fallback. AR3 / PLR5 closed.

### IR2 `Planner::computeCartesianPath` is now true for MoveItClient
move_group (MoveIt 2.5.9) answers with TOTG time samples every 0.1 s, not
with points every `max_step`; the Cartesian jog and the manual bend therefore
ran the tip up to 4x the commanded speed (the reference GUI has the same
flaw). `MoveItClient` re-samples the answer to even tip progress
(`motion::resampleByTipProgress`, additive in planner.hpp; FK of every point)
and runs the flip guard before and after. MR5 (bend slower than asked)
still holds in the same way.

### IR3 A MOVEL to where the tool already is, is done without moving
Within 0.5 mm / 0.1 deg (`kMoveLAlreadyThereM/Rad`, additive) of the target,
judged at rest from FK of the PLC actuals. Before: one-point plan, 30 s of
retries, run failed. Deviation from the reference (which failed the same way).

### IR4 Jog stop of a closed connection: app's own stop lane, final
Not `HttpServer::postUrgent` (one urgent thread shared with every `stop`; a
jog stop blocks up to ~150 ms). AP3 / S1 settled; core_app.hpp updated.

### IR5 Meshes of a `--symlink-install` description package
Served as explicit file routes (the names present at start-up); the server's
"real path must stay inside the mount" rule is unchanged.

### IR6 Open after this round (details INTEGRATION.md 6)
* pick_ik answers are ~1 mm off (`cost_threshold: 0.001` in
  robot_mitsu_moveit_config, not this package) - move.pose / MOVEL precision.
* A 10 mm point spacing at 250 mm/s is 40 ms per CT point: measure the FX5U
  handshake (`plc.last_ack_ms`) before allowing fast Cartesian jogs (PLR4).
* `stopping` refuses starts for ~50 ms after every STOP (also the connect
  acknowledge and reset) while the state reads IDLE - the UI could retry a
  servo / jog start once instead of showing "retry".
* move_group segfaults on shutdown (MoveIt 2.5.9); harmless.

## final round - ladder

Files: `plc_v3_4.st`, `src/robot_mitsu_plcsim` (ladder.cpp / ladder.hpp, tests,
README), `gui/PLC.py` (`REJECT_TEXT[8]` only). No register was added, moved or
re-typed; D184 gains no new code. The ST file is still uncompiled.

### FL1 Section 24 starts every axis at most once per arm (LAD-1, closes P2.2)
Six new non-retained Bit labels `M_CtSeen1..6` (no device). The arm (section
22) clears them; section 24 sets `M_CtSeenN` while `Ct_Start_Hold` when
`U1\G31501.(N-1)` is on, raises `[Cd.184]` only for axes not yet seen, and
ends the hold when all six are seen or `Ct_Start_Hold_Cnt` has run out. An
axis that finished a short block inside the hold is no longer started again
from No.1. The core's zero-travel dither (`ct_shape_zero_travel`) is no
longer needed for THIS reason; it was not touched and may stay.
* **Residual, changed behaviour:** section 24 cannot tell BUSY of the previous
  block from BUSY for this arm. An axis that is BUSY on the arm scan is "seen"
  at once and never gets a start for the new block. Before, that was the case
  only when the other axes completed the "all six BUSY" picture; when they
  did not (zero-travel axes that never show BUSY) the v2.8 logic started the
  straggler when its own BUSY dropped. The simulator test
  `ArmWhileOneAxisIsBusyStartsItWhenItFinishes` asserted that and is now the
  trait `TraitArmWhileOneAxisIsBusyNeverStartsItEvenWhenTheHoldLasts`.
  Core / old GUI: arm only when no axis is BUSY (D212.D = 0). Telling the two
  apart in the ladder needs a second bit per axis ("start raised for this
  arm") - not done, the integrator decided six labels.
* `plc_v3_4_checklist.md` (not a file of this group): add `M_CtSeen1..6` to
  the label list of section 1, and the new VERIFY items 17 - 19 of the ST
  header.

### FL2 Code 8 also for a JOG bit and D124.5; D124.6 still holds back (LAD-3)
A classic point_move requested while a D126 bit is set or D124.5 = 1 is
refused with `Last_Reject = 8` (D124.1 cleared, Cmd_Ack not advanced, sequence
remembered) instead of waiting and starting by itself on JOG release. The
target check still comes first (invalid target = 7).
* **D124.6 is NOT refused** (integrator rule applied): the old GUI publishes a
  MOVEL result (`box['result']`, program_ui.py `_movel_worker`) BEFORE its
  `finally: plc.ct_owner(False)` has run, and `ct_owner(False)` first does
  `cleanse_slot2()` (a status read + a CT handshake) before it writes
  D124.6 = 0. The GUI tick can therefore dispatch the next MOVEJ
  (`arm_position()` + `point_move()`) while D124.6 is still set. Refusing
  there would fail programs that run today. The residual (P2.5 / P2.3: the
  held request goes out on the release scan, into section 23's stop hold, and
  is acknowledged but lost) is documented in the ST header under code 8.
* Core: `PlcDriver` already refuses both cases on the PC side
  (plc_driver.cpp, "a JOG bit is set" / "CT owns the axes"), nothing to
  change. The text of code 8 in `plc/register_map.hpp` ("gate closed (manual
  mode off, module not ready, forced stop or servo OFF)") should also name
  "JOG bit set / D124.5" - text only, core group.
* `rmc_test_plc` of the integrated build (w3), run against the new simulator:
  87 / 87 pass.

### FL3 Not changed
* LAD-7 `U1\G35 := 1` (forced-stop input disabled): user decision, untouched.
  The reviewer's pre-test item "confirm that the E-stop also removes servo
  power in hardware (STO / MC), independent of the PLC" belongs in
  `plc_v3_4_checklist.md` section 9 - not a file of this group.
* LAD-9: comments only (H0100 + pattern, code 8 in the D184 map, D212.D /
  M_Any_Busy).

### FL4 CT arm is refused while any axis is BUSY (integrator follow-up to FL1)
Supersedes the "Residual, changed behaviour" bullet of FL1: the stale-BUSY
axis can no longer be left out silently.
* `plc_v3_4.st` section 22: the arm gate has `AND NOT M_Any_Busy` (this scan's
  value, section 3.5). Refused -> `Ct_Start_OK = 0`, `Last_Reject = 5`. Header:
  C3 rewritten with the reason (P2.1 / LAD-1), code 5 text, behaviours list,
  VERIFY item 19. Sections 23 / 24 do not need an arm while BUSY; a classic
  point_move and an arm cannot start in the same scan (M212).
* **Machine risk to verify (VERIFY 19):** BUSY must drop after a normal block
  end, after a STOP inside a CT table, after a JOG release and after the
  release hold. If the module keeps BUSY ON after a STOP inside a table (the
  v3.2 note; simulator `PLCSIM_CT_STOP_BUSY=until_abort`), NO CT block can be
  armed until a classic point_move has run.
* Simulator: `ladder.cpp` in line; the four arm-while-BUSY traits are now
  `ArmWhileAllSixAxesAreBusyIsRefusedWithCode5`, `CtArmWhileBusy.*` (two
  module readings) and `TraitBusyStuckAfterAStopRefusesEveryArmUntilAPointMoveRan`.
  plcsim_test 269 / 269; `rmc_test_plc` (w3 binary) 87 / 87 against it.
* Old GUI `gui/PLC.py`: `read_status()` returns `any_busy` (bit 13, only with
  the marker); `ct_arm()` waits up to 0.5 s (`CT_ARM_BUSY_WAIT_S`) for it to
  clear when the marker is present, else returns False with last_error
  "axes still BUSY (D212.D)". Old ladder: path unchanged. No caller needs a
  change (all report `last_error` on a False / None). Not run against a PLC
  or the simulator, only py_compile.
* Core: the code-5 text may add "or an axis still BUSY". The driver already
  waits for any_busy before arming. The w3 end-to-end scenarios were not
  re-run with this simulator.

## final round - server

Findings of the final review for server/ + store/ and what became of them.
Tests: `test/server/test_final.cpp` (new), additions in `test_pure.cpp`,
`test_tls.cpp`. Items marked **-> core / web / integrator** need a change
outside server/.

### FS1 (SEC-1) Only (account, source address) is locked; the network is throttled
`LoginRateLimiter`: the per-/24 key no longer locks anything. LOCK key = the
pair account + source address (`addressKeyOfIp`: IPv4 the address, IPv6 its
/64). The network key (`rateKeyOfIp`) and loopback only DELAY the password
check: `LoginRateLimiter::delayMs()` (new), `RateLimitConfig::net_delay_ms`
500 / `net_delay_max_ms` 4000 / `loopback_delay_ms` 250 /
`loopback_delay_max_ms` 1000 (new, not in core.json). The HTTP server waits
on a timer of the connection (at most 10 s; cancelled by stop()), then
`lockedFor` -> verify as before. `retryAfter` / `lockedFor` look at the pair
key only. API.md 'Rate limit' rewritten.
Honest limit: a delay is not a hard bound against somebody who rotates source
addresses inside one /24 (5 guesses per address and account per lock period);
what bounds that is the global 20 logins/s, the one auth worker (~4 checks/s)
and the 8 connections per address. That is the price of "a correct password
from another host is never refused" (integrator decision).

### FS2 (SEC-4) Loopback: slowed down, never locked - **-> core**
Loopback failures are now counted (one key for all of loopback) and delay
further loopback logins by 0.25 s per failure, at most 1 s; no lock.
* **-> core**: `account.set_password` (core_app_commands.cpp,
  cmdAccountSetPassword) calls `retryAfter` / `onFailure` through
  `AccountsPort`, which has no `delayMs`. Its wrong-old-password guesses are
  counted and locked per (account, address) for remote clients as before, and
  on loopback they now feed the loopback throttle, but the command itself is
  not delayed. Add `delayMs` to `AccountsPort` and sleep that long on the pool
  thread before `verify` (the reviewer measured 12 guesses in 3.1 s there).
* **-> integrator (docs)**: "on the panel the minimum role is local_role"
  is now stated in http_server.hpp (IDENTITY) and in API.md 'Rate limit'
  (the only API.md section this group may edit). It belongs into the
  identity / roles text of API.md, WEB.md and the install notes too, with
  the recommendation `server.local_role: "viewer"` where operators must log
  in on the panel.

### FS3 (SEC-2) Audit: one line per distinct (cmd, code)
`RefusalDedupe`: 256 keys per WebSocket (was 16; more than cmd_burst +
cmd_rate_per_s lets through in the window). Different refusals are never
filed under another command's name. Beyond the cap ONE summary line per
second: `{"cmd":"*","ok":false,"error":"merged","args":{"merged":{"<cmd>|<code>":n,...<=16},"others":n}}`
(HTTP refusals: keys `<address>|<cmd>|<code>`, 256 in total). audit.hpp
describes it. NOT changed: HTTP refusals with the same (address, cmd, code)
but different texts (e.g. Origin refusals of different origins) are still one
line per second showing the newest text with `repeats` - that is the
documented "identical (connection, cmd, code)" rule, and keying on the
attacker-chosen Origin would let one client fill the table.
* **-> integrator (docs)**: API.md / INTEGRATION.md do not mention the `*`
  line; whoever reads audit files with a script should know `cmd: "*"`.

### FS4 (SEC-5) HSTS
`Strict-Transport-Security: max-age=31536000` on every response over TLS
(HTTP responses, the WebSocket 101, the 503 of a refused upgrade); never
without TLS. No includeSubDomains. Side effect to know: browsers apply HSTS
per host NAME on all ports (and ignore it for IP-address URLs) - after one
visit by https://name:8262 that browser will not open plain http:// services
under the same name any more.
* **-> web (scripts)**: `scripts/robot_mitsu_ui` still tries http:// first
  and falls back to https://; with `server.tls` it should try https:// first
  (second half of SEC-5).
* Not changed: CSP `style-src 'unsafe-inline'` (the UI sets inline styles;
  removing it is a web change).

### FS5 (SEC-6) Several session cookies
`cookieValues()` (new, static_files.hpp); `identify()` looks at every
`rmc_session` cookie in every Cookie header: values that are no live session
are ignored; more than one DISTINCT live session, or more than 8 cookies of
the name -> no session is accepted (loopback then gets local_role, a remote
client 401). A planted invalid cookie no longer logs the user out; a planted
VALID cookie of another account can no longer switch the identity - it makes
the request unauthenticated instead (the user must clear cookies; only TLS
with the `__Host-` prefix prevents the planting itself).
* **-> web**: a UI that keeps getting 401 / `login_required` right after a
  successful login may be in exactly this state; a hint "clear the cookies
  of this site" would help. Not required.

### FS6 (DEP-6) Audit write failure is observable - **-> core**
`AuditLog::health()` -> `AuditHealth {failing, failures, written,
last_failure_text, last_failure_time, last_failure_unix_ms}` (new;
`lastError()` unchanged). `failures` counts every entry that was not written
and never resets; `failing` is true until a write succeeds again.
* **-> core**: nothing in app reads it yet, so the UI still learns nothing.
  Poll `audit->health()` (1 Hz is plenty) and emit an error event /
  `core.notice` "audit log not written: <last_failure_text>" when `failures`
  grew, clear it when `failing` is false again; mention it in the docs.

### FS7 (DEP-14) $ROBOT_MITSU_USERS - **-> core, one line**
`server::defaultUsersFile()` (new, auth.hpp): `$ROBOT_MITSU_USERS` if set and
not empty, else `~/.config/robot_mitsu_core/users.json`. `robot_mitsu_passwd`
uses it (behaviour unchanged, CLI contract kept).
* **-> core**: `src/app/config.cpp:488-491` still builds the default itself,
  so the core ignores the variable until it says
  `c.server.users_file = server::defaultUsersFile();` for an empty
  `server.users_file` (keep the "no home directory" error for an empty
  result; an explicit `server.users_file` in core.json keeps priority, like
  `--file` in the tool). Until then the defect is NOT closed. If the core
  group prefers not to honour the variable, delete it from
  `defaultUsersFile()` instead - one place either way.

## final round - web

Fixes of the final review round in `web/` and `scripts/` (findings UI-1 ..
UI-11, SAF-1, PAR-1, PAR-3, DEP-8, DEP-13). What changed the contract is in
`docs/WEB.md`; entries here are decisions, deviations and what stays open.

### FW1 Decisions recorded
* **PAR-1 record speed.** The program page has its own record speed
  (`store.ui.program_rec_speed`, default 50 %, not persisted over a reload)
  for Rec J / Rec L / Add, shown beside those buttons. The action-bar speed
  (`ui.speedPct`, default 30 %) is joint jog / go-to / go-to-point only. In
  the short wide layout (the 1280x800 tab) the field took a cell of the
  two-column tool grid: "▷ To" (run-to-step) is one cell wide there instead
  of two, and stands before ▲ ▼.
* **PAR-3 Cartesian tap step.** The default stays **1 mm** (old GUI:
  10 mm) - the safer direction, decided by the integrator. But see FW2.
* **UI-1 jog side.** `jogSide: left` moves the whole tabbed panel to the
  left screen edge (a mirrored page alone would put the pad in the middle
  of a two-column screen), and keeps "−" left of "+" on both sides (a true
  mirror would swap the directions under the operator's fingers).
* **UI-2 stale.** Disabled = every control that sends a command (through
  `canSend`); local controls (tabs, 3D view buttons, device settings, the
  speed value, mode selectors) stay usable. `jog.keepalive` stays allowed so
  that a held button ends through its own 250 ms rule and sends `jog.stop`.
  The socket give-up time (`STALE_STREAM_MS` 3 s + one 1 s tick) was NOT
  shortened to 1.5 s: a drop loses the control token, and with the stale
  flag nothing can be sent in that window anyway. Not done (server side,
  optional in the finding): a client send time in motion / servo commands.
* **UI-8 contrast.** Beyond the finding the error red was split the same
  way (`--c-error-fill` under white text, a lighter `--c-error` as text).
  Not done: the light theme's `--c-warn` as TEXT on a light surface (about
  2 : 1) and the limit-zone colours `--c-zone-1/2` as text.
* **UI-9.** The Data cell shows a motion step's own target short (whole mm
  / degrees: `745/-1/1012 mm · -180/0/-177°`, `J 1/-30/127/0/82/1°`) and
  wraps to two lines; the core's full `summary` is the cell's title and is
  what the run-to-step question shows. The mock's `summaryOf` now produces
  the core's texts (`store::stepSummary`), which it did not before.

### FW2 For the core group: Cartesian steps of 1 mm and 0.1 mm fail (w3 build)
Seen while testing SAF-1 against the integrated w3 binaries (simulator,
MoveIt, work pose J = 0, 35, 87, 0, -94, 16): `jog.cart.start` with
`mode: step` and `step: 1` or `0.1` is accepted and ends at once with
`jog_done` "workspace edge/obstacle - path too short", on every axis tried
(x, y, z, both directions) - the robot does not move. 5 mm works (z -4.5 mm,
x +0.8 mm drift), 10 mm moved 9.8 mm and then reported "servo never reached
the target (CT timeout)". So with the default step of FW1 (1 mm) a tap does
nothing on that build; two of the four offered steps (0.1, 1) are unusable.
Probably the re-sampling to even 10 mm tip steps (IR2 / D4) leaves a line
shorter than one step with a single point. Not a web defect; the UI sends
what API.md says. If it cannot be fixed, the default step must be 10 mm and
the 0.1 / 1 mm choices should go (`hello.limits.cart_steps_mm`).
(`w4/fix_web/py/step_probe.py`, output in `w4/fix_web_report.md`.)

### FW3 DEP-8: a snap Firefox cannot use ~/.local/state either
Decided: the kiosk profile under `~/.local/state/robot_mitsu_ui` (not /tmp).
Measured on this PC (Firefox 154 snap): with `--profile` under
`~/.local/state/...` Firefox creates nothing there and answers "Firefox is
already running, but is not responding" - the snap's `home` interface hides
every hidden directory of the home directory, so it falls back to the
default profile of the running browser. `scripts/robot_mitsu_ui` therefore
uses `~/snap/firefox/common/robot_mitsu_ui` when the Firefox is the snap
(detected from the command's path / wrapper) and
`~/.local/state/robot_mitsu_ui/firefox` otherwise. Verified with the real
snap Firefox on a headless compositor while the user's Firefox was running:
own instance, the UI is loaded, and after `kill -9` (three times) the next
start loads the UI again. NOT verified by eye: that no first-run tab lies in
front of the UI (no screenshot of a kiosk window without WebDriver) - look at
the panel once. A `--browser` command that names its own profile (`-P`,
`--profile`) keeps it and gets no `--no-remote`.

### FW4 Open / to do on the real panel
* **UI-5**: measure CPU with the jog page open on the real panel PC with the
  panel preset (15 fps, no antialiasing, pixel ratio 1); a hold button's
  keepalive must not miss 250 ms. Only the settings exist; nothing was
  measured on weak hardware.
* **UI-1**: with ten tabs (engineer) the tab bar has two rows at 1280x800 now
  that the gap between tabs is the full 1.5 mm (UI-7); the page box is
  81.6 mm high and the 79.5 mm jog pad fits with 2 mm to spare. Whenever the
  page box is lower than the pad - a banner (core notice, "UI was updated",
  version mismatch) takes 9 mm or more from the main area - the jog page
  scrolls inside itself and its scroll bar pushes the pad 2 mm inward
  (5.0 / 25.5 mm from the edge instead of 3.0 / 23.5). Run the edge check of
  `check_web_browser.py` on the panel itself once (its fonts decide where
  the tab bar wraps).
* A stale refusal is judged at the moment of the call: after the page's own
  thread was blocked for more than 600 ms a press that is handled before the
  queued frames is refused once ("no data from the core - the command was
  not sent"). The safe direction; not seen in the tests.
* The core may add state fields (effective go-to speed, notices): the UI
  does not depend on any of them yet.

## final round - core

Fixes of the final review for plc / motion / seq / app / launch / config
(SAF-2/3/4/6, LAD-2 recovery, DEP-5/6/7/9/10, DEP-3 domain, PAR-2/4) plus the
requests of the other groups (FS2, FS6, FS7, FL2, FL4, FW2). Tests:
`test/plc/test_final_round.cpp`, `test/motion/test_final_round.cpp`,
`test_busy_recovery_sim.cpp`, `test_cart_step_sim.cpp`,
`test/app/test_final_round.cpp`, additions in `test_driver_sim.cpp` and
`test_ros_nodes.cpp`.

### FC1 (SAF-3) Frozen PLC scan = lost link, reason `plc_frozen`
`PlcConfig::scan_frozen_ms` / config `plc.scan_frozen_ms` (300; 0 = off, else
100..10000). D220 unchanged for that long while reads succeed and D212.E is
set: one STOP + D126 := 0 is written (found by the first scan), event
`plc_frozen` (error), link Lost with `StatusSnapshot::scan_frozen`; the
background re-connect is refused while D220 still holds the same value (no
Online / Lost flapping). Core: FAULT with reasons `plc_lost` + `plc_frozen`,
text "PLC scan frozen ...". STRICT: also a ladder whose D220 never counts is
"frozen" 300 ms after the connect.
* **-> checklist (integrator):** before the first connect on the machine,
  watch D220 count in GX Works (label PLC_Scan_Counter = D220, section 19).
  If it does not, the core is unusable until `plc.scan_frozen_ms: 0`.
* Not covered: monitor-only (no marker) - nothing is written there anyway.

### FC2 (SAF-4) Short alive limit for every held jog
`Plc::setHoldJogActive(bool)` (new, NOT pure - default no-op, so
`test/support/null_plc.hpp` is untouched). `JogController::tick()` sets it
every tick for a joint hold and a Cartesian hold; the driver then uses
`alive_stale_jog_ms` (400) also without a D126 bit. A Cartesian STEP keeps the
long limit (it has no deadman by the API, WB1R-2).

### FC3 (SAF-2) Manual straight line: tool speed capped
`LadderOptions::max_tip_speed_mms` -> `Pacing::tip_cap_mms / seg_len_m`: no
planned segment (<= max_step of tool travel) in less than max_step / cap.
`move.pose` with `linear: true` sets `motion.cart_speed_mms_max`; program
MOVEL / BEND are unchanged. Reply `{"linear": true, "tip_speed_max_mms"}`,
state frame `job.tip_speed_mms` (new key, in API.md) and `job.text`
("tool speed limited to 250 mm/s (100 % would be up to 742 mm/s)"), event
`tip_speed`. Measured (simulator + move_group): 200 mm at 100 % now 1.2 s
including planning and settle (0.37 s before).
* The cap relies on "planned points are at most max_step apart" - the same
  assumption the Cartesian jog paces with. Acceleration ramps of the servo are
  not part of it (a Cartesian hold at 250 measured 252 mm/s).
* **-> web:** the go-to confirmation can show `hello.limits.cart_speed_mms[1]`
  for the linear form and `job.tip_speed_mms` while it runs; the mock needs
  `job.tip_speed_mms: 0` in its state frame.

### FC4 (LAD-2 / FL4) BUSY stuck after a stop: one zero-travel move
`motion/busy_recovery.hpp` (`BusyStuckWatch`, `clearStuckBusy()`), wired in
`CoreApp::tick()`; needs the new snapshot fields `stop_count`, `last_stop_s`,
`last_motion_s`. When D212.D is still set 1.5 s after the stop latch was last
seen, positions quiet for 1.5 s, core IDLE, no job / jog, no fault, marker
present, gate already open (Module Ready, Servo ON, Manual Mode): ONE
`point_move` to the actual position as a normal job (kind `busy_recovery`,
STOP aborts it). Events `busy_recovery`: warn "... sending ONE zero-travel
move", then warn "BUSY stuck after stop - cleared with a zero-travel move";
or, when the bit is still set 1.5 s after the attempt: error + notice "PLC
axes still BUSY after stop - press Reset / check the module" and every motion
start (not `servo.set`, not `stop`) is refused `bad_state` with that text
until the bit drops, the link goes, or `reset` (which allows one more
attempt). Once per stop; the STOP a failed attempt sends to withdraw its own
request does not count.
* Deliberate limits: (1) the recovery never switches the servo on - after an
  E-stop it runs once the operator has pressed Servo ON; (2) it is tied to a
  stop seen on THIS connection (`stop_count` > 0; a re-connect's own STOP
  counts); (3) a start pressed inside the first 1.5 s after the stop still
  waits at its rest gate (4 s) and a CT start then fails with the ladder's
  code 5 / "axes are still moving or BUSY" - the recovery follows when that
  job has ended.
* With the new ladder (FL4) the refusal text of a CT arm names "an axis is
  still BUSY (D212.D)" among the gate conditions; `rejectText(5)` / `(8)` and
  API.md 6.2 carry the new meanings (FL2 / FL4).
* Tested against the simulator with `PLCSIM_CT_STOP_BUSY=until_abort`
  (old and new ladder); whether the REAL module clears BUSY on a zero-travel
  start is VERIFY 19 of the ST header - **-> checklist**.

### FC5 (SAF-6 / B3) `app.on_control_lost`
New config section `app`: `"on_control_lost": "continue" | "pause" | "stop"`
(default continue = as before). Applied when the holder's connection closes
or is kicked (not on `control.release` / a take-over - a holder is present
then). pause: a running program is paused; a go-to / bend is stopped. Event
`control_lost` (warn, `data.action`). **User decision still open** - the
default was not changed.

### FC6 (DEP-5 / DEP-6) Event file, audit health
`app/event_log.hpp`: `<logs_dir>/events-YYYYMMDD.jsonl`, mode 0640, retention
= `server.audit_keep_days`; every warn / error event plus the info events
core_state, plc_connect, plc_disconnect, link_online, link_reconnect, control,
settings_changed; own writer thread, bounded queue. Written whenever the HTTP
server runs (`CoreAppOptions::event_log` for tests). The main loop polls
`AuditLog::health()` once a second: error event `audit_log` + notice "audit
log not written: <text>" when failures grew, info event + notice removed when
it writes again; the event log's own failure is the error event `event_log`.
* The audit poll has no unit test (the AuditLog exists only with the HTTP
  server); the event-log failure path is tested.
* **-> docs (integrator):** BUILD.md "Files the core writes" needs the
  events file; `/.gitignore` already covers `/logs/`.

### FC7 (DEP-7) Who decides the PLC address
Start-up prints "robot_mitsu_core: PLC <ip>:<port> unit <n> (from <source>)"
and, when a `--config` file was given and settings.json changes any of its
run-time values, a NOTE on stderr and the same text as the start-up notice of
the UI (every start, until the values agree). Precedence documented in
`config/core.example.json` and `--help`. **-> docs:** BUILD.md.

### FC8 (DEP-9) Motion-log limits
`motion.motion_log_max_mb` (500; oldest sessions deleted after a save, never
the one just saved; 0 = off) and `motion.motion_log_max_minutes` (120; the
recording stops and saves itself; 0 = off). Not done here: ROS logs
(`~/.ros/log`, move_group ~35 MB/day) - **-> docs / deploy:** set
`ROS_LOG_DIR` and purge it by cron; the launch does not delete files.

### FC9 (DEP-10, DEP-3) Launch
`sim:=false` passes `--no-sim`. New argument `ros_domain_id` (default 42):
`ROS_DOMAIN_ID` of every node of the launch, OVERRIDING the shell's value.
* **-> integrator / everybody with an isolated run:** an exported
  `ROS_DOMAIN_ID` no longer reaches the launched nodes - pass
  `ros_domain_id:=<n>`. Terminal tools need `ROS_DOMAIN_ID=42`.

### FC10 (PAR-2, PAR-4)
Rec J / Rec L default name: `P%03d` / `L%03d` of steps + 1, counted on until
free (API.md updated). `servo_max_dps` 1..100 in the config file, in
settings.json and in `settings.set` (API.md updated).
* A settings.json that already holds a value above 100 is refused as a whole
  at start-up (backed up as `.corrupt-<n>`, the config file's values are
  used, notice). **-> web:** `RANGE.servo_max_dps` in
  `web/js/pages/connection.js` must be 1..100, and the field should not round
  to 3 decimals (the core takes the number as sent).

### FC11 (FS2, FS7) Requests of the server group
`AccountsPort::delayMs` (new, pure): `account.set_password` waits
`LoginRateLimiter::delayMs()` (at most 10 s) on its pool thread before the
check. An empty `server.users_file` is `server::defaultUsersFile()`
(`$ROBOT_MITSU_USERS`).

### FC12 (FW2) Short Cartesian lines: the exact end point
Cause (measured against move_group, w4 probe): its Cartesian interpolation
solves every point with the IK plugin's tolerance (pick_ik, ~1 mm) and drops
near-identical points. A 0.1 / 1 mm line came back with fraction 1 and ONE
point ("path too short", nothing moved); 5 mm ended after 4.6 mm, 10 mm after
9.5 mm. `MoveItClient::computeCartesianPath` now, for a completely planned
path, moves the last point ONTO the last waypoint: `refineToPose()` (damped
Newton, numeric Jacobian through compute_fk, ~15 FK calls) and
`withExactEnd()` (points within a quarter step of the end are merged into
it). A one-point answer with fraction 1 becomes [start, exact end]. Measured
after the fix (real move_group): every tap 0.1 / 1 / 10 / 50 mm on x / y / z
and 0.1 / 1 / 5 deg ends within 0.001 mm; end to end (core + simulator +
move_group) all 17 taps report done on the commanded offset. The same code
serves hold lines, MOVEL and bend arcs when they are planned completely
(fraction 1); a line cut at the reach limit keeps move_group's end.
* The refined end state is not collision-checked again (it lies within the
  IK tolerance of a state move_group did check). A `check_state_validity`
  call could close that; not done.
* INTERMEDIATE points keep move_group's tolerance (up to ~1 mm beside the
  line): that is the known IK-precision item of the moveit config (user).
* The old GUI has the same limit with this move_group (it also needs two
  points); it was not touched.

### FC-SIM For the ladder / simulator group: an axis can stay BUSY for ever
Found with `CartStepSim` (1 mm tap at 50 mm/s -> "CT timeout" although every
axis is on its target). `src/robot_mitsu_plcsim/src/module.cpp`
stepPositioning(): when the travel of a point is an exact multiple of
speed x cycle time, rounding can leave the axis ~1e-19 deg short;
`limitSpeed()` answers 0 for such a remainder (`sqrt(b*b - 2*q*c)` == b), so
the axis never arrives and never drops BUSY -> D212.D stays set -> the core
waits and reports a CT timeout. Seen on the resting axes' 0.001 deg dither
(0.05 deg/s x 4 ms x 5 cycles); which moves hit it is a matter of rounding
(1 mm at 50 mm/s, 0.5 mm at 5 and 25 mm/s in the toy kinematics). Probably
also the "10 mm ... CT timeout" of FW2. Suggested fix: treat a remainder
below one command unit (1e-5 deg) as arrived (`step >= dist - 1e-9`). Until
then `CartStepSim.DISABLED_EveryTapSizeAtFiftyMmPerSecond` stays disabled
(the enabled twin runs at 30 mm/s) and SIM mode can show a sporadic CT
timeout on short moves. Not a defect of the ladder or of the real module.

## final round - integrator (2026-11-20)

What the final integrator changed after the four fixers, and what stays
open. Results, numbers and the table of all 50 findings:
`docs/INTEGRATION.md` sections 7-12. The operator's documents are
`docs/HANDOVER_TH.md` and `/home/it/Robot_mitsu/plc/plc_v3_4_checklist.md`.

### FI1 FC-SIM fixed: an axis no longer stays BUSY for ever (simulator)
`robot_mitsu_plcsim/src/module.cpp` stepPositioning(): a remainder below
`kArrivedDeg` (1e-9 deg; targets are whole command units of 1e-5 deg) is
"on the point". Reproduced first with the new test
`CtProfile.DitherThatDividesEvenlyIntoCyclesArrivesAndDropsBusy` (300 dither
tables; before the fix: "start 0 nudge 0.001 in 3 cycles: busy mask 0x01, J1
slot 2 short by -1.08e-19 deg", 27 tables never run). The core's
`CartStepSim.EveryTapSizeAtFiftyMmPerSecond` is enabled again and passes.

### FI2 A recovery move nobody asked for (found end to end, fixed in motion/)
FC4's watch fired on ANY snapshot with D212.D set while the core was idle,
1.5 s or more after the last stop. A classic move with zero travel (a go-to
to where the arm already stands) shows BUSY for one module cycle, and that
snapshot can still be there when its job has ended: **15 of 30** such go-tos
3.5 s after a STOP were answered with a `busy_recovery` job (one more
zero-travel point_move) and two warn events ("PLC axes still BUSY ...",
"BUSY stuck after stop - cleared ..."), also with the simulator's default
BUSY model. Fix (`motion/busy_recovery.hpp`): BUSY that the watch has seen
CLEAR after the stop is not that stop's leftover (`last_clear_s_`); a lost
link forgets it. Tests: `BusyStuckWatch.BusyThatDroppedAfterTheStopIsNotStuck`,
`FinalRoundApp.ABusyBlipLongAfterAStopStartsNoRecovery`, end to end scenario
s24 (30 go-tos, 0 events) and s19 (the real recovery still works).
* **Existing app tests changed on purpose:** `makeBusyStuck()` in
  `test/app/test_final_round.cpp` dated the stop 5 s into the PAST although
  the watch had seen BUSY clear until that very moment - exactly the picture
  the new rule refuses. It now sets the stop to NOW with BUSY set from then
  on; the positive tests tick until the recovery starts (and check that it
  does not start within the first second), the five negative cases tick for
  1.9 s of real time instead of 20 ticks (20 ticks would pass for the wrong
  reason). The app suite takes 24 s instead of 7 s.
* Not changed: a start that leaves BUSY set for good WITHOUT a stop is not
  this watch's business (it never was); the start's own time-outs report it.

### FI3 Web follow-ups done here (FC3, FC10, mock in step)
`connection.js` `RANGE.servo_max_dps` 1..100; the field shows / re-enters up
to 6 decimals without trailing zeros (`NumberField` prop `trim`, additive).
Go to pose "Straight line": the confirmation names the limit
(`hello.limits.cart_speed_mms[1]`), the status line keeps the tool speed
beside the result. Mock: `job.tip_speed_mms`, the linear `move.pose` reply,
`servo_max_dps` 1..100. `plc_frozen` and job kind `busy_recovery` need no UI
text: the UI shows the core's `fault.text` / `job.text` as they come.
Not done (optional in FS5): a "clear the cookies of this site" hint.

### FI4 `scripts/robot_mitsu_ui`: https first (SEC-5, second half)
For an `http://` URL the same address is tried with `https://` FIRST and
plain http only when https does not answer; `--tls` or an `https://` URL
never falls back. The launcher cannot read the core's config, so "TLS is
configured" is found out by asking. Checked with a fake browser against the
plain-http core (http used, `--tls` exits 1) and against a throw-away TLS
endpoint (the http URL is opened as https). Not checked against a core
started with `server.tls` (the TLS path of the server itself is covered by
`Tls.HttpsLoginAndWss`).

### FI5 Tool speed from state frames is not a measurement
The frame's `tcp` comes from TF, which lags the joints by a varying 20-40 ms
(C4). Over a 250 ms window a 238 mm/s line reads as 267 mm/s - reproducibly
(a beat between the 50 Hz TF and the 20 Hz frames). Scenario s17 therefore
measures (a) the planned pace (`path.get` through `compute_fk`) and (b) the
simulator's axis positions sampled at ~250 Hz through `compute_fk`:
planned 238.4, executed 240-243 mm/s at "100 %" (cap 250). The same caveat
applies to the "48-52 mm/s" of INTEGRATION.md 4 (frame based, +-4 %). On the
machine measure with distance / stopwatch (checklist N8, N9).

### FI6 Deployment files (templates, NOT installed)
`deploy/start_robot_mitsu_core.sh` (refuses to start beside the old system
or a second core, sources in the right order, restores SIGINT for the
launch, forwards INT / TERM / HUP, purges ROS logs older than 14 days) and
`deploy/robot_mitsu_core.desktop` (autostart entry, disabled in the file).
The old `~/.config/autostart/robot_startup.desktop` and `~/start_robot.sh`
were not touched. What was tested: INTEGRATION.md 9.

### FI7 Still open after this round
* Everything "needs the real machine": `plc_v3_4_checklist.md` sections 0-5
  list each item with its test (ST VERIFY 1-19, FC1-FC4, A8-A10, P3 / PR3 /
  PLR3-4, MR4 / C8, C1 / C4 / C5 / C7, FW3 / FW4, IR6).
* User decisions (HANDOVER_TH.md 14): `app.on_control_lost` default,
  `U1\G35 := 1`, pick_ik `cost_threshold`, the autostart switch-over, editor
  ranges, the settings.json notice, `local_role` on the panel, the 1 mm
  default tap, B1 / B15 / C1.
* `gui/PLC.py` (ct_arm waits for D212.D, code-8 text) is only py_compile'd.
* A core started with `server.tls` was not launched in this round.
* The deploy start script was run in SIM mode only; the .desktop entry was
  validated (`desktop-file-validate`) but never used for a real login.
* Live `event` frames are still not rate-limited (SR4 / AR3).
* CSP `style-src 'unsafe-inline'` stays (SEC-5, minor).
* The refined end state of a Cartesian line is not collision-checked again
  (FC12); intermediate points keep move_group's ~1 mm IK tolerance.
