# Integration rounds - the parts as one system

Sections 1-6: the first integration round (w3). Sections 7-12: the FINAL
round (w4) after the last review (50 findings) and its fixes - read those
first for the current state; sections 1-6 are kept as the record of what the
first round found.

Date 2026-11-20, development PC (Ubuntu 22.04, ROS 2 Humble, MoveIt 2.5.9,
12 cores, 15 GB). For the first time every module ran together: real
lower modules in every test (`-DRMC_LOWER_REAL=ON`), the whole system
started by its launch file, driven through its network API and through the
web UI in a real browser. Scratch area of this round:
`/home/it/.cache/robot_mitsu_work/w3` (build, logs, data copies, scripts,
screenshots).

## 1. What was run

| Step | How | Result |
|---|---|---|
| Build | `colcon ... --cmake-args -DRMC_LOWER_REAL=ON`, both packages, `MAKEFLAGS=-j3` | clean, **0 warnings** (`-Wall -Wextra -Wpedantic`); first build 15 min |
| Unit / integration tests | every binary, `ROBOT_MITSU_PLCSIM` set (simulator-backed tests ran, none skipped) | plcsim 267, common 15, store 140 (+1 skipped: `CrossCheck.LiveVerdicts`), plc 87, motion 209 (+1 skipped, see next row), seq 143, server 55, app 111 - **1027 passed, 0 failed** |
| `MoveItSmoke` | `RMC_MOVEIT_SMOKE=1` against a real rsp + move_group (own ROS domain) | passed: FK 1.3 ms, IK 1.9 ms, 50 mm Cartesian line 9.2 ms -> 6 points (10 mm each) |
| `scripts/check_headers.sh` | | 52 headers OK, layering OK |
| Whole system | `ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true config:=<w3>/etc/core.json` (data dir = copies of `programs/` and `variable/`; users file in the scratch area; `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=47`) | starts cleanly, see 1.1 |
| End-to-end scenarios | `w3/e2e/scenarios.py` (hand-written RFC 6455 WebSocket client + Modbus client for the simulator hooks, `w3/e2e/rmc.py`) | **15 / 15 pass**, section 2 |
| Web UI against the real core | `check_web.py` and `check_web_browser.py` (4 window sizes) against `http://127.0.0.1:8080/`; `w3/e2e/ui_drive.py` in Firefox on `gnome-shell --headless --virtual-monitor 2900x1800` (real WebGL 2) | all pass; 19 / 19 UI checks, section 3 |
| Mock self-test | `check_web_browser.py --selftest` against `robot_mitsu_webdev` | 145 / 145 + all page self-tests |

### 1.1 Start-up log of the whole system

robot_state_publisher, move_group (planning services only:
`allow_trajectory_execution` = False), robot_mitsu_plcsim and the core start;
the core auto-connects in SIM (`ready: http://127.0.0.1:8080/ mode SIM`),
state IDLE, `moveit.ready`, TF tool pose valid, no `moveit.conflict`. Lines
that look like problems but are not:

* move_group `[ERROR] No 3D sensor plugin(s) defined for octomap updates` -
  MoveIt's standard message when no sensors are configured (C3: no
  controller warnings appear).
* move_group **segfaults when it is shut down** (`TrajectoryExecutionManager`
  destructor, MoveIt 2.5.9). Happens after the core has stopped; harmless,
  not ours.
* On shutdown the launch sends SIGINT to the simulator and the core at the
  same time; when the simulator is gone first the core prints
  `shutdown STOP not confirmed: PLC link lost`. SIM only, cosmetic.

## 2. End-to-end scenarios (through the real network API)

| # | Scenario | Result |
|---|---|---|
| s01 | `/api/version`, `/api/session` (loopback = operator), login eng1 (cookie HttpOnly), wrong password 401, foreign Origin 403, foreign Host 421, WebSocket `hello` as loopback operator and as logged-in engineer | pass |
| s02 | take control, servo refused without it; `plc.disconnect` -> ladder trips its watchdog (D212.C) -> `plc.connect` -> IDLE with the trip acknowledged (0.30 s); servo ON (simulator: servo really on) | pass |
| s03 | joint jog: hold with keepalives 1.5 s, release -> rest; **deadman**: keepalives stop -> jog bit cleared after 308 ms, `jog_done` "keepalive lost (deadman)" | pass |
| s04 | Cartesian tap 10 mm (dz -10.01 mm) and hold 1.5 s at 50 mm/s (66 mm, constant 48-52 mm/s) | pass after defect D4 |
| s05 | `move.joints`, limit refusal, `move.point`, `move.pose` (joint and `linear`) | pass (0.97 mm IK error, see 5) |
| s06 | `move.bend` 5 deg about an offset pivot | pass |
| s07 | **every program** of `programs/` (copies), each started where it realistically starts (at the target of its last motion step): A1-6, A3, Show, TestRunB1F3, bendtest loop for ever (LABEL ... JUMP) - one full pass then STOP; P1-2, Pick2, Testrun6, bending end `done` | pass after D5; CALL (bendtest -> P1-2), BEND, DELAY, SET_VAR covered |
| s08 | pause + resume inside a MOVEJ (A3) and inside a MOVEL (A1-6): frozen, held still 1 s, resumed, run completed; STOP in the middle of a MOVEL run | pass |
| s09 | E-stop (simulator hook D9100) during a move: FAULT `estop`, job ended, servo off, `reset` refused while pressed, nothing restarts on release, reset -> IDLE | pass |
| s10 | alarm injection: sticky (reset refused `alarm`, stays FAULT), cause removed -> reset IDLE; non-sticky (one reset clears it) | pass |
| s11 | heartbeat loss: core `SIGSTOP` 2 s -> PLC trips (D212.C, simulator M_HB_Trip); `SIGCONT` -> FAULT `watchdog` + `plc_lost`, no self-recovery, WebSocket survived, reset -> IDLE, trip acknowledged in the PLC | pass |
| s12 | PLC link loss: simulator `SIGKILL` -> FAULT `plc_lost` after 43 ms; simulator restarted -> background re-connect after 1.0 s, stays FAULT until reset | pass |
| s13 | two operators: second gets `control_held`, cannot move, can STOP; viewer (login): `control.take` / jog / move `forbidden`, STOP and `POST /api/stop` work; engineer takeover with `force`; holder disconnect frees the token | pass |
| s14 | state frame timing, idle, 10 s | pass |
| s15 | CT point round trip during a MOVEL program | pass |

## 3. Web UI against the real core

* `check_web.py` (54 files) and `check_web_browser.py` at 1280x800,
  1920x1080, 2560x1440, 800x1280: booted, STOP >= 15 mm and never covered,
  no page scroll, no console errors.
* `ui_drive.py`, Firefox with real WebGL 2 ("Intel HD Graphics"): the
  browser takes control with the action-bar button; **joint jog by holding
  "J1 +" for 1.5 s with WebDriver pointer actions** (J1 +15.1 deg, the core
  reports `jog_done "released"` on the pointer-up); **program Show started
  with the action-bar Run button**; every tab screenshotted at 1280x800 and
  1920x1080 while the robot moves (`w3/ui/shots/*.png`, looked at: robot,
  goal ghost, planned path, trail, taught points, Axis busy LED lit while
  moving, register / log / connection pages with live values); **STOP
  button** ends the run ("Last run: stopped"); no `console.error` in the
  whole session.

## 4. Measurements (simulator at real time, loopback, this PC)

| What | Value |
|---|---|
| State frames, idle, 10 s | 19.98 Hz, interval mean 50.0 ms, sd 0.2 ms, p99 50.9 ms, max 50.9 ms, no sequence gaps |
| Core CPU idle / while a program runs | 2.5-2.9 % / 3.6-4.8 % of one core |
| PLC status read | period 10.0 ms (13.8 ms max while a CT block streams; busy period 20 ms by design), round trip 0.1-0.2 ms |
| CT point round trip (Ct_Seq -> Ct_Ack, `plc.last_ack_ms`) | 1.9-4.6 ms (= one 4 ms simulator scan); arm handshake 3.6-4.6 ms |
| STOP (command) -> arm at rest, MOVEL program | 85 ms |
| Pause request -> arm at rest | 131-147 ms (MOVEL / MOVEJ) |
| Joint jog release -> rest (30 %) | 41-87 ms |
| Cartesian hold release -> rest (50 mm/s) | 65-108 ms |
| Deadman: last keepalive -> jog bit cleared / arm at rest | 302-309 ms / 344-390 ms |
| E-stop -> FAULT state frame | 50 ms |
| PLC link lost -> FAULT | 43 ms; background re-connect 1.0 s |
| `plc.connect` -> IDLE (trip acknowledged) | 0.30 s, then `stopping` for another 50 ms |
| Cartesian hold TCP speed, 50 / 200 mm/s requested | 48-52 / 191-208 mm/s (per 250 ms window of state frames) |

None of these are FX5U numbers: the real PLC answers one Modbus
transaction per END scan (A8 / A9), so the CT round trip and the STOP
latency will be several times larger there.

## 5. Defects found in this round and their fixes

| # | Defect (how it showed) | Fix (where) |
|---|---|---|
| D1 | **I1 not implemented in the simulator**: D212.D (any axis BUSY) never set. | `robot_mitsu_plcsim/src/ladder.cpp` section 17 sets bit 13 from M_Any_Busy of section 3.5 (not with `--old-ladder`); tests `StatusWord.AnyBusyBitFollowsTheModuleBusyBits`, `OldLadder.NeverSetsTheAnyBusyBit`; README. |
| D2 | **I1 rest of the chain**: `any_busy` not in the state frame, docs, mock, monitor page; motion's "start only from rest" judged positions only. | `app/state_frame.cpp` (`plc.flags.any_busy`), `docs/API.md` (example + field table), `web/js/mock/mock_world.js`, monitor page LED "Axis busy" (`pages/monitor.js`, `strings.b1.js`), `test_frames_and_log.cpp` (15 flags); `motion::RestDetector::feed(StatusSnapshot)` (additive): never at rest while D212.D with the marker, positions remain the fallback; used by `waitRest` and the Cartesian jog; tests `test/motion/test_integration_rest.cpp`. `--selftest` stays green. |
| D3 | **Store writer starvation**: `ProgramStore` serialised calls with a plain `std::mutex`; readers / a lister re-locking in a loop won every time, `ProgramStore.ConcurrentUseIsSafe` hung 11 min at 100 % CPU (a program save from the UI could be held up the same way). | `src/store/program_store.cpp`: FIFO (ticket) lock; the test now takes 0.8 s. |
| D4 | **Cartesian jog / manual bend ran up to 4x the commanded tip speed** (50 mm/s asked, 200 mm/s measured; the 250 mm/s cap therefore did not hold). move_group's `compute_cartesian_path` returns a TOTG time-parameterised path RESAMPLED every 0.1 s (a 300 mm line: 17 points, tip steps 0.8-36 mm), while every caller paces "one nominal time per point of max_step". The reference GUI has the same assumption. | `src/motion/moveit_client.cpp` + new pure helper `motion::resampleByTipProgress()` (`planner.hpp`, additive): the answer is brought back to what `Planner::computeCartesianPath` promises - even tip steps of `max_step` (rotation `kCartStepRad`), via `compute_fk` of every point (~1.5 ms each); the flip guard runs on the raw answer AND on the even path. Tests `test/motion/test_integration_resample.cpp`, `test_ros_nodes.cpp` updated (the fake move_group's path is now re-sampled - the contract, not a relaxation). After it: 48-52 mm/s at 50, 191-208 at 200. |
| D5 | **MOVEL to the pose the tool already stands on** (a program started on its first point, `bending`): move_group answers with ONE point, the retry ladder retried "path too short" for 30 s and failed the run. | `src/motion/motion_jobs.cpp` `moveLinear`: at rest, FK of the PLC actuals within `kMoveLAlreadyThereM` 0.5 mm / `kMoveLAlreadyThereRad` 0.1 deg of the target -> done "already at the target" without moving (constants additive in `motion_constants.hpp`; tighter than the 0.3 deg MOVEJ done tolerance). Test `RetryLadder.IntegrationMoveLToTheCurrentPoseIsDoneWithoutMoving`. |
| D6 | **No robot in the 3D view** ("Robot model not available"): the description package is installed with `--symlink-install`, every mesh is a symlink into `src/`, and the server's mount (correctly) refuses a file whose real path leaves the mount directory -> every `/robot/meshes/*` was 404. | `src/app/core_app.cpp`: the meshes present in `paths.meshes_dir` at start-up are served as explicit file routes (an allow-list of exactly those names), the mount stays; the server's rule is unchanged. Test `IntegrationMeshes.SymlinkedMeshesAreServedAndNothingElse` (real HttpServer). |
| D7 | `scripts/check_web.py` could not check the core: it split curl's output on spaces (`text/html; charset=utf-8`), and the core's 404 for `js/mock/*` (by design) counted as an error. | `scripts/check_web.py`. |
| D8 | `docs/API.md` `path.get`: "duration into point i" read as cumulative; the core sends per-segment durations. | wording fixed. |

Decision (task 3): the jog stop of a closed / taken-over connection stays
on **app's own stop lane**, not `HttpServer::postUrgent`. The server's
urgent lane is ONE thread shared with every client's `stop`, and a jog stop
blocks up to ~150 ms for the D212.7 confirmation; on its own lane it never
delays anybody's STOP. `app/core_app.hpp` (contract text) updated; the port
adapters (`core_ports_real.cpp`) were reviewed - they only forward, the
wiring of `CoreApp::init` (driver, MoveItClient, TcpPoseProvider,
JointStatePublisher, JobRunner / PauseCoordinator / JogController,
Sequencer, UserDb / SessionStore / limiter, HttpServer with the URDF route)
builds the real objects from the real config, and all of it is exercised by
section 2.

Things that were NOT defects but cost time (for whoever repeats this):
* a Cartesian line from home (all zeros) or from stretched poses
  (J = 0, 10, 20, 0, +-30, 0) gets fraction 0 from move_group even without
  collision checking - the elbow singularity, not the core;
* starts are refused with `stopping - retry` for ~50 ms after every STOP,
  also the one that acknowledges the watchdog trip at connect and the reset
  pulse, while the state already says IDLE (documented behaviour; the UI's
  STOPPING LED shows it). A script must wait for `plc.flags.stopping` to clear;
* a background job of a non-interactive shell inherits SIGINT as IGNORED:
  `ros2 launch` started that way ignores Ctrl-C / SIGINT and so do its
  children (`w3/run/launch.sh` restores the default before exec).

## 6. Not fixed / needs the real machine or the user

* **pick_ik precision ~1 mm**: `move.pose` lands 0.97 mm from the target,
  Cartesian lines run 0.7-1 mm beside the straight line - the IK answers of
  `robot_mitsu_moveit_config/config/kinematics.yaml` (`cost_threshold:
  0.001`, outside this package). Same for the old GUI. Decide whether to
  tighten it (and re-test `compute_cartesian_path` as that file says).
* **CT feed rate at high Cartesian speed (PLR4)**: after D4 a Cartesian
  line has one point per 10 mm, i.e. 40 ms per point at 250 mm/s. If the
  FX5U's CT handshake (~one END scan per transaction, A9) is near that, a
  drip-fed line can catch up with its feed. Measure `plc.last_ack_ms` on the
  cell; if it is above ~20 ms, cap the Cartesian speed or space the points
  wider for fast lines.
* Everything of OPEN_ISSUES C1-C8, A8-A10, P3, PL1 / PLR3 (zero-travel
  shaping), PLR5 (does D212.D drop after a STOP inside a CT table - ladder
  VERIFY item 14), MR4 / C8 (`kRestQuietDeg`), C5 (panel deadman list), C7
  (D9000 on the FX5U). Nothing here was run against the real PLC.
* User decisions still open: B1, B3, B15, WA1/C5, WB2-3, WB2R-4.
* Live `event` frames are not rate-limited (SR4 / AR3), unchanged.
* Only the simulator's motion model checked the motion: real acceleration,
  BUSY timing and the module's handling of `[Cd.180]` / zero-travel points
  (P3, PR3) are assumptions until the cell runs it.

---

# Final round (w4, 2026-11-20)

Six reviewers (safety, security, parity with the old GUI, ladder,
deployment, UI) produced 50 findings; four fixers worked on disjoint files
(core, server, web, ladder + simulator); the final integrator closed what
was left between the groups, rebuilt the w3 tree in place, re-ran
everything and wrote the hand-over. Scratch area:
`/home/it/.cache/robot_mitsu_work/w4/final` (logs, scripts, screenshots,
copies of the data).

## 7. What was run in the final round

| Step | How | Result |
|---|---|---|
| Build | incremental, in place: `MAKEFLAGS=-j3 colcon ... --parallel-workers 1 --cmake-args -DRMC_LOWER_REAL=ON`, both packages | clean, **0 compiler warnings**; 11 min 20 s after the four fixers (server headers touched), peak 3.3 GB in one compiler process |
| Unit / integration tests | every binary, `ROBOT_MITSU_PLCSIM` = the rebuilt simulator | plcsim 270, common 15, store 140 (+1 skipped: `CrossCheck.LiveVerdicts`), plc 93, motion 235 (+2 skipped: `MoveItSmoke`, next row), seq 143, server 65, app 136 - **1097 passed, 0 failed, 0 disabled** (w3: 1027). `CartStepSim.EveryTapSizeAtFiftyMmPerSecond` is enabled again |
| `scripts/check_headers.sh` | | 54 headers OK, layering OK |
| `MoveItSmoke` | `RMC_MOVEIT_SMOKE=1`, real rsp + move_group, own ROS domain | 2 / 2 pass: FK, IK, a 50 mm line (4.7 ms), and `ShortLinesAndRotationsEndOnTheirTarget`: every line of 0.1 / 1 / 5 / 9.99 / 10 / 10.01 / 50 mm on x, y, z and every rotation of 0.1 / 1 / 5 deg ends within 0.001 mm of its target (1-6 ms each) |
| Whole system | `ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true ros_domain_id:=47 config:=<w4/final>/etc/core.json` (fresh copies of `programs/` and `variable/`) | starts in 3 s to `ready ... mode SIM` |
| The 15 scenarios of section 2 | `w4/final/e2e/scenarios.py` (the w3 script, results path changed) | **15 / 15 pass, no expectation had to be changed** |
| New scenarios s16-s24 | `w4/final/e2e/final.py`; three of them on their own launch (simulator with `PLCSIM_CT_STOP_BUSY=until_abort`; core with `app.on_control_lost` pause / stop) | **11 / 11 pass**, section 8 |
| Web against the real core | `check_web.py` (54 files), `check_web_browser.py --gl` at the four sizes (Firefox on `gnome-shell --headless --virtual-monitor 2900x1800`, real WebGL 2) | 0 problems; 4 sizes ok; jog edge **3.0 / 23.5 mm** (outer / inner column) for the joint and the Cartesian pad at every size |
| UI drive | `w4/final/e2e/ui_drive.py` (the w3 drive plus the final-round checks), real WebGL | **31 / 31**, section 8.2 |
| Mock self-test | `check_web_browser.py --selftest` against `robot_mitsu_webdev` (62 files) | shell 183 / 183, frame and hello shapes equal API.md, b1 jog 66 / 66, states 75 / 75, layout 12 / 12 at each of 4 sizes, b2 38 / 38 |
| Install recipe for the cell PC | section 9 | tried once, then deleted: 3 min 37 s, 89 MB; the Release install passed all 15 + 8 default-launch scenarios |
| `deploy/start_robot_mitsu_core.sh` | SIM mode, section 9 | starts; stops everything on INT / TERM / group INT / HUP; refuses a second start and a start beside the old GUI |

The first run of the new scenarios found one real defect (FI2 below) and two
errors of the test harness itself (the tool speed read from state frames,
FI5; a `control_lost` event expected where the core by design sends none).
After the fix everything was run again on the final binaries; the results
in this document are from that last run.

## 8. End-to-end results of the final round

### 8.1 New scenarios

| # | Scenario | Result |
|---|---|---|
| s16 | every Cartesian tap size at 50 mm/s from the work pose: 0.1 / 1 / 10 / 50 mm on x, y, z in both directions, 0.1 / 1 / 5 deg about rx, ry, rz in both directions (42 taps) | pass: every tap reports done on its target; worst position error 0.001 mm, worst angle error 0.0001 deg (state-frame resolution) |
| s17 | manual straight line 200 mm at 100 %, out and back (SAF-2) | pass: reply `tip_speed_max_mms` 250, `job.tip_speed_mms` 250, text "tool speed limited to 250 mm/s (100 % would be up to 772 mm/s)"; planned pace 238.4 mm/s (21 segments of 9.5 mm in 40 ms); executed 240.2-240.5 mm/s over 250 ms windows, 242.6-243.5 over 100 ms (simulator axes at ~250 Hz through `compute_fk`); end error 0.001 mm |
| s18 | PLC scan frozen during a joint move (simulator hook D9106) (SAF-3) | pass: FAULT `plc_lost` + `plc_frozen` 349 ms after the freeze, the job ends, stays lost while frozen, link back by itself when the scan runs again, nothing moves, FAULT until reset |
| s19 | BUSY stuck after a STOP inside a MOVEL (`PLCSIM_CT_STOP_BUSY=until_abort`) (LAD-2) | pass: BUSY mask 0x3F stays; recovery job 1.56 s after the STOP, BUSY clear at 1.65 s, events "... sending ONE zero-travel move" / "BUSY stuck after stop - cleared ...", job kind `busy_recovery` in the frames; then a Cartesian tap and a full pass of A1-6 run |
| s20 continue | holder's socket hard-closed while program Show runs / while a go-to runs (SAF-6) | pass: both keep running (state RUNNING / MOVING), token free, no `control_lost` event; anyone's STOP ends them |
| s20 pause | same, core with `app.on_control_lost: "pause"` | pass: program PAUSED and holding still (event `control_lost` action pause); the go-to is stopped (action stop) |
| s20 stop | same, `"stop"` | pass: program and go-to stopped, IDLE |
| s21 | E-stop, then an alarm; read `<logs_dir>/events-YYYYMMDD.jsonl` (DEP-5) | pass: file of the day, mode 0640, `core_state` lines `IDLE -> FAULT` with reasons `estop` and `alarm`, level error |
| s22 | 50 mm Cartesian tap at 5 mm/s, the controlling socket is hard-closed after 3.7 mm | pass: at rest 98 ms later, 0.13 mm further, `jog_done "control lost"`, token free |
| s23 | STOP 0-100 ms after a start, on the same and on another connection: move.joints, joint jog, Cartesian tap, program run (44 races, 39 starts accepted) | pass: worst "still moving after the STOP reply" 27 ms; nothing active afterwards, nothing starts later |
| s24 | 30 go-tos to where the arm already stands, 3.5 s after a STOP (FI2) | pass: 0 `busy_recovery` events (15 of 30 before the fix) |

Adapted on purpose: nothing in the 15 old scenarios. In the new ones: the
tool speed of s17 is no longer taken from state frames (OPEN_ISSUES FI5),
and s20 "continue" expects the `control` event with `reason: disconnect`
instead of a `control_lost` event (the core sends that one only when it
acts).

Observed and left: after `SIGCONT` in s11 the first FAULT frame names
`plc_lost` only (the scenario accepts `watchdog` or `plc_lost`); a STOP on a
program that `on_control_lost: pause` had paused ends it with the error
event "Program: pause cancelled by the PLC (stop) - program stopped".

### 8.2 UI drive (Firefox, real WebGL 2 "Intel HD Graphics")

31 / 31. Beyond the w3 drive (take control, hold "J1 +" 1.5 s with pointer
actions, Run, screenshots, STOP, no `console.error`): the Cartesian pad
stands 3.0 / 23.5 mm from the screen edge with 12.0 mm buttons; **a tap on
"Z −" with the default 1 mm step moves the tool by -1.0000 mm and reports
done** (this did nothing on the w3 build); Go to pose with "Straight line":
the confirmation says "The tool speed is limited to 250 mm/s." and has the
focus on Cancel, the status line shows "tool speed limited to 250 mm/s
(100 % would be up to 767 mm/s)" while it runs and "done · tool speed up to
250 mm/s" afterwards; engineer login from the page: ten tabs (two rows at
1280x800), Connection page with "Servo maximum 33.333333 °/s".

Screenshots of every tab at 1280x800 and 1920x1080, operator view while
program Show runs (`1280_*.png`, `1920_*.png`) and engineer view idle
(`eng_1280_*.png`, `eng_1920_*.png`, with the jog page in its four modes):
`w4/final/shots/` (47 files, looked at: robot with goal ghost, planned
path and trail, taught points with labels, jog pads at the right edge, STOP
always visible, Users page).

## 9. Deployment trial

The recipe of BUILD.md 5.1 / HANDOVER_TH.md 3 was run once into
`w4/final/install_try/{build,install,log}` and deleted afterwards
(`build.log`, the RSS samples and `du.txt` are kept there):

| What | Measured |
|---|---|
| Command | `MAKEFLAGS=-j2 colcon --log-base $B/log build --packages-select robot_mitsu_core robot_mitsu_plcsim --build-base $B/build --install-base $B/install --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release` |
| Wall time | **3 min 37 s** (plcsim 4 s, core 3 min 33 s) |
| Peak RAM | 1.47 GB in one compiler process; 2.3 GB summed over the compiler / linker processes alive at a time (sampled every 2 s) |
| Disk | build 61 MB, install 28 MB, log < 1 MB (89 MB by `df`); 28 MB after `rm -rf build` |
| Compared with the development build (tests, default flags, `-j3`) | 15 min, 3.3 GB per compiler, 3.5 GB + 0.73 GB |

The Release install was then started in SIM mode by
`deploy/start_robot_mitsu_core.sh` (`RMC_WS` = the trial base) and driven by
the 15 scenarios of section 2 and the eight default-launch scenarios of
section 8.1 (s16-s18, s20 continue, s21-s24): **23 / 23 pass**. Not repeated
on the Release build: the unit tests (they are not built there), s19 and
s20 pause / stop, the browser runs.


`deploy/start_robot_mitsu_core.sh` in SIM mode (`RMC_WS` = the w3 install,
`RMC_UI=none`, `RMC_DOMAIN=47`): the system comes up; a second start is
refused ("robot_mitsu_core is already running"); SIGINT to the script,
SIGTERM, SIGINT to the whole process group (= Ctrl-C in a terminal) and
SIGHUP (= terminal closed) each end launch, core, simulator, move_group and
robot_state_publisher within 1-2 s, exit code 0, nothing left. **The user's
old GUI (`gui_main_v1.py`) was running on this PC during the round**: the
script refused to start beside it (exit 1), also in REAL mode with the
simulator override set; only `RMC_SIM=true` together with
`RMC_SIM_BESIDE_OLD=1` let the simulator run start. NOT tested: the script
in REAL mode, the kiosk UI started by it, `deploy/robot_mitsu_core.desktop`
at a real login (validated with `desktop-file-validate` only).

`scripts/robot_mitsu_ui` (https first): against the plain-http core the http
URL is used and `--tls` exits 1; against a throw-away TLS endpoint an
`http://` URL is opened as `https://`. Not run against a core with
`server.tls`.

## 10. The 50 findings

| Id | Sev. | Status | Where / note |
|---|---|---|---|
| DEP-1 | high | fixed (docs) | BUILD.md 0 / 1: job limit in the command, RAM reason, real times; bare `-j` removed |
| DEP-2 | high | fixed (docs), recipe tried | BUILD.md 5.1, HANDOVER_TH.md 3; section 9 |
| DEP-3 | high | fixed: launch + docs + templates; the switch itself is the user's | `ros_domain_id` (default 42); `deploy/`; HANDOVER_TH.md 7 / 8; old autostart files untouched |
| DEP-4 | medium | fixed (docs) | HANDOVER_TH.md 9, checklist 6 |
| DEP-5 | medium | fixed | `events-YYYYMMDD.jsonl`; s21 |
| DEP-6 | medium | fixed | `AuditLog::health()` + 1 Hz poll in the core (the poll has no unit test) |
| DEP-7 | medium | fixed | start-up line and UI notice; BUILD.md 5.2 |
| DEP-8 | medium | fixed, with a deviation | snap Firefox profile in `~/snap/firefox/common/robot_mitsu_ui`; "no first-run tab in front" not seen by eye (checklist N22) |
| DEP-9 | medium | fixed | motion-log limits; ROS logs: documented + purged by the deploy script |
| DEP-10 | low | fixed | `sim:=false` passes `--no-sim` |
| DEP-11 | low | fixed (docs) | BUILD.md 5.4, HANDOVER_TH.md 11; `.gitignore` lines listed, NOT applied (repo root is not ours) |
| DEP-12 | low | fixed (docs) | panel command line in BUILD.md 5.2, HANDOVER_TH.md 6, deploy script |
| DEP-13 | low | fixed | `--browser` with arguments |
| DEP-14 | low | fixed | `$ROBOT_MITSU_USERS` honoured by tool and core |
| LAD-1 | high | fixed (ladder + simulator); machine: VERIFY 17 / 19 | `M_CtSeen1..6`; CT arm refused while BUSY |
| LAD-2 | high | fixed: checklist E2-E5, N15 + core recovery (simulator only) | s19; FI2 |
| LAD-3 | medium | fixed for JOG and D124.5; D124.6 deliberately not refused | the old GUI legitimately sends a point_move while D124.6 is still set |
| LAD-4 | medium | fixed (checklist D10, D10b) | D10c cannot be done by hand - simulator only |
| LAD-5 | medium | fixed (checklist A2.2, B0) | |
| LAD-6 | medium | fixed (checklist C1b, D2b, B0b, C13) | VERIFY 13 only indirectly |
| LAD-7 | medium | **user decision** (`U1\G35 := 1` unchanged) | checklist S1: hardware E-stop path must be proven first |
| LAD-8 | low | fixed (checklist 2.2, 2.3) | |
| LAD-9 | low | fixed (comments) | |
| PAR-1 | medium | fixed | record speed field |
| PAR-2 | low | fixed | record names |
| PAR-3 | low | decision recorded (1 mm), **user may change** | taps of 0.1 / 1 mm work now (s16, UI drive) |
| PAR-4 | low | fixed | `servo_max_dps` 1..100 in core, mock and UI; exact value shown |
| SAF-1 | high | fixed | page sends `jog.stop` on hidden / blur / unmount; s22 for the socket |
| SAF-2 | medium | fixed | s17 |
| SAF-3 | medium | fixed | s18 |
| SAF-4 | low | fixed | unit tests (`HoldJogFlag.*`, `FinalRoundDriver.*`); s03 deadman 304 ms |
| SAF-5 | low | fixed (docs) | OPEN_ISSUES MR2 |
| SAF-6 | low | implemented, default **user decision** | `app.on_control_lost`; s20 x 3 |
| SEC-1 | high | fixed | lock per account + address; network delay |
| SEC-2 | medium | fixed | audit dedupe, `cmd "*"` summary (API.md 5) |
| SEC-3 | medium | fixed (docs) | ARCHITECTURE.md 6.1, HANDOVER_TH.md 12, checklist S2 / S3 |
| SEC-4 | low | fixed | loopback delay, `account.set_password` delay; API.md 2, WEB.md |
| SEC-5 | low | fixed; CSP `style-src 'unsafe-inline'` left | HSTS; launcher https first |
| SEC-6 | low | fixed | several cookies |
| UI-1 | high | fixed | jog pads at the screen edge, jog side setting; measured 3.0 / 23.5 mm |
| UI-2 | high | fixed | stale frames disable everything but STOP |
| UI-3 | medium | fixed | toasts |
| UI-4 | medium | fixed | 3D labels |
| UI-5 | medium | settings only - **not measured on the panel PC** | checklist N23 |
| UI-6 | low | fixed | planned path only while something runs |
| UI-7 | low | fixed | tab gaps (ten tabs = two rows at 1280x800) |
| UI-8 | low | fixed; light-theme warn text left | contrast |
| UI-9 | low | fixed | program table |
| UI-10 | low | fixed | Run needs steps |
| UI-11 | low | fixed | path colour, camera presets |

Totals: **fixed 46**, **user decision 3** (LAD-7, PAR-3, the default of
SAF-6), **open 1** (UI-5: only the settings exist, the measurement on the
panel PC is missing). Of the fixed ones DEP-3 leaves the moment of the
switch-over to the user, DEP-8 has a part only the real panel can confirm,
and LAD-1 / LAD-2 / LAD-3 are proven on the simulator only.

Found by the integrator on top of the 50: FC-SIM (simulator: BUSY for ever,
fixed) and FI2 (core: recovery move nobody asked for, fixed).

## 11. Measurements of the final round (simulator at real time, this PC)

| What | Value | w3 |
|---|---|---|
| State frames, idle, 10 s | 19.98 Hz, mean 50.0 ms, sd 0.1 ms, max 50.3 ms, no gaps | 19.98 Hz |
| Core CPU idle / while a program runs | 2.9 % / 3.7-4.6 % of one core | 2.5-2.9 / 3.6-4.8 % |
| PLC status period | 10.0 ms (13.8 ms max while a CT block streams) | same |
| CT point round trip (`plc.last_ack_ms`) / arm | 3.2-4.2 ms / 3.9-4.2 ms | 1.9-4.6 / 3.6-4.6 ms |
| STOP -> rest, MOVEL program | 83 ms | 85 ms |
| Pause -> rest (MOVEL / MOVEJ) | 138 / 147 ms | 131-147 ms |
| Joint jog release -> rest (30 %) | 41 ms (85 ms in the first run) | 41-87 ms |
| Cartesian hold release -> rest (50 mm/s) | 74 ms | 65-108 ms |
| Deadman: last keepalive -> jog bit cleared / at rest | 304 ms / 382 ms | 302-309 / 344-390 ms |
| E-stop -> FAULT frame | 50 ms | 50 ms |
| PLC link lost -> FAULT / background re-connect | 42 ms / 1.0 s | 43 ms / 1.0 s |
| PLC scan frozen -> FAULT (`plc.scan_frozen_ms` 300) | 349 ms | new |
| BUSY stuck: STOP -> recovery starts / BUSY clear | 1.56 s / 1.65 s | new |
| Cartesian tap, controlling socket closed -> rest | 98 ms | new |
| STOP racing a start: last motion after the STOP reply | <= 27 ms (44 races) | new |
| Manual straight line at 100 %, tool speed | planned 238 mm/s, executed 240-243 mm/s (cap 250) | 742 mm/s before the cap |
| Cartesian tap end error (0.1-50 mm, 0.1-5 deg) | <= 0.001 mm / 0.0001 deg | 1 mm taps did not move |
| `move.pose` joint form, end error | 0.97 mm (pick_ik, unchanged) | 0.97 mm |

None of these are FX5U numbers (section 4).

## 12. Not verified / open after the final round

* **Nothing ran against the real PLC, the real panel or a compiled
  `plc_v3_4.st`.** The single plan for that session is
  `/home/it/Robot_mitsu/plc/plc_v3_4_checklist.md` (Thai): safety pre-checks,
  the 50 new labels, scan-time tunables on both sides, ladder tests A-E with
  the old GUI, the new system N1-N24, rollback.
* The BUSY-stuck recovery, the frozen-scan fault, the code-5 / code-8
  refusals and section 24's "one start per arm" exist on the simulator only.
* Not launched: a core with `server.tls`; the deploy script in REAL mode;
  the autostart entry at a real login; the kiosk Firefox on the panel.
* `gui/PLC.py` of the old GUI (waits for D212.D before a CT arm, new code-8
  text) was only compiled, never run.
* User decisions: HANDOVER_TH.md section 14.
* The hand-over for the operator: `docs/HANDOVER_TH.md` (Thai).
