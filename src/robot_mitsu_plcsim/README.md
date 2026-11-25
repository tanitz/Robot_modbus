# robot_mitsu_plcsim

A Modbus TCP server that behaves like the FX5U running `plc_v3_4.st` with its
FX5-80SSC-G simple-motion module and six MR-J5 axes. It is used for

* automated tests of `robot_mitsu_core` (no hardware needed), and
* the operator-facing **SIM mode** (`ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true`).

## Rules for the implementer (binding)

1. **Written from `plc_v3_4.st`, not from the core.** The simulator is an
   independent reading of the ladder (ARCHITECTURE 2.5). Do not include, link,
   copy or read `src/robot_mitsu_core/` (not even its register map header) and
   do not derive behaviour from `gui/PLC.py`. When the ST file and anything
   else disagree, the ST file wins; write the disagreement down in
   `src/robot_mitsu_core/docs/OPEN_ISSUES.md`.
2. Dependencies: C++17 standard library, POSIX sockets, pthreads, gtest for
   tests. No ROS libraries, no Boost, no JSON library (the little JSON that is
   written is produced by hand).
3. `CMakeLists.txt` globs `src/*.cpp` and `test/*.cpp`; do not edit it.
   `src/options.{hpp,cpp}` already parse the complete command line below.
4. One process, one "PLC". Several Modbus clients may connect at the same
   time (the core plus a test probe); they see the same device memory.

## Command line (contract)

```
robot_mitsu_plcsim [options]
  --port N             TCP port, default 1502. 0 = any free port (see READY line)
  --bind ADDR          IPv4 listen address, default 127.0.0.1
  --unit N             Modbus unit id, default 1 (requests for 0 and 255 are answered too)
  --scan-ms X          ladder scan period in ms, default 4 (the value the ST constants assume)
  --time-scale X       run X times faster than real time, default 1 (scan and axis physics both)
  --start a,b,c,d,e,f  initial joint position, WIRE frame, degrees; default all 0
  --estop              start with the E-stop pressed
  --estop-file PATH    the E-stop is pressed for as long as PATH exists (checked every scan)
  --state-file PATH    write the internal state as one JSON object, atomically, every --state-ms
  --state-ms N         default 100
  --old-ladder         never set D212.E (emulates a pre-v3.4 ladder: the core must go MONITOR-ONLY)
  --no-stdin           do not read test commands from stdin (launch files use this)
  --quiet              no EVT lines on stdout
  --version  --help
```

Exit codes: `0` clean exit (SIGINT, SIGTERM or `quit`), `1` cannot listen,
`2` usage error. End of file on stdin does **not** stop the simulator.

`--time-scale` shortens EVERYTHING that the ladder counts in scans, also
`HB_Stale_Limit` (125 scans = 500 ms at scale 1, 100 ms at scale 5). A
client that beats every 50 ms - `robot_mitsu_core` does - therefore trips
the heartbeat watchdog from about scale 5. **With the core connected use
`--time-scale` ≤ 3**; to shorten such a test, raise the axis speed instead
(`speed <pct>` / D9110), which leaves the ladder timing alone.

### stdout protocol

* First line, as soon as the socket listens (tests wait for it):
  `PLCSIM READY bind=<addr> port=<port> unit=<n> scan_ms=<x>`
* Last line: `PLCSIM EXIT`
* Reply to every stdin command: one line starting with `OK` or `ERR <reason>`.
* Unless `--quiet`: one line per noteworthy internal event,
  `EVT <ms since start> <name> key=value ...`, e.g.
  `EVT 5321 stop_latch on trig=pc_stop`, `EVT 5380 stop_latch off`,
  `EVT 8120 hb_trip`, `EVT 9003 reject code=4 slot=7`, `EVT 9100 ct_arm ok=1 slots=14`,
  `EVT 9950 move_start seq=41`, `EVT 12000 pause latched`, `EVT 12010 pause ready`,
  `EVT 13000 resume`, `EVT 14000 servo on|off`, `EVT 15000 client connect|disconnect n=2`.

Everything is line-buffered and flushed.

## Test hooks

The same hooks are reachable three ways: stdin commands, the `--estop-file`,
and **test registers** that any Modbus client can write (so a gtest in
another package needs nothing but a socket).

### stdin commands

| Command | Effect |
|---|---|
| `estop on` / `estop off` | press / release the E-stop (input X0 is NC: pressed = X0 OFF) |
| `alarm <code>` | inject an axis error: `Alarm_Code` (D214) becomes `<code>` |
| `alarm clear` | remove the injected error cause (a Reset Alarm request then clears D214, as on the machine) |
| `alarm sticky on` / `off` | on: Reset Alarm does not clear the alarm (cause still present) |
| `x <index> <0\|1>` | set digital input X index 1..15 (index 0 is the E-stop) |
| `drop ct_write <n>` | the next n CT slot writes are acknowledged with `Last_Reject = 0` but NOT stored (stale slot) |
| `drop ct_ack <n>` | the next n CT commands get no `Ct_Ack` (PC handshake timeout) |
| `drop ct_start <n>` | the next n CT arms report `Ct_Start_OK = 1` but the axes never start (missed start pulse) |
| `drop move_start <n>` | the next n classic point_move triggers are acknowledged but the axes never start |
| `freeze on` / `off` | stop / resume the ladder scan (scan counter and heartbeat echo stall, Modbus still answers) |
| `delay <ms>` | add this latency to every Modbus response |
| `disconnect` | close every client connection now (the server keeps listening) |
| `speed <pct>` | scale every axis speed (100 = nominal), to shorten tests |
| `pos a,b,c,d,e,f` | teleport the axes (WIRE deg); refused unless every axis is at rest |
| `reboot` | PLC power cycle (see "Power cycle" below) |
| `set <address> <value>` | write holding register D`<address>` (16-bit, decimal) |
| `get <address> [count]` | reply `OK v0 v1 ...` (decimal, unsigned) |
| `dump` | reply `OK ` followed by the state JSON (same object as `--state-file`) |
| `quit` | exit |

### Test registers (holding registers; not part of the real PLC)

Read-only mirror of internal state, refreshed every scan:

| Register | Content |
|---|---|
| D9000 | magic `0x5349` ("SI") - lets a client check it talks to the simulator. `robot_mitsu_core` reads exactly this register once after every connect to decide SIM / REAL; it must answer from the first scan on, also with `--old-ladder` and while `freeze` is on. |
| D9001 | simulator version, major * 100 + minor |
| D9002 | configured scan time in microseconds (low word) |
| D9003 | internal bits: b0 `M_Stop_Latch`, b1 `M_EStop`, b2 `M_Start_Inhibit`, b3 `M_HB_Alive`, b4 `M_HB_Trip`, b5 `M_Pause_Latch`, b6 `M_Pause_Ready`, b7 `M_Pause_Allow`, b8 `M_Pause_Pend`, b9 `Ct_Start_Hold`, b10 `M_Target_OK`, b11 `M_Cmd_Rej`, b12 CT block executing, b13 servo really on, b14 `M_Any_Busy` |
| D9004 | BUSY mask, bit n = axis n+1 |
| D9005 | positioning data No. the CT table is executing (0 = none) |
| D9006 | number of slots written since the last arm |
| D9007 | count of classic point_move starts (wraps at 65536) |
| D9008 | count of accepted CT arms |
| D9009 | count of stop-latch triggers |
| D9010-D9021 | commanded position of axes 1..6, float32, WIRE deg, low word first |
| D9022 | number of connected Modbus clients |
| D9023 | count of `[Cd.6]` restarts issued (resume) |

Test hooks, read / write:

| Register | Content |
|---|---|
| D9100 | 1 = E-stop pressed (OR-ed with stdin and `--estop-file`) |
| D9101-D9102 | injected alarm code, DINT low word first; 0 = cause removed |
| D9103 | 1 = alarm sticky |
| D9104 | drop the next N CT slot writes (counts down) |
| D9105 | suppress `Ct_Ack` for the next N CT commands (counts down) |
| D9106 | 1 = freeze the scan |
| D9107 | X input mask, bit i = X index i (bit 0 ignored) |
| D9108 | drop the next N point_move starts (counts down) |
| D9109 | drop the next N CT starts (counts down) |
| D9110 | axis speed scale in percent (0 is taken as 100) |
| D9111 | extra Modbus response delay in ms |
| D9112 | write 1: close every client connection (reads back 0) |
| D9113 | write 1: PLC power cycle, see below (reads back 0 after it) |
| D9114-D9125 | teleport target, axes 1..6, float32, WIRE deg, low word first (plain storage until D9126 is written) |
| D9126 | write 1: teleport the axes to D9114-D9125 - the Modbus form of `pos`. Applied between two scans when every axis is at rest; reads back 0 when applied, 2 when refused (an axis was moving, or a target is not a finite number) |

A write to any other register above D8999 is refused with exception 2.

### Power cycle (`reboot`, D9113)

What a client sees when the real PLC is switched off and on again while the
PC keeps running - needed to test that a client re-seeds its shadows and
sequence counters on a re-connect and does NOT acknowledge the watchdog trip
by itself:

* every client connection is closed (the server keeps listening);
* device memory D0-D8999 is cleared and the ladder starts with its first
  scan again: D124 / D126 = 0, `Cmd_Seq` / `Cmd_Ack` / `Ct_Seq` / `Ct_Ack` /
  `Last_Reject` = 0, coils Y0-Y15 off, the heartbeat trip latched as on a
  fresh start (no PC has been beating), no stop latch, no pause latch, the
  CT table (positioning data) empty, servo off;
* kept: the axis positions (absolute encoders), the E-stop state, the X
  inputs, the scan time and every test hook D9100-D9111 (an injected alarm
  is still there after the reboot);
* the counters D9007-D9009 and D9023 restart at 0;
* an `EVT <ms> reboot` line is printed.

### State file / `dump` JSON

One object, keys stable:

```json
{"t_ms": 123456, "scan": 30864, "clients": 1,
 "actual_deg": [0,0,0,0,0,0], "command_deg": [0,0,0,0,0,0], "feedrate": [0,0,0,0,0,0],
 "busy": [false,false,false,false,false,false],
 "status_word": 16399, "alarm_code": 0, "cmd_seq": 41, "cmd_ack": 41,
 "ct_seq": 310, "ct_ack": 310, "ct_start_ok": 1, "last_reject": 0,
 "d124": 17, "d126": 0, "servo_on": true, "manual_mode": true,
 "estop": false, "stop_latch": false, "start_inhibit": false,
 "hb_alive": true, "hb_trip": false,
 "pause_latch": false, "pause_ready": false, "pause_allow": true,
 "ct_owner": false, "ct_running": false, "ct_slot": 0, "ct_slots_written": 14,
 "x": 1, "y": 0,
 "counters": {"move_starts": 12, "ct_arms": 30, "stop_trigs": 2, "restarts": 1, "rejects": 0}}
```

## What must be emulated (read the ST file; section numbers are its own)

Modbus side

* FC03 / FC06 / FC16 on holding registers = D devices; FC01 / FC05 on coils =
  Y index 0..15; FC02 on discrete inputs = X index 0..15. Other function
  codes: exception 1. Illegal addresses / counts: exception 2 / 3.
* PC writes are applied between scans ("END processing"): a multi-register
  write is seen whole by one scan, never half.
* Registers the ladder owns: D100-D126, D132, D150-D185, D200-D221; program
  variables D1000-D1015 are plain storage. 32-bit values are low word first.

Ladder behaviour, every scan (`--scan-ms`)

* sections 1-3: decode D124 / D126; X0 = PLC ready / E-stop (NC).
* section 3.5 (sets A, B): the ONE stop trigger (`M_Stop_Trig`) from PC STOP,
  E-stop edge, alarm edge, heartbeat trip, rejected CT point during a block;
  the stop latch with minimum hold, release when all feedrates are 0 or the
  give-up cap; `M_Start_Inhibit`.
* section 4-5 (set C): Common_Speed clamp 0..100, default 10; target
  validation (raw NaN/INF test on the high words, then the WIRE-frame
  `Tgt_Min/Max` limits); conversion skipped when invalid.
* section 6: servo ON / OFF incl. the delayed servo-off after alarm / E-stop,
  D124.0 cleared while E-stop / alarm / pending servo-off.
* sections 7-12: JOG (velocity mode at Common_Speed, accel / decel ramps,
  master enable, same-axis interlock, lock-out during pause / CT / inhibit).
* section 13 + 13.5 (sets A, D): STOP handling and the cancel block
  (`Cmd_Ack := Cmd_Seq`, D124.1 / .7 / .8 cleared, D126 := 0, pause latch
  dropped, `M_Pause_Allow := FALSE`, Last_Reject clean-up); pause request
  consumed, latched only when BUSY and allowed, `M_Pause_Pend` during
  `Ct_Start_Hold`; stop bits held until at rest; D212.8 / D212.9; resume =
  one `[Cd.6]` restart when latched and ready, otherwise per the rules.
* section 14: alarm reset pulse (also acknowledges the heartbeat trip).
* section 15: classic point_move on a new `Cmd_Seq` with D124.1 - gate M501,
  refusal with `Last_Reject = 7` (Cmd_Ack NOT advanced, same seq stays
  refused), drop during inhibit / pause (Cmd_Ack advanced), positioning data
  No.2, identifier reset every trigger.
* sections 16-19: actual position D200-D211, Status_Word D212 (every bit of
  the header table incl. D212.E and D212.D = any axis BUSY; `--old-ladder`
  sets neither), Alarm_Code, Cmd_Ack, heartbeat echo, scan counter.
* section 20 (set B): heartbeat watchdog - stale for `HB_Stale_Limit` scans
  -> trip, latched until the heartbeat is back AND a STOP or Reset arrives.
* section 22 (set C): CT engine - `Ct_Seq <> Ct_Ack` handshake; `Ct_Cmd = 1`
  slot write with validation codes 1..4 (nothing stored when rejected, stop
  latch when rejected during a block); `Ct_Cmd = 2` arm with the gate,
  `Ct_Start_OK`, code 5; unknown command code 6; `Ct_Ack` always echoes.
* sections 23-24: CT release clean-up (stop hold when D124.6 falls), the
  start hold (`Ct_Start_Hold`, up to 50 scans until BUSY).

Simple-motion module model (what the ladder talks to)

* Positioning data table per axis, 100 slots: identifier (pattern 0 = stop
  at the end of this point, 3 = continuous: flow into the next slot without
  stopping), target position, speed.
* A started table runs slot by slot in real time. Each axis follows its own
  table with a trapezoid: acceleration / deceleration limited, cruise at the
  slot speed; with pattern 3 it blends into the next slot's speed without
  stopping; with pattern 0 it decelerates to rest on the target. A slot that
  was never rewritten still holds its OLD data (this is what makes the
  "stale slot" failure reproducible - see `drop ct_write`).
* BUSY per axis, feedrate per axis (0 exactly at rest), axis stop signal
  (`[Cd.180]`: decelerate, keep the interrupted positioning restartable),
  restart (`[Cd.6]`), error code per axis, servo on / off.
* Classic point_move: all axes start together at `Common_Speed` % of
  2,000,000 command units (= 33.33 deg/s) for the axis with the longest
  travel, the others scaled to arrive together; 1 deg = 100,000 command
  units. JOG: the same speed scale.
* Software stroke limit per axis = the ladder's own `Tgt_Min_Jn` /
  `Tgt_Max_Jn` of section 5 (WIRE frame). The ST file does not contain the
  module parameter, so this is an assumption - but without it a JOG in SIM
  runs on for ever, and neither the "axis at limit" notice of the core nor
  the limit colouring of the UI can be tested. An axis that runs into its
  limit (a JOG held towards it; a table point is validated by the ladder
  before it gets that far) is stopped there, stays not-BUSY, raises NO axis
  error and prints `EVT <ms> stroke_limit axis=<n>`; jogging away from the
  limit works at once.
* No collision or reach model: the simulator moves joints, nothing else.

Document every assumption that the ST file does not settle (module
acceleration, exact blending, timing of BUSY) at the top of the source file
that implements it.

## How tests observe the simulator

* Through Modbus, like the core: D200-D221, D180-D185, the coils.
* Through the test registers D9000+ (internal bits the real PLC does not
  expose).
* Through `--state-file` / `dump` for a complete picture, and the `EVT`
  lines for sequences ("stop latch came on before servo off").
* Deterministic time: `--time-scale` speeds everything up by the same
  factor; tests should wait on conditions (a register value) with a timeout,
  never on fixed sleeps.

## Build and test

See `src/robot_mitsu_core/docs/BUILD.md` (section "robot_mitsu_plcsim").

## Model assumptions

Everything below is NOT settled by `plc_v3_4.st`; it is what this
implementation chose. The source files carry the same lists
(`src/module.cpp` M1..M17, `src/ladder.cpp` L1..L5). Tests named `Trait...`
pin behaviour that follows from the ladder itself, not from these choices.

### Source layout

| File | Content |
|---|---|
| `src/ladder.*` | `plc_v3_4.st`, statement by statement, one scan per call |
| `src/module.*` | the simple-motion module behind `U1\G...` (buffer memory, six axes) |
| `src/plc.*` | device memory + ladder + module + test hooks; `Plc::scan()` = one PLC cycle, no clock, no threads |
| `src/modbus.*` | Modbus request -> device access (no sockets) |
| `src/runtime.*` | real-time scan thread, TCP server (one thread per client), stdin, state file |

One PLC cycle = END processing (whatever clients wrote since the last scan;
every Modbus request runs under the same lock as the scan) -> input refresh
(X0 from the E-stop hooks) -> program scan (unless frozen) -> one module
cycle -> refresh of D9000-D9023.

### Simple-motion module (`src/module.cpp`)

* **M1 profile.** One acceleration = deceleration for every axis, 400
  deg/s^2. It is set with the option `--accel X` (deg/s^2, 1..100000) or the
  environment variable `PLCSIM_ACCEL_DEG_S2`; the option wins. A `PLCSIM_ACCEL_DEG_S2` or `PLCSIM_CT_STOP_BUSY` value that cannot be used is reported on stderr and the default stays. `--accel` is
  NOT in the contract table at the top of this file - it is a model switch
  like the `PLCSIM_*` variables, parsed by `src/options.cpp` and printed by
  `--help`. Trapezoid in speed, sampled per cycle, ends exactly on the
  target: the speed changes by at most accel x cycle time per cycle; only
  the cycle in which an axis ARRIVES (target, reversal point, stroke limit)
  reports speed 0 at once, which reads as up to two ramp steps. `[Da.3]` /
  `[Da.4]` and D114-D117 are ignored. JOG uses the same ramps.
* **M2 operation cycle.** One module cycle per scan, right after the scan.
  A control word written in scan N acts in cycle N; monitor words read in
  scan N+1 are what cycle N left. D200-D211 are therefore one cycle behind
  D9010-D9021.
* **M3 BUSY.** ON in the cycle a start is accepted (the ladder sees it one
  scan after its start pulse), OFF in the cycle the last point is reached.
  Motion begins one cycle after the start.
* **M4 zero travel.** A start with zero travel shows BUSY for exactly one
  cycle. `PLCSIM_ZERO_TRAVEL_BUSY=0` selects the other reading of the
  ladder's note C4: it never shows BUSY (then the section 24 hold runs its
  50 scans whenever one axis of a block does not move; since the final round
  the axes that did move are not started again during that time).
* **M5 BUSY of an axis stopped inside a continuous-path table.** It stays ON
  while the axis sits stopped AND `[Cd.180]` is ON, and drops when the stop
  signal goes OFF (the v3.2 field note was taken with the stop bits held).
  `PLCSIM_CT_STOP_BUSY=until_abort` keeps it ON until the table was
  restarted and completed or a new start / JOG replaced it;
  `PLCSIM_CT_STOP_BUSY=at_rest` drops it at rest (`stop_signal` = default).
  Stopped inside a pattern-0 point: BUSY drops at rest in every reading.
* **M6 `[Cd.180]`.** Level. Positioning axis: decelerates to rest, becomes
  "Stopped" and stays restartable; the deceleration runs to rest even when
  the signal drops earlier. JOG: decelerates and ends. No effect on an idle
  axis; asserting it again on a Stopped axis keeps the restartable state.
  A positioning / JOG start while it is ON is refused silently, no axis
  error.
* **M7 `[Cd.6]`.** Sampled every cycle. Restarts a Stopped axis when the stop
  signal is OFF, the servo is ON and PLC READY is ON; otherwise ignored
  without an axis error (also on an axis with nothing to restart, and while
  it is still decelerating). The module writes the word back to 0 in every
  case.
* **M8 starts.** `[Cd.184]` acts on its rising edge with `[Cd.3]` of that
  moment (1..100). A start on an operating axis is ignored. JOG starts on a
  rising edge, runs at the JOG speed word (read every cycle) while the
  signal is ON; after a stop the held signal does not start again. A new
  start or JOG on a Stopped axis discards the restartable state.
* **M9 stroke limits** = `Tgt_Min/Max` of the ladder, no axis error. A JOG
  towards a limit slows down with the normal ramp so that it comes to rest
  exactly ON the limit and ends there (it used to hit the limit at speed
  and stop dead, which looked like a crash in SIM mode). A JOG started on
  or beyond a limit towards the outside ends in its first cycle without
  moving (BUSY for one cycle, `stroke_limit` event); an axis standing
  beyond a limit (`pos` / D9126 put it there) is not pulled back and jogs
  home normally. A positioning that crosses a limit (table data written
  past the ladder's validation) is clamped there and stops at once.
* **M10 axis errors of the model.** `1B24H` when a table enters a point whose
  control method is not `01H` / pattern 2, or runs past No.100 (the axis
  first comes to rest on the last good point); `1A40H` (simulator's own
  number) for a command or JOG speed below 1. An injected error does not
  stop the axis by itself. `[Cd.5]` works while `[Cd.180]` is ON. An error
  does not block a start.
* **M11 PLC READY OFF** (E-stop: `U1\G5950.0 := X0`): READY `U1\G31500.0`
  follows one cycle later, so **D212.0 is 0 while the E-stop is pressed**;
  moving axes decelerate as for `[Cd.180]`; no axis error.
* **M12 servo.** Really on = `5951.0` AND forced stop released; independent
  of PLC READY. Servo OFF while moving: standstill at once, operation and
  restartable state discarded, no axis error. `U1\G4231` reads 1 once the
  ladder has written `U1\G35 = 1`.
* **M13 continuous path.** Look-ahead: slows before the switching point to
  what the next point allows, accelerates after it. Reversal between two
  points = stop at the point. Pattern 1 = stop at the point, go on, BUSY
  stays ON.
* **M14 table data.** A point's data is taken when it becomes the current
  one; later points are read live. A slot that was not rewritten keeps its
  old data.
* **M15 no servo lag.** Feed value = commanded position; `[Md.22]` = |speed|
  in 1e-3 deg/min, exactly 0 at rest.
* **M16 no interpolation.** Each axis runs its own table (control method
  `01H`). A classic point_move is six independent starts at the same speed:
  the axes do NOT arrive together (the sentence in "What must be emulated"
  that says so is not what section 15 does - see OPEN_ISSUES "From plcsim").
  In a CT block the axes stay together only because the PC gives every axis
  speed = travel / segment time. A point with ZERO travel for one axis takes
  that axis no time: an axis that rests for some segments in the middle of
  a block runs ahead of the others (test `ModelTraitAxisWithZeroTravel...`).
  Consequences for a block that is fed while it runs (rolling terminator):
  an axis that rests through every point fed so far runs through all of
  them in ONE cycle and (a) ends on the first terminator (pattern 0) it
  meets - later points that move it are not executed on that axis; (b)
  when the PC overwrites the old terminator with a pattern-3 point BEFORE
  it has written the new terminator behind it, the resting axis flows into
  that next slot at once: an empty slot gives `1B24H` (alarm stop), a slot
  left from an earlier block moves the axis to that block's old target.
  Terminator first, then the point, is safe for (b); nothing in the ladder
  avoids (a). Tests `CtProfile.ModelTraitRestingAxis...`,
  `CtProfile.RollingTerminatorWrittenFirstIsSafeForARestingAxis`.
* **M17 speed hook** = time dilation of the axes (speed x k, acceleration
  x k^2).

### Ladder revision (`src/ladder.cpp`)

`ladder.cpp` is the `plc_v3_4.st` of 2026-11-20 ("final round"), compared
section by section (1-24). Against the first transcription that changed:

* **Section 4**: `Common_Speed < 1` (not only `= 0`) becomes 10. A negative
  value no longer reaches the module as speed 0. Speed 0 is still possible:
  `Speed_Per_Pct := Max_Speed_Reg / 100` is an integer division, so D132 =
  1..99 makes every speed 0 (test `TraitMaxSpeedRegBelow100...`).
* **Section 15**: a classic point_move that passes the first gate (`M501`)
  but finds the second gate closed (manual mode off, module not ready,
  forced stop, servo OFF) is refused with **`Last_Reject = 8`** - D124.1
  cleared, `Cmd_Ack` not advanced, the sequence remembered (`M_Cmd_Rej`),
  event `reject code=8 seq=N`. Nothing stays queued and nothing starts on
  Servo ON. The target check comes first (invalid target + closed gate = 7).
  A re-submitted refused sequence keeps code 8 only while `Last_Reject`
  still reads 8 and the target is valid; otherwise it reads 7.
* **Sections 13 / 13.5**: the two "stale code" clean-ups of a dropped
  request accept 7 or 8.

* **Section 15, final round**: a point_move requested while a JOG bit is set
  (`M_JOG_Active`) or while the reserved bit D124.5 is 1 is refused with
  `Last_Reject = 8` as well (same bookkeeping). Both used to hold the request
  back; it then started by itself on JOG release. Only the CT owner bit
  D124.6 still holds a request back without a refusal (the old GUI can issue
  a MOVEJ while its MOVEL worker is still releasing the bit); such a request
  goes out on the release scan and is lost in section 23's stop hold (test
  `TraitRequestHeldByTheCtOwnerBitGoesOutOnReleaseAndIsLost`).
* **Sections 22 / 24, final round**: six bits `M_CtSeen1..6` ("axis n has
  shown BUSY since the arm"; `LadderVars::M_CtSeen`). The arm clears them,
  section 24 sets them while the hold lasts, raises `[Cd.184]` only for axes
  not yet seen and ends the hold when all six are seen or the 50 scans are
  over. An axis that finished a short block inside the hold is no longer
  started a second time (test `NeverBusyAxisKeepsTheHoldButAShortBlockRunsOnce`).
* **Section 22, final round**: the arm gate has `AND NOT M_Any_Busy`. An arm
  while any axis is BUSY is refused (`Ct_Start_OK = 0`, `Last_Reject = 5`,
  events `ct_arm ok=0` / `reject code=5`). Before, it was accepted and the
  BUSY axes were left out of the new block (or, with all six BUSY, nothing
  started). Tests `ArmWhileAllSixAxesAreBusyIsRefusedWithCode5`,
  `CtArmWhileBusy.*`. With `PLCSIM_CT_STOP_BUSY=until_abort` no block can be
  armed after a STOP inside a table until a point_move / JOG has run (test
  `TraitBusyStuckAfterAStopRefusesEveryArmUntilAPointMoveRan`).

Where "What must be emulated" above says "default 10" for section 4 and
"refusal with `Last_Reject = 7`" for section 15, read it with these points.

### Ladder reading (`src/ladder.cpp`)

* **L1** `REAL_TO_DINT` rounds to nearest; the product is single precision.
* **L2** `Alarm_Code := U1\G2406` is a signed 16 -> 32 bit assignment.
* **L3** `Ct_Ident_n` takes the low 16 bits of `H0100 + Ct_Pattern_n`.
* **L4** `Common_Speed * Speed_Per_Pct` wraps at 32 bits.
* **L5** bits of DINT labels are addressed through the low word;
  `Status_Word := 0` clears D212 and D213.
* All internal labels start at 0 / FALSE (also `PLC_Scan_Counter`).

### Simulator behaviour the contract leaves open

* Holding registers D0-D8999 exist (everything the ladder does not own is
  plain storage), D9000-D9199 are the test registers; reads beyond D9199 are
  exception 2. Coils and discrete inputs exist for index 0..15 only. The
  ladder does not use Y: coils are storage.
* One scan is executed before the READY line, so the first read already
  shows D212.E and the actual positions.
* `EVT <ms>` and `"t_ms"` are SIMULATED time (scans x scan-ms); `"scan"` is
  the number of PLC cycles since start (not D220, which wraps at 32000).
  `delay` / D9111 is wall-clock time. When the host cannot keep up with
  `--time-scale` the simulation just runs slower; after a stall of more than
  250 ms **or more than 60 scans** (whichever is shorter: 240 ms at scale 1,
  80 ms at scale 3) it does not catch up. The bound in scans is there for
  the heartbeat watchdog: caught-up scans run back to back, no heartbeat
  write of a client falls between them at its real rate, and a burst longer
  than `HB_Stale_Limit` (125 scans; 250 ms at scale 3 were 187) tripped the
  watchdog of a PC that had never stopped beating
  (`ReviewTimeScale.HostStallDoesNotTripTheHeartbeatWatchdog`).
* **stdout and the state file are written by an output thread**, never by
  the scan thread: a parent that does not read the pipe, or a slow disk,
  cannot stop the simulated PLC (and the axes on the operator's screen).
  Every line after READY is queued while the PLC lock is held, so stdout is
  in PLC order: the reply to a stdin command comes after the event lines of
  every scan before the command, and before the events the command itself
  causes (`reboot`: `OK`, then `EVT <ms> reboot`). At most 4096 event lines
  wait for a reader; beyond that events are dropped and
  `EVT <ms> events_lost n=<count>` is printed in their place once the pipe
  flows again. Replies are never dropped. Only the newest state JSON is
  written; a state file that cannot be written is reported once on stderr
  and the simulator keeps running.
* **Exit with a stdout nobody reads.** `PLCSIM EXIT` is written by the
  output thread as well, after everything that was queued. On SIGINT /
  SIGTERM / `quit` the process waits at most 2 s for stdout to take those
  lines; when the pipe stays blocked it ends all the same, exit code 0,
  WITHOUT the remaining lines and without `PLCSIM EXIT` (one note on stderr
  if that can be written). Before, it never ended
  (`ReviewProcess.SigtermEndsTheProcessWhenStdoutIsNotRead`). A parent that
  reads its pipe always gets `PLCSIM EXIT` as the last line.
* A stdin "line" of more than 65536 bytes without a newline is discarded
  and answered with `ERR line too long`. `get <address> <count>` refuses
  every range that does not lie inside D0-D9199 (`ERR illegal address`).
  Integer options beyond the int range are usage errors.
* `[Md.22]` feedrate saturates at 2147483647 (a DINT) when the speed hook
  drives an axis faster than that; it never reads 0 or negative while the
  axis moves.
* `PLC_Scan_Counter + 1` wraps like the CPU's DINT addition when a client
  has written 7FFFFFFFH into D220-D221.
* `alarm <code>` puts the low 16 bits of the code into `[Md.23]` of axis 1.
  Not sticky: a Reset Alarm clears the error and D9101-D9102 read 0 again.
  Sticky: the reset has no effect until `alarm clear` (D9101 = 0), then the
  next reset clears it. `alarm clear` alone leaves D214 latched.
* `drop ct_ack`: the command is swallowed whole - not evaluated, no
  `Last_Reject`, no `Ct_Ack` - until the PC writes D150-D179 again (the same
  or a new `Ct_Seq`).
* `drop ct_start` / `drop move_start`: the ladder runs normally
  (`Ct_Start_OK = 1` / `Cmd_Ack`), the module ignores the start edges until
  all six start signals are OFF again (for a CT arm: the 50-scan hold).
* `freeze` stops the program scan only; the module keeps running (an axis in
  motion finishes its point, a JOG runs on).
* `pos` also discards a restartable "Stopped" state. So does D9126. Both
  refuse a value that is not finite or beyond +-21474 deg (the module's
  position is a DINT in 1e-5 deg): `ERR position out of range` / D9126 = 2.
  The same bound applies to `--start` (usage error).
* **D9114-D9126.** D9114-D9125 are plain storage (they survive a reboot).
  A write of any non-zero value to D9126 teleports to them at once - the
  request is handled between two scans like every Modbus request, also while
  `freeze` is on - and D9126 then reads 0 (applied) or 2 (refused). Writing
  0 clears a 2. When ONE write carries D9114-D9125 and D9126, the targets of
  that write are used. D9010-D9021 follow at once, D200-D211 with the next
  scan. The servo is not touched and nothing is stopped.
* **Power cycle (`reboot`, D9113 = any non-zero value).** Executed at once.
  D0-D8999, Y, every internal label of the ladder and the module's whole
  buffer memory are cleared; the axes stand still where they are (also
  when they were moving), a paused move is forgotten; the counters and
  D9006 restart. Then the restarted ladder's FIRST SCAN runs before the
  connections are closed, as before the READY line: a client that connects
  again at once already reads D212.E and its positions. The state after it
  is exactly that of a simulator started with `--start` at the same
  position (test `Reboot.LeavesExactlyWhatAFreshStart...`). That includes
  what every fresh start of this ladder shows: the heartbeat trigger sets
  the **stop latch for the first 10 scans** (D212.B, 40 ms) and D9009 reads
  1 - "no stop latch" in the section "Power cycle" above holds from then
  on, not on the first read of a very fast client. The trip (D212.C) stays
  until a STOP or Reset arrives with the heartbeat alive. The write to
  D9113 gets its normal response, then every connection is closed. While
  `freeze` is on the ladder does not scan after the reboot either: D212 = 0
  until `freeze off`, D9000 answers. `"t_ms"` / `"scan"` / the `EVT` clock
  keep running (they count from the start of the simulator). Not modelled:
  the seconds a real PLC is unreachable while it boots.
* **What a real power cycle keeps is not settled by the ST file.** Its
  header declares `PLC_Scan_Counter` as `VAR_GLOBAL_RETAIN` (D220), and
  which D devices are latched is a CPU parameter (device latch range), not
  ladder code. The simulator clears D0-D8999 as "Power cycle" says;
  `PLCSIM_RETAIN_SCAN_COUNTER=1` keeps D220-D221 over a `reboot` instead
  (it then goes on counting). A client must not take "D220 jumped back" as
  its sign of a power cycle.
* D9000-D9002 are written when the `Plc` object is built and after every
  cycle, frozen or not, `--old-ladder` or not; a client write to them is
  refused. They answer before the first scan.
* D9003.12 / `"ct_running"` = an axis is executing (or decelerating in) a
  table started from No.1; D9005 / `"ct_slot"` = the lowest data No. such an
  axis is on. D9006 is reset by an accepted arm. `"servo_on"` and D9003.13
  are the module's servo state, D212.1 is the ladder's output bit.
* Extra event names: `estop on|off`, `hb_alive`, `hb_lost`, `hb_ack`,
  `alarm code=N`, `alarm_reset`, `stop_latch retrig trig=..`,
  `stop_latch off reason=give_up`, `move_drop seq=N reason=inhibit|pause`,
  `pause dropped`, `pause cancelled`, `resume ignored`, `ct_release`,
  `ct_start_hold give_up`, `motion_done`, `axis_error axis=N code=0x..`,
  `stroke_limit axis=N`, `start_ignored reason=operating|stop_signal|not_ready|hook axes=0x..`,
  `hook drop ...`, `reboot`, `reject code=7|8 seq=N` (classic point_move),
  `events_lost n=N`.

### Tests

`plcsim_test` (gtest): `test/test_ladder_*.cpp`, `test/test_module.cpp`,
`test/test_modbus_hooks.cpp`, `test/test_reboot_teleport.cpp`,
`test/test_motion_profile.cpp` step `Plc` / `MotionModule` in-process, scan
by scan, without sockets or clocks (`test/rig.hpp`); `test/test_process.cpp`
starts the real executable on `--port 0` (`test/proc.hpp`).
`test/test_review.cpp` (suites `Review...`) holds the regression tests of
the independent review, both kinds: one per defect it fixed, and the server
edge cases it checked (writes / reads across the block edges D8999 | D9000 |
D9100 | D9126 | D9199, every truncated request, malformed frames, a client
that leaves in the middle of a frame, shutdown with clients in the middle
of requests).

### Motion in SIM mode (what was measured)

`test/test_motion_profile.cpp` records one position / speed sample per
module cycle and pins what an operator should see:

* JOG at 1 / 10 / 25 / 50 / 100 %: ramp of exactly accel x cycle time per
  cycle, cruise at exactly the percentage of 33.33 deg/s, the same ramp
  down, distance = speed x hold time.
* Classic move: one hump (trapezoid or triangle), never backwards, no
  overshoot, exactly on the target, duration = d/v + v/a.
* CT block of 40 x 150 ms on a straight joint line: constant speed from the
  first ramp to the last - no dip at any of the 39 slot boundaries; 60 x
  100 ms on a curved path and 99 x 20 ms: no speed jump, no rest except
  where an axis' own path turns round, final point exact, duration = plan
  + ramps; the same with the points drip-fed while the block runs.
* All of it at 100, 400 and 2000 deg/s^2.

Real-time check over Modbus (executable at scale 1, D200-D211 polled
every 5 ms, speed over 10-poll windows; three runs, host load 11-13):
JOG 10 / 50 / 100 % cruise means 3.33 / 16.66 / 33.34 deg/s (command
3.333 / 16.667 / 33.333), classic 30 deg at 60 % in 1.55 s (d/v + v/a =
1.55), a 60 x 40 ms CT block drip-fed with a rolling terminator in 2.43 s
for a 2.40 s plan, ending exactly on the last point, longest poll gap
without movement 7 ms.

Over the wire the positions advance once per scan (4 ms): a client that
polls D200-D211 every 10 ms sees 2 or 3 scans per poll, i.e. a +-20 %
ripple in a speed it computes from two polls. That is the scan raster (the
real CPU refreshes D200-D211 once per scan as well), not a stall.

Real stalls come from the host: the scan thread is an ordinary thread, and
on a busy machine it is sometimes not scheduled for 10-40 ms. It then
catches up at once (the axes jump by that much); after more than 250 ms it
does not catch up and the simulation is simply late. It no longer waits for
stdout or the disk (see the output thread above).
