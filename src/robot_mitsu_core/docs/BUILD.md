# Building and testing

Workspace: `/home/it/Robot_mitsu` (ROS 2 Humble, Ubuntu 22.04, g++ 11).
Packages of the new system: `src/robot_mitsu_core`, `src/robot_mitsu_plcsim`.

## 0. Rules for everybody

* `source /opt/ros/humble/setup.bash` first; run colcon from the workspace
  root.
* **Never** build into the repo-root `build/ install/ log/` (they belong to
  the old system that is still in use). Always pass your own base
  directories - and each implementer uses a **different** one, so parallel
  builds never share a CMake tree:

  ```bash
  export B=<your-scratch>/<module>           # a DEVELOPMENT base, e.g. ~/.cache/<work>/plc
  ```

  A base under `/tmp` is gone after a reboot - fine for a throw-away
  development build, never for the installation on the cell PC (section 5.1).
* **Always limit the jobs** (DEP-1): `MAKEFLAGS=-j2` (or `-j3`) and
  `--parallel-workers 1` in the command itself. Without them colcon runs
  `make -j<cores>` (12 on this PC) for both packages at once, and the
  server's Boost.Beast units (`http_server`, `http_session_plain/tls`,
  `ws_session_plain/tls`, plus four server test units) need 1.5-3.3 GB of
  RAM EACH (measured: 1.47 GB in the Release build without tests, 3.3 GB in
  the development build) - a 15 GB PC runs out of memory in the middle of
  the build.

* `--log-base` is a global colcon option: it goes **before** the verb
  (`colcon --log-base … build …`). After the verb colcon refuses it.
* Do not edit `CMakeLists.txt`. Sources are globbed with
  `CONFIGURE_DEPENDS`: a new `src/<module>/*.cpp` or `test/<module>/*.cpp`
  is picked up by the next build automatically. A file named `main.cpp` or
  `*_main.cpp` is never part of a module library.
* Do not edit another module's files or `include/robot_mitsu_core/common/`.
  Additive changes to your own module's public headers are allowed;
  anything that changes an existing declaration goes to
  `docs/OPEN_ISSUES.md` first.
* **Never edit or delete anything under `src/<module>/stub/`** (the frozen
  skeleton stubs, section 2), `test/support/` (shared test helpers) or a
  file whose header says "architect-owned" (`plc/codec.hpp`,
  `plc/ct_math.hpp`, `test/plc/test_ct_math.cpp`,
  `test/motion/test_contract.cpp`, `test/seq/test_seams.cpp`,
  `test/app/test_command_table_js.cpp`, `web/js/command_table.js`).
* A module directory or a test directory WITHOUT any source of yours still
  configures and builds (a generated placeholder stands in), so you may add
  your first file at any time and delete `test_skeleton.cpp` when you like.

## 1. Whole build (what CI / the integrator runs)

```bash
cd /home/it/Robot_mitsu && source /opt/ros/humble/setup.bash
source /home/it/Robot_mitsu/install/setup.bash    # robot_mitsu_description + robot_mitsu_moveit_config (old workspace)
MAKEFLAGS=-j3 colcon --log-base $B/log build \
  --packages-select robot_mitsu_core robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install \
  --parallel-workers 1 --cmake-args -DRMC_LOWER_REAL=ON
```

Measured on the 12-core / 15 GB development PC with `-j3`, tests included:
a clean build takes about **15 min** and peaks at about 3.3 GB of RAM in one
compiler process (up to three run at once); the build tree is 3.5 GB, the
install 0.73 GB. An incremental build after the final round's changes
(server headers touched) took 11 min 20 s. (The "about 45 s" this section
used to quote was the empty skeleton.) The colcon warning that
`robot_mitsu_description` / `robot_mitsu_moveit_config` "haven't been built"
and are used from `/home/it/Robot_mitsu/install` is expected. For the
installation on the cell PC - no tests, a fixed base, less disk - see
section 5.1.

Tests:

```bash
colcon --log-base $B/log test \
  --packages-select robot_mitsu_core robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install
colcon test-result --test-result-base $B/build --verbose
```

Header and layering check (every public header compiles on its own; nobody
includes a module above itself; `server/` includes only `server/`):

```bash
src/robot_mitsu_core/scripts/check_headers.sh
```

## 2. Building only your module (parallel implementers)

Per module there are three CMake targets:

| Target | From | What |
|---|---|---|
| `rmc_<module>` | `src/<module>/*.cpp` | YOUR code (an object library; empty at first) |
| `rmc_<module>_stub` | `src/<module>/stub/*_stub.cpp` | the frozen skeleton stubs, **one file per public header** |
| `rmc_test_<module>` | `test/<module>/*.cpp` | the gtest executable |

An executable is linked from all real objects first and the stub archives
after them: the linker takes a stub file only for functions that nobody has
implemented yet. So you implement your module **header by header**:

* write `src/<module>/<name>.cpp` with **all** functions of one header (the
  stub file `stub/<name>_stub.cpp` shows the complete list - copy bodies you
  have not written yet from there into YOUR file). From then on the stub of
  that header is simply not linked any more; the other headers of your
  module keep working through their stubs.
* a header implemented only in part gives **"multiple definition of ..."**
  at link time. That is deliberate: mixing stub and real functions of one
  class would run on two different private `Impl` layouts.
* nothing in `stub/` is ever edited or deleted.

**`RMC_LOWER_REAL`** decides what a TEST target links for the modules BELOW
its own (it never changes your own module, and never the executables):

| Value | Lower modules of a test | Use |
|---|---|---|
| `ON` (default) | their real objects + stubs | the truth: integrator, CI, and anybody whose lower modules are in a compiling state |
| `OFF` | only their frozen stubs - their sources are not even compiled | **parallel work**: a half-written file of another implementer cannot break your test build |

Build just your test target - with `OFF` it compiles your module and the
stubs, nothing else:

| Implementer | Build target (`--cmake-target`) | Builds | Test binary |
|---|---|---|---|
| plc | `rmc_dev_plc` | `rmc_test_plc` | `$B/build/robot_mitsu_core/rmc_test_plc` |
| store | `rmc_dev_store` | `rmc_test_store` | `…/rmc_test_store` |
| motion | `rmc_dev_motion` | `rmc_test_motion` | `…/rmc_test_motion` |
| seq | `rmc_dev_seq` | `rmc_test_seq` | `…/rmc_test_seq` |
| server + app | `rmc_dev_server_app` | `rmc_test_server`, `rmc_test_app`, `robot_mitsu_passwd` | `…/rmc_test_server`, `…/rmc_test_app` |
| (common, architect) | `rmc_dev_common` | `rmc_test_common` | `…/rmc_test_common` |

(colcon's `--cmake-target` takes exactly ONE target name - hence the
`rmc_dev_*` aggregates.)

Exact command (example: motion, isolated from plc and store):

```bash
cd /home/it/Robot_mitsu && source /opt/ros/humble/setup.bash
colcon --log-base $B/log build --packages-select robot_mitsu_core \
  --build-base $B/build --install-base $B/install \
  --cmake-args -DRMC_LOWER_REAL=OFF \
  --cmake-target rmc_dev_motion
$B/build/robot_mitsu_core/rmc_test_motion            # run the tests
$B/build/robot_mitsu_core/rmc_test_motion --gtest_filter='AbortCause*'
```

With `--cmake-target` colcon builds only that target and does not install
(so `ros2 run` / `ros2 launch` need the whole build of section 1).
First configure + build of one low module: about 15 s; an incremental
rebuild: 1-5 s. The option is remembered in the build directory; switch
with `--cmake-args -DRMC_LOWER_REAL=ON`.

Notes per module:

* **plc, store, server** have no lower module: the option makes no
  difference to them.
* **motion** and **seq** need NOTHING real from below: they talk to
  `plc::Plc`, `motion::Planner`, `motion::PoseSource`, `motion::PauseGate`,
  `motion::MotionOps` and callbacks, and the pure helpers they call
  (`plc/ct_math.hpp`, `plc/codec.hpp`, `common/*`, `motion::abortCause`) are
  header-only and complete. Work with `OFF`.
* **app** is the integration module: its pure parts (config, core state,
  control token, frames, command table) build with `OFF`; its command
  handlers need the real store / seq / motion - build with `ON` once those
  compile. If a lower module is broken at that moment, work in a private
  copy (`rsync -a src/robot_mitsu_core/ <scratch>/src/robot_mitsu_core/`
  and point colcon at it with `--base-paths <scratch>/src`).
* The executables `robot_mitsu_core` / `robot_mitsu_passwd` and the whole
  build of section 1 always compile every module's real sources.

Equivalent without colcon, once the build directory exists:

```bash
cmake --build $B/build/robot_mitsu_core --target rmc_test_plc -j3
cmake --build $B/build/robot_mitsu_core --target rmc_test_server rmc_test_app -j2   # several at once
```

What depends on what (a change in a lower module's header rebuilds the
modules above it):

```
rmc_common (headers) ─┬─ plc ───┐
                      └─ store ─┴─ motion ── seq ──┐
                             server (stand-alone) ─┴─ app ── robot_mitsu_core
```

**Fakes.** Unit tests of motion / seq / app use fakes of the interfaces,
not the real lower modules. Shared, header-only helpers are in
`test/support/` (on the include path of every test; architect-owned):

| Header | What |
|---|---|
| `null_plc.hpp` | `rmc::test::NullPlc` - a `plc::Plc` where everything succeeds and nothing moves; derive from it and override what the test needs |
| `toy_kinematics.hpp` | `ToyPlanner` (a `motion::Planner` with exact toy FK / IK: straight Cartesian lines are straight joint lines) and `ToyPoseSource` (FK of the PLC actuals) - enough to run a MOVEL, a Cartesian jog or a teach without move_group, also against `robot_mitsu_plcsim` |

A fake `motion::PauseGate` and the complete `seq::SequencerDeps` wiring are
shown in `test/seq/test_seams.cpp`. `app::CoreAppOptions` takes an injected
`plc::Plc`, `motion::Planner` and `motion::PoseSource`.

Tests get these compile definitions: `RMC_SOURCE_DIR` (the package source
directory), `RMC_WORKSPACE_DIR` (the workspace root - `programs/*.json`,
`variable/*.json` there are real data files to test loaders with; **read
only**, write your outputs to a temp directory), `RMC_TEST_DATA_DIR`
(`test/<module>/data`, for your own fixtures).

Tests must not need a PLC, a network beyond loopback, a display, or
move_group. A test that needs the simulator looks for the executable in the
environment variable `ROBOT_MITSU_PLCSIM` and is **skipped**
(`GTEST_SKIP()`) when it is not set:

```bash
ROBOT_MITSU_PLCSIM=$B/build/robot_mitsu_plcsim/robot_mitsu_plcsim \
  $B/build/robot_mitsu_core/rmc_test_plc
```

With the core connected, start the simulator with `--time-scale` ≤ 3 (its
heartbeat watchdog counts scans; see the simulator README).

## 3. robot_mitsu_plcsim

Independent package (no dependency on `robot_mitsu_core`, no ROS libraries).

```bash
colcon --log-base $B/log build --packages-select robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install
$B/build/robot_mitsu_plcsim/plcsim_test
$B/build/robot_mitsu_plcsim/robot_mitsu_plcsim --port 1502      # prints "PLCSIM READY ..."
```

Targets: `plcsim_lib` (everything in `src/` except `main.cpp`),
`robot_mitsu_plcsim`, `plcsim_test`. CLI and test hooks:
`src/robot_mitsu_plcsim/README.md`.

## 4. Web UI (no build)

```bash
src/robot_mitsu_core/scripts/robot_mitsu_webdev --port 8099 &
#   -> http://127.0.0.1:8099/?mock=1        (mock backend, no core needed)
src/robot_mitsu_core/scripts/check_web.py http://127.0.0.1:8099
src/robot_mitsu_core/scripts/check_web_browser.py --selftest "http://127.0.0.1:8099/?mock=1&mm=5.9"
```

`check_web_browser.py` loads the page in headless Firefox at the four window
sizes of ARCHITECTURE 8 (the viewport, not the outer window, is set to each
size) and checks boot, STOP (≥ 15 mm, visible), page scrolling, clipped tabs
and console errors; `--selftest` additionally exercises the frozen A / B
contracts in the browser (selectors, control token, dialogs, the HoldButton
deadman, STOP over WebSocket and HTTP, faults).

`?mock=1` works only where no real core answers (`/api/version` missing or
with `"mock": true`); against a running core it is ignored.

`robot_mitsu_webdev` serves `web/` like `python3 -m http.server` and adds
`/robot/urdf`, `/robot/meshes/*` and `/api/version`. A plain
`python3 -m http.server` in `web/` works too (the 3D view then has no robot
model). There is no node / npm on this machine and none is needed.

## 5. Installing and running the system

The operator's version of this section, in Thai, with the switch-over from
the old GUI, the fallback and the network rules: `docs/HANDOVER_TH.md`.

### 5.1 Install on the cell PC (DEP-2)

A fixed base outside the repository and outside `/tmp`, no tests, at most
two compile jobs:

```bash
source /opt/ros/humble/setup.bash
source ~/Robot_mitsu/install/setup.bash         # old workspace: description + moveit config
cd ~/Robot_mitsu
B=~/robot_mitsu_core_ws
MAKEFLAGS=-j2 colcon --log-base $B/log build \
  --packages-select robot_mitsu_core robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install \
  --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
rm -rf $B/build                                  # the install works without it
```

`-DBUILD_TESTING=OFF` leaves the test binaries out; `Release` drops the
debug information. Measured once on the development PC (12 cores, 15 GB)
into a scratch base that was deleted afterwards: **3 min 37 s**, peak
1.47 GB in one compiler process (2.3 GB over all compiler / linker
processes at a time), disk 61 MB build + 28 MB install (the development
build with tests: 15 min, 3.3 GB per compiler, 3.5 GB + 0.73 GB). The
install was then started in SIM mode through
`deploy/start_robot_mitsu_core.sh` and driven by the end-to-end scenarios
(INTEGRATION.md 9). With less than 8 GB of RAM use `MAKEFLAGS=-j1`.

Sourcing order for every shell that runs the new system (the old install
provides `robot_mitsu_description` and `robot_mitsu_moveit_config`; never
build into the repo-root `build/ install/ log/`):

```bash
source /opt/ros/humble/setup.bash
source ~/Robot_mitsu/install/setup.bash
source ~/robot_mitsu_core_ws/install/setup.bash
```

### 5.2 Start, stop, UI

```bash
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true     # simulator + core + move_group + robot_state_publisher
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=false config:=$HOME/.config/robot_mitsu_core/core.json   # real PLC
ros2 run robot_mitsu_core robot_mitsu_ui --kiosk --mm 5.9 --wait 120  # the 10.1" 1280x800 panel (5.88 px/mm), full screen
ros2 run robot_mitsu_core robot_mitsu_ui                              # a normal window, http://127.0.0.1:8080/
ros2 run robot_mitsu_core robot_mitsu_passwd add eng1 --role engineer    # -> ~/.config/robot_mitsu_core/users.json ($ROBOT_MITSU_USERS)
```

`--wait 120` (DEP-12): at boot move_group needs a while before the core
answers. `robot_mitsu_ui` tries `https://` first and `http://` second;
`--tls` = https only. A kiosk Firefox uses its own profile
(`~/snap/firefox/common/robot_mitsu_ui` for the snap,
`~/.local/state/robot_mitsu_ui/firefox` otherwise).

Launch arguments: `sim` (default false; `sim:=false` passes `--no-sim`, so
the argument alone decides between SIM and REAL), `use_rviz` (default
false), `config` (path of a JSON config; see `config/core.example.json`),
`sim_port` (default 1502), `ros_domain_id` (default **42**: the launch sets
`ROS_DOMAIN_ID` for every node it starts and OVERRIDES the shell's value, so
the new system never shares a DDS domain with the old one on domain 0; an
isolated test run must pass `ros_domain_id:=<n>`, terminal tools need
`ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1`), `ros_localhost_only` (default
true: the launch sets `ROS_LOCALHOST_ONLY=1` for every node it starts, so
that no other host of the plant network can publish `/joint_states` / `/tf`
or answer the planning services; false only for debugging from another
machine).

Stop: ONE Ctrl-C (SIGINT) in the launch terminal; the core sends a safe stop
and closes the PLC link (`sigterm_timeout` 8 s). A `ros2 launch` started as
a background job of a non-interactive shell ignores SIGINT - use
`deploy/start_robot_mitsu_core.sh`, which restores the default and forwards
the signal. Check afterwards:
`pgrep -af "robot_mitsu_core|robot_mitsu_plcsim|move_group"` prints nothing.

**The old system starts by itself at login** (DEP-3:
`~/.config/autostart/robot_startup.desktop` → `~/start_robot.sh` starts
`robot_mitsu.launch.py` and `gui_main_v1.py`). Do **not** run the old GUI or
`robot_mitsu.launch.py` together with the new core: both would write
commands and the heartbeat to the one PLC, and nothing in the PLC prevents
it. The core only notices a second `/joint_states` publisher in its OWN ROS
domain (`moveit.conflict`), which the old system on domain 0 is not. The
switch-over (disable the old autostart, install `deploy/robot_mitsu_core.desktop`)
and the way back to the old GUI are step-by-step in `docs/HANDOVER_TH.md`
sections 7 and 9. `deploy/start_robot_mitsu_core.sh` refuses to start while
the old system or another core is running.

**Who decides the PLC address** (DEP-7): built-in defaults < the `--config`
file < `<data_dir>/settings.json` (written by the UI's Connection page) <
command line. Once settings.json exists, changing `plc.ip` in the config
file has no effect. The core prints `robot_mitsu_core: PLC <ip>:<port> unit
<n> (from <source>)` at start-up and shows a notice in the UI when
settings.json overrides the config file.

### 5.3 Files the core writes - never commit them

The default data directory is the git work tree (shared with the old GUI,
OPEN_ISSUES B10):

| File | Where | Note |
|---|---|---|
| `users.json` (password hashes) | `~/.config/robot_mitsu_core/` (mode 0600, directory 0700), or `$ROBOT_MITSU_USERS`, or `server.users_file` | deliberately outside the work tree |
| `settings.json` | `<data_dir>/` | run-time settings; WINS over the config file (5.2) |
| `logs/audit-YYYYMMDD.jsonl` | `<data_dir>/logs/` | mode 0640, newest 90 days kept (`server.audit_keep_days`); `cmd: "*"` = summary of merged refusals (API.md 5) |
| `logs/events-YYYYMMDD.jsonl` | `<data_dir>/logs/` | mode 0640, same retention: every warn / error event (all faults) and the state / link / control / settings changes |
| `motion_logs/motion_*.csv` | `<data_dir>/motion_logs/` | newest 100 sessions and at most 500 MB kept; a recording ends itself after 120 min (`motion.motion_log_*`) |
| `*.corrupt-<n>` | next to a data file that could not be read | backup copies |
| ROS logs | `~/.ros/log` or `$ROS_LOG_DIR` | **not purged by the launch** (move_group writes about 35 MB a day): `deploy/start_robot_mitsu_core.sh` sets `ROS_LOG_DIR` and deletes files older than 14 days; otherwise `find ~/.ros/log -mindepth 1 -mtime +14 -delete` from cron |

Suggested lines for the workspace `.gitignore` (the repository root is
outside this package - add them yourself; they were NOT applied):

```
/settings.json
/users.json
/logs/
/motion_logs/
*.corrupt-*
```

### 5.4 Backup and restore (DEP-11)

`programs/` and `variable/*.json` are live machine data inside the git work
tree. The core caches points and variables in memory and never re-reads
them, so **stop the core (and the old GUI) before a backup or a restore**:

```bash
D=~/backup_robot_$(date +%Y%m%d_%H%M); mkdir -p $D
cp -a ~/Robot_mitsu/programs ~/Robot_mitsu/variable $D/
cp -a ~/Robot_mitsu/settings.json $D/ 2>/dev/null
cp -a ~/.config/robot_mitsu_core $D/config_robot_mitsu_core
# restore: cp -a $D/programs/. ~/Robot_mitsu/programs/ ; cp -a $D/variable/. ~/Robot_mitsu/variable/
```

Never `git checkout` / `git stash` over `programs/` or `variable/` of a
machine in use.

## 6. Layout reference

```
src/robot_mitsu_core/
  CMakeLists.txt  package.xml
  docs/           ARCHITECTURE.md  API.md  WEB.md  BUILD.md  OPEN_ISSUES.md  INTEGRATION.md  HANDOVER_TH.md
  deploy/         start_robot_mitsu_core.sh  robot_mitsu_core.desktop   (templates, NOT installed)
  include/robot_mitsu_core/
    common/       types result error_codes units limits geometry cancel events   (header-only, complete)
    plc/          register_map codec* ct_math* modbus_client plc_types plc_interface plc_driver   (* header-only, complete)
    store/        types fs_util validate json_file json_api program_store point_store variable_store
    motion/       motion_constants planner moveit_client tcp_pose_provider joint_state_publisher
                  pause_coordinator job_runner motion_jobs jog_controller pivot_calibration
    seq/          call_resolver sequencer
    server/       command_handler auth audit static_files ws_hub http_server
    app/          config core_state control_token command_table motion_log state_frame core_app
  src/<module>/*.cpp        the implementers' code (empty at first) -> rmc_<module>
  src/<module>/stub/*.cpp   frozen skeleton stubs, one per header    -> rmc_<module>_stub
  src/app/main.cpp          -> robot_mitsu_core
  src/server/passwd_main.cpp-> robot_mitsu_passwd
  test/<module>/*.cpp       one gtest executable per module
  test/support/*.hpp        shared test helpers (NullPlc, toy kinematics)
  third_party/nlohmann/     json.hpp, json_fwd.hpp (3.11.3)
  web/                      index.html css/ js/ vendor/   (js/command_table.js mirrors app/command_table.hpp)
  launch/robot_mitsu_core.launch.py
  config/core.example.json
  scripts/                  robot_mitsu_ui  robot_mitsu_webdev  check_headers.sh  check_web.py  check_web_browser.py
                            plc_label_diff.py (new labels of plc_v3_4.st against plc.st)
src/robot_mitsu_plcsim/
  CMakeLists.txt  package.xml  README.md  src/{main,options}.cpp  src/options.hpp  test/
```
