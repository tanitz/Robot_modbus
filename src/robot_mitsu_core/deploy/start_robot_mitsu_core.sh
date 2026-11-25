#!/bin/bash
# start_robot_mitsu_core.sh - start the NEW control system (core + move_group +
# robot_state_publisher, optionally the simulator) and the panel UI, and stop
# all of it in order on Ctrl-C / SIGINT / SIGTERM / closing the terminal.
#
# NOT INSTALLED. This file is a ready-to-use template that lives in the source
# tree (src/robot_mitsu_core/deploy/). Nothing starts it until YOU put the
# .desktop entry next to it into ~/.config/autostart/ (docs/HANDOVER_TH.md,
# "SWITCH-OVER"). The old system's ~/start_robot.sh is not touched by it.
#
# It REFUSES to start while the old system (robot_mitsu.launch.py /
# gui_main_v1.py) or another robot_mitsu_core launch is running: two masters
# on one PLC must never happen.
#
# Settings (environment variables, all optional):
#   RMC_WS       install base of the new system   (default ~/robot_mitsu_core_ws)
#   RMC_OLD_WS   workspace with robot_mitsu_description + robot_mitsu_moveit_config
#                                                  (default ~/Robot_mitsu)
#   RMC_CONFIG   core config file                 (default ~/.config/robot_mitsu_core/core.json;
#                                                  not there = built-in defaults)
#   RMC_SIM      true = simulator instead of the real PLC   (default false)
#   RMC_DOMAIN   ROS_DOMAIN_ID of the new system  (default 42)
#   RMC_UI       kiosk | window | none            (default kiosk)
#   RMC_MM       px per mm of the screen, FIXED   (default empty = the UI fits itself to the
#                screen in the 10.1" 1280x800 panel's proportions; 5.9 = the panel exactly)
#   RMC_ROS_LOG_DAYS  ROS log files older than this are deleted at start (default 14)
#   RMC_SIM_BESIDE_OLD=1  ONLY together with RMC_SIM=true: start although the old
#                system is running (the simulator run never touches the PLC).
#                Use a config with its OWN paths.data_dir then - the old GUI
#                and the core must not write the same programs/ and variable/.
#                Ignored (the start is refused) whenever RMC_SIM is not true.
set -u

WS="${RMC_WS:-$HOME/robot_mitsu_core_ws}"
OLD_WS="${RMC_OLD_WS:-$HOME/Robot_mitsu}"
CONFIG="${RMC_CONFIG:-$HOME/.config/robot_mitsu_core/core.json}"
SIM="${RMC_SIM:-false}"
DOMAIN="${RMC_DOMAIN:-42}"
UI="${RMC_UI:-kiosk}"
MM="${RMC_MM:-}"
LOG_DAYS="${RMC_ROS_LOG_DAYS:-14}"

say() { echo "[robot_mitsu_core start] $*"; }
die() { echo "[robot_mitsu_core start] ERROR: $*" >&2; exit 1; }

# ---- 1. never two systems on one PLC ---------------------------------------
old="$(pgrep -af 'gui_main_v1\.py|gui_main\.py|robot_mitsu\.launch\.py|ros2_control_node' | grep -v pgrep || true)"
if [ -n "$old" ]; then
  if [ "$SIM" = true ] && [ "${RMC_SIM_BESIDE_OLD:-0}" = 1 ]; then
    say "WARNING: the OLD system is running. Continuing only because this is a SIMULATOR run"
    say "         (RMC_SIM=true, RMC_SIM_BESIDE_OLD=1): the PLC is not touched. The config must have its own data_dir."
  else
    die "the OLD system is running - stop it first (close the GUI, Ctrl-C its launch):
$old"
  fi
fi
other="$(pgrep -af 'ros2 launch robot_mitsu_core |lib/robot_mitsu_core/robot_mitsu_core' | grep -v pgrep || true)"
[ -z "$other" ] || die "robot_mitsu_core is already running:
$other"

# ---- 2. environment: the ORDER matters -------------------------------------
[ -f /opt/ros/humble/setup.bash ] || die "/opt/ros/humble/setup.bash not found"
[ -f "$OLD_WS/install/setup.bash" ] || die "$OLD_WS/install/setup.bash not found (robot description + moveit config)"
[ -f "$WS/install/setup.bash" ] || die "$WS/install/setup.bash not found (build the new system first, docs/HANDOVER_TH.md)"
set +u
source /opt/ros/humble/setup.bash
source "$OLD_WS/install/setup.bash"
source "$WS/install/setup.bash"
set -u
export ROS_LOG_DIR="$WS/log/ros"
export RCUTILS_COLORIZED_OUTPUT=0
mkdir -p "$ROS_LOG_DIR"
# the launch deletes nothing: keep the ROS logs small here
find "$ROS_LOG_DIR" -mindepth 1 -mtime +"$LOG_DAYS" -delete 2>/dev/null || true

args=(sim:="$SIM" ros_domain_id:="$DOMAIN")
if [ -f "$CONFIG" ]; then args+=(config:="$CONFIG"); else say "no config file at $CONFIG - built-in defaults"; fi

# ---- 3. start the launch; SIGINT must reach it ------------------------------
# A background job of a non-interactive shell inherits SIGINT as IGNORED, and
# ros2 launch would then ignore Ctrl-C together with every node it starts.
# The small python wrapper restores the default before exec.
say "starting: ros2 launch robot_mitsu_core robot_mitsu_core.launch.py ${args[*]}"
python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' ros2 launch robot_mitsu_core robot_mitsu_core.launch.py "${args[@]}" &
launch_pid=$!
ui_pid=""

stopping=0
stop_all() {
  [ "$stopping" -eq 0 ] || return
  stopping=1
  say "stopping (SIGINT to the launch: the core sends a safe stop and closes the PLC link)"
  kill -INT "$launch_pid" 2>/dev/null || true
  # the launch gives its nodes 8 s + 8 s; wait at most 25 s, then insist
  for _ in $(seq 1 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.5; done
  if kill -0 "$launch_pid" 2>/dev/null; then say "launch still alive - SIGTERM"; kill -TERM "$launch_pid" 2>/dev/null || true; sleep 3; fi
  [ -z "$ui_pid" ] || kill "$ui_pid" 2>/dev/null || true
}
trap stop_all INT TERM HUP

# ---- 4. the panel UI --------------------------------------------------------
if [ "$UI" != none ]; then
  ui_args=(--wait 120)
  [ -n "$MM" ] && ui_args=(--mm "$MM" "${ui_args[@]}")
  [ "$UI" = kiosk ] && ui_args=(--kiosk "${ui_args[@]}")
  ( ros2 run robot_mitsu_core robot_mitsu_ui "${ui_args[@]}" || say "the UI did not start (exit $?) - open http://127.0.0.1:8080/ by hand" ) &
  ui_pid=$!
fi

# ---- 5. wait for the launch (a trapped signal interrupts `wait`) ------------
while kill -0 "$launch_pid" 2>/dev/null; do
  wait "$launch_pid" 2>/dev/null
done
stop_all
left="$(pgrep -af 'lib/robot_mitsu_core/robot_mitsu_core|robot_mitsu_plcsim|moveit_ros_move_group/move_group' | grep -v pgrep || true)"
if [ -n "$left" ]; then
  say "WARNING - still running after the stop:"; echo "$left"
  exit 1
fi
say "stopped."
