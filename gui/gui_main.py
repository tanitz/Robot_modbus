#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/gui_main.py — main window: layout + page assembly (v2.0: AUTO/MANUAL;
v2.4: Cartesian jog gets a World/Tool frame switch (same buttons, pendant
COORD-style) + absolute wrist-flip guard replacing the service's relative
jump_threshold (which false-tripped on every long rotation jog);
v1.8/1.9: Cartesian step jog via cartesian path + CT; v1.7: Move-to-pose
auto-delivers to the PLC; v1.6: realtime monitor + Joint/Cartesian jog
dropdown; v1.5: real-robot /joint_states mux).

v2.0: the PLC card is reduced to IP/port/ID + Connect, ONE AUTO/MANUAL
toggle, Stop/Reset/Log and the status labels.
  * MANUAL (default) = jog only: joint jog + Cartesian step jog work; an
    RViz Execute never reaches the robot. The Cartesian jog's
    behind-the-scenes CT machinery (ct_jog_stream / one-shot auto-arm)
    still runs - it is invisible, not gone.
  * AUTO = execute only: Plan+Execute in RViz auto-runs on the robot as a
    CT block; the whole jog card is locked out.
  The old Follow mode, SIM-loopback selector, ⟲SIM button and the
  Invert-vs-URDF checkbox row are gone from the UI: /joint_states already
  mirrors the real robot (v1.5), and per-joint inversion is the backend
  config PLC.DEFAULT_INVERT applied at connect. The v1.3 CT-Mode/Auto-run
  checkboxes still exist as HIDDEN widgets driven by the AUTO/MANUAL
  button, so all proven CT logic is unchanged underneath.

v1.8: holding a Cartesian ± button jogs SMOOTHLY: /compute_cartesian_path
("use cartesian path = true") plans a straight line from the current pose
along that world axis (far past any realistic hold; reach/collision limits
just shorten it via `fraction`), and the whole line runs as ONE CT block -
every point pattern 3, so there are no intermediate decel stops - with a
quick-start (prefill 6 slots, GO, drip-feed the rest mid-run; ladder
section 22 allows slot writes while BUSY). Releasing the button sends STOP
(D124.2, decel stop - the ladder's designed CT abort) and section 23's
cleanup forces the module back to idle. See PLC.ct_jog_stream and
JogController._cart_start/_cart_stop.

v1.7: pressing "Move to pose" (or a nudge) in Cartesian jog auto-arms
CT-Mode + Auto-run when a PLC is connected, so the resulting plan runs on
the real robot in the same press - the full diagram flow (target -> IK ->
RobotTrajectory -> PLC -> until reached) with no manual checkbox dance.
The auto-arm is ONE-SHOT: the boxes are unticked again as soon as the CT
block finishes (or the IK/plan fails) - ct_auto_arm()/ct_auto_disarm().
Boxes the user ticked manually are never touched. If the Auto-run edge
detector misses a very short execution, _on_jog_done fires the captured
plan as a CT block itself (the "press ▶ CT for you" fallback).
SIM loopback now also mirrors a CT block's final target into the actual
registers (PLC.py), so Cartesian jog is testable end-to-end in loopback.

v1.6: RIGHT column = MonitorPanel (tool-tip X/Y/Z/Rx/Ry/Rz + servo actual
degrees, realtime) over JogModePanel - ONE card holding both jog panels
behind a Joint/Cartesian dropdown (only the visible page is clickable, so
the two modes can't be driven simultaneously; switching force-releases any
held jog button so no D126 bit can stay latched). The Speed spin is shared
and lives on the card header.

Split of plc_gui_v1_3.py into a package:
  * gui/PLC.py          — Modbus connection, PlcServo, PLC register table
  * gui/Jog_controll.py — joint jog + Cartesian (tool tip) jog panels/logic
  * gui/gui_main.py     — (this file) ROS node, MainWindow layout, Follow/CT
                          mode logic, 50 Hz mirror pump, motion log, main()

Run with:
    source /opt/ros/humble/setup.bash
    ros2 launch robot_mitsu_moveit_config robot_mitsu.launch.py   (NOT demo)
    python3 gui/gui_main.py            (or: python3 -m gui.gui_main)

v1.5: this GUI now OWNS /joint_states (requires robot_mitsu.launch.py, where
the mock joint_state_broadcaster is moved to /joint_state_broadcaster/
joint_states via use_local_topics). GuiNode republishes:
  * PLC not connected -> passthrough of the mock stream (everything behaves
    like the old demo.launch.py setup), or
  * PLC connected     -> the servo's ACTUAL position (read_status over
    Modbus, 25 Hz idle/CT, 10 Hz while Follow streams).
Downstream everything follows the real robot for free: robot_state_publisher
FK -> TF (so the Tool Tip pose readout is the real tip), RViz display,
compute_ik seeds (current_joints) and move_group planning start states. The
mock controller still executes trajectories internally - it stays the
plan-capture engine for the CT block - but it no longer drives the displayed
state, which is what made the sim "run ahead and finish" while the real
robot was still moving (or not moving at all).

v1.3 adds "CT position mode" (checkbox): instead of Follow-streaming each
setpoint (which the PLC ran as a jog-like path = jittery), on Plan+Execute in
RViz the GUI captures the full planned trajectory (/display_planned_path) and
replays it on the PLC as a point-by-point Continuous-Trajectory positioning
block (ladder section 22): each waypoint -> a positioning-data slot with
per-axis pattern 3 (H C001 continuous flow), last point pattern 0 (stop). The
module builds its own smooth velocity profile in hardware -> no jog jitter.
The CT block runs on a worker thread (blocking handshakes) so the UI stays live.
CT segment speed uses deg/s x 60000 (= 1e-3 deg/min unit; same factor the
Follow path needs). Requires the existing v1.1/v2.5 ladder (CT engine already
present) - no reflash. Also keeps the v1.x Follow mode and the motion log.

Runs ALONGSIDE the unmodified `ros2 launch robot_mitsu_moveit_config
demo.launch.py` (mock ros2_control hardware + move_group + RViz).

DO NOT re-enable any J3/J5 register swapping - that was a confirmed
misdiagnosis bug (registers map straight through; only the per-joint
direction sign differs).
"""

import csv
import math
import os
import signal
import sys
import threading
import time
import traceback
from datetime import datetime

import transforms3d

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PoseStamped, Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, MotionPlanRequest, PlanningOptions,
    RobotState, PositionIKRequest, DisplayTrajectory,
)
from moveit_msgs.srv import GetPositionIK, GetCartesianPath
from builtin_interfaces.msg import Duration as DurationMsg
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import InteractiveMarkerFeedback

from PyQt5.QtCore import QObject, QTimer, pyqtSignal, Qt
from PyQt5.QtGui import QFont, QFontMetrics
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QPushButton, QSpinBox, QDoubleSpinBox, QLineEdit,
    QCheckBox, QStatusBar, QMessageBox, QSizePolicy, QTabWidget, QScrollArea,
)

try:
    from .PLC import (
        RAD2DEG, DEG2RAD, NUM_JOINTS, JOINT_NAMES, JN, DEFAULT_INVERT,
        CT_MAX_POINTS, PlcServo, PlcRegisterTable, IOMonitorPanel,
        SERVO_MAX_DPS, set_servo_max_dps, set_ui_scale, sx, fpx,
        check_target_deg, ct_keep_indices,
    )
    from .Jog_controll import (
        JointJogPanel, GoToPosePanel, MonitorPanel, JogModePanel, JogController,
        BendPanel,
    )
    from .program_ui import ProgramPanel
    from .points import GlobalPoints, PointsPanel
    from .variables import Variables, VarsPanel
except ImportError:                       # run as a plain script (no package)
    from PLC import (
        RAD2DEG, DEG2RAD, NUM_JOINTS, JOINT_NAMES, JN, DEFAULT_INVERT,
        CT_MAX_POINTS, PlcServo, PlcRegisterTable, IOMonitorPanel,
        SERVO_MAX_DPS, set_servo_max_dps, set_ui_scale, sx, fpx,
        check_target_deg, ct_keep_indices,
    )
    from Jog_controll import (
        JointJogPanel, GoToPosePanel, MonitorPanel, JogModePanel, JogController,
        BendPanel,
    )
    from program_ui import ProgramPanel
    from points import GlobalPoints, PointsPanel
    from variables import Variables, VarsPanel

GROUP_NAME = "arm_group"
BASE_FRAME = "world"     # SRDF virtual joint root
TIP_LINK = "link6"       # last link of arm_group's kinematic chain
# v2.4 wrist-flip guard for cartesian paths: truncate where any SINGLE joint
# jumps more than this between consecutive trajectory points. Normal paths
# stay well under (measured <= ~4 deg/step at 0.01 m / 2 deg spacing); an IK
# branch flip is a 90-180 deg jump. Replaces the service's relative
# jump_threshold, which false-tripped on rotation jogs (see _call_cartesian).
CART_JUMP_ABS_RAD = math.radians(15)

# v1.5: where the mock joint_state_broadcaster publishes when launched via
# robot_mitsu.launch.py (use_local_topics: true). The GUI mux republishes
# this to /joint_states while no PLC is connected.
SIM_JS_TOPIC = "joint_state_broadcaster/joint_states"

STREAM_HZ = 50            # servo mirror rate (Modbus TCP budget-friendly)
SOURCE_STALE_S = 2.0      # setpoint feed considered dead beyond this age

# v1.1 motion-phase detection: a trajectory counts as "moving" while any
# desired velocity exceeds this (rad/s); once all six sit below it for
# IDLE_TICKS_TO_SETTLE consecutive stream ticks, the move is declared done
# (FF zeroed, Ct_Pattern -> 0 so the PLC settles the axes).
MOVING_VEL_EPS = 0.002              # rad/s (~0.11 deg/s)
IDLE_TICKS_TO_SETTLE = 5            # x 20 ms = 100 ms of zero velocity

# v1.3: "Auto-run on Execute" trigger - the minimum per-tick change (rad) in the
# controller setpoint that counts as "the trajectory is executing" (Execute was
# pressed). POSITION-based so it works even when the mock controller_state omits
# velocities (the reason the old velocity-edge auto-trigger was unreliable).
CT_AUTORUN_POS_EPS = 0.0005        # rad (~0.03 deg) per 20 ms stream tick

# set C: a captured MoveIt plan is only replayed on the servo when its first
# point is where the servo actually IS (any joint further away than this =
# the plan was made for another start state: stale plan, arm jogged since,
# RViz start state edited). The CT block would otherwise open with a jump.
CT_PLAN_START_TOL_DEG = 0.5


# ═══════════════════════════════════════════════════════════════
# ROS node: joint_states + controller setpoint taps, MoveIt jog client
# ═══════════════════════════════════════════════════════════════
class Bridge(QObject):
    joint_state = pyqtSignal(dict)      # {joint name: rad}
    tip_pose = pyqtSignal(dict)         # {'pos': [x,y,z] m, 'euler': [rx,ry,rz] rad}
    jog_done = pyqtSignal(bool, str)
    mg_ready = pyqtSignal(bool)
    ct_result = pyqtSignal(bool, str)   # v1.3: CT block outcome, from the worker thread
    goal_marker = pyqtSignal(dict)      # v1.4: RViz "Query Goal State" drag-marker pose (pos/euler), live while dragging
    cart_jog_done = pyqtSignal(bool, str)  # v1.8: held Cartesian jog session ended (worker thread)


class GuiNode(Node):
    def __init__(self):
        super().__init__('jog_plc_gui')
        self.bridge = Bridge()
        self._lock = threading.Lock()
        self._joint_pos = {}
        self._desired = None            # latest executed setpoint [rad]*6
        self._desired_vel = [0.0] * NUM_JOINTS   # matching setpoint vel [rad/s]
        self._desired_acc = [0.0] * NUM_JOINTS   # matching setpoint accel [rad/s^2]
        self._desired_t = 0.0
        self._busy = False
        self._plan = None               # v1.3: latest planned trajectory (list of ([6 rad], t_s))
        self.plan_error = ""            # set C: why the newest plan was dropped ("" = it was fine)
        self._plan_seq = 0              # v1.3: bumped on every captured plan (Execute-edge gating)
        self._mux_real = False          # v1.5: True = /joint_states carries PLC actuals

        # v1.5 /joint_states mux: this GUI is the only publisher of
        # /joint_states (robot_mitsu.launch.py moves the mock broadcaster to
        # SIM_JS_TOPIC). Everything downstream (robot_state_publisher TF,
        # RViz, move_group's CurrentStateMonitor, our own _on_js) follows
        # whichever source the mux selects.
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(JointState, SIM_JS_TOPIC, self._on_sim_js, 10)

        self.create_subscription(JointState, 'joint_states', self._on_js, 10)
        # the mock JTC's live setpoint stream - only changes while a
        # trajectory is executing (Execute pressed / jog goal running).
        # (~/state is a deprecated alias for this same topic - don't also
        # subscribe to it, it just triggers a controller warning for nothing.)
        self.create_subscription(
            JointTrajectoryControllerState,
            'joint_trajectory_controller/controller_state', self._on_ctrl_state, 10)
        # v1.3: full planned trajectory (published by move_group on Plan) - the
        # CT block source. Captured here so the GUI has every waypoint upfront.
        self.create_subscription(
            DisplayTrajectory, 'display_planned_path', self._on_display_traj, 10)
        # v1.4: RViz's MotionPlanning "Query Goal State" interactive marker -
        # the drag arrows shown at the tool tip. Reports its live pose here
        # WHILE being dragged, before Plan or Execute is pressed.
        self.create_subscription(
            InteractiveMarkerFeedback,
            'rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/feedback',
            self._on_marker_feedback, 10)

        self._move_client = ActionClient(self, MoveGroup, 'move_action')
        self._ik_client = self.create_client(GetPositionIK, 'compute_ik')
        # v1.8: straight-line path planner for the held Cartesian jog (the
        # diagram's "use cartesian path = true")
        self._cart_client = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.create_timer(1.0, lambda: self.bridge.mg_ready.emit(
            self._move_client.server_is_ready()))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self._publish_tip_pose)   # 10 Hz readout (v1.6 monitor)

    def _publish_tip_pose(self):
        tf = self.current_tip_pose()
        if tf is None:
            return
        t, q = tf.translation, tf.rotation
        rx, ry, rz = transforms3d.euler.quat2euler([q.w, q.x, q.y, q.z], 'sxyz')
        self.bridge.tip_pose.emit({'pos': [t.x, t.y, t.z], 'euler': [rx, ry, rz]})

    def current_tip_pose(self):
        try:
            return self.tf_buffer.lookup_transform(
                BASE_FRAME, TIP_LINK, rclpy.time.Time()).transform
        except Exception:
            return None

    def _on_js(self, msg):
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._joint_pos[n] = p
            snap = dict(self._joint_pos)
        self.bridge.joint_state.emit(snap)

    # ---- v1.5 /joint_states mux -------------------------------------------
    def set_mux_real(self, on):
        """Select the /joint_states source: True = PLC actuals (the stream
        pump calls publish_real_joints), False = passthrough of the mock
        broadcaster stream. Flipped by MainWindow on connect/disconnect."""
        with self._lock:
            self._mux_real = bool(on)

    def _on_sim_js(self, msg):
        # passthrough leg: while no PLC is connected, the mock stream IS
        # /joint_states, so RViz/MoveIt behave exactly like the old demo
        # setup even before the first Connect.
        with self._lock:
            real = self._mux_real
        if not real:
            self.js_pub.publish(msg)

    def publish_real_joints(self, model_deg6):
        """Real leg of the mux: publish the servo's actual position (model
        frame, deg) as /joint_states. Called from the stream pump at the
        status-read cadence while a PLC is connected."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = [d * DEG2RAD for d in model_deg6]
        self.js_pub.publish(msg)

    def _on_ctrl_state(self, msg):
        # Humble publishes the setpoint in `desired`; newer JTC uses
        # `reference` - take whichever is populated.
        pts = msg.desired.positions or msg.reference.positions
        if len(pts) < NUM_JOINTS:
            return
        idx = {n: i for i, n in enumerate(msg.joint_names)}
        try:
            ordered = [float(pts[idx[n]]) for n in JOINT_NAMES]
        except KeyError:
            return
        # v1.1: also take the setpoint velocities (rad/s) for the PLC
        # feed-forward. Empty/short array (some controllers omit it when
        # idle) counts as all-zero = not moving.
        vels = msg.desired.velocities or msg.reference.velocities
        ordered_v = [0.0] * NUM_JOINTS
        if len(vels) >= NUM_JOINTS:
            try:
                ordered_v = [float(vels[idx[n]]) for n in JOINT_NAMES]
            except KeyError:
                pass
        # accelerations (rad/s^2) for logging/analysis; may be empty when idle.
        accs = msg.desired.accelerations or msg.reference.accelerations
        ordered_a = [0.0] * NUM_JOINTS
        if len(accs) >= NUM_JOINTS:
            try:
                ordered_a = [float(accs[idx[n]]) for n in JOINT_NAMES]
            except KeyError:
                pass
        with self._lock:
            self._desired = ordered
            self._desired_vel = ordered_v
            self._desired_acc = ordered_a
            self._desired_t = time.time()

    def latest_desired(self):
        """-> (positions rad or None, velocities rad/s, accels rad/s^2, age s)."""
        with self._lock:
            if self._desired is None:
                return None, [0.0] * NUM_JOINTS, [0.0] * NUM_JOINTS, 1e9
            return (list(self._desired), list(self._desired_vel),
                    list(self._desired_acc), time.time() - self._desired_t)

    def _on_display_traj(self, msg):
        """v1.3: capture the last planned joint trajectory as [( [6 rad], t_s )],
        reordered to JOINT_NAMES. This is what a CT block replays on the PLC."""
        if not msg.trajectory:
            return
        jt = msg.trajectory[-1].joint_trajectory
        if not jt.points:
            return
        idx = {n: i for i, n in enumerate(jt.joint_names)}
        try:
            order = [idx[n] for n in JOINT_NAMES]
        except KeyError:
            return
        plan, err = [], ""
        try:
            for p in jt.points:
                pos = [float(p.positions[o]) for o in order]
                t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                plan.append((pos, t))
        except (IndexError, TypeError, ValueError):
            # set C: a point with fewer positions than joints used to raise
            # inside this ROS callback. Drop the plan - and do NOT keep the
            # previous one as "latest": Run must never replay an older path
            # than the one the operator just planned.
            err = (f"the newest plan from MoveIt is malformed (point "
                   f"{len(plan) + 1} has too few / non-numeric positions)")
            plan = None
        with self._lock:
            self._plan = plan
            self.plan_error = err
            self._plan_seq += 1

    def latest_plan(self):
        """-> list of ([6 rad], t_s) or None (last planned trajectory)."""
        with self._lock:
            return list(self._plan) if self._plan else None

    def _on_marker_feedback(self, msg):
        """v1.4: only the GOAL marker matters here (MoveIt names the two
        query markers 'EE:goal_<group>' / 'EE:start_<group>'); ignore the
        start-state one if that's also enabled. Pose is in the RViz Fixed
        Frame, which is 'world' == BASE_FRAME for this setup."""
        if 'goal' not in msg.marker_name.lower():
            return
        p, q = msg.pose.position, msg.pose.orientation
        rx, ry, rz = transforms3d.euler.quat2euler([q.w, q.x, q.y, q.z], 'sxyz')
        self.bridge.goal_marker.emit({'pos': [p.x, p.y, p.z], 'euler': [rx, ry, rz]})

    def plan_version(self):
        """-> monotonically increasing counter, bumped each time a new plan is
        captured. Used to auto-fire a CT block once per distinct plan."""
        with self._lock:
            return self._plan_seq

    def current_joints(self):
        with self._lock:
            if len(self._joint_pos) < NUM_JOINTS:
                return None
            return [self._joint_pos[n] for n in JOINT_NAMES]

    def move_to_joints(self, target_rad, velocity_scale):
        """Plan+execute an absolute joint-space goal. Used by 'Sync Sim ->
        Servo' (passes the servo's actual position) and by the jog-settle
        resync after a direct-to-PLC joint jog (see JogController._jog /
        _jog_settle_tick - joint jog itself bypasses MoveIt and writes
        straight to the PLC via PlcServo.point_move, this is only the
        follow-up sim/RViz sync)."""
        if not self._start_or_reject():
            return
        self._send_joint_goal(target_rad, velocity_scale)

    def _send_joint_goal(self, target_rad, velocity_scale):
        """Actually build+send the MoveGroup goal. Assumes the busy guard is
        already held by the caller (move_to_joints, or jog_cartesian's IK
        callback) - do not call this directly without _start_or_reject()."""
        if not self._move_client.server_is_ready():
            self._finish(False, 'move_action not available (demo.launch.py running?)')
            return

        constraints = Constraints()
        for n, v in zip(JOINT_NAMES, target_rad):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = v
            jc.tolerance_above = jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name = GROUP_NAME
        req.goal_constraints.append(constraints)
        req.num_planning_attempts = 3
        req.allowed_planning_time = 2.0
        req.max_velocity_scaling_factor = velocity_scale
        req.max_acceleration_scaling_factor = velocity_scale

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()

        fut = self._move_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_resp)

    # ---- tool-tip (Cartesian) jog: IK-solve then plan+execute like above --
    def jog_cartesian(self, axis, delta, velocity_scale):
        """Jog the tool tip along/around one world axis, industrial-teach-
        pendant style: axis in {x,y,z} translates by `delta` metres,
        {rx,ry,rz} rotates by `delta` radians about that world axis. Solved
        with compute_ik (seeded at the current joints) then executed as a
        normal joint-space MoveGroup goal - collision-checked like any
        other jog."""
        if not self._start_or_reject():
            return
        cur = self.current_joints()
        tf = self.current_tip_pose()
        if cur is None or tf is None:
            self._finish(False, 'no joint_states/tf yet')
            return

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = tf.translation.x
        pose.pose.position.y = tf.translation.y
        pose.pose.position.z = tf.translation.z
        pose.pose.orientation = tf.rotation
        if axis == 'x':
            pose.pose.position.x += delta
        elif axis == 'y':
            pose.pose.position.y += delta
        elif axis == 'z':
            pose.pose.position.z += delta
        elif axis in ('rx', 'ry', 'rz'):
            q = tf.rotation
            cur_q = [q.w, q.x, q.y, q.z]                     # transforms3d order
            ax = {'rx': [1, 0, 0], 'ry': [0, 1, 0], 'rz': [0, 0, 1]}[axis]
            dq = transforms3d.quaternions.axangle2quat(ax, delta)
            nw, nx, ny, nz = transforms3d.quaternions.qmult(dq, cur_q)  # world-frame rotate
            pose.pose.orientation.w = nw
            pose.pose.orientation.x = nx
            pose.pose.orientation.y = ny
            pose.pose.orientation.z = nz

        self._solve_ik_and_move(pose, cur, velocity_scale)

    def move_tip_to_pose(self, pos_xyz_m, euler_rpy_rad, velocity_scale):
        """Move the tool tip to an ABSOLUTE world-frame pose: pos_xyz_m = [x,y,z]
        metres, euler_rpy_rad = [rx,ry,rz] radians (sxyz). Solved with compute_ik
        seeded at the current joints, then executed as a collision-checked
        joint-space MoveGroup goal - same IK->execute path as jog_cartesian,
        just an absolute target instead of a relative delta. Used by the
        'Go to pose' entry in the Tool Tip panel."""
        if not self._start_or_reject():
            return
        cur = self.current_joints()
        if cur is None:
            self._finish(False, 'no joint_states yet')
            return
        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = float(pos_xyz_m[0])
        pose.pose.position.y = float(pos_xyz_m[1])
        pose.pose.position.z = float(pos_xyz_m[2])
        qw, qx, qy, qz = transforms3d.euler.euler2quat(
            float(euler_rpy_rad[0]), float(euler_rpy_rad[1]),
            float(euler_rpy_rad[2]), 'sxyz')
        pose.pose.orientation.w = qw
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        self._solve_ik_and_move(pose, cur, velocity_scale)

    def _solve_ik_and_move(self, pose, seed_cur, velocity_scale):
        """Shared tail of jog_cartesian / move_tip_to_pose: compute_ik for
        `pose` (seeded at seed_cur), then plan+execute the solution. Assumes the
        busy guard is already held by the caller (_start_or_reject)."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = TIP_LINK
        req.ik_request.pose_stamped = pose
        req.ik_request.timeout = DurationMsg(sec=0, nanosec=200_000_000)
        req.ik_request.avoid_collisions = True
        rs = RobotState()
        rs.joint_state.name = list(JOINT_NAMES)
        rs.joint_state.position = list(seed_cur)
        req.ik_request.robot_state = rs

        if not self._ik_client.wait_for_service(timeout_sec=1.0):
            self._finish(False, 'compute_ik service not available')
            return
        fut = self._ik_client.call_async(req)
        fut.add_done_callback(lambda f: self._on_ik_result(f, velocity_scale))

    def _on_ik_result(self, fut, velocity_scale):
        try:
            res = fut.result()
        except Exception as e:
            self._finish(False, f'IK call failed: {e}')
            return
        if res.error_code.val != 1:      # moveit_msgs/MoveItErrorCodes.SUCCESS
            self._finish(False, f'IK failed (code {res.error_code.val}) - target unreachable')
            return
        name_to_pos = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        try:
            target = [name_to_pos[n] for n in JOINT_NAMES]
        except KeyError:
            self._finish(False, 'IK solution missing arm joints')
            return
        self._send_joint_goal(target, velocity_scale)

    # ---- v1.8: straight-line path for the held Cartesian jog ---------------
    def plan_cartesian_line(self, axis, sign, step_m, max_dist_m,
                            step_rad, max_rot_rad, done_cb, frame='world'):
        """Plan a straight tool-tip line from the CURRENT pose along one axis
        via /compute_cartesian_path (diagram: "use cartesian path=true").
        axis in {x,y,z} translates up to max_dist_m; {rx,ry,rz} rotates up to
        max_rot_rad about that axis THROUGH the tip point (position pinned).
        v2.4 `frame` picks the axis set, pendant-style:
          'world' - base/world axes: translation parallel to the floor plane,
                    rotation about a world axis (dq PRE-multiplied).
          'tool'  - the tool's own axes as they are NOW: z = where the tool
                    points, rz twists about it (dq POST-multiplied; each 2-deg
                    waypoint composes body-frame, so a long line keeps
                    following the tool, like a real TOOL-coord jog).
        The far end is intentionally past any hold - reach/collision limits
        just shrink `fraction` and the line ends there (a natural safety
        boundary). Rotation is waypointed every step_rad OURSELVES because
        the service's MaxEEFStep only interpolates translation (rotation step
        defaults to 0 = one giant leap).
        done_cb(ok, points_rad_list, msg, fraction) fires on the ROS executor
        thread - keep it free of Qt widget access."""
        cur = self.current_joints()
        tf = self.current_tip_pose()
        if cur is None or tf is None:
            done_cb(False, None, 'no joint_states/tf yet', 0.0)
            return
        t, q0 = tf.translation, tf.rotation
        cur_q = [q0.w, q0.x, q0.y, q0.z]                 # transforms3d order

        def mkpose(px, py, pz, qw, qx, qy, qz):
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(px), float(py), float(pz)
            p.orientation.w, p.orientation.x = float(qw), float(qx)
            p.orientation.y, p.orientation.z = float(qy), float(qz)
            return p

        waypoints = []
        if axis in ('x', 'y', 'z'):
            d = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}[axis]
            if frame == 'tool':                          # tool axis, in world coords
                d = transforms3d.quaternions.rotate_vector(list(d), cur_q)
            waypoints.append(mkpose(
                t.x + sign * max_dist_m * d[0],
                t.y + sign * max_dist_m * d[1],
                t.z + sign * max_dist_m * d[2],
                q0.w, q0.x, q0.y, q0.z))
        else:
            ax = {'rx': [1, 0, 0], 'ry': [0, 1, 0], 'rz': [0, 0, 1]}[axis]
            k = 1
            while k * step_rad <= max_rot_rad + 1e-9:
                dq = transforms3d.quaternions.axangle2quat(ax, sign * k * step_rad)
                if frame == 'tool':
                    nw, nx, ny, nz = transforms3d.quaternions.qmult(cur_q, dq)
                else:
                    nw, nx, ny, nz = transforms3d.quaternions.qmult(dq, cur_q)
                waypoints.append(mkpose(t.x, t.y, t.z, nw, nx, ny, nz))
                k += 1

        self._call_cartesian(waypoints, step_m, cur, done_cb)

    # ---- v2.9: sheet-metal bend = orbit around a remote pivot (die/bend line) --
    def plan_cartesian_pivot(self, offset_xyz_m, angle_rad, step_m, step_rad,
                             done_cb, pivot_world=None):
        """Orbit link6 around a REMOTE pivot P by `angle_rad` about the
        World-Y axis through P - for robot-assisted press-brake bending.
        P = die / bend line. pivot_world given -> P is that ABSOLUTE world
        position (a calibrated die-centre global point), independent of the
        current pose. Otherwise P is snapshotted at motion start from the
        CURRENT tool pose plus a FIXED offset given in the TOOL frame:
            P = tip + R(q) . offset          (offset = link6->die vector, m)
        Every waypoint the flange ORBITS P instead of spinning in place:
            pos'  = P + Rdq . (tip - P)       (Rdq = rotate by phi about World-Y)
            quat' = Rdq . q                   (world pre-multiply, like frame='world')
        so the offset point stays pinned at P and the gripper swings the
        gripped sheet up around the bend line. Rotation is waypointed every
        step_rad ourselves (the service only interpolates translation);
        _call_cartesian then subdivides each orbit chord to step_m so the arc
        stays straight-segmented. done_cb(ok, pts_rad, msg, fraction) fires on
        the ROS executor thread, same contract as plan_cartesian_line."""
        cur = self.current_joints()
        tf = self.current_tip_pose()
        if cur is None or tf is None:
            done_cb(False, None, 'no joint_states/tf yet', 0.0)
            return
        total = abs(float(angle_rad))
        if total < 1e-6:
            done_cb(False, None, 'bend angle = 0', 0.0)
            return
        t, q0 = tf.translation, tf.rotation
        cur_q = [q0.w, q0.x, q0.y, q0.z]                 # transforms3d order
        tip = [t.x, t.y, t.z]
        if pivot_world is not None:
            P = [float(v) for v in pivot_world]          # calibrated die centre
        else:
            off_world = transforms3d.quaternions.rotate_vector(
                [float(v) for v in offset_xyz_m], cur_q)
            P = [tip[i] + off_world[i] for i in range(3)]  # pivot in world (fixed)
        rel0 = [tip[i] - P[i] for i in range(3)]         # flange arm from P

        def mkpose(px, py, pz, qw, qx, qy, qz):
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(px), float(py), float(pz)
            p.orientation.w, p.orientation.x = float(qw), float(qx)
            p.orientation.y, p.orientation.z = float(qy), float(qz)
            return p

        sign = 1.0 if angle_rad >= 0 else -1.0
        n = max(1, math.ceil(total / step_rad - 1e-9))
        dstep = total / n                                # land EXACTLY on target
        ay = [0.0, 1.0, 0.0]                             # World-Y rotation axis
        waypoints = []
        for k in range(1, n + 1):
            dq = transforms3d.quaternions.axangle2quat(ay, sign * k * dstep)
            rel = transforms3d.quaternions.rotate_vector(rel0, dq)
            nw, nx, ny, nz = transforms3d.quaternions.qmult(dq, cur_q)
            waypoints.append(mkpose(P[0] + rel[0], P[1] + rel[1], P[2] + rel[2],
                                    nw, nx, ny, nz))
        self._call_cartesian(waypoints, step_m, cur, done_cb)

    def plan_cartesian_to_pose(self, pos_xyz_m, euler_rpy_rad, step_m, done_cb):
        """v2.1 (program MOVEL): straight line from the CURRENT pose to an
        ABSOLUTE world pose (pos m, euler sxyz rad) via
        /compute_cartesian_path. done_cb(ok, pts_rad, msg, fraction) - the
        program executor refuses fraction < 1.0 (target not reachable in a
        straight line), unlike the jog which happily runs partial lines."""
        cur = self.current_joints()
        if cur is None:
            done_cb(False, None, 'no joint_states yet', 0.0)
            return
        p = Pose()
        p.position.x, p.position.y, p.position.z = [float(v) for v in pos_xyz_m]
        qw, qx, qy, qz = transforms3d.euler.euler2quat(
            float(euler_rpy_rad[0]), float(euler_rpy_rad[1]),
            float(euler_rpy_rad[2]), 'sxyz')
        p.orientation.w, p.orientation.x = qw, qx
        p.orientation.y, p.orientation.z = qy, qz
        self._call_cartesian([p], step_m, cur, done_cb)

    def _call_cartesian(self, waypoints, step_m, cur, done_cb):
        """Shared tail of plan_cartesian_line / plan_cartesian_to_pose."""
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.group_name = GROUP_NAME
        req.link_name = TIP_LINK
        req.waypoints = waypoints
        req.max_step = float(step_m)
        # v2.4: MUST stay 0.0. The service-side guard is RELATIVE (step >
        # 1.5x the path-wide mean joint distance): long rotation paths mix
        # tiny pick_ik-jitter steps into the mean, so every 10-deg+ rotation
        # jog false-tripped at the first step (fraction ~0.01 -> "no path").
        # Wrist flips are caught by the ABSOLUTE per-joint check in
        # _on_cart_path_result instead.
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        rs = RobotState()
        rs.joint_state.name = list(JOINT_NAMES)
        rs.joint_state.position = list(cur)
        req.start_state = rs

        if not self._cart_client.wait_for_service(timeout_sec=1.0):
            done_cb(False, None, 'compute_cartesian_path service not available', 0.0)
            return
        fut = self._cart_client.call_async(req)
        fut.add_done_callback(lambda f: self._on_cart_path_result(f, done_cb))

    def _on_cart_path_result(self, fut, done_cb):
        try:
            res = fut.result()
        except Exception as e:              # noqa: BLE001
            done_cb(False, None, f'cartesian path call failed: {e}', 0.0)
            return
        if res.error_code.val != 1:
            done_cb(False, None, f'cartesian path failed (code {res.error_code.val})', 0.0)
            return
        jt = res.solution.joint_trajectory
        if len(jt.points) < 2:
            done_cb(False, None, 'workspace edge/obstacle - path too short', 0.0)
            return
        idx = {n: i for i, n in enumerate(jt.joint_names)}
        try:
            order = [idx[n] for n in JOINT_NAMES]
        except KeyError:
            done_cb(False, None, 'cartesian path missing arm joints', 0.0)
            return
        pts = [[float(p.positions[o]) for o in order] for p in jt.points]
        # v2.4 absolute wrist-flip guard (replaces jump_threshold, see
        # _call_cartesian): cut the path at the first single-joint jump, like
        # a reach limit shrinking `fraction`.
        n = len(pts)
        fraction = float(res.fraction)
        for i in range(1, n):
            if any(abs(a - b) > CART_JUMP_ABS_RAD
                   for a, b in zip(pts[i], pts[i - 1])):
                pts = pts[:i]
                fraction *= (i - 1) / (n - 1)
                break
        if len(pts) < 2:
            done_cb(False, None, 'joint jump (wrist flip) at path start', 0.0)
            return
        cut = '' if len(pts) == n else f' (flip-guard cut {len(pts)}/{n})'
        done_cb(True, pts, f'fraction {fraction:.0%}{cut}', fraction)

    def _start_or_reject(self):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
        return True

    def _on_goal_resp(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self._finish(False, 'goal rejected')
            return
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        code = fut.result().result.error_code.val
        self._finish(code == 1, 'ok' if code == 1 else f'move_group error {code}')

    def _finish(self, ok, msg):
        with self._lock:
            self._busy = False
        self.bridge.jog_done.emit(ok, msg)


# ═══════════════════════════════════════════════════════════════
# Single-page GUI: LEFT = PLC panel + register monitor (PLC.py),
# RIGHT = joint + Cartesian jog (Jog_controll.py)
# ═══════════════════════════════════════════════════════════════
class MainWindow(QMainWindow):
    def __init__(self, node: GuiNode):
        super().__init__()
        self.node = node
        self.plc: PlcServo | None = None
        self._follow = False
        self._tick_n = 0
        self._logging = False            # motion-analysis capture active
        self._log_rows = []              # page 2 (track): runtime samples
        self._path_rows = []             # page 1 (path): planned waypoints
        self._event_rows = []            # page 3 (events): PLC comms / sequencer events
        self._log_t0 = 0.0               # log start time (common timeline origin)
        self._ct_mode = False            # v1.3: CT positioning mode (vs Follow)
        self._ct_running = False         # v1.3: a CT block is executing on a worker thread
        self._prev_moving = False        # v1.3: previous-tick motion state (edge detect)
        self._prev_desired = None        # v1.3: previous-tick controller setpoint (Execute-edge detect)
        self._ct_fired_plan_seq = 0      # v1.3: plan version last auto-fired as a CT block
        self._ct_auto_boxes = []         # v1.7: checkboxes ct_auto_arm() ticked for this move
        self._prog_running = False       # v2.1: ProgramPanel owns this while executing
        self._ct_abort = threading.Event()   # set A: STOP/shutdown -> _ct_worker quits
        self._prev_estop = False         # set A: E-stop edge detect (status message)
        self.setWindowTitle("robot_mitsu jog + PLC  v2.1 (program page)  [robot_mitsu.launch.py]")

        node.bridge.joint_state.connect(self._on_joint_state)
        node.bridge.tip_pose.connect(self._on_tip_pose)
        node.bridge.jog_done.connect(self._on_jog_done)
        node.bridge.mg_ready.connect(self._on_mg_ready)
        node.bridge.ct_result.connect(self._on_ct_result)
        node.bridge.goal_marker.connect(self._on_goal_marker)
        node.bridge.cart_jog_done.connect(self._on_cart_jog_done)

        # single page: PROGRAM (v2.1 teach & run) | PLC + register monitor |
        # monitor + jog
        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(sx(4), sx(4), sx(4), sx(4))
        h.setSpacing(sx(4))
        # v2.9: global teach-point registry (Home/pick01/... reusable across
        # every program). Created BEFORE ProgramPanel, which reads self.points.
        self.points = GlobalPoints()
        # v3.3: D0-D15 program variables (counters). Like points, created
        # BEFORE ProgramPanel - the run engine reads self.vars. attach(self)
        # gives the registry the PLC handle it mirrors to (D1000+).
        self.vars = Variables()
        self.vars.attach(self)
        self.program = ProgramPanel(self)
        # 4-column proportion: program spans 2 columns, PLC 1, monitor+jog 1
        # (stretch ratio 2:1:1).
        h.addWidget(self.program, 2)
        lw = QWidget()
        left = QVBoxLayout(lw)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(sx(3))
        left.addWidget(self._build_plc_group())
        # v2.9: PLC register table and the global-points manager share the
        # left column behind a tab switch.
        self.reg_table = PlcRegisterTable()
        self.points_panel = PointsPanel(self, self.points)
        self.vars_panel = VarsPanel(self, self.vars)
        reg_tabs = QTabWidget()
        reg_tabs.addTab(self.reg_table, "PLC Register")
        reg_tabs.addTab(self.points_panel, "Points")
        reg_tabs.addTab(self.vars_panel, "Vars")
        left.addWidget(reg_tabs, 1)
        h.addWidget(lw, 1)
        rw = QWidget()
        right = QVBoxLayout(rw)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(sx(3))
        # v1.6: realtime monitor (tool-tip pose + servo actual degrees) on top
        self.monitor = MonitorPanel()
        right.addWidget(self.monitor)
        self.joint_jog = JointJogPanel()
        self.cart_jog = GoToPosePanel()
        self.bend_jog = BendPanel()          # v2.9: sheet-metal bend (pivot-Y)
        # v1.6: both jog panels live in ONE card behind a Joint/Cartesian
        # dropdown - only the selected page is visible/clickable, so the two
        # modes can never be driven at the same time. v2.9 adds a third page.
        self.jog_mode = JogModePanel(self.joint_jog, self.cart_jog, self.bend_jog)
        right.addWidget(self.jog_mode)
        # v2.2: digital I/O monitor fills the space below the jog card
        self.io_panel = IOMonitorPanel()
        right.addWidget(self.io_panel)
        right.addStretch()
        h.addWidget(rw, 1)
        # v2.7: lock the 3 columns to the 2:1:1 stretch ratio only.  With the
        # default Preferred policy every label/button text change alters a
        # column's sizeHint and Qt re-balances the widths, so the whole UI
        # jitters left-right while a program runs.  Ignored = the layout
        # divides the window purely by stretch factor, hints never move it.
        for col in (self.program, lw, rw):
            sp = col.sizePolicy()
            sp.setHorizontalPolicy(QSizePolicy.Ignored)
            col.setSizePolicy(sp)
        # v2.9: wrap in a scroll area so that on a screen too small for the
        # full layout (10.1" panel) the content scrolls instead of being
        # clipped - the auto UI scale keeps this from usually being needed,
        # but it's the safety net for very small / very dense screens.
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(central)
        self.setCentralWidget(scroll)

        # jog behaviour (joint -> PLC D126 jog + settle resync, cart -> MoveIt)
        self.jog_ctl = JogController(self, self.joint_jog, self.cart_jog,
                                     self.jog_mode.speed_spin, self.bend_jog)
        # force-release a held jog when the page flips - a hidden button
        # never gets its mouse-release, which would latch the D126 bit on
        self.jog_mode.mode_changed.connect(self.jog_ctl.release_held)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self._mg_led = QLabel("move_group: ?")
        self.status.addPermanentWidget(self._mg_led)

        # set C: data files - a save that failed or a file that could not be
        # loaded is reported, never swallowed. The startup warning waits for
        # the event loop (the window - and the touch layout's Messages box -
        # exist by then).
        self.points.save_failed.connect(self._on_points_save_failed)
        self.vars.save_failed.connect(self._on_vars_save_failed)
        warn = [w for w in (self.points.load_warning, self.vars.load_warning) if w]
        if warn:
            QTimer.singleShot(0, lambda: self._show_data_warnings(warn))

        # Size the window to the minimum both dimensions actually need - the
        # register table now reports a real minimumHeight (all rows, no
        # internal scrollbar), so adjustSize() alone gives the true minimum
        # with nothing cut off and nothing to scroll.
        self.adjustSize()
        # Ignored h-policy above makes adjustSize() report a near-zero width,
        # which would be the geometry a Restore from maximized falls back to -
        # give the un-maximized window a usable floor.
        self.resize(max(self.width(), 1280), self.height())

        # servo mirror pump (GUI thread owns all Modbus traffic)
        self._stream_timer = QTimer(self)
        self._stream_timer.setInterval(int(1000 / STREAM_HZ))
        self._stream_timer.timeout.connect(self._stream_tick)
        # set B: GUI-thread liveness for the PLC heartbeat. Its own timer
        # (not _stream_tick): a modal box opened from inside that slot keeps
        # the slot busy, and Qt would not re-fire it while the box is up.
        self._alive_timer = QTimer(self)
        self._alive_timer.setInterval(100)
        self._alive_timer.timeout.connect(self._ui_alive_tick)
        self._alive_timer.start()

    # ---- set C: data-file problems -----------------------------------------
    def _show_data_warnings(self, warn):
        self.status.showMessage("⚠ " + warn[0].splitlines()[0], 15000)
        QMessageBox.warning(self, "Data file problem", "\n\n".join(warn))

    def _on_points_save_failed(self, msg):
        # Teach / Update / Rename / Delete are operator clicks - a box is fine
        self.status.showMessage("⚠ " + msg.splitlines()[0], 15000)
        QMessageBox.warning(self, "Points not saved", msg)

    def _on_vars_save_failed(self, msg):
        # may fire from a SET_VAR step inside the sequencer tick: no modal
        # box there (it would hold the tick), message + event log instead
        self.log_event('var_save_fail', msg)
        self.status.showMessage("⚠ " + msg, 15000)

    # ---- PLC panel ---------------------------------------------------------
    def _build_plc_group(self):
        box = QGroupBox("PLC  (Modbus TCP)")
        g = QVBoxLayout(box)

        r1 = QHBoxLayout()
        self.conn_led = QLabel("●")
        self.conn_led.setStyleSheet(f"color:#cc3333;font-size:{fpx(16)}px;")
        r1.addWidget(self.conn_led)
        self.ip_edit = QLineEdit("192.168.3.250")
        self.ip_edit.setFixedWidth(sx(120))
        r1.addWidget(self.ip_edit)
        r1.addWidget(QLabel(":"))
        self.port_spin = QSpinBox()
        self.port_spin.setRange(1, 65535)
        self.port_spin.setValue(502)
        self.port_spin.setFixedWidth(sx(70))
        r1.addWidget(self.port_spin)
        r1.addWidget(QLabel("ID"))
        self.unit_spin = QSpinBox()
        self.unit_spin.setRange(0, 255)
        self.unit_spin.setValue(1)
        self.unit_spin.setFixedWidth(sx(48))
        r1.addWidget(self.unit_spin)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._on_connect)
        r1.addWidget(self.connect_btn)
        r1.addStretch()
        g.addLayout(r1)

        r2 = QHBoxLayout()
        # v2.0: ONE AUTO/MANUAL toggle replaces the old Follow / CT-Mode /
        # ▶ CT / Auto-run cluster.
        #   MANUAL (default) = jog only - joint jog + Cartesian step jog work,
        #                      an RViz Execute never reaches the robot.
        #   AUTO             = execute only - Plan+Execute in RViz runs on the
        #                      robot as a CT block, all jog is locked out.
        # Internally it just drives the HIDDEN v1.3 CT-Mode/Auto-run
        # checkboxes below, so the whole proven CT machinery (arm gate,
        # plan capture, auto-run edge, one-shot Move-to-pose) is unchanged.
        r2.addWidget(QLabel("Mode:"))
        self.auto_btn = QPushButton("MANUAL (jog)")
        self.auto_btn.setCheckable(True)
        self.auto_btn.setEnabled(False)
        self.auto_btn.setToolTip(
            "MANUAL: jog only (joint / cartesian step) - RViz Execute never reaches the robot\n"
            "AUTO: execute allowed (RViz Plan+Execute runs as a CT block) - jog locked out")
        self.auto_btn.toggled.connect(self._on_auto_toggled)
        # fixed width sized to the longer label ("AUTO (execute)") so
        # toggling MANUAL<->AUTO doesn't resize the button and shift the
        # whole PLC column layout.
        bold_font = QFont(self.auto_btn.font())
        bold_font.setBold(True)
        fm = QFontMetrics(bold_font)
        self.auto_btn.setFixedWidth(
            max(fm.horizontalAdvance("MANUAL (jog)"),
                fm.horizontalAdvance("AUTO (execute)")) + 30)
        r2.addWidget(self.auto_btn)
        r2.addStretch()
        g.addLayout(r2)

        # hidden legacy controls: never added to the layout, driven by the
        # AUTO/MANUAL button (and by the Cartesian jog's behind-the-scenes
        # one-shot auto-arm in gui/Jog_controll.py + ct_auto_arm below).
        self.ct_check = QCheckBox("CT-Mode")
        self.ct_check.toggled.connect(self._on_ct_toggled)
        self.ct_check.hide()
        self.auto_ct_check = QCheckBox("Auto-run")
        self.auto_ct_check.hide()
        self.ct_run_btn = QPushButton("▶ CT")
        self.ct_run_btn.clicked.connect(self._on_ct_run_clicked)
        self.ct_run_btn.hide()

        r2b = QHBoxLayout()
        self.stop_btn = QPushButton("■ Stop")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self._on_stop)
        r2b.addWidget(self.stop_btn)
        self.reset_btn = QPushButton("Reset")
        self.reset_btn.setEnabled(False)
        self.reset_btn.clicked.connect(lambda: self.plc and self.plc.reset_alarm())
        r2b.addWidget(self.reset_btn)
        # motion-analysis log: MoveIt plan (pos/vel/acc) + cmd sent + actual read
        self.log_btn = QPushButton("●Log")
        self.log_btn.setEnabled(False)
        self.log_btn.clicked.connect(self._toggle_log)
        r2b.addWidget(self.log_btn)
        r2b.addStretch()
        g.addLayout(r2b)

        # v2.0: per-joint direction inversion vs URDF is now a backend config
        # only (PLC.DEFAULT_INVERT, applied at connect) - no UI row.

        # CT 100% reference speed (SERVO_MAX_DPS). PC-side pacing constant
        # for ct_seg_times - NOT a PLC register; the CT engine already gets
        # raw per-segment speeds, so this just scales what MOVEL/cart-jog ask
        # for. The servo's real ceiling stays the Simple Motion [Pr.8] limit.
        r3 = QHBoxLayout()
        r3.addWidget(QLabel("CT max spd:"))
        self.ctmax_spin = QDoubleSpinBox()
        self.ctmax_spin.setRange(1.0, 100.0)
        self.ctmax_spin.setDecimals(2)
        self.ctmax_spin.setSingleStep(1.0)
        self.ctmax_spin.setValue(SERVO_MAX_DPS)
        self.ctmax_spin.setSuffix(" °/s")
        self.ctmax_spin.setFixedWidth(sx(110))
        self.ctmax_spin.setToolTip(
            "Reference speed at Speed% = 100 for MOVEL (CT path), and the\n"
            "per-joint ceiling of the Cartesian jog (the jog is set in TCP mm/s\n"
            "but no joint may exceed this - auto-slowed near singularities).\n"
            f"Original ladder value = {SERVO_MAX_DPS:.2f} °/s (2,000,000 CU).\n"
            "PC-side value only - the real ceiling is the [Pr.8] speed limit in\n"
            "the Simple Motion module: exceed it and the module clamps/errors,\n"
            "check GX Works3 before pushing past the original.\n"
            "No effect on joint jog / point_move (those scale in the ladder via D112).\n"
            "Takes effect only when Set is pressed.")
        # value applies ONLY on the Set button - not while typing/spinning
        # (keyboardTracking off so even valueChanged can't fire per digit).
        self.ctmax_spin.setKeyboardTracking(False)
        r3.addWidget(self.ctmax_spin)
        self.ctmax_btn = QPushButton("Set")
        self.ctmax_btn.setFixedWidth(sx(50))
        self.ctmax_btn.clicked.connect(self._on_ctmax_set)
        r3.addWidget(self.ctmax_btn)
        self.ctmax_lbl = QLabel(f"active: {SERVO_MAX_DPS:.2f}")
        r3.addWidget(self.ctmax_lbl)
        r3.addStretch()
        g.addLayout(r3)

        r4 = QHBoxLayout()
        self.servo_lbl = QLabel("servo: --")
        r4.addWidget(self.servo_lbl)
        self.alarm_lbl = QLabel("alarm: --")
        r4.addWidget(self.alarm_lbl)
        self.src_lbl = QLabel("setpoint source: --")
        r4.addWidget(self.src_lbl)
        r4.addStretch()
        g.addLayout(r4)
        return box

    def _on_ctmax_set(self):
        v = self.ctmax_spin.value()
        set_servo_max_dps(v)
        self.ctmax_lbl.setText(f"active: {v:.2f}")
        self.status.showMessage(
            f"CT max speed = {v:.2f} °/s - applies to MOVEL/cart-jog started from now on", 5000)

    # ---- v2.0 AUTO/MANUAL --------------------------------------------------
    def _on_auto_toggled(self, auto):
        """MANUAL = jog only, AUTO = execute only. Just drives the hidden
        CT-Mode + Auto-run checkboxes - all the proven CT machinery
        (_on_ct_toggled arm/gate, plan capture, auto-run edge detection)
        runs unchanged behind the scenes. Jog lockout in AUTO comes from the
        existing guards in Jog_controll (they block while _ct_mode is on)."""
        self.ct_check.setChecked(auto)
        self.auto_ct_check.setChecked(auto)
        if auto and not self._ct_mode:      # arming refused (gate/PLC state)
            self.auto_btn.blockSignals(True)
            self.auto_btn.setChecked(False)
            self.auto_btn.blockSignals(False)
            self.auto_ct_check.setChecked(False)
            auto = False
        self._style_auto_btn(auto)

    def _style_auto_btn(self, auto):
        if auto:
            self.auto_btn.setText("AUTO (execute)")
            self.auto_btn.setStyleSheet(
                "font-weight:bold;color:white;background:#cc8800;padding:2px 10px;")
        else:
            self.auto_btn.setText("MANUAL (jog)")
            self.auto_btn.setStyleSheet(
                "font-weight:bold;color:white;background:#227722;padding:2px 10px;")

    # ---- PLC actions --------------------------------------------------------
    def _on_connect(self):
        if self.plc is not None and self.plc.connected:
            # set A: never drop the link with something still moving / a
            # jog bit latched - stop + abort the workers first
            self._safe_stop()
            self._stream_timer.stop()
            self.plc.disconnect()
            self.plc = None
            self._apply_conn_ui(False, "disconnected")
            return
        # v2.0: real PLC only (the SIM loopback selector is gone); per-joint
        # direction inversion comes from the backend config PLC.DEFAULT_INVERT
        plc = PlcServo(self.ip_edit.text().strip(), self.port_spin.value(),
                       self.unit_spin.value(), False, list(DEFAULT_INVERT))
        if not plc.connect():
            self._apply_conn_ui(False, f"connect failed: {plc.last_error}")
            return
        self.plc = plc
        plc.event_log = self.log_event   # CT comms events -> motion-analysis page 3
        self._stream_timer.start()
        self._apply_conn_ui(True, f"connected ({plc.backend})")
        # v3.3: the PLC's D1000+ words are whatever they were before this
        # connection (stale, or zero after a power cycle) while the GUI holds
        # the persisted truth - push the variables so the mirror matches.
        self.vars.mirror_all()
        # v1.5: the mux now feeds /joint_states from PLC actuals. If the OLD
        # demo.launch.py is running, its joint_state_broadcaster also
        # publishes /joint_states and the two publishers fight (RViz robot
        # flickers between mock and real pose) - detect and warn.
        if self.node.count_publishers('joint_states') > 1:
            QMessageBox.warning(
                self, "/joint_states conflict",
                "Another /joint_states publisher is active - you are probably\n"
                "running the old demo.launch.py. Use:\n\n"
                "    ros2 launch robot_mitsu_moveit_config robot_mitsu.launch.py\n\n"
                "(its joint_state_broadcaster is moved off /joint_states so the\n"
                "GUI can publish the real robot's position there).")
        # auto-sync once right after connecting, so Follow's sync guard
        # passes immediately instead of failing on the first attempt
        QTimer.singleShot(300, self._sync_sim_to_servo)

    def _apply_conn_ui(self, connected, msg):
        # v1.5: flip the /joint_states mux - PLC actuals while connected,
        # mock-broadcaster passthrough otherwise.
        self.node.set_mux_real(connected)
        self.conn_led.setStyleSheet(
            f"color:{'#22aa44' if connected else '#cc3333'};font-size:{fpx(16)}px;")
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        for w in (self.auto_btn, self.stop_btn, self.reset_btn, self.log_btn,
                 self.ct_check, self.ct_run_btn, self.auto_ct_check):
            w.setEnabled(connected)
        if not connected:
            # back to MANUAL + release the (hidden) CT machinery
            self.auto_btn.blockSignals(True)
            self.auto_btn.setChecked(False)
            self.auto_btn.blockSignals(False)
            self._style_auto_btn(False)
            self.ct_check.setChecked(False)
            self.auto_ct_check.setChecked(False)
            self._ct_mode = False
            self._ct_running = False
            if self._logging:
                self._toggle_log()          # flush any open log on disconnect
            self.joint_jog.clear_servo()
            self.monitor.clear_joints()
            self.servo_lbl.setText("servo: --")
            self.servo_lbl.setStyleSheet("")
            self._prev_estop = False
            self.alarm_lbl.setText("alarm: --")
            self.reg_table.clear_values()
            self.io_panel.refresh(None)
        for w in (self.ip_edit, self.port_spin, self.unit_spin):
            w.setEnabled(not connected)
        self.status.showMessage(msg, 5000)

    def _sync_sim_to_servo(self):
        """Move the MOCK CONTROLLER's internal state (via MoveIt) to the
        servo's current actual position. v1.5: the displayed state already
        follows the servo (mux), but the mock JTC keeps its own internal
        joint state - left unsynced it drifts from the real robot after
        direct-to-PLC jogs, its controller_state setpoints go stale (Follow's
        sync guard compares those against the servo), and the first captured
        plan after a jog would start from the wrong pose. Planning start =
        current /joint_states = servo, goal = servo, so this is a zero-length
        move: nothing visible happens, the JTC just snaps its setpoint."""
        if self.plc is None or not self.plc.connected:
            return
        st = self.plc.read_status()
        if st is None:
            self.status.showMessage("Sync failed: cannot read PLC status", 5000)
            return
        target_rad = [d * DEG2RAD for d in st['actual_model_deg']]
        self.node.move_to_joints(target_rad, velocity_scale=0.3)
        self.status.showMessage("Syncing sim to servo position...", 3000)

    def _on_ct_toggled(self, on):
        """v1.3: enter/leave CT positioning mode. Mutually exclusive with
        Follow. In CT mode _stream_tick watches for an Execute (motion edge)
        and replays the planned trajectory as a CT block."""
        if on and self._follow:
            self.ct_check.blockSignals(True)
            self.ct_check.setChecked(False)
            self.ct_check.blockSignals(False)
            QMessageBox.warning(self, "Cannot enable CT mode",
                                "Turn off 'Enable Follow' first.")
            return
        self._ct_mode = on
        self._prev_moving = False
        # arm the auto-run gate at the current plan version so a plan captured
        # BEFORE entering CT mode can't auto-fire immediately - only a fresh
        # Plan+Execute after this point will.
        self._ct_fired_plan_seq = self.node.plan_version()
        if on and self.plc is not None and self.plc.connected:
            if not self.plc.arm_position():     # Manual + servo, Follow OFF
                # set A: refused (alarm / E-stop) - do not enter CT mode;
                # _on_auto_toggled / ct_auto_arm see _ct_mode False and roll back
                self._ct_mode = False
                self.ct_check.blockSignals(True)
                self.ct_check.setChecked(False)
                self.ct_check.blockSignals(False)
                self.status.showMessage(
                    f"AUTO / CT mode refused: {self.plc.last_error}", 8000)
                return
            ok, missing = self.plc.ct_arm_ready()
            if ok:
                self.status.showMessage("CT position mode ARMED - press Plan+Execute in RViz", 5000)
            else:
                self.status.showMessage(
                    "CT position mode armed, but PLC not yet ready: missing "
                    + ", ".join(missing) + " - check before pressing Run", 8000)
        elif not on and self.plc is not None and self.plc.connected:
            if self._ct_running:
                self.plc.ct_stop()
                self._ct_running = False
            self.plc.ct_owner(False)

    def _on_stop(self):
        ok = self._safe_stop()
        self.status.showMessage(
            "STOP sent" if ok or ok is None else
            "STOP WRITE FAILED - check the PLC link / use the E-stop", 5000)

    def _safe_stop(self, ui=True):
        """set A: the ONE stop path - STOP button, window close, Disconnect,
        the excepthooks and the end of main() all come here.
          1. tell everything that could start motion behind the stop to
             quit: program sequencer + MOVEL worker (program._abort), the
             Cartesian-jog worker and held jog buttons (jog_ctl.abort_all),
             the CT-block worker (_ct_abort);
          2. PlcServo.safe_stop(): STOP pulse (D124.2) + clear D126.
        Non-blocking beyond the two Modbus writes (bounded by
        MODBUS_TIMEOUT_S each). `ui=False` = called off the Qt thread or
        after the event loop ended: flags + Modbus only, no widget access.
        Returns safe_stop()'s result, or None when no PLC is connected."""
        self._ct_abort.set()
        jog_ctl = getattr(self, 'jog_ctl', None)
        if jog_ctl is not None:
            jog_ctl.abort_all()
        program = getattr(self, 'program', None)
        if program is not None:
            program._abort.set()
        plc = self.plc
        ok = None
        if plc is not None and plc.connected:
            ok = plc.safe_stop()
        if ui and program is not None and program._running:
            program._finish("stopped")
        return ok

    def closeEvent(self, ev):
        """set A: closing the window (✕ / Ctrl+Q in the touch layout) must
        never leave the robot moving or a jog bit latched."""
        self._safe_stop()
        super().closeEvent(ev)

    # ---- v1.7: one-shot CT auto arm/disarm for Cartesian jog -----------------
    def ct_auto_arm(self):
        """Called by the Cartesian jog right before planning: tick CT-Mode +
        Auto-run for THIS move only, remembering which boxes were ticked HERE
        so ct_auto_disarm() unticks exactly those once the move finishes or
        fails - the auto-armed state never stays latched. Boxes the user had
        already ticked manually are left alone (both arm and disarm).
        Returns True when CT mode ended up armed."""
        boxes = []
        if not self.ct_check.isChecked():
            self.ct_check.setChecked(True)       # runs _on_ct_toggled inline
            boxes.append(self.ct_check)
        if not self.auto_ct_check.isChecked():
            self.auto_ct_check.setChecked(True)
            boxes.append(self.auto_ct_check)
        if not self._ct_mode:                    # arming refused - roll back
            for cb in boxes:
                cb.setChecked(False)
            return False
        if boxes:                                # [] = user armed it manually
            self._ct_auto_boxes = boxes
        return True

    def ct_auto_disarm(self):
        """Untick whatever ct_auto_arm() ticked (no-op if nothing was)."""
        for cb in self._ct_auto_boxes:
            cb.setChecked(False)
        self._ct_auto_boxes = []

    # ---- v1.3: CT positioning block ------------------------------------------
    def _plan_to_ct(self, plan):
        """Convert a captured plan [([6 rad], t_s)] into
        (start_deg6, waypoints_deg[], seg_times_s[]) for a CT block, downsampled
        to <= CT_MAX_POINTS points while preserving segment timing.
        set C: the cap is what ct_run_trajectory really accepts (one slot is
        the guard terminator) - it used to be one more, and the 'keep the
        endpoint' append could add another, so a plan of exactly 99 (or 196,
        ...) points raised in the worker instead of running."""
        pts = [([p * RAD2DEG for p in pos], t) for pos, t in plan]
        if len(pts) < 2:
            return None
        start = pts[0][0]
        rest = pts[1:]
        # evenly thinned, always ending on the true endpoint; the absolute
        # time stamps travel with the points, so segment timing is preserved
        rest = [rest[i] for i in ct_keep_indices(len(rest), CT_MAX_POINTS)]
        waypoints, seg_times, prev_t = [], [], pts[0][1]
        for pos, t in rest:
            waypoints.append(pos)
            seg_times.append(max(1e-3, t - prev_t))
            prev_t = t
        return start, waypoints, seg_times

    def _plan_refusal(self, plan, start, waypoints, st):
        """set C: "" when the captured MoveIt plan may be replayed on the
        servo, else the reason for the operator. Refused: a non-finite
        position / time stamp (NaN compares false with everything, so it
        would sail through every later check), time running backwards, a
        waypoint outside the joint limits (the same check PlcServo applies -
        done here first so nothing is half-loaded), and a plan whose first
        point is not where the servo is (`st` = a fresh read_status())."""
        prev_t = None
        for k, (pos, t) in enumerate(plan):
            if len(pos) != NUM_JOINTS or not math.isfinite(t) \
                    or not all(math.isfinite(v) for v in pos):
                return f"plan point {k + 1} holds a non-finite value (NaN/Inf)"
            if prev_t is not None and t < prev_t:
                return f"plan point {k + 1}: time_from_start runs backwards"
            prev_t = t
        for k, wp in enumerate(waypoints):
            _clean, why = check_target_deg(wp)
            if why:
                return f"waypoint {k + 1}/{len(waypoints)}: {why}"
        if st is None:
            return "cannot read the servo position to compare the plan start with"
        act = st['actual_model_deg']
        for j in range(NUM_JOINTS):
            if not abs(start[j] - act[j]) <= CT_PLAN_START_TOL_DEG:
                return (f"the plan starts at {JN[j]} = {start[j]:.2f} deg but "
                        f"the servo is at {act[j]:.2f} deg (more than "
                        f"{CT_PLAN_START_TOL_DEG} deg apart) - plan again "
                        "from the current position")
        return ""

    def _on_ct_run_clicked(self):
        if not self._ct_mode:
            QMessageBox.warning(self, "CT run",
                                "Tick 'CT position mode' first (arms servo + Manual).")
            return
        if self._ct_running:
            self.status.showMessage("CT block already running", 3000)
            return
        self._launch_ct_block()

    def _launch_ct_block(self):
        plan = self.node.latest_plan()
        if not plan:
            self.ct_auto_disarm()        # v1.7: don't leave an auto-armed CT on
            QMessageBox.warning(self, "CT run",
                                (self.node.plan_error + "\n" if self.node.plan_error
                                 else "No planned path captured.\n") +
                                "Press Plan in RViz first (publishes /display_planned_path).")
            return
        conv = self._plan_to_ct(plan)
        if conv is None:
            self.ct_auto_disarm()
            self.status.showMessage("CT: plan too short (<2 points)", 5000)
            return
        # Block (don't just warn) if the ladder's Ct_Cmd=2 arm/start gate
        # isn't satisfied: the PLC ACKs the handshake unconditionally even
        # when this gate blocks the actual axis start, so a bad gate looks
        # like a successful run that just never moves (see ct_arm_ready).
        st = self.plc.read_status() if self.plc is not None else None
        ok, missing = self.plc.ct_arm_ready(st) if self.plc is not None else (False, ["PLC not connected"])
        # set A: after an alarm / E-stop the ladder dropped Servo ON and only
        # an explicit request brings it back. This Run IS that request: the
        # worker's arm_position() re-sends the gate and ct_arm() re-checks
        # Ct_Start_OK, so "Servo ON" alone (no alarm / E-stop / stop latch -
        # those add their own entries) must not dead-end here.
        if not ok and missing != ["Servo ON"]:
            self.ct_auto_disarm()
            QMessageBox.warning(
                self, "CT run blocked",
                "PLC not ready to start a CT block - missing:\n  "
                + ", ".join(missing) +
                "\n\nThe handshake would still ACK (Ct_Ack is unconditional in "
                "the ladder), but the axes would never get the start pulse, "
                "so the robot would silently not move. Fix the condition(s) "
                "above (check e-stop / mode switch / servo-on) and retry.")
            return
        start, waypoints, seg_times = conv
        # set C: never replay a plan that is broken, leaves the joint limits
        # or does not start where the servo is
        why = self._plan_refusal(plan, start, waypoints, st)
        if why:
            self.ct_auto_disarm()
            self.log_event('plan_refused', why)
            QMessageBox.warning(self, "CT run refused",
                                "The planned path was NOT sent to the robot:\n" + why)
            return
        self._ct_abort.clear()
        self._ct_running = True
        self.status.showMessage(f"CT: sending {len(waypoints)} points to robot...", 4000)
        threading.Thread(target=self._ct_worker,
                         args=(start, waypoints, seg_times), daemon=True).start()

    def _ct_worker(self, start, waypoints, seg_times):
        """Runs on a worker thread (blocking Modbus handshakes) so the UI stays
        responsive. Modbus IO is lock-guarded, so concurrent status reads on the
        Qt thread are safe. Emits ct_result (via the Bridge signal, thread-safe
        into Qt) instead of touching widgets directly."""
        plc = self.plc
        try:
            if plc is None or not plc.connected:
                return
            abort = self._ct_abort
            # set A: don't race the stop latch of a STOP just sent, and never
            # arm behind an alarm / E-stop
            if not plc.wait_stopped(abort=abort) or not plc.arm_position():
                if abort.is_set():
                    self.node.bridge.ct_result.emit(True, "stopped before start (STOP)")
                else:
                    self.node.bridge.ct_result.emit(
                        False, f"CT block not started: {plc.last_error}")
                return
            final = plc.ct_run_trajectory(waypoints, seg_times, start, abort=abort)
            if final is None and abort.is_set():
                plc.ct_owner(False)
                self.node.bridge.ct_result.emit(True, "stopped before start (STOP)")
                return
            if final is None:
                # ct_arm() reported the gate refused the start (Ct_Start_OK
                # == 0) or the handshake itself failed - the axes never
                # moved even though nothing "errored". Re-check the gate to
                # report which condition is at fault right now.
                # set C: with the gate fine, the block was refused for the
                # reason PlcServo recorded - a waypoint failed the target
                # check, a point load failed or the ladder rejected it
                # (Last_Reject) - and was never started.
                why = plc.last_error
                ok, missing = plc.ct_arm_ready()
                # ct_run_trajectory took CT ownership before the first point
                # load: give it back (D124.6 off + slot-2 cleanse) like every
                # other exit, or the next classic point_move is never
                # triggered. After `why` is read - the cleanse can replace it.
                if plc.connected:
                    plc.ct_owner(False)
                if ok:
                    self.node.bridge.ct_result.emit(
                        False, "CT block NOT started: "
                        + (why or "PLC status changed before start"))
                else:
                    # the recorded reason too, when the gate list does not
                    # already say it (e.g. "no Ct_Ack (STOP sent)" behind a
                    # gate that now only shows the stop latch)
                    self.node.bridge.ct_result.emit(
                        False, "CT block REFUSED by PLC - missing: "
                        + ", ".join(missing)
                        + (f" ({why})" if why and not all(m in why for m in missing)
                           else ""))
                return
            timeout = sum(seg_times) + 5.0
            t0 = time.time()
            while time.time() - t0 < timeout:
                if plc is not self.plc or not plc.connected or not self._ct_mode:
                    break
                done = plc.ct_done()
                # set A: STOP pressed, or the ladder killed the block on an
                # alarm / E-stop (ct_done just refreshed those flags). STOP
                # is checked AFTER ct_done() and wins over it: safe_stop()
                # clears plc._ct_final, which makes ct_done() answer True.
                if abort.is_set() or (not done and (plc.estop or plc.alarm_code or plc.hb_trip
                                                    or plc.stopping)):
                    plc._ct_final = None
                    plc.ct_owner(False)
                    if abort.is_set():
                        self.node.bridge.ct_result.emit(True, "stopped (STOP)")
                    else:
                        self.node.bridge.ct_result.emit(
                            False, "CT block interrupted: " + plc.start_blocked())
                    return
                if done:
                    break
                time.sleep(0.05)
            plc.ct_owner(False)
            self.node.bridge.ct_result.emit(True, f"CT block done ({len(waypoints)} pts)")
        except  Exception as e:                # noqa: BLE001 - surface any PLC error
            plc.last_error = str(e)
            self.node.bridge.ct_result.emit(False, f"CT block error: {e}")
        finally:
            self._ct_running = False

    def _ct_autorun_check(self, desired, age):
        """v1.3 auto-run: in CT mode with 'Auto-run on Execute' ticked, fire the
        CT block automatically the moment a freshly-planned trajectory starts
        executing (Execute pressed in RViz) - so a single Plan+Execute moves the
        real robot, no second '▶ Run planned path' press.

        The Execute edge is detected from the controller setpoint POSITION
        changing between ticks (not velocity - the mock controller_state often
        omits velocities). One-shot per plan version, so a Plan-only preview
        (no Execute -> setpoints stay put) never lurches the robot and an
        in-progress block is never re-fired."""
        if not self.auto_ct_check.isChecked() or self._ct_running:
            return
        if self._prog_running:
            # v2.1: while a program runs, a stray RViz Plan+Execute must not
            # inject its plan as a CT block mid-program
            return
        seq = self.node.plan_version()
        if seq == self._ct_fired_plan_seq:      # already fired (or no new plan)
            return
        if not self.node.latest_plan():
            return
        # require the plan to actually be executing: fresh, moving setpoints
        if desired is None or age >= SOURCE_STALE_S or self._prev_desired is None:
            return
        moving = any(abs(d - p) > CT_AUTORUN_POS_EPS
                     for d, p in zip(desired, self._prev_desired))
        if not moving:
            return
        self._ct_fired_plan_seq = seq           # gate before launch (fire once)
        self.status.showMessage("CT auto-run: Execute detected → sending planned path", 4000)
        self._launch_ct_block()

    # ---- 50 Hz mirror pump ---------------------------------------------------
    def _ui_alive_tick(self):
        if self.plc is not None:
            self.plc.ui_alive()

    def _stream_tick(self):
        if self.plc is None or not self.plc.connected:
            return
        self._tick_n += 1

        # MoveIt setpoint (pos rad, vel rad/s, acc rad/s^2) - fetched every
        # tick for the CT auto-run edge detection and the logger. (v2.0: the
        # Follow streaming branch is gone with the Follow UI - CT only.)
        desired, vel, acc, age = self.node.latest_desired()
        if self._ct_mode:
            # v1.3: the CT block is fired either by the explicit "Run planned
            # path" button or automatically ("Auto-run on Execute"). Auto uses a
            # POSITION-delta edge, robust to the mock controller_state omitting
            # velocities (which made the old velocity-edge auto-trigger flaky).
            self._ct_autorun_check(desired, age)
            plan = self.node.latest_plan()
            npts = len(plan) if plan else 0
            auto = self.auto_ct_check.isChecked()
            if self._ct_running:
                self.src_lbl.setText("AUTO: running CT block on robot...")
            elif npts:
                self.src_lbl.setText(
                    f"AUTO - plan ready ({npts} pts)"
                    + (" - waiting for Execute" if auto else ""))
            else:
                self.src_lbl.setText("AUTO - no plan yet (press Plan in RViz)")

        # remember this tick's setpoint so the next tick can detect an Execute
        # (idle -> moving) edge for CT auto-run.
        self._prev_desired = desired

        # v1.5: PLC actuals drive /joint_states (mux) - read status at 25 Hz
        # for smooth TF/RViz.
        if self._tick_n % 2 == 0:
            st = self.plc.read_status()
            if st is None:
                return
            self.node.publish_real_joints(st['actual_model_deg'])
            self.joint_jog.update_servo(st['actual_model_deg'])
            self.monitor.update_joints(st['actual_model_deg'])
            # v2.5: announce a held joint jog parking on its stroke limit
            # (hardware stops the axis silently - see JogController.notify_limits)
            self.jog_ctl.notify_limits(st['actual_model_deg'])
            # set A: E-STOP / STOPPING (Status_Word bits 10/11) take over the
            # servo readout while active
            if st['estop']:
                self.servo_lbl.setText("servo: E-STOP")
                self.servo_lbl.setStyleSheet("color:#cc3333;font-weight:bold;")
            elif st['stopping']:
                self.servo_lbl.setText("servo: STOPPING")
                self.servo_lbl.setStyleSheet("color:#cc8800;font-weight:bold;")
            elif st['hb_trip']:
                self.servo_lbl.setText("servo: WATCHDOG")
                self.servo_lbl.setStyleSheet("color:#cc3333;font-weight:bold;")
            else:
                self.servo_lbl.setText(
                    f"servo: {'ON' if st['status'] & 0b10 else 'off'}")
                self.servo_lbl.setStyleSheet("")
            if st['estop'] != self._prev_estop:
                self._prev_estop = st['estop']
                self.status.showMessage(
                    "⚠ E-STOP ACTIVE - motion cancelled, servo off" if st['estop'] else
                    "E-stop released - servo stays OFF until the next jog / Run / "
                    "AUTO requests it", 10000)
            alarm = st['alarm']
            self.alarm_lbl.setText(f"alarm: {alarm if alarm else 'none'}")
            self.alarm_lbl.setStyleSheet(
                "color:#cc3333;font-weight:bold;" if alarm else "")
            # single-timeline log row: MoveIt plan (pos/vel/acc) + commanded
            # (sent to PLC) + actual (read back), all sampled at this instant.
            if self._logging:
                self._log_sample(desired, vel, acc, age, st)

        if self._tick_n % 10 == 0:     # 5 Hz register-map + digital I/O refresh
            self.reg_table.refresh(self.plc)
            self.io_panel.refresh(self.plc)

    # ---- motion-analysis logging ----------------------------------------------
    # Three pages per session (v2.4 format):
    #   <name>_path.csv   - page 1: the PLANNED joint path of every program
    #                       step (one row per waypoint, timestamped with the
    #                       planned cumulative segment time), written by
    #                       log_path_points() from the program executor.
    #   <name>_track.csv  - page 2: runtime samples - the target most
    #                       recently commanded to the servo vs the position
    #                       read back, at the status-read cadence, plus the
    #                       PLC status/alarm words of the same read.
    #   <name>_events.csv - page 3: discrete PLC-comms / sequencer events
    #                       (ct_point ACK latency, arm/start gate verdicts,
    #                       stream results, step dispatch, MOVEL retries) on
    #                       the same t_s timeline. Added after the 20260710
    #                       _165431 analysis: the track page proved the PLC
    #                       ignores a whole first CT stream on ~12% of L
    #                       moves (~5 s freeze, retry always recovers) but
    #                       cannot show WHY - this page records what the PLC
    #                       said at each comms step so a stalled block is
    #                       attributable (write failed / no ACK / gate bit /
    #                       start_ok refused / everything-acked-still-froze).
    _PATH_HDR = (["step", "t_s"]
                 + [f"j{n}_path_deg" for n in range(1, NUM_JOINTS + 1)])
    _TRACK_HDR = (["step", "t_s"]
                  + [f"j{n}_target_deg" for n in range(1, NUM_JOINTS + 1)]
                  + [f"j{n}_actual_deg" for n in range(1, NUM_JOINTS + 1)]
                  + ["status_word", "alarm_word"])
    _EVENT_HDR = ["step", "t_s", "event", "detail"]

    def log_path_points(self, step, pts_deg, seg_times=None):
        """Page 1: the program executor hands over one step's planned joint
        waypoints (deg, model frame) the moment the block is dispatched.
        `seg_times[k]` = planned duration INTO waypoint k; timestamps are
        log-relative dispatch time + the cumulative plan time, so the plan
        overlays the _track page on one timeline. Called from the MOVEL
        worker thread - list.append is atomic, no lock needed."""
        if not self._logging:
            return
        t = time.time() - self._log_t0
        for k, p in enumerate(pts_deg):
            t += float(seg_times[k]) if seg_times and k < len(seg_times) else 0.0
            self._path_rows.append([step, round(t, 4)]
                                   + [round(float(v), 4) for v in p])

    def _log_sample(self, desired, vel, acc, age, st):
        """Page 2 (track): one runtime sample - the target most recently
        commanded to the servo (point_move/CT waypoint, whichever the
        program/jog last sent) vs the servo readback. Called at the
        status-read cadence (v1.5: 25 Hz idle/CT, 10 Hz during Follow) so
        every row's actual reading is fresh. `step` names the ProgramPanel
        waypoint in flight (e.g. "3:P003"), blank when nothing is running.
        (desired/vel/acc of the mock JTC are no longer logged - they were
        NaN/zero in practice; signature kept so the caller is untouched.)"""
        t = time.time() - self._log_t0
        cmd = self.plc.last_target_deg() or [float('nan')] * NUM_JOINTS
        act = st['actual_model_deg']
        step = self.program.current_step_label() if self._prog_running else ""
        self._log_rows.append([step, round(t, 4)]
                              + [round(cmd[i], 4) for i in range(NUM_JOINTS)]
                              + [round(act[i], 4) for i in range(NUM_JOINTS)]
                              + [st['status'], st['alarm']])

    def log_event(self, event, detail=""):
        """Page 3 (events): one discrete comms/sequencer event. Called from
        PlcServo (via its event_log hook, worker threads) and from the
        ProgramPanel sequencer - list.append is atomic, no lock needed,
        same convention as log_path_points()."""
        if not self._logging:
            return
        t = time.time() - self._log_t0
        step = self.program.current_step_label() if self._prog_running else ""
        self._event_rows.append([step, round(t, 4), event, detail])

    def _toggle_log(self):
        if not self._logging:
            self._log_rows = []
            self._path_rows = []
            self._event_rows = []
            self._log_t0 = time.time()
            self._logging = True
            self.log_btn.setText("■Log")
            self.log_btn.setStyleSheet("color:#cc3333;font-weight:bold;")
            self.status.showMessage("Logging motion... (Execute a move in RViz)", 4000)
            return
        # stop + flush both pages to CSV
        self._logging = False
        self.log_btn.setText("●Log")
        self.log_btn.setStyleSheet("")
        if not self._log_rows and not self._path_rows and not self._event_rows:
            self.status.showMessage("Log stopped - no rows captured", 5000)
            return
        d = os.path.join(os.getcwd(), "motion_logs")
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, datetime.now().strftime("motion_%Y%m%d_%H%M%S"))
        try:
            for suffix, hdr, rows in (("_path.csv", self._PATH_HDR, self._path_rows),
                                      ("_track.csv", self._TRACK_HDR, self._log_rows),
                                      ("_events.csv", self._EVENT_HDR, self._event_rows)):
                with open(base + suffix, "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(hdr)
                    w.writerows(rows)
            self.status.showMessage(
                f"Saved {len(self._path_rows)} path + "
                f"{len(self._log_rows)} track + "
                f"{len(self._event_rows)} event rows -> {base}_*.csv", 10000)
        except OSError as e:
            self.status.showMessage(f"Log save failed: {e}", 8000)

    # ---- feedback slots --------------------------------------------------------
    def _on_ct_result(self, ok, msg):
        self.status.showMessage(("CT OK: " if ok else "CT FAILED: ") + msg,
                                8000 if ok else 12000)
        # v1.7: a Cartesian-jog auto-armed CT mode is one-shot - untick it
        # again the moment its block finishes (or fails), never leave it on.
        self.ct_auto_disarm()
        if not ok:
            QMessageBox.warning(self, "CT block did not run", msg)

    def _on_cart_jog_done(self, ok, msg):
        """v1.8: a held Cartesian jog session ended (released / line end /
        error). Resync the mock JTC's internal state to wherever the servo
        stopped, exactly like the joint-jog settle does, so the next plan
        starts from the right pose."""
        self.status.showMessage(("Cart jog: " if ok else "Cart jog FAILED: ") + msg,
                                4000 if ok else 8000)
        QTimer.singleShot(400, self._sync_sim_to_servo)

    def _on_joint_state(self, pos):
        self.joint_jog.update_sim(pos, JOINT_NAMES)

    def _on_tip_pose(self, pose):
        self.cart_jog.update_pose(pose)
        self.monitor.update_pose(pose)
        self.bend_jog.update_pose(pose)      # v2.9: live pivot/radius readout

    def _on_goal_marker(self, pose):
        self.cart_jog.update_goal_marker(pose)

    def _on_jog_done(self, ok, msg):
        self.status.showMessage(("OK: " if ok else "FAILED: ") + msg, 4000)
        if not self._ct_auto_boxes:
            return
        if not ok:
            # IK/plan failed - no plan, no CT block coming: disarm right away
            self.ct_auto_disarm()
            return
        # v1.7 fallback ("press ▶ CT for the user"): the mock finished
        # executing but the Auto-run position-delta edge never fired (can
        # happen on a very short trajectory) - fire the captured plan as a
        # CT block now. Normally Auto-run already fired during execution and
        # plan_version()==_ct_fired_plan_seq makes this a no-op.
        if (not self._ct_running
                and self.node.latest_plan()
                and self.node.plan_version() != self._ct_fired_plan_seq):
            self._ct_fired_plan_seq = self.node.plan_version()
            self.status.showMessage("CT auto: firing planned path (fallback)", 4000)
            self._launch_ct_block()

    def _on_mg_ready(self, ready):
        self._mg_led.setText("move_group: " + ("connected" if ready else "NOT connected"))
        self._mg_led.setStyleSheet(
            f"color:{'green' if ready else 'red'};font-weight:bold;")


# The UI was laid out on a ~1920x1080 desktop; auto-shrink it to whatever
# screen is actually attached (e.g. a 1280x800 10.1" panel).
UI_REF_W, UI_REF_H = 1920.0, 1080.0


def _apply_ui_scale(app):
    """Pick one global UI scale from the real screen size (or ROBOT_UI_SCALE
    override) and push it into PLC.UI_SCALE + the app font BEFORE any widget
    is built, so every sx()/fpx() and default-font widget comes out sized for
    this screen. Returns nothing; MainWindow reads the scale during __init__."""
    scr = app.primaryScreen()
    override = os.environ.get('ROBOT_UI_SCALE', '').strip()
    if override:
        try:
            scale = float(override)
        except ValueError:
            scale = 1.0
    elif scr is not None:
        g = scr.availableGeometry()
        scale = min(g.width() / UI_REF_W, g.height() / UI_REF_H)
    else:
        scale = 1.0
    eff = set_ui_scale(scale)
    f = app.font()
    pt = f.pointSizeF() if f.pointSizeF() > 0 else 10.0
    f.setPointSizeF(max(6.5, pt * eff))
    app.setFont(f)


def install_safe_excepthook(win, app):
    """set A: any uncaught exception -> log the traceback, then put the
    robot in a safe state (MainWindow._safe_stop: abort workers + STOP +
    clear jog bits). Shared by gui_main.py and gui_main_v1.py.

    The app is KEPT ALIVE afterwards (deliberate): without a hook PyQt5
    aborts the process on an exception in a slot - no stop is sent, a
    latched D126 jog bit or a flowing CT block keeps the arm moving, and
    the operator loses the STOP / Reset buttons and the status readout
    exactly when they are needed (the PLC heartbeat watchdog that would
    catch a dead PC is a later change set). With motion stopped and the
    workers aborted, staying up is the safer side; a broken handler then
    simply stops again each time it fires. Ctrl+C still quits (cleanly,
    through main()'s own safe stop + disconnect).
    Worker threads get the same treatment via threading.excepthook, minus
    any widget access."""
    def _stop(ui):
        try:
            ok = win._safe_stop(ui=ui)
            print(f"[safe-stop] after uncaught exception: "
                  f"{'no PLC connected' if ok is None else 'OK' if ok else 'WRITE FAILED'}",
                  file=sys.stderr)
        except Exception:                  # noqa: BLE001 - the hook must never raise
            traceback.print_exc()

    def hook(etype, value, tb):
        traceback.print_exception(etype, value, tb)
        on_qt = threading.current_thread() is threading.main_thread()
        _stop(ui=on_qt)
        if issubclass(etype, KeyboardInterrupt):
            app.quit()
            return
        if on_qt:
            try:
                win.status.showMessage(
                    f"INTERNAL ERROR - robot stopped: {etype.__name__}: {value}", 15000)
            except Exception:              # noqa: BLE001
                pass

    sys.excepthook = hook
    threading.excepthook = lambda a: hook(a.exc_type, a.exc_value, a.exc_traceback)


def install_signal_quit(app):
    """set A: SIGHUP (terminal closed) / SIGTERM end the Qt loop through
    app.quit() instead of killing the process, so main()'s safe stop after
    app.exec_() still runs. Call AFTER rclpy.init() (it installs its own
    SIGTERM handler, which this replaces - main() shuts rclpy down itself).
    SIGINT is left alone (KeyboardInterrupt -> excepthook -> quit).
    Python only runs a signal handler when the interpreter gets control, so
    a no-op timer keeps that happening while the stream timer is off."""
    for name in ('SIGHUP', 'SIGTERM'):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            signal.signal(sig, lambda *_: app.quit())
        except (ValueError, OSError):      # not the main thread / unsupported
            pass
    app._sig_wake = QTimer()
    app._sig_wake.timeout.connect(lambda: None)
    app._sig_wake.start(200)


def main():
    rclpy.init()
    node = GuiNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    # High-DPI hygiene must precede QApplication construction.
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    _apply_ui_scale(app)                  # sets PLC.UI_SCALE + app font
    win = MainWindow(node)
    install_safe_excepthook(win, app)     # set A: uncaught exception -> safe stop
    install_signal_quit(app)              # set A: SIGHUP/SIGTERM -> quit -> safe stop
    win.showMaximized()
    code = app.exec_()

    # set A: belt and braces - closeEvent already did this on a normal quit,
    # but app.quit() / a signal end the loop without a close event
    win._safe_stop(ui=False)
    if win.plc is not None and win.plc.connected:
        win.plc.disconnect()
    executor.shutdown()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
