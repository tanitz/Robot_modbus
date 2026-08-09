#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui_robot.py — realtime Joint (J1-J6) + Cartesian (XYZ/RxRyRz) jog GUI, with
a PLC (Modbus TCP) connection panel.

Jog path — BOTH joint and Cartesian jog go through the same channel, MoveIt:
  * Joint jog:     current joints + delta                -> /move_action
  * Cartesian jog: current tip pose (TF) + delta, resolved in the chosen
                   reference frame (Base or Tool)         -> /compute_ik
                                                           -> /move_action
Every jog is therefore collision-checked like any other MoveIt goal, and the
mock/real ros2_control controller executes it — RViz updates like any other
motion (see plc_gui_v1_1.py, which this jog code is taken from unchanged
apart from adding the Base/Tool frame choice to the Cartesian jog).

Cartesian frame choice:
  * Base  — delta is expressed directly in BASE_FRAME axes (world/base).
  * Tool  — delta is expressed in the tool tip's own local axes; the
            translation vector is rotated into BASE_FRAME by the tip's
            current orientation before being added to its position, and
            the rotation delta is applied as a local (post-multiplied)
            quaternion so it turns about the tool's own axes, not the
            base's. Only these two frames are ever used — nothing else.

PLC panel (connection only — no Follow/CT streaming in this program):
  Modbus TCP connect/disconnect, per-joint direction inversion vs the URDF,
  Stop / Reset Alarm, and a live status readback (actual servo position,
  servo-on, alarm, connected LED). Register map, connect() sequence and
  direction-mapping are taken from plc_gui_v1_3.py unchanged.

DO NOT re-enable any J3/J5 register swapping — that was a confirmed
misdiagnosis bug (registers map straight through; only the per-joint
direction sign differs).

Run alongside `ros2 launch robot_mitsu_moveit_config demo.launch.py`
(mock ros2_control hardware + move_group + RViz):
  source /opt/ros/humble/setup.bash
  python3 gui_robot.py
"""

import math
import struct
import sys
import threading

try:
    from pymodbus.client import ModbusTcpClient            # pymodbus 3.x
    HAS_MODBUS = True
except ImportError:
    try:
        from pymodbus.client.sync import ModbusTcpClient    # pymodbus 2.x
        HAS_MODBUS = True
    except ImportError:
        ModbusTcpClient = None
        HAS_MODBUS = False

_UNIT_KW = "slave"
if HAS_MODBUS:
    try:
        import inspect as _inspect
        _params = _inspect.signature(ModbusTcpClient.read_holding_registers).parameters
        for _name in ("device_id", "slave", "unit"):
            if _name in _params:
                _UNIT_KW = _name
                break
    except Exception:
        pass

import transforms3d

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints, JointConstraint, MotionPlanRequest, PlanningOptions, RobotState,
)
from moveit_msgs.srv import GetPositionIK, GetCartesianPath
from builtin_interfaces.msg import Duration as DurationMsg
from tf2_ros import Buffer, TransformListener

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QLabel, QPushButton, QDoubleSpinBox, QSpinBox, QLineEdit,
    QComboBox, QCheckBox, QStatusBar,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView,
)

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0
NUM_JOINTS = 6
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
JN = ["J1", "J2", "J3", "J4", "J5", "J6"]
GROUP_NAME = "arm_group"
BASE_FRAME = "world"     # SRDF virtual joint root
TIP_LINK = "link6"       # last link of arm_group's kinematic chain
# must match the Setup-Assistant-era URDF <limit> values (radians)
JOINT_LIMITS = [
    (-3.2289, 3.2289),
    (-1.3265, 1.0472),
    (-3.8397, 2.3038),
    (-6.2832, 6.2832),
    (-2.1817, 2.1817),
    (-6.2832, 6.2832),
]

JOG_REPEAT_MS = 150       # HoldButton auto-repeat while pressed
PLC_POLL_HZ = 10          # status readback rate while connected
CARTESIAN_MAX_STEP = 0.005   # m, waypoint spacing for /compute_cartesian_path

# Per-joint direction vs URDF: servo J2 and J5 run opposite to the URDF
# convention (matches the proven reference GUI's dir=[1,-1,1,1,-1,1]).
DEFAULT_INVERT = [False, True, False, False, True, False]


# ═══════════════════════════════════════════════════════════════
# Modbus register helpers + trimmed PLC client (connection, direction
# mapping and status-readback only — same register map as plc_gui_v1_3.py)
# ═══════════════════════════════════════════════════════════════
def enc_dint(value, word_order="low_first"):
    u = int(value) & 0xFFFFFFFF
    lo, hi = u & 0xFFFF, (u >> 16) & 0xFFFF
    return [lo, hi] if word_order == "low_first" else [hi, lo]


def dec_float32(regs, word_order="low_first"):
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    b = bytes([(hi >> 8) & 0xFF, hi & 0xFF, (lo >> 8) & 0xFF, lo & 0xFF])
    return struct.unpack('>f', b)[0]


def dec_dint(regs, word_order="low_first"):
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    u = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return u - 0x100000000 if u >= 0x80000000 else u


def enc_float32(value, word_order="low_first"):
    b = struct.pack('>f', value)
    hi, lo = (b[0] << 8) | b[1], (b[2] << 8) | b[3]
    return [lo, hi] if word_order == "low_first" else [hi, lo]


_S = dict(STATUS=6, ALARM=7)          # status-block 32-bit slot offsets
_B = dict(SERVO=0, START=1, STOP=2, RESET=3, MODE=4, FOLLOW=5, CT=6)  # D124 bits


class PlcServo:
    """Modbus TCP client for the robot PLC — connection + direction mapping
    + status readback only (no Follow/CT streaming in this program).
    sim=True is a loopback so the GUI can be exercised with no PLC attached."""

    def __init__(self, ip, port, unit_id, sim, invert):
        self.ip, self.port, self.unit_id = ip, port, unit_id
        self.sim = sim or not HAS_MODBUS
        self.invert = list(invert)          # per-joint True = reversed vs URDF
        self.offset = [0.0] * NUM_JOINTS    # deg, reserved for future calib
        self.target_base, self.status_base = 100, 200
        self.cmd_bits_addr, self.jog_bits_addr = 124, 126
        self.word_order = "low_first"
        self._cli = None
        self._connected = False
        self._d124 = 0
        self._lock = threading.Lock()
        self._sim_regs = {}
        self.last_error = ""

    # ---- direction mapping (URDF/model deg <-> servo wire deg) ----------
    def dir(self):
        return [-1.0 if inv else 1.0 for inv in self.invert]

    def wire_to_model(self, wire6):
        d = self.dir()
        return [(wire6[i] - self.offset[i]) / d[i] for i in range(NUM_JOINTS)]

    def model_to_wire(self, model6):
        d = self.dir()
        return [model6[i] * d[i] + self.offset[i] for i in range(NUM_JOINTS)]

    def write_target(self, model6_deg):
        """Write J1-J6 target (deg, model/URDF convention) to the servo
        target registers — same dir()/offset mapping as wire_to_model, just
        inverted."""
        wire = self.model_to_wire(model6_deg)
        regs = []
        for v in wire:
            regs += enc_float32(v, self.word_order)
        return self._write_regs(self.target_base, regs)

    # ---- connection ------------------------------------------------------
    @property
    def connected(self):
        return self._connected

    @property
    def backend(self):
        return "SIM (loopback)" if self.sim else "pymodbus"

    def connect(self):
        if self.sim:
            self._connected = True
            return True
        try:
            self._cli = ModbusTcpClient(self.ip, port=self.port)
            self._connected = bool(self._cli.connect())
            self.last_error = "" if self._connected else "connect() returned False"
            return self._connected
        except Exception as e:
            self.last_error = str(e)
            self._connected = False
            return False

    def disconnect(self):
        try:
            if self._cli:
                self._cli.close()
        finally:
            self._connected = False

    # ---- raw register IO (lock keeps each TCP transaction atomic) --------
    def _write_regs(self, address, values):
        if self.sim:
            for i, v in enumerate(values):
                self._sim_regs[address + i] = v & 0xFFFF
            return True
        try:
            with self._lock:
                r = self._cli.write_registers(address, values, **{_UNIT_KW: self.unit_id})
            return not r.isError()
        except Exception as e:
            self.last_error = str(e)
            return False

    def _read_regs(self, address, count):
        if self.sim:
            return [self._sim_regs.get(address + i, 0) for i in range(count)]
        try:
            with self._lock:
                r = self._cli.read_holding_registers(address, count=count,
                                                     **{_UNIT_KW: self.unit_id})
            return None if r.isError() else list(r.registers)
        except Exception as e:
            self.last_error = str(e)
            return None

    def _wr_d124(self, bit, on):
        if on:
            self._d124 |= (1 << bit)
        else:
            self._d124 &= ~(1 << bit)
        return self._write_regs(self.cmd_bits_addr, [self._d124 & 0xFFFF])

    # ---- basic command bits (no Follow/CT arming in this program) --------
    def servo(self, on):        return self._wr_d124(_B['SERVO'], on)
    def stop(self):              return self._wr_d124(_B['STOP'], True)
    def reset_alarm(self):       return self._wr_d124(_B['RESET'], True)

    def read_regs(self, address, count):
        """Public raw register read (used by the register monitor table)."""
        return self._read_regs(address, count)

    def read_word(self, addr):
        r = self._read_regs(addr, 1)
        return None if r is None else r[0]

    # ---- status readback ---------------------------------------------------
    def read_status(self):
        """-> dict(actual_model_deg, status, alarm) or None."""
        regs = self._read_regs(self.status_base, (_S['ALARM'] + 1) * 2)
        if regs is None:
            return None
        wire = [dec_float32(regs[i * 2:i * 2 + 2], self.word_order)
                for i in range(NUM_JOINTS)]
        status = dec_dint(regs[_S['STATUS'] * 2:_S['STATUS'] * 2 + 2], self.word_order)
        alarm = dec_dint(regs[_S['ALARM'] * 2:_S['ALARM'] * 2 + 2], self.word_order)
        if self.sim:
            status, alarm = 0b111, 0
        return {
            'actual_model_deg': self.wire_to_model(wire),
            'status': status,
            'alarm': alarm,
        }


# ═══════════════════════════════════════════════════════════════
# ROS node: joint_states, MoveIt jog client (joint + Cartesian, Base/Tool)
# ═══════════════════════════════════════════════════════════════
class Bridge(QObject):
    joint_state = pyqtSignal(dict)      # {joint name: rad}
    tip_pose = pyqtSignal(dict)         # {'pos': [x,y,z] m, 'euler': [rx,ry,rz] rad}
    jog_done = pyqtSignal(bool, str)
    mg_ready = pyqtSignal(bool)


class GuiNode(Node):
    def __init__(self):
        super().__init__('gui_robot')
        self.bridge = Bridge()
        self._lock = threading.Lock()
        self._joint_pos = {}
        self._busy = False
        self.plc = None   # set/cleared by MainWindow on PLC connect/disconnect

        self.create_subscription(JointState, 'joint_states', self._on_js, 10)

        self._move_client = ActionClient(self, MoveGroup, 'move_action')
        self._ik_client = self.create_client(GetPositionIK, 'compute_ik')
        # only used for Cartesian jog's optional "Use Cartesian Path" mode
        self._cart_path_client = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self._exec_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.create_timer(1.0, lambda: self.bridge.mg_ready.emit(
            self._move_client.server_is_ready()))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self._publish_tip_pose)   # 5 Hz readout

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

    def current_joints(self):
        with self._lock:
            if len(self._joint_pos) < NUM_JOINTS:
                return None
            return [self._joint_pos[n] for n in JOINT_NAMES]

    # ---- joint jog through MoveIt (plan + collision check + execute) -----
    def jog_joint(self, index, delta_rad, velocity_scale):
        cur = self.current_joints()
        if cur is None:
            self.bridge.jog_done.emit(False, 'no joint_states yet')
            return
        lo, hi = JOINT_LIMITS[index]
        target = list(cur)
        target[index] = max(lo, min(hi, target[index] + delta_rad))
        self.move_to_joints(target, velocity_scale)

    def move_to_joints(self, target_rad, velocity_scale):
        """Plan+execute an absolute joint-space goal (used by jog_joint's
        current+delta, and by jog_cartesian's IK result)."""
        if not self._start_or_reject():
            return
        self._send_joint_goal(target_rad, velocity_scale)

    def _send_joint_goal(self, target_rad, velocity_scale):
        """Actually build+send the MoveGroup goal. Assumes the busy guard is
        already held by the caller — do not call this directly without
        _start_or_reject()."""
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

        self.get_logger().info('jog: MoveGroup goal SENT to /move_action')
        fut = self._move_client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_goal_resp(f, target_rad))

    # ---- tool-tip (Cartesian) jog: IK-solve then plan+execute like above --
    def jog_cartesian(self, axis, delta, velocity_scale, ref_frame='base'):
        """Jog the tool tip, industrial-teach-pendant style: axis in
        {x,y,z} translates by `delta` metres, {rx,ry,rz} rotates by `delta`
        radians. ref_frame selects which axes the delta is expressed in —
        only 'base' (BASE_FRAME) or 'tool' (TIP_LINK's own current axes) are
        ever used:
          * 'base': delta is added straight to the base-frame pose (world
            axes), and rotation is pre-multiplied (dq * cur_q) — the
            standard "rotate about the fixed base axes" convention.
          * 'tool': the translation axis is rotated into BASE_FRAME by the
            tip's current orientation before being added to its position,
            and the rotation is post-multiplied (cur_q * dq) so it turns
            about the tool's own local axes.
        Solved with compute_ik (seeded at the current joints) then executed
        as a normal joint-space MoveGroup goal — collision-checked like any
        other jog."""
        assert ref_frame in ('base', 'tool')
        self.get_logger().info(f'jog_cartesian attempt: axis={axis} delta={delta:+.5f} ref_frame={ref_frame}')
        if not self._start_or_reject():
            self.get_logger().warn(f'jog_cartesian DROPPED (busy): axis={axis} delta={delta:+.5f}')
            return
        cur = self.current_joints()
        tf = self.current_tip_pose()
        if cur is None or tf is None:
            self._finish(False, 'no joint_states/tf yet')
            return

        q = tf.rotation
        cur_q = [q.w, q.x, q.y, q.z]                     # transforms3d order

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = tf.translation.x
        pose.pose.position.y = tf.translation.y
        pose.pose.position.z = tf.translation.z
        pose.pose.orientation = q

        if axis in ('x', 'y', 'z'):
            vec = {'x': [1, 0, 0], 'y': [0, 1, 0], 'z': [0, 0, 1]}[axis]
            if ref_frame == 'tool':
                dx, dy, dz = transforms3d.quaternions.rotate_vector(
                    [v * delta for v in vec], cur_q)
            else:
                dx, dy, dz = [v * delta for v in vec]
            pose.pose.position.x += dx
            pose.pose.position.y += dy
            pose.pose.position.z += dz
        elif axis in ('rx', 'ry', 'rz'):
            ax = {'rx': [1, 0, 0], 'ry': [0, 1, 0], 'rz': [0, 0, 1]}[axis]
            dq = transforms3d.quaternions.axangle2quat(ax, delta)
            if ref_frame == 'tool':
                nw, nx, ny, nz = transforms3d.quaternions.qmult(cur_q, dq)   # local (tool) rotate
            else:
                nw, nx, ny, nz = transforms3d.quaternions.qmult(dq, cur_q)   # base rotate
            pose.pose.orientation.w = nw
            pose.pose.orientation.x = nx
            pose.pose.orientation.y = ny
            pose.pose.orientation.z = nz

        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP_NAME
        req.ik_request.ik_link_name = TIP_LINK
        req.ik_request.pose_stamped = pose
        req.ik_request.timeout = DurationMsg(sec=0, nanosec=200_000_000)
        req.ik_request.avoid_collisions = True
        rs = RobotState()
        rs.joint_state.name = list(JOINT_NAMES)
        rs.joint_state.position = list(cur)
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
            self.get_logger().warn(f'jog: IK FAILED code={res.error_code.val} - target unreachable')
            self._finish(False, f'IK failed (code {res.error_code.val}) - target unreachable')
            return
        name_to_pos = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        try:
            target = [name_to_pos[n] for n in JOINT_NAMES]
        except KeyError:
            self._finish(False, 'IK solution missing arm joints')
            return
        self._send_joint_goal(target, velocity_scale)

    def _start_or_reject(self):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
        return True

    def _on_goal_resp(self, fut, target_rad):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn('jog: goal REJECTED by move_group')
            self._finish(False, 'goal rejected')
            return
        gh.get_result_async().add_done_callback(lambda f: self._on_result(f, target_rad))

    def _on_result(self, fut, target_rad):
        code = fut.result().result.error_code.val
        self.get_logger().info(f'jog: RESULT error_code={code} ({"SUCCESS" if code == 1 else "FAILED"})')
        if code == 1:
            self._write_plc_target(target_rad)
        self._finish(code == 1, 'ok' if code == 1 else f'move_group error {code}')

    def _write_plc_target(self, target_rad):
        """Mirror the just-executed joint goal to the real servo's J1-J6
        target registers, using the same dir()/offset mapping as the PLC
        panel's status readback (PlcServo.wire_to_model)."""
        if self.plc is None or not self.plc.connected:
            return
        model_deg = [v * RAD2DEG for v in target_rad]
        if not self.plc.write_target(model_deg):
            self.get_logger().warn(f'jog: PLC write_target FAILED: {self.plc.last_error}')

    def _finish(self, ok, msg):
        with self._lock:
            self._busy = False
        self.bridge.jog_done.emit(ok, msg)


# ═══════════════════════════════════════════════════════════════
# GUI: PLC connection panel on the left, jog controls on the right
# ═══════════════════════════════════════════════════════════════
class HoldButton(QPushButton):
    """Press-and-hold auto-repeat button used for every jog +/- control, so
    jogging feels like a teach-pendant instead of one discrete tap == one
    fixed step."""

    def __init__(self, text, on_fire):
        super().__init__(text)
        self._on_fire = on_fire
        self._timer = QTimer(self)
        self._timer.setInterval(JOG_REPEAT_MS)
        self._timer.timeout.connect(self._on_fire)
        self.pressed.connect(self._start)
        self.released.connect(self._timer.stop)

    def _start(self):
        self._on_fire()
        self._timer.start()


class PlcRegisterTable(QWidget):
    """Live PLC register monitor - same rows/columns as plc_gui_v1_1/v1_3.
    Raw = value as-is at the register; Value = model-side degrees
    ((raw - offset)/dir) annotated with the x1 / x-1 direction. Purely a
    read-only monitor - it displays whatever is on the wire regardless of
    whether this program wrote it (Speed/Accel/Decel/Jog word etc. are not
    written by gui_robot.py, but still reflect live PLC state)."""
    # (block, index, name, dir, type, unit)  T=target(write) S=status(read)
    # B=D124 bit, J=D126 jog word/bit
    _ROWS = [
        ('T', 0,  "J1 target",      "W", "FLOAT32", "deg"),
        ('T', 1,  "J2 target",      "W", "FLOAT32", "deg"),
        ('T', 2,  "J3 target",      "W", "FLOAT32", "deg"),
        ('T', 3,  "J4 target",      "W", "FLOAT32", "deg"),
        ('T', 4,  "J5 target",      "W", "FLOAT32", "deg"),
        ('T', 5,  "J6 target",      "W", "FLOAT32", "deg"),
        ('T', 6,  "Speed",          "W", "DINT",    "%"),
        ('T', 7,  "Accel",          "W", "DINT",    "%"),
        ('T', 8,  "Decel",          "W", "DINT",    "%"),
        ('T', 9,  "Move type",      "W", "DINT",    "0=J 1=L"),
        ('T', 10, "Cmd Seq",        "W", "DINT",    "cnt"),
        ('T', 11, "Heartbeat",      "W", "DINT",    "cnt"),
        ('S', 0,  "J1 actual",      "R", "FLOAT32", "deg"),
        ('S', 1,  "J2 actual",      "R", "FLOAT32", "deg"),
        ('S', 2,  "J3 actual",      "R", "FLOAT32", "deg"),
        ('S', 3,  "J4 actual",      "R", "FLOAT32", "deg"),
        ('S', 4,  "J5 actual",      "R", "FLOAT32", "deg"),
        ('S', 5,  "J6 actual",      "R", "FLOAT32", "deg"),
        ('S', 6,  "Status word",    "R", "DINT",    "bits"),
        ('S', 7,  "Alarm code",     "R", "DINT",    "-"),
        ('S', 8,  "Cmd Ack",        "R", "DINT",    "cnt"),
        ('S', 9,  "Heartbeat echo", "R", "DINT",    "cnt"),
        ('S', 10, "Scan Counter",   "R", "DINT",    "cnt"),
        ('J', 0,  "Jog word",       "W", "WORD",    "D126"),
        ('J', 10, "J6+",            "W", "BIT",     "D126.10"),
        ('J', 11, "J6-",            "W", "BIT",     "D126.11"),
        ('B', 0,  "Servo ON",       "W", "BIT",     "D124.0"),
        ('B', 1,  "Start Move",     "W", "BIT",     "D124.1"),
        ('B', 2,  "Stop",           "W", "BIT",     "D124.2"),
        ('B', 3,  "Reset Alarm",    "W", "BIT",     "D124.3"),
        ('B', 4,  "Manual Mode",    "W", "BIT",     "D124.4"),
        ('B', 5,  "Follow (M211)",  "W", "BIT",     "D124.5"),
    ]

    def __init__(self, parent=None):
        super().__init__(parent)
        v = QVBoxLayout(self)
        v.setContentsMargins(2, 2, 2, 2)
        v.setSpacing(3)
        hdr = QLabel("PLC Register Map  —  live values polled from PLC")
        f = QFont()
        f.setBold(True)
        hdr.setFont(f)
        v.addWidget(hdr)

        self._tbl = QTableWidget(len(self._ROWS), 7)
        self._tbl.setHorizontalHeaderLabels(
            ["Parameter", "Dir", "Address", "Type", "Unit", "Raw", "Value"])
        hh = self._tbl.horizontalHeader()
        # Parameter and Value are fixed narrow widths (user-draggable); the
        # Address column soaks up the remaining space instead (it varies most
        # in length, e.g. "D108-109 ⇄").
        hh.setSectionResizeMode(0, QHeaderView.Interactive)
        hh.setSectionResizeMode(1, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(2, QHeaderView.Interactive)
        for c in (3, 4, 5):
            hh.setSectionResizeMode(c, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(6, QHeaderView.Interactive)
        self._tbl.setColumnWidth(0, 105)
        self._tbl.setColumnWidth(2, 110)
        self._tbl.setColumnWidth(6, 50)
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setAlternatingRowColors(True)
        self._tbl.verticalHeader().setVisible(False)
        self._tbl.verticalHeader().setDefaultSectionSize(20)
        mono = QFont("monospace", 9)
        clr = {'W': '#1a5fa8', 'R': '#2a7050'}
        for r, (blk, idx, name, d, typ, unit) in enumerate(self._ROWS):
            self._tbl.setItem(r, 0, QTableWidgetItem(name))
            di = QTableWidgetItem(d)
            di.setForeground(QColor(clr.get(d, '#333')))
            self._tbl.setItem(r, 1, di)
            self._tbl.setItem(r, 3, QTableWidgetItem(typ))
            self._tbl.setItem(r, 4, QTableWidgetItem(unit))
            for c in (2, 5, 6):
                it = QTableWidgetItem("—")
                it.setFont(mono)
                self._tbl.setItem(r, c, it)

        # Fit the table's own height to show every row with no internal
        # scrollbar, and turn the scrollbar off (there is nothing to scroll).
        row_h = self._tbl.verticalHeader().defaultSectionSize()
        needed_h = (self._tbl.horizontalHeader().height()
                   + len(self._ROWS) * row_h + 2 * self._tbl.frameWidth() + 2)
        self._tbl.setMinimumHeight(needed_h)
        self._tbl.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        v.addWidget(self._tbl)

    def clear_values(self):
        for r in range(len(self._ROWS)):
            self._tbl.item(r, 5).setText("—")
            self._tbl.item(r, 6).setText("—")

    def refresh(self, plc: 'PlcServo'):
        tb, sb, wo = plc.target_base, plc.status_base, plc.word_order
        tregs = plc.read_regs(tb, 12 * 2)
        sregs = plc.read_regs(sb, 11 * 2)
        d124 = plc.read_word(plc.cmd_bits_addr)
        d126 = plc.read_word(plc.jog_bits_addr)
        dirs = plc.dir()
        offs = plc.offset

        for r, (blk, idx, name, d, typ, unit) in enumerate(self._ROWS):
            if blk == 'T':
                a = tb + idx * 2
                self._tbl.item(r, 2).setText(f"D{a}-{a+1}")
            elif blk == 'S':
                a = sb + idx * 2
                self._tbl.item(r, 2).setText(f"D{a}-{a+1}")
            elif blk == 'J':
                self._tbl.item(r, 2).setText(f"D{plc.jog_bits_addr}.{idx}" if typ == 'BIT' else f"D{plc.jog_bits_addr}")
            else:
                self._tbl.item(r, 2).setText(f"D{plc.cmd_bits_addr}.{idx}")

            raw, val = "—", "—"
            regs = tregs if blk == 'T' else sregs
            if blk in ('T', 'S') and regs is not None:
                pair = regs[idx * 2:idx * 2 + 2]
                if typ == 'FLOAT32':
                    x = dec_float32(pair, wo)
                    raw = f"{x:.4f}"
                    model = (x - offs[idx]) / dirs[idx]
                    val = f"{model:+.3f}°  (×{int(dirs[idx])})"
                else:
                    x = dec_dint(pair, wo)
                    raw = str(x)
                    val = bin(x & 0xFF) if name == "Status word" else str(x)
            elif blk == 'B' and d124 is not None:
                bit = (d124 >> idx) & 1
                raw = str(bit)
                val = "ON" if bit else "OFF"
            elif blk == 'J' and d126 is not None:
                if typ == 'BIT':
                    bit = (d126 >> idx) & 1
                    raw = str(bit)
                    val = "ON" if bit else "OFF"
                else:
                    raw = str(d126)
                    val = f"0x{d126:04X}"
            self._tbl.item(r, 5).setText(raw)
            self._tbl.item(r, 6).setText(val)


class MainWindow(QMainWindow):
    def __init__(self, node: GuiNode):
        super().__init__()
        self.node = node
        self.plc: PlcServo | None = None
        self._reg_tick = 0
        self.setWindowTitle("gui_robot — realtime Joint/Cartesian jog + PLC connection")

        node.bridge.joint_state.connect(self._on_joint_state)
        node.bridge.tip_pose.connect(self._on_tip_pose)
        node.bridge.jog_done.connect(self._on_jog_done)
        node.bridge.mg_ready.connect(self._on_mg_ready)

        # single page, split LEFT (PLC connection) | RIGHT (jog)
        central = QWidget()
        h = QHBoxLayout(central)
        lw = QWidget()
        left = QVBoxLayout(lw)
        left.setContentsMargins(0, 0, 0, 0)
        left.addWidget(self._build_plc_group())
        self.reg_table = PlcRegisterTable()
        left.addWidget(self.reg_table, 1)
        h.addWidget(lw, 2)
        rw = QWidget()
        right = QVBoxLayout(rw)
        right.setContentsMargins(0, 0, 0, 0)
        right.addWidget(self._build_jog_group())
        right.addWidget(self._build_cartesian_group())
        right.addStretch()
        h.addWidget(rw, 3)
        self.setCentralWidget(central)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self._mg_led = QLabel("move_group: ?")
        self.status.addPermanentWidget(self._mg_led)
        self.adjustSize()

        # PLC status-readback poll (connection-only — no Follow/CT streaming)
        self._plc_poll_timer = QTimer(self)
        self._plc_poll_timer.setInterval(int(1000 / PLC_POLL_HZ))
        self._plc_poll_timer.timeout.connect(self._plc_poll_tick)

    # ---- PLC panel -----------------------------------------------------------
    def _build_plc_group(self):
        box = QGroupBox("PLC  (Modbus TCP — connection only)")
        g = QVBoxLayout(box)

        r1 = QHBoxLayout()
        self.conn_led = QLabel("●")
        self.conn_led.setStyleSheet("color:#cc3333;font-size:16px;")
        r1.addWidget(self.conn_led)
        self.ip_edit = QLineEdit("192.168.3.250")
        self.ip_edit.setFixedWidth(120)
        r1.addWidget(self.ip_edit)
        r1.addWidget(QLabel(":"))
        self.port_spin = QSpinBox()
        self.port_spin.setRange(1, 65535)
        self.port_spin.setValue(502)
        self.port_spin.setFixedWidth(70)
        r1.addWidget(self.port_spin)
        r1.addWidget(QLabel("ID"))
        self.unit_spin = QSpinBox()
        self.unit_spin.setRange(0, 255)
        self.unit_spin.setValue(1)
        self.unit_spin.setFixedWidth(48)
        r1.addWidget(self.unit_spin)
        r1.addWidget(QLabel("Mode"))
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(["Real PLC", "SIM (loopback)"])
        self.mode_combo.setCurrentText("SIM (loopback)")
        self.mode_combo.currentTextChanged.connect(self._update_mode_label)
        r1.addWidget(self.mode_combo)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._on_connect)
        r1.addWidget(self.connect_btn)
        r1.addStretch()
        g.addLayout(r1)

        r2 = QHBoxLayout()
        self.mode_led = QLabel()
        r2.addWidget(self.mode_led)
        self._update_mode_label()
        r2.addStretch()
        g.addLayout(r2)

        r2b = QHBoxLayout()
        self.stop_btn = QPushButton("■ Stop")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self._on_stop)
        r2b.addWidget(self.stop_btn)
        self.reset_btn = QPushButton("Reset Alarm")
        self.reset_btn.setEnabled(False)
        self.reset_btn.clicked.connect(lambda: self.plc and self.plc.reset_alarm())
        r2b.addWidget(self.reset_btn)
        r2b.addStretch()
        g.addLayout(r2b)

        # per-joint direction inversion vs URDF — J2/J5 default (dir=[1,-1,1,1,-1,1])
        r3 = QHBoxLayout()
        r3.addWidget(QLabel("Invert vs URDF:"))
        self.invert_checks = []
        for i, name in enumerate(JN):
            cb = QCheckBox(name)
            cb.setChecked(DEFAULT_INVERT[i])
            cb.toggled.connect(lambda on, idx=i: self._on_invert(idx, on))
            r3.addWidget(cb)
            self.invert_checks.append(cb)
        r3.addStretch()
        g.addLayout(r3)

        r4 = QHBoxLayout()
        self.servo_lbl = QLabel("servo: --")
        r4.addWidget(self.servo_lbl)
        self.alarm_lbl = QLabel("alarm: --")
        r4.addWidget(self.alarm_lbl)
        r4.addStretch()
        g.addLayout(r4)

        grid = QGridLayout()
        self.plc_pos_lbls = []
        for i, name in enumerate(JN):
            grid.addWidget(QLabel(name), 0, i)
            l = QLabel("--")
            l.setAlignment(Qt.AlignCenter)
            grid.addWidget(l, 1, i)
            self.plc_pos_lbls.append(l)
        g.addLayout(grid)
        return box

    def _update_mode_label(self):
        sim = self.mode_combo.currentText().startswith("SIM")
        if sim:
            self.mode_led.setText("MODE: SIM")
            self.mode_led.setStyleSheet("font-weight:bold;padding:2px 6px;"
                                        "color:white;background:#cc8800;")
        else:
            self.mode_led.setText("MODE: REAL PLC")
            self.mode_led.setStyleSheet("font-weight:bold;padding:2px 6px;"
                                        "color:white;background:#aa2222;")

    # ---- joint jog panel (through MoveIt — same channel as Cartesian) ------
    def _build_jog_group(self):
        box = QGroupBox("Joint Jog J1-J6  (ผ่าน MoveIt → RViz, realtime)")
        grid = QGridLayout(box)
        for col, hdr in enumerate(["Joint", "Sim (°)", "−  +"]):
            lbl = QLabel(f"<b>{hdr}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            grid.addWidget(lbl, 0, col)

        self.sim_lbls = []
        for i, name in enumerate(JN):
            grid.addWidget(QLabel(name), i + 1, 0)
            s = QLabel("--")
            s.setAlignment(Qt.AlignCenter)
            s.setStyleSheet("font-size:15px;font-weight:bold;")
            grid.addWidget(s, i + 1, 1)
            self.sim_lbls.append(s)

            row = QHBoxLayout()
            row.addWidget(HoldButton("−", lambda idx=i: self._jog(idx, -1)))
            row.addWidget(HoldButton("+", lambda idx=i: self._jog(idx, +1)))
            w = QWidget()
            w.setLayout(row)
            grid.addWidget(w, i + 1, 2)

        foot = QHBoxLayout()
        foot.addWidget(QLabel("Step:"))
        self.step_spin = QDoubleSpinBox()
        self.step_spin.setRange(0.1, 45.0)
        self.step_spin.setValue(2.0)
        self.step_spin.setSuffix("°")
        foot.addWidget(self.step_spin)
        foot.addWidget(QLabel("  Speed:"))
        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(1, 100)
        self.speed_spin.setValue(30)
        self.speed_spin.setSuffix(" %")
        foot.addWidget(self.speed_spin)
        foot.addStretch()
        fw = QWidget()
        fw.setLayout(foot)
        grid.addWidget(fw, NUM_JOINTS + 1, 0, 1, 3)
        return box

    def _jog(self, index, sign):
        self.node.jog_joint(index, sign * self.step_spin.value() * DEG2RAD,
                            self.speed_spin.value() / 100.0)

    # ---- Tool-tip (Cartesian) jog — industrial-teach-pendant style --------
    def _build_cartesian_group(self):
        box = QGroupBox("Tool Tip Jog  (ผ่าน IK + MoveIt, realtime)")
        v = QVBoxLayout(box)

        fr = QHBoxLayout()
        fr.addWidget(QLabel("Reference frame:"))
        self.frame_combo = QComboBox()
        self.frame_combo.addItems(["Base", "Tool"])
        fr.addWidget(self.frame_combo)
        fr.addStretch()
        v.addLayout(fr)

        grid = QGridLayout()
        for col, hdr in enumerate(["Axis", "Value", "Unit", "−  +"]):
            lbl = QLabel(f"<b>{hdr}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            grid.addWidget(lbl, 0, col)

        axes = [("X", "m", 'x'), ("Y", "m", 'y'), ("Z", "m", 'z'),
               ("Rx", "°", 'rx'), ("Ry", "°", 'ry'), ("Rz", "°", 'rz')]
        self.cart_lbls = {}
        row = 1
        for name, unit, key in axes:
            if key == 'rx':
                sep = QLabel()
                sep.setFixedHeight(1)
                sep.setStyleSheet("background:#bbb;")
                grid.addWidget(sep, row, 0, 1, 4)
                row += 1
            grid.addWidget(QLabel(name), row, 0)
            lv = QLabel("--")
            lv.setAlignment(Qt.AlignCenter)
            lv.setStyleSheet("font-size:14px;font-weight:bold;")
            grid.addWidget(lv, row, 1)
            self.cart_lbls[key] = lv
            grid.addWidget(QLabel(unit), row, 2, Qt.AlignCenter)

            hb = QHBoxLayout()
            hb.addWidget(HoldButton("−", lambda k=key: self._jog_cart(k, -1)))
            hb.addWidget(HoldButton("+", lambda k=key: self._jog_cart(k, +1)))
            w = QWidget()
            w.setLayout(hb)
            grid.addWidget(w, row, 3)
            row += 1

        foot = QHBoxLayout()
        foot.addWidget(QLabel("XYZ step:"))
        self.xyz_step_spin = QDoubleSpinBox()
        self.xyz_step_spin.setRange(0.001, 0.2)
        self.xyz_step_spin.setSingleStep(0.001)
        self.xyz_step_spin.setDecimals(3)
        self.xyz_step_spin.setValue(0.010)
        self.xyz_step_spin.setSuffix(" m")
        foot.addWidget(self.xyz_step_spin)
        foot.addWidget(QLabel("  Rot step:"))
        self.rot_step_spin = QDoubleSpinBox()
        self.rot_step_spin.setRange(0.5, 45.0)
        self.rot_step_spin.setValue(5.0)
        self.rot_step_spin.setSuffix("°")
        foot.addWidget(self.rot_step_spin)
        foot.addStretch()
        grid.addWidget(_wrap(foot), row, 0, 1, 4)

        v.addLayout(grid)
        return box

    def _jog_cart(self, key, sign):
        vs = self.speed_spin.value() / 100.0
        ref_frame = self.frame_combo.currentText().lower()   # 'base' | 'tool'
        if key in ('x', 'y', 'z'):
            self.node.jog_cartesian(key, sign * self.xyz_step_spin.value(), vs, ref_frame)
        else:
            self.node.jog_cartesian(key, sign * self.rot_step_spin.value() * DEG2RAD, vs, ref_frame)

    # ---- PLC actions --------------------------------------------------------
    def _on_connect(self):
        if self.plc is not None and self.plc.connected:
            self._plc_poll_timer.stop()
            self.plc.disconnect()
            self.plc = None
            self.node.plc = None
            self._apply_conn_ui(False, "disconnected")
            return
        sim = self.mode_combo.currentText().startswith("SIM")
        plc = PlcServo(self.ip_edit.text().strip(), self.port_spin.value(),
                       self.unit_spin.value(), sim,
                       [cb.isChecked() for cb in self.invert_checks])
        if not plc.connect():
            self._apply_conn_ui(False, f"connect failed: {plc.last_error}")
            return
        self.plc = plc
        self.node.plc = plc
        self._plc_poll_timer.start()
        self._apply_conn_ui(True, f"connected ({plc.backend})")

    def _apply_conn_ui(self, connected, msg):
        self.conn_led.setStyleSheet(
            f"color:{'#22aa44' if connected else '#cc3333'};font-size:16px;")
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        for w in (self.stop_btn, self.reset_btn):
            w.setEnabled(connected)
        if not connected:
            for l in self.plc_pos_lbls:
                l.setText("--")
            self.servo_lbl.setText("servo: --")
            self.alarm_lbl.setText("alarm: --")
            self.reg_table.clear_values()
        for w in (self.ip_edit, self.port_spin, self.unit_spin, self.mode_combo):
            w.setEnabled(not connected)
        self.status.showMessage(msg, 5000)

    def _on_stop(self):
        if self.plc is not None:
            self.plc.stop()
        self.status.showMessage("STOP sent", 5000)

    def _on_invert(self, idx, on):
        if self.plc is not None:
            self.plc.invert[idx] = on

    # ---- PLC status-readback poll (connection only, no motion writes) -----
    def _plc_poll_tick(self):
        if self.plc is None or not self.plc.connected:
            return
        st = self.plc.read_status()
        if st is None:
            return
        for i, l in enumerate(self.plc_pos_lbls):
            l.setText(f"{st['actual_model_deg'][i]:+7.2f}")
        self.servo_lbl.setText(f"servo: {'ON' if st['status'] & 0b10 else 'off'}")
        alarm = st['alarm']
        self.alarm_lbl.setText(f"alarm: {alarm if alarm else 'none'}")
        self.alarm_lbl.setStyleSheet("color:#cc3333;font-weight:bold;" if alarm else "")

        self._reg_tick += 1
        if self._reg_tick % 2 == 0:      # register table refresh at half rate (5 Hz)
            self.reg_table.refresh(self.plc)

    # ---- feedback slots --------------------------------------------------------
    def _on_joint_state(self, pos):
        for i, n in enumerate(JOINT_NAMES):
            if n in pos:
                self.sim_lbls[i].setText(f"{pos[n] * RAD2DEG:+7.2f}")

    def _on_tip_pose(self, pose):
        for key, val in zip(('x', 'y', 'z'), pose['pos']):
            self.cart_lbls[key].setText(f"{val:+.4f}")
        for key, val in zip(('rx', 'ry', 'rz'), pose['euler']):
            self.cart_lbls[key].setText(f"{val * RAD2DEG:+7.2f}")

    def _on_jog_done(self, ok, msg):
        self.status.showMessage(("OK: " if ok else "FAILED: ") + msg, 4000)

    def _on_mg_ready(self, ready):
        self._mg_led.setText("move_group: " + ("connected" if ready else "NOT connected"))
        self._mg_led.setStyleSheet(
            f"color:{'green' if ready else 'red'};font-weight:bold;")


def _wrap(layout):
    w = QWidget()
    w.setLayout(layout)
    return w


def main():
    rclpy.init()
    node = GuiNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    app = QApplication(sys.argv)
    win = MainWindow(node)
    win.show()
    code = app.exec_()

    if win.plc is not None and win.plc.connected:
        win.plc.disconnect()
    executor.shutdown()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
