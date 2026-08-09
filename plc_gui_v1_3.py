#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plc_gui_v1_3.py — standalone jog + PLC mirror GUI, version 1.3.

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

v1.1 (pairs with the PLC program Plc_ST_v1_1.txt - flash that first):
  * Velocity feed-forward: the desired velocities from
    /joint_trajectory_controller/controller_state are streamed to the PLC's
    FF registers FF_Reg1..6 (D134-D144, DINT = deg/s x100, direction sign
    applied) alongside each position point, so the PLC Follow loop runs at
    the sim's planned speed per axis (speed = Vff + Kp*error) instead of
    pure-P chasing - axes stay in proportion with the sim.
  * Continuous-motion phase flag: Ct_Pattern_1..6 (D156-D166) are written
    3 while a trajectory is executing and 0 once it finishes. The v1.1 PLC
    program uses this in Follow mode to keep a minimum creep speed and a
    tight direction deadband while pattern=3, so the servo never decelerates
    to zero and re-starts between streamed points (the jerk/กระตุก), then
    settles normally when pattern returns to 0.

Runs ALONGSIDE the unmodified `ros2 launch robot_mitsu_moveit_config
demo.launch.py` (mock ros2_control hardware + move_group + RViz):

  1. Joint jog +/- writes straight to the PLC (classic point_move, ladder
     section 15) - no MoveIt planning round-trip and no collision check.
     Blocked while Follow or CT mode owns the axes. Sim/RViz is resynced
     once the servo settles (see MainWindow._jog / _jog_settle_tick).
  2. Cartesian ("Tool Tip") jog still goes through MoveIt (IK + plan +
     execute on the mock controller) - unaffected by the above.
  3. The PLC servo can also be driven by MIRRORING the mock controller's live
     setpoint stream (/joint_trajectory_controller/controller_state) while
     "Enable Follow" is on. That stream only changes while a trajectory is
     actually EXECUTING - so pressing Plan in RViz moves nothing, pressing
     Execute moves the servo, as required.
  4. Launch directly:  source /opt/ros/humble/setup.bash
                       python3 plc_gui_v1_1.py
  5. Per-joint direction inversion vs the URDF (default: J2 and J5 inverted)
     is applied symmetrically to servo writes and reads, adjustable from the
     UI checkboxes while Follow is off.
  6. PLC panel and jog controls live on one single page.

DO NOT re-enable any J3/J5 register swapping here - that was a confirmed
misdiagnosis bug (registers map straight through; only the per-joint
direction sign differs).
"""

import csv
import math
import os
import struct
import sys
import threading
import time
from datetime import datetime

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
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, MotionPlanRequest, PlanningOptions,
    RobotState, PositionIKRequest, DisplayTrajectory,
)
from moveit_msgs.srv import GetPositionIK
from builtin_interfaces.msg import Duration as DurationMsg
from tf2_ros import Buffer, TransformListener

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QLabel, QPushButton, QDoubleSpinBox, QSpinBox, QLineEdit,
    QComboBox, QCheckBox, QStatusBar, QMessageBox,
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

STREAM_HZ = 50            # servo mirror rate (Modbus TCP budget-friendly)
SOURCE_STALE_S = 2.0      # stop streaming (drops PLC watchdog) if mock feed dies
SYNC_TOL_DEG = 5.0        # max |sim - servo| allowed when arming Follow
JOG_REPEAT_MS = 150
JOG_SETTLE_TOL_DEG = 0.5  # |actual - jog target| below this = settled -> resync sim
JOG_SETTLE_TIMEOUT_S = 5.0  # give up waiting for settle and resync anyway

# v1.1 motion-phase detection: a trajectory counts as "moving" while any
# desired velocity exceeds this (rad/s); once all six sit below it for
# IDLE_TICKS_TO_SETTLE consecutive stream ticks, the move is declared done
# (FF zeroed, Ct_Pattern -> 0 so the PLC settles the axes).
MOVING_VEL_EPS = 0.002              # rad/s (~0.11 deg/s)
IDLE_TICKS_TO_SETTLE = 5            # x 20 ms = 100 ms of zero velocity

# Per-joint direction vs URDF: servo J2 and J5 run opposite to the URDF
# convention (matches the proven reference GUI's dir=[1,-1,1,1,-1,1]).
# Adjustable live from the UI checkboxes (while Follow is off).
DEFAULT_INVERT = [False, True, False, False, True, False]


# ═══════════════════════════════════════════════════════════════
# Modbus register helpers + trimmed PLC client (same register map
# and D124 gate sequence as modbus_moveit_action_driver)
# ═══════════════════════════════════════════════════════════════
def enc_dint(value, word_order="low_first"):
    u = int(value) & 0xFFFFFFFF
    lo, hi = u & 0xFFFF, (u >> 16) & 0xFFFF
    return [lo, hi] if word_order == "low_first" else [hi, lo]


def enc_float32(value, word_order="low_first"):
    b = struct.pack('>f', float(value))
    hi = (b[0] << 8) | b[1]
    lo = (b[2] << 8) | b[3]
    return [lo, hi] if word_order == "low_first" else [hi, lo]


def dec_float32(regs, word_order="low_first"):
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    b = bytes([(hi >> 8) & 0xFF, hi & 0xFF, (lo >> 8) & 0xFF, lo & 0xFF])
    return struct.unpack('>f', b)[0]


def dec_dint(regs, word_order="low_first"):
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    u = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return u - 0x100000000 if u >= 0x80000000 else u


# target-block 32-bit slot offsets (x2 = register offset from target_base)
_T = dict(SPEED=6, ACCEL=7, DECEL=8, MOVETYPE=9, SEQ=10, HEARTBEAT=11,
          FOLLOW_MAX=14, KP10=15,
          FFJ1=17)                  # FF_Reg1..6 = slots 17..22 -> D134-D145
_S = dict(STATUS=6, ALARM=7, ACK=8, HEARTBEAT=9, SCAN_CTR=10)
_B = dict(SERVO=0, START=1, STOP=2, RESET=3, MODE=4, FOLLOW=5, CT=6)
CT_PATTERN_ADDR = 156               # Ct_Pattern_1..6, 6 DINTs D156-D167

# v1.3: Continuous-Trajectory engine registers (ladder section 22), absolute
# D-addresses. The point's 6 joint angles reuse the point_move regs D100-D111.
_CT = dict(CMD=150, SEQ=152, SLOT=154, PATTERN=156, SPEED=168, ACK=180, START_OK=182)
_CT_SPD_SCALE = 60000.0             # [Da.8] seg speed = deg/s * 60000 (-> 1e-3 deg/min)
_CT_MAX_SLOTS = 99                  # positioning data No.1..99 usable
_CT_MIN_SPEED_DPS = 0.01            # floor so a near-stationary segment never gets speed 0


class PlcServo:
    """Modbus TCP client for the robot PLC (Float32 joint registers,
    D124 command bits, position-Follow streaming). sim=True is a loopback."""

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
        self._hb = 0
        self._pattern_last = None       # last Ct_Pattern value written (v1.1)
        self._ct_seq = 0                 # v1.3: CT handshake counter (PC side)
        self._ct_final = None            # v1.3: robot-frame final target of the running CT block
        self._seq = 0                    # classic point_move Cmd_Seq counter (PC side)
        self._lock = threading.Lock()
        self._sim_regs = {}
        self.last_error = ""

    # ---- direction mapping (URDF/model deg <-> servo wire deg) ----------
    def dir(self):
        return [-1.0 if inv else 1.0 for inv in self.invert]

    def model_to_wire(self, deg6):
        d = self.dir()
        return [d[i] * deg6[i] + self.offset[i] for i in range(NUM_JOINTS)]

    def wire_to_model(self, wire6):
        d = self.dir()
        return [(wire6[i] - self.offset[i]) / d[i] for i in range(NUM_JOINTS)]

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

    def _wr_dint(self, slot, value):
        return self._write_regs(self.target_base + slot * 2,
                                enc_dint(value, self.word_order))

    def _wr_d124(self, bit, on):
        if on:
            self._d124 |= (1 << bit)
        else:
            self._d124 &= ~(1 << bit)
        return self._write_regs(self.cmd_bits_addr, [self._d124 & 0xFFFF])

    # ---- command bits / gates --------------------------------------------
    def servo(self, on):        return self._wr_d124(_B['SERVO'], on)
    def manual_mode(self, on):  return self._wr_d124(_B['MODE'], on)
    def follow_enable(self, on): return self._wr_d124(_B['FOLLOW'], on)
    def stop(self):             return self._wr_d124(_B['STOP'], True)
    def reset_alarm(self):      return self._wr_d124(_B['RESET'], True)

    def jog_stop(self):
        # clear all D126 JOG bits; a leftover jog bit blocks the Follow gate
        return self._write_regs(self.jog_bits_addr, [0])

    def arm_follow(self):
        """Full gate sequence the PLC requires before Follow drives servos:
        clear jog bits -> Manual Mode -> servo on -> Follow bit.
        v1.1: also starts from a clean motion phase (FF = 0, pattern = 0)
        so stale values from a previous session can't shove the axes."""
        self.jog_stop()
        self.clear_ff()
        self.set_ct_pattern(0)
        self.manual_mode(True)
        self.servo(True)
        self.follow_enable(True)

    def arm_position(self):
        """v1.3: gate sequence for CT/positioning moves - like arm_follow but
        Follow is OFF (M501/CT positioning trigger requires NOT M211): clear
        jog bits -> Manual Mode -> servo on -> Follow OFF."""
        self.jog_stop()
        self.follow_enable(False)
        self.manual_mode(True)
        self.servo(True)

    def tick_heartbeat(self):
        self._hb = (self._hb + 1) & 0x7FFFFFFF
        return self._wr_dint(_T['HEARTBEAT'], self._hb)

    def set_tuning(self, follow_max, kp):
        self._wr_dint(_T['FOLLOW_MAX'], int(max(1, min(100, follow_max))))
        self._wr_dint(_T['KP10'], int(max(1, min(2000, round(kp * 10)))))

    # ---- streaming + feedback ---------------------------------------------
    def stream_point(self, model_deg6, model_vel_dps6=None):
        """Write J1-J6 targets (Float32, direction applied) + heartbeat.
        v1.1: pass model_vel_dps6 (deg/s, model frame) to also stream the
        velocity feed-forward block FF_Reg1..6 (D134-144, DINT deg/s x100).
        The direction sign applies to velocity exactly like position -
        an inverted joint's FF must push the wire the same way its target
        moves, or the feed-forward fights the P-term."""
        if not self._connected:
            return False
        wire = self.model_to_wire(model_deg6)
        regs = []
        for v in wire:
            regs += enc_float32(v, self.word_order)
        ok = self._write_regs(self.target_base, regs)
        if model_vel_dps6 is not None:
            d = self.dir()
            ff = []
            for i in range(NUM_JOINTS):
                ff += enc_dint(int(round(d[i] * model_vel_dps6[i] * 100.0)),
                               self.word_order)
            self._write_regs(self.target_base + _T['FFJ1'] * 2, ff)
        self.tick_heartbeat()
        if self.sim:
            # loopback: pretend the servo reached the target instantly
            for i in range(NUM_JOINTS * 2):
                self._sim_regs[self.status_base + i] = self._sim_regs.get(self.target_base + i, 0)
        return ok

    def point_move(self, model_deg6, speed_pct=30, accel_pct=80, decel_pct=80, move_type=0):
        """Classic discrete positioning move (ladder section 15, M501): write
        the target + Speed/Accel/Decel/MoveType, bump Cmd_Seq, hold the
        Start Move Request bit (D124.1) - the ladder triggers once per new
        Cmd_Seq value and is tolerant of the bit being held (see the ladder's
        v1.1 changelog), so it does not need to be pulsed/cleared here.
        Requires Manual Mode + Servo ON armed (arm_position()) and BOTH
        Follow (M211) and CT (M212) off - M501 excludes both, so a move
        requested while either owns the axes is simply never triggered.
        Non-blocking: poll read_status()['cmd_ack'] == the return value to
        know the PLC has accepted/started it (unlike the CT engine's
        Ct_Ack, this handshake only acks on an actual successful trigger -
        see section 15's Cmd_Ack placement inside the gated IF)."""
        if not self._connected:
            return None
        wire = self.model_to_wire(model_deg6)
        regs = []
        for v in wire:
            regs += enc_float32(v, self.word_order)
        self._write_regs(self.target_base, regs)
        self._wr_dint(_T['SPEED'], int(max(1, min(100, speed_pct))))
        self._wr_dint(_T['ACCEL'], int(max(1, min(100, accel_pct))))
        self._wr_dint(_T['DECEL'], int(max(1, min(100, decel_pct))))
        self._wr_dint(_T['MOVETYPE'], int(move_type))
        self._seq = (self._seq + 1) & 0x7FFFFFFF
        self._wr_dint(_T['SEQ'], self._seq)
        self._wr_d124(_B['START'], True)        # D124.1 Start Move Request
        self.tick_heartbeat()
        if self.sim:
            # loopback: pretend the servo reached the target instantly and
            # acked this Cmd_Seq
            for i in range(NUM_JOINTS * 2):
                self._sim_regs[self.status_base + i] = self._sim_regs.get(self.target_base + i, 0)
            ack_regs = enc_dint(self._seq, self.word_order)
            for i, v in enumerate(ack_regs):
                self._sim_regs[self.status_base + _S['ACK'] * 2 + i] = v
        return self._seq

    def clear_ff(self):
        """Zero the whole feed-forward block (trajectory done / follow off).
        The PLC treats FF=0 as 'no feed-forward' and falls back to pure-P."""
        if self._connected:
            self._write_regs(self.target_base + _T['FFJ1'] * 2,
                             [0] * (NUM_JOINTS * 2))

    def set_ct_pattern(self, value):
        """v1.1 motion-phase flag, reusing the CT engine's per-axis pattern
        registers (D156-166): 3 = trajectory in progress (PLC v1.1 Follow
        keeps the axes creeping through the direction deadband instead of
        stopping between streamed points), 0 = trajectory finished (normal
        stop + settle). Writes all six axes in one transaction; skips the
        bus write when the value hasn't changed."""
        if not self._connected or value == self._pattern_last:
            return
        regs = []
        for _ in range(NUM_JOINTS):
            regs += enc_dint(value, self.word_order)
        if self._write_regs(CT_PATTERN_ADDR, regs):
            self._pattern_last = value

    # ---- v1.3: Continuous-Trajectory positioning (ladder section 22) --------
    # Port of the proven CT engine from Modbus_Robot_v2_5.ct_run_block. Sends a
    # whole trajectory as point-by-point continuous positioning: each waypoint
    # is loaded into a positioning-data slot with per-axis pattern 3 (H C001
    # continuous flow); the last point gets pattern 0 (stop). The module then
    # flows through the table building its own smooth velocity profile in
    # hardware -> no per-tick streaming, no jog-mode jitter.
    def ct_owner(self, on):
        """Claim/release CT ownership (D124.6 / M212). While ON the PLC blocks
        the classic point_move trigger so the two can't fight."""
        return self._wr_d124(_B['CT'], on)

    def _ct_handshake(self, timeout=1.0):
        """Bump Ct_Seq and wait for the PLC to echo it in Ct_Ack."""
        self._ct_seq = (self._ct_seq + 1) & 0x7FFFFFFF
        self._write_regs(_CT['SEQ'], enc_dint(self._ct_seq, self.word_order))
        if self.sim:
            self._write_regs(_CT['ACK'], enc_dint(self._ct_seq, self.word_order))
            return True
        t0 = time.time()
        while time.time() - t0 < timeout:
            r = self._read_regs(_CT['ACK'], 2)
            if r and dec_dint(r, self.word_order) == self._ct_seq:
                return True
            time.sleep(0.005)
        return False

    def ct_point(self, slot, pattern6, targ_model_deg6, speed_dps6):
        """Load ONE trajectory point (all 6 axes) into positioning slot `slot`.
        pattern6: per-axis 3=continuous / 0=stop. Angles reuse D100-D111."""
        if not self._connected:
            return False
        if isinstance(pattern6, int):
            pattern6 = [pattern6] * NUM_JOINTS
        wire = self.model_to_wire(targ_model_deg6)
        regs = []
        for d in wire:
            regs += enc_float32(d, self.word_order)
        self._write_regs(self.target_base, regs)              # D100-D111 (like point_move)
        self._write_regs(_CT['CMD'], enc_dint(1, self.word_order))
        self._write_regs(_CT['SLOT'], enc_dint(int(slot), self.word_order))
        pregs = []
        for p in pattern6:
            pregs += enc_dint(3 if p else 0, self.word_order)
        self._write_regs(_CT['PATTERN'], pregs)
        sregs = []
        for v in speed_dps6:
            sregs += enc_dint(max(1, int(round(max(v, _CT_MIN_SPEED_DPS) * _CT_SPD_SCALE))),
                              self.word_order)
        self._write_regs(_CT['SPEED'], sregs)
        return self._ct_handshake()

    def ct_arm(self):
        """Start all 6 axes flowing through their tables from data No.1.
        Returns False if the handshake itself fails OR the ladder's arm/
        start gate refused the start (Ct_Start_OK == 0, D182-183) - Ct_Ack
        alone acks unconditionally even on a refused start (ladder section
        22), so it cannot be trusted by itself to mean the axes moved."""
        if not self._connected:
            return False
        self._write_regs(_CT['CMD'], enc_dint(2, self.word_order))
        if not self._ct_handshake():
            return False
        if self.sim:
            return True
        r = self._read_regs(_CT['START_OK'], 2)
        return bool(r) and dec_dint(r, self.word_order) == 1

    def ct_run_trajectory(self, waypoints_model, seg_times, start_model_deg6):
        """Load a whole trajectory as a CT block and start it. waypoints_model:
        list of [6 deg] model-frame points (excluding the start). seg_times:
        matching list of per-segment durations (s) from time_from_start deltas.
        Per-axis per-segment speed = |dtheta|/dt so the 6 axes finish each
        segment together. BLOCKING (handshake per point) -> call off the UI
        thread. Returns wire-frame final target (for done-detection)."""
        if not self._connected or not waypoints_model:
            return None
        n = len(waypoints_model)
        if n > _CT_MAX_SLOTS:
            raise ValueError(f"CT block needs {n} slots > {_CT_MAX_SLOTS}; "
                             f"downsample the trajectory further")
        self.ct_owner(True)
        prev = list(start_model_deg6)
        for k, wp in enumerate(waypoints_model):
            dt = max(1e-3, seg_times[k])
            speed = [abs(wp[j] - prev[j]) / dt for j in range(NUM_JOINTS)]
            pattern6 = [0] * NUM_JOINTS if k == n - 1 else [3] * NUM_JOINTS
            self.ct_point(k + 1, pattern6, wp, speed)
            prev = list(wp)
        self._ct_final = self.model_to_wire(waypoints_model[-1])
        if not self.ct_arm():
            # gate refused the start (or handshake failed) - see ct_arm().
            # Clear the pending target so ct_done() doesn't wait forever
            # for a move that never began.
            self._ct_final = None
            return None
        return self._ct_final

    def ct_done(self, tol_deg=0.1):
        """True once the servo has reached the CT block's final target."""
        if self._ct_final is None:
            return True
        st = self.read_status()
        if not st:
            return False
        return all(abs(a - f) <= tol_deg
                   for a, f in zip(st['actual_wire_deg'], self._ct_final))

    def ct_stop(self):
        """Abort a CT block: normal STOP + release ownership."""
        self.stop()
        self._ct_final = None
        return self.ct_owner(False)

    def read_regs(self, address, count):
        """Public raw register read (used by the register monitor table)."""
        return self._read_regs(address, count)

    def read_word(self, addr):
        r = self._read_regs(addr, 1)
        return None if r is None else r[0]

    def read_status(self):
        """-> dict(actual_model_deg, actual_wire_deg, status, alarm, cmd_ack) or None."""
        regs = self._read_regs(self.status_base, (_S['SCAN_CTR'] + 1) * 2)
        if regs is None:
            return None
        wire = [dec_float32(regs[i * 2:i * 2 + 2], self.word_order)
                for i in range(NUM_JOINTS)]
        status = dec_dint(regs[_S['STATUS'] * 2:_S['STATUS'] * 2 + 2], self.word_order)
        alarm = dec_dint(regs[_S['ALARM'] * 2:_S['ALARM'] * 2 + 2], self.word_order)
        cmd_ack = dec_dint(regs[_S['ACK'] * 2:_S['ACK'] * 2 + 2], self.word_order)
        if self.sim:
            status, alarm = 0b1111, 0    # Module Ready, Servo ON, Forced Stop Released, Manual Mode
        return {
            'actual_wire_deg': wire,
            'actual_model_deg': self.wire_to_model(wire),
            'status': status,
            'alarm': alarm,
            'cmd_ack': cmd_ack,
        }

    # Status_Word bits (Plc_ST_v1_1.txt D212, section around line 268) that
    # the CT engine's Ct_Cmd=2 arm/start gate requires (section 22:
    # "IF M210 AND M320 AND M330 AND U1\G5951.0 AND NOT M_JOG_Active").
    # Ct_Ack is echoed unconditionally regardless of this gate (Ct_Ack :=
    # Ct_Seq sits outside the inner IF), so a failed gate looks identical to
    # success on the handshake alone - the servo just never gets the start
    # pulse. Check these bits explicitly instead of trusting the handshake.
    _CT_GATE_BITS = [
        (0, True,  "Module Ready"),
        (1, True,  "Servo ON"),
        (2, True,  "Forced Stop Released"),
        (3, True,  "Manual Mode"),
        (7, False, "JOG Active"),
    ]

    def ct_arm_ready(self, st=None):
        """-> (ok, [missing condition names]) against the CT engine's
        Ct_Cmd=2 gate. Call before arming/starting a CT block - see
        _CT_GATE_BITS."""
        st = st if st is not None else self.read_status()
        if st is None:
            return False, ["cannot read PLC status"]
        bits = st['status']
        missing = [name for i, want, name in self._CT_GATE_BITS
                  if bool(bits & (1 << i)) != want]
        return not missing, missing


# ═══════════════════════════════════════════════════════════════
# ROS node: joint_states + controller setpoint taps, MoveIt jog client
# ═══════════════════════════════════════════════════════════════
class Bridge(QObject):
    joint_state = pyqtSignal(dict)      # {joint name: rad}
    tip_pose = pyqtSignal(dict)         # {'pos': [x,y,z] m, 'euler': [rx,ry,rz] rad}
    jog_done = pyqtSignal(bool, str)
    mg_ready = pyqtSignal(bool)
    ct_result = pyqtSignal(bool, str)   # v1.3: CT block outcome, from the worker thread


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

        self._move_client = ActionClient(self, MoveGroup, 'move_action')
        self._ik_client = self.create_client(GetPositionIK, 'compute_ik')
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
        plan = []
        for p in jt.points:
            pos = [float(p.positions[o]) for o in order]
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            plan.append((pos, t))
        with self._lock:
            self._plan = plan

    def latest_plan(self):
        """-> list of ([6 rad], t_s) or None (last planned trajectory)."""
        with self._lock:
            return list(self._plan) if self._plan else None

    def current_joints(self):
        with self._lock:
            if len(self._joint_pos) < NUM_JOINTS:
                return None
            return [self._joint_pos[n] for n in JOINT_NAMES]

    def move_to_joints(self, target_rad, velocity_scale):
        """Plan+execute an absolute joint-space goal. Used by 'Sync Sim ->
        Servo' (passes the servo's actual position) and by the jog-settle
        resync after a direct-to-PLC joint jog (see MainWindow._jog /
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
# Single-page GUI: PLC panel on top, jog table below
# ═══════════════════════════════════════════════════════════════
class HoldButton(QPushButton):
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
    """Live PLC register monitor - same rows/columns as the previous GUI.
    Raw = value as-is at the register; Value = model-side degrees
    ((raw - offset)/dir) annotated with the x1 / x-1 direction."""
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
        self._follow = False
        self._tick_n = 0
        self._last_cmd_deg = None        # last positions streamed to the PLC [deg]*6
        self._logging = False            # motion-analysis capture active
        self._log_rows = []              # accumulated CSV rows while logging
        self._log_t0 = 0.0               # log start time (common timeline origin)
        self._ct_mode = False            # v1.3: CT positioning mode (vs Follow)
        self._ct_running = False         # v1.3: a CT block is executing on a worker thread
        self._prev_moving = False        # v1.3: previous-tick motion state (edge detect)
        self._jog_target_deg = None      # joint jog: pending point_move target (model deg)
        self._jog_t0 = 0.0                # joint jog: when the pending move was sent
        self.setWindowTitle("robot_mitsu jog + PLC mirror  v1.3 (CT position mode)  [demo.launch.py]")

        node.bridge.joint_state.connect(self._on_joint_state)
        node.bridge.tip_pose.connect(self._on_tip_pose)
        node.bridge.jog_done.connect(self._on_jog_done)
        node.bridge.mg_ready.connect(self._on_mg_ready)
        node.bridge.ct_result.connect(self._on_ct_result)

        # single page, split LEFT (PLC + register monitor) | RIGHT (jog)
        central = QWidget()
        h = QHBoxLayout(central)
        lw = QWidget()
        left = QVBoxLayout(lw)
        left.setContentsMargins(0, 0, 0, 0)
        left.addWidget(self._build_plc_group())
        self.reg_table = PlcRegisterTable()
        left.addWidget(self.reg_table, 1)
        h.addWidget(lw, 3)
        rw = QWidget()
        right = QVBoxLayout(rw)
        right.setContentsMargins(0, 0, 0, 0)
        right.addWidget(self._build_jog_group())
        right.addWidget(self._build_cartesian_group())
        right.addStretch()
        h.addWidget(rw, 2)
        self.setCentralWidget(central)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self._mg_led = QLabel("move_group: ?")
        self.status.addPermanentWidget(self._mg_led)

        # Size the window to the minimum both dimensions actually need - the
        # register table now reports a real minimumHeight (all rows, no
        # internal scrollbar), so adjustSize() alone gives the true minimum
        # with nothing cut off and nothing to scroll.
        self.adjustSize()

        # servo mirror pump (GUI thread owns all Modbus traffic)
        self._stream_timer = QTimer(self)
        self._stream_timer.setInterval(int(1000 / STREAM_HZ))
        self._stream_timer.timeout.connect(self._stream_tick)

        # joint jog settle-detect: after a direct-to-PLC point_move, poll
        # until the servo reaches the target (or times out) then resync
        # sim/RViz once via _sync_sim_to_servo - see _jog / _jog_settle_tick
        self._jog_settle_timer = QTimer(self)
        self._jog_settle_timer.setInterval(100)
        self._jog_settle_timer.timeout.connect(self._jog_settle_tick)

    # ---- PLC panel ---------------------------------------------------------
    def _build_plc_group(self):
        box = QGroupBox("PLC  (Modbus TCP)")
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
        self.follow_check = QCheckBox("Enable Follow (servo mirrors Execute)")
        self.follow_check.setEnabled(False)
        self.follow_check.toggled.connect(self._on_follow_toggled)
        r2.addWidget(self.follow_check)
        # v1.3: CT positioning mode - on Execute, replay the planned trajectory
        # as a point-by-point continuous-trajectory block (smooth, no jog jitter)
        self.ct_check = QCheckBox("CT position mode")
        self.ct_check.setToolTip(
            "On Plan+Execute in RViz, send the planned trajectory to the PLC as a\n"
            "continuous-trajectory positioning block (Ct_Pattern flow) instead of\n"
            "Follow streaming. The module builds its own smooth profile in hardware.")
        self.ct_check.setEnabled(False)
        self.ct_check.toggled.connect(self._on_ct_toggled)
        r2.addWidget(self.ct_check)
        # v1.3: explicit trigger - send the LAST planned path to the robot as a
        # CT block. More reliable than auto motion-edge detection (which fails
        # when the mock controller_state omits velocities).
        self.ct_run_btn = QPushButton("▶ Run planned path (CT)")
        self.ct_run_btn.setToolTip(
            "Replay the last RViz-planned trajectory on the real robot as a\n"
            "continuous-trajectory positioning block. Press Plan in RViz first.")
        self.ct_run_btn.setEnabled(False)
        self.ct_run_btn.clicked.connect(self._on_ct_run_clicked)
        r2.addWidget(self.ct_run_btn)
        self.sync_btn = QPushButton("⟲ Sync Sim → Servo")
        self.sync_btn.setToolTip(
            "Move the sim (RViz/MoveIt) to match the servo's actual position.\n"
            "Runs once automatically right after Connect; press anytime to re-sync\n"
            "(e.g. if the real robot was jogged from elsewhere).")
        self.sync_btn.setEnabled(False)
        self.sync_btn.clicked.connect(self._sync_sim_to_servo)
        r2.addWidget(self.sync_btn)
        r2.addStretch()
        g.addLayout(r2)

        r2b = QHBoxLayout()
        r2b.addWidget(QLabel("Follow max:"))
        self.tune_fmax = QSpinBox()
        self.tune_fmax.setRange(1, 100)
        self.tune_fmax.setValue(20)
        self.tune_fmax.setSuffix(" %")
        r2b.addWidget(self.tune_fmax)
        r2b.addWidget(QLabel("Kp:"))
        self.tune_kp = QDoubleSpinBox()
        self.tune_kp.setRange(0.1, 200.0)
        self.tune_kp.setValue(2.0)
        self.tune_kp.setDecimals(1)
        r2b.addWidget(self.tune_kp)
        self.tune_btn = QPushButton("Apply")
        self.tune_btn.setEnabled(False)
        self.tune_btn.clicked.connect(
            lambda: self.plc and self.plc.set_tuning(self.tune_fmax.value(),
                                                     self.tune_kp.value()))
        r2b.addWidget(self.tune_btn)
        self.stop_btn = QPushButton("■ Stop")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self._on_stop)
        r2b.addWidget(self.stop_btn)
        self.reset_btn = QPushButton("Reset Alarm")
        self.reset_btn.setEnabled(False)
        self.reset_btn.clicked.connect(lambda: self.plc and self.plc.reset_alarm())
        r2b.addWidget(self.reset_btn)
        # motion-analysis log: MoveIt plan (pos/vel/acc) + cmd sent + actual read
        self.log_btn = QPushButton("● Start Log")
        self.log_btn.setEnabled(False)
        self.log_btn.clicked.connect(self._toggle_log)
        r2b.addWidget(self.log_btn)
        r2b.addStretch()
        g.addLayout(r2b)

        # per-joint direction inversion vs URDF (condition 4) - J2/J5 default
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
        self.src_lbl = QLabel("setpoint source: --")
        r4.addWidget(self.src_lbl)
        r4.addStretch()
        g.addLayout(r4)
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

    # ---- jog panel ----------------------------------------------------------
    def _build_jog_group(self):
        box = QGroupBox("Joint Jog  (เขียนตรงเข้า PLC point_move;  Sim จะ sync ตามหลังหยุดนิ่ง)")
        grid = QGridLayout(box)
        for col, hdr in enumerate(["Joint", "Sim (°)", "Servo (°)", "−  +"]):
            lbl = QLabel(f"<b>{hdr}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            grid.addWidget(lbl, 0, col)

        self.sim_lbls, self.servo_lbls = [], []
        for i, name in enumerate(JN):
            grid.addWidget(QLabel(name), i + 1, 0)
            s = QLabel("--")
            s.setAlignment(Qt.AlignCenter)
            s.setStyleSheet("font-size:15px;font-weight:bold;")
            grid.addWidget(s, i + 1, 1)
            self.sim_lbls.append(s)
            p = QLabel("--")
            p.setAlignment(Qt.AlignCenter)
            grid.addWidget(p, i + 1, 2)
            self.servo_lbls.append(p)

            row = QHBoxLayout()
            row.addWidget(HoldButton("−", lambda idx=i: self._jog(idx, -1)))
            row.addWidget(HoldButton("+", lambda idx=i: self._jog(idx, +1)))
            w = QWidget()
            w.setLayout(row)
            grid.addWidget(w, i + 1, 3)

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
        grid.addWidget(fw, NUM_JOINTS + 1, 0, 1, 4)
        return box

    def _jog(self, index, sign):
        """Joint jog +/- : writes straight to the PLC (classic point_move,
        ladder section 15) instead of going through MoveIt - no planning
        round-trip before the real robot moves, but also NO collision
        checking. Blocked while Follow/CT own the axes (the ladder's M501
        trigger excludes both M211 and M212, so a move requested during
        either would just never fire); sim/RViz is resynced once the servo
        settles (_jog_settle_tick), not on every tap."""
        if self.plc is None or not self.plc.connected:
            self.status.showMessage("Jog: PLC not connected", 3000)
            return
        if self._follow or self._ct_mode:
            QMessageBox.warning(
                self, "Jog blocked",
                "Turn off 'Enable Follow' / 'CT position mode' first.\n\n"
                "The PLC's positioning trigger (M501) is disabled while "
                "Follow (M211) or CT (M212) owns the axes, so a jog sent "
                "now would silently never move the robot.")
            return
        st = self.plc.read_status()
        if st is None:
            self.status.showMessage("Jog: cannot read PLC status", 3000)
            return
        lo, hi = JOINT_LIMITS[index]
        target = list(st['actual_model_deg'])
        target[index] = max(lo * RAD2DEG, min(hi * RAD2DEG,
                            target[index] + sign * self.step_spin.value()))
        self.plc.arm_position()          # ensure Manual Mode + Servo ON, Follow off
        if self.plc.point_move(target, speed_pct=self.speed_spin.value()) is None:
            self.status.showMessage("Jog: point_move failed to send", 3000)
            return
        self._jog_target_deg = target
        self._jog_t0 = time.time()
        if not self._jog_settle_timer.isActive():
            self._jog_settle_timer.start()

    def _jog_settle_tick(self):
        """Poll the servo while a joint-jog point_move is in flight; once it
        reaches the target (or JOG_SETTLE_TIMEOUT_S elapses) resync sim/RViz
        to match via the existing 'Sync Sim -> Servo' path."""
        if self.plc is None or not self.plc.connected or self._jog_target_deg is None:
            self._jog_settle_timer.stop()
            self._jog_target_deg = None
            return
        st = self.plc.read_status()
        settled = st is not None and all(
            abs(a - t) <= JOG_SETTLE_TOL_DEG
            for a, t in zip(st['actual_model_deg'], self._jog_target_deg))
        timed_out = time.time() - self._jog_t0 > JOG_SETTLE_TIMEOUT_S
        if settled or timed_out:
            self._jog_settle_timer.stop()
            self._jog_target_deg = None
            self._sync_sim_to_servo()

    # ---- Tool-tip (Cartesian) jog - industrial-teach-pendant style --------
    def _build_cartesian_group(self):
        box = QGroupBox("Tool Tip Jog  (world frame, ผ่าน IK + MoveIt)")
        grid = QGridLayout(box)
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
            v = QLabel("--")
            v.setAlignment(Qt.AlignCenter)
            v.setStyleSheet("font-size:14px;font-weight:bold;")
            grid.addWidget(v, row, 1)
            self.cart_lbls[key] = v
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
        fw = QWidget()
        fw.setLayout(foot)
        grid.addWidget(fw, row, 0, 1, 4)
        return box

    def _jog_cart(self, key, sign):
        vs = self.speed_spin.value() / 100.0
        if key in ('x', 'y', 'z'):
            self.node.jog_cartesian(key, sign * self.xyz_step_spin.value(), vs)
        else:
            self.node.jog_cartesian(key, sign * self.rot_step_spin.value() * DEG2RAD, vs)

    # ---- PLC actions --------------------------------------------------------
    def _on_connect(self):
        if self.plc is not None and self.plc.connected:
            self._set_follow(False)
            self._stream_timer.stop()
            self.plc.disconnect()
            self.plc = None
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
        self._stream_timer.start()
        self._apply_conn_ui(True, f"connected ({plc.backend})")
        # auto-sync once right after connecting, so Follow's sync guard
        # passes immediately instead of failing on the first attempt
        QTimer.singleShot(300, self._sync_sim_to_servo)

    def _apply_conn_ui(self, connected, msg):
        self.conn_led.setStyleSheet(
            f"color:{'#22aa44' if connected else '#cc3333'};font-size:16px;")
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        for w in (self.follow_check, self.tune_btn, self.stop_btn, self.reset_btn,
                 self.sync_btn, self.log_btn, self.ct_check, self.ct_run_btn):
            w.setEnabled(connected)
        if not connected:
            self.follow_check.setChecked(False)
            self.ct_check.setChecked(False)
            self._ct_mode = False
            self._ct_running = False
            if self._logging:
                self._toggle_log()          # flush any open log on disconnect
            for l in self.servo_lbls:
                l.setText("--")
            self.servo_lbl.setText("servo: --")
            self.alarm_lbl.setText("alarm: --")
            self.reg_table.clear_values()
        for w in (self.ip_edit, self.port_spin, self.unit_spin, self.mode_combo):
            w.setEnabled(not connected)
        self.status.showMessage(msg, 5000)

    def _sync_sim_to_servo(self):
        """Move the sim (via MoveIt) to the servo's current actual position -
        this is what lets Enable Follow's sync guard pass without manually
        jogging each joint by hand."""
        if self.plc is None or not self.plc.connected:
            return
        st = self.plc.read_status()
        if st is None:
            self.status.showMessage("Sync failed: cannot read PLC status", 5000)
            return
        target_rad = [d * DEG2RAD for d in st['actual_model_deg']]
        self.node.move_to_joints(target_rad, velocity_scale=0.3)
        self.status.showMessage("Syncing sim to servo position...", 3000)

    def _on_follow_toggled(self, on):
        if not on:
            self._set_follow(False)
            return
        if self._ct_mode:                       # Follow and CT are mutually exclusive
            self.follow_check.blockSignals(True)
            self.follow_check.setChecked(False)
            self.follow_check.blockSignals(False)
            QMessageBox.warning(self, "Cannot enable Follow",
                                "Turn off 'CT position mode' first.")
            return
        ok, why = self._can_arm_follow()
        if not ok:
            self.follow_check.blockSignals(True)
            self.follow_check.setChecked(False)
            self.follow_check.blockSignals(False)
            QMessageBox.warning(self, "Cannot enable Follow", why)
            return
        self._set_follow(True)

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
        if on and self.plc is not None and self.plc.connected:
            self.plc.arm_position()             # Manual + servo, Follow OFF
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

    def _can_arm_follow(self):
        if self.plc is None or not self.plc.connected:
            return False, "PLC not connected"
        desired, _, _, age = self.node.latest_desired()
        if desired is None:
            return False, ("No controller setpoint received yet.\n"
                           "demo.launch.py must be running (mock controller).")
        st = self.plc.read_status()
        if st is None:
            return False, "Cannot read PLC status"
        # refuse to arm if sim and servo disagree - otherwise the servo would
        # snap-jump to the sim pose the moment Follow engages
        sim_deg = [q * RAD2DEG for q in desired]
        diffs = [abs(sim_deg[i] - st['actual_model_deg'][i]) for i in range(NUM_JOINTS)]
        worst = max(range(NUM_JOINTS), key=lambda i: diffs[i])
        if diffs[worst] > SYNC_TOL_DEG:
            return False, (f"Sim/servo mismatch: {JN[worst]} differs "
                           f"{diffs[worst]:.1f}° (> {SYNC_TOL_DEG}°).\n"
                           f"Jog the sim to match the robot (or vice versa) first.")
        return True, ""

    def _set_follow(self, on):
        self._follow = on
        if self.plc is not None and self.plc.connected:
            if on:
                self.plc.arm_follow()
            else:
                self.plc.set_ct_pattern(0)
                self.plc.follow_enable(False)
        # freeze direction config while motion is possible
        for cb in self.invert_checks:
            cb.setEnabled(not on)
        self.follow_check.blockSignals(True)
        self.follow_check.setChecked(on)
        self.follow_check.blockSignals(False)

    def _on_stop(self):
        if self.plc is not None:
            self.plc.stop()
        self._set_follow(False)
        self.status.showMessage("STOP sent, Follow disabled", 5000)

    def _on_invert(self, idx, on):
        if self.plc is not None:
            self.plc.invert[idx] = on

    # ---- v1.3: CT positioning block ------------------------------------------
    def _plan_to_ct(self, plan):
        """Convert a captured plan [([6 rad], t_s)] into
        (start_deg6, waypoints_deg[], seg_times_s[]) for a CT block, downsampled
        to <= _CT_MAX_SLOTS points while preserving segment timing."""
        pts = [([p * RAD2DEG for p in pos], t) for pos, t in plan]
        if len(pts) < 2:
            return None
        start = pts[0][0]
        rest = pts[1:]
        if len(rest) > _CT_MAX_SLOTS:
            step = math.ceil(len(rest) / _CT_MAX_SLOTS)
            kept = rest[::step]
            if kept[-1] is not rest[-1]:
                kept.append(rest[-1])          # always keep the true endpoint
            rest = kept
        waypoints, seg_times, prev_t = [], [], pts[0][1]
        for pos, t in rest:
            waypoints.append(pos)
            seg_times.append(max(1e-3, t - prev_t))
            prev_t = t
        return start, waypoints, seg_times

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
            QMessageBox.warning(self, "CT run",
                                "No planned path captured.\n"
                                "Press Plan in RViz first (publishes /display_planned_path).")
            return
        conv = self._plan_to_ct(plan)
        if conv is None:
            self.status.showMessage("CT: plan too short (<2 points)", 5000)
            return
        # Block (don't just warn) if the ladder's Ct_Cmd=2 arm/start gate
        # isn't satisfied: the PLC ACKs the handshake unconditionally even
        # when this gate blocks the actual axis start, so a bad gate looks
        # like a successful run that just never moves (see ct_arm_ready).
        ok, missing = self.plc.ct_arm_ready() if self.plc is not None else (False, ["PLC not connected"])
        if not ok:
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
            plc.arm_position()
            final = plc.ct_run_trajectory(waypoints, seg_times, start)
            if final is None:
                # ct_arm() reported the gate refused the start (Ct_Start_OK
                # == 0) or the handshake itself failed - the axes never
                # moved even though nothing "errored". Re-check the gate to
                # report which condition is at fault right now.
                ok, missing = plc.ct_arm_ready()
                reason = ("PLC status changed before start" if ok else
                         ", ".join(missing))
                self.node.bridge.ct_result.emit(
                    False, f"CT block REFUSED by PLC - missing: {reason}")
                return
            timeout = sum(seg_times) + 5.0
            t0 = time.time()
            while time.time() - t0 < timeout:
                if plc is not self.plc or not plc.connected or not self._ct_mode:
                    break
                if plc.ct_done():
                    break
                time.sleep(0.05)
            plc.ct_owner(False)
            self.node.bridge.ct_result.emit(True, f"CT block done ({len(waypoints)} pts)")
        except Exception as e:                # noqa: BLE001 - surface any PLC error
            plc.last_error = str(e)
            self.node.bridge.ct_result.emit(False, f"CT block error: {e}")
        finally:
            self._ct_running = False

    # ---- 50 Hz mirror pump ---------------------------------------------------
    def _stream_tick(self):
        if self.plc is None or not self.plc.connected:
            return
        self._tick_n += 1

        # MoveIt setpoint (pos rad, vel rad/s, acc rad/s^2) - fetched every
        # tick so both the Follow stream and the logger see the same value.
        desired, vel, acc, age = self.node.latest_desired()
        if self._follow:
            if desired is not None and age < SOURCE_STALE_S:
                self.plc.set_ct_pattern(3)
                cmd_deg = [q * RAD2DEG for q in desired]
                self.plc.stream_point(cmd_deg, [v * RAD2DEG for v in vel])
                self._last_cmd_deg = cmd_deg          # what actually went on the wire
                self.src_lbl.setText(f"setpoint source: controller_state ({age*1000:.0f} ms)")
            else:
                self.plc.set_ct_pattern(0)
                # stale feed: stop writing so the PLC watchdog halts Follow
                self.src_lbl.setText("setpoint source: STALE - not streaming")
        elif self._ct_mode:
            # v1.3: CT block is fired by the explicit "Run planned path" button
            # (auto motion-edge detection was unreliable when the mock
            # controller_state omits velocities). Show plan/run status here.
            plan = self.node.latest_plan()
            npts = len(plan) if plan else 0
            if self._ct_running:
                self.src_lbl.setText("CT: running block on robot...")
            elif npts:
                self.src_lbl.setText(f"CT mode - plan ready ({npts} pts), press ▶ Run")
            else:
                self.src_lbl.setText("CT mode - no plan yet (press Plan in RViz)")

        if self._tick_n % 5 == 0:      # 10 Hz feedback readout
            st = self.plc.read_status()
            if st is None:
                return
            for i, l in enumerate(self.servo_lbls):
                l.setText(f"{st['actual_model_deg'][i]:+7.2f}")
            self.servo_lbl.setText(
                f"servo: {'ON' if st['status'] & 0b10 else 'off'}")
            alarm = st['alarm']
            self.alarm_lbl.setText(f"alarm: {alarm if alarm else 'none'}")
            self.alarm_lbl.setStyleSheet(
                "color:#cc3333;font-weight:bold;" if alarm else "")
            if alarm and self._follow:
                self._set_follow(False)
                self.status.showMessage(f"PLC alarm {alarm} - Follow disabled", 8000)
            # single-timeline log row: MoveIt plan (pos/vel/acc) + commanded
            # (sent to PLC) + actual (read back), all sampled at this instant.
            if self._logging:
                self._log_sample(desired, vel, acc, age, st)

        if self._tick_n % 10 == 0:     # 5 Hz register-map monitor refresh
            self.reg_table.refresh(self.plc)

    # ---- motion-analysis logging ----------------------------------------------
    _LOG_HDR = (["t_s", "age_ms"]
                + [f"j{n}_{k}" for n in range(1, NUM_JOINTS + 1)
                   for k in ("des_pos_deg", "des_vel_dps", "des_acc_dps2",
                             "cmd_pos_deg", "act_pos_deg")])

    def _log_sample(self, desired, vel, acc, age, st):
        """One row on a single timeline: MoveIt plan (pos/vel/acc, converted
        rad->deg), the position streamed to the PLC (cmd), and the position
        read back from the servo (act). Called at the 10 Hz status cadence so
        every row's actual reading is fresh."""
        t = time.time() - self._log_t0
        des = [d * RAD2DEG for d in desired] if desired else [float('nan')] * NUM_JOINTS
        vd = [v * RAD2DEG for v in vel] if desired else [float('nan')] * NUM_JOINTS
        ad = [a * RAD2DEG for a in acc] if desired else [float('nan')] * NUM_JOINTS
        cmd = self._last_cmd_deg or [float('nan')] * NUM_JOINTS
        act = st['actual_model_deg']
        row = [round(t, 4), round(age * 1000.0, 1)]
        for i in range(NUM_JOINTS):
            row += [round(des[i], 4), round(vd[i], 4), round(ad[i], 4),
                    round(cmd[i], 4), round(act[i], 4)]
        self._log_rows.append(row)

    def _toggle_log(self):
        if not self._logging:
            self._log_rows = []
            self._log_t0 = time.time()
            self._logging = True
            self.log_btn.setText("■ Stop Log")
            self.log_btn.setStyleSheet("color:#cc3333;font-weight:bold;")
            self.status.showMessage("Logging motion... (Execute a move in RViz)", 4000)
            return
        # stop + flush to CSV
        self._logging = False
        self.log_btn.setText("● Start Log")
        self.log_btn.setStyleSheet("")
        if not self._log_rows:
            self.status.showMessage("Log stopped - no rows captured", 5000)
            return
        d = os.path.join(os.getcwd(), "motion_logs")
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, datetime.now().strftime("motion_%Y%m%d_%H%M%S.csv"))
        try:
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(self._LOG_HDR)
                w.writerows(self._log_rows)
            self.status.showMessage(f"Saved {len(self._log_rows)} rows -> {path}", 10000)
        except OSError as e:
            self.status.showMessage(f"Log save failed: {e}", 8000)

    # ---- feedback slots --------------------------------------------------------
    def _on_ct_result(self, ok, msg):
        self.status.showMessage(("CT OK: " if ok else "CT FAILED: ") + msg,
                                8000 if ok else 12000)
        if not ok:
            QMessageBox.warning(self, "CT block did not run", msg)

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
        win._set_follow(False)
        win.plc.disconnect()
    executor.shutdown()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
