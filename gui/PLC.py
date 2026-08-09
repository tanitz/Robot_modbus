#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/PLC.py — PLC (Modbus TCP) connection layer + register table widget.

Split out of plc_gui_v1_3.py (v1.3, CT position mode). Contains:
  * Modbus register encode/decode helpers (DINT / Float32, word order)
  * The full register map (_T/_S/_B/_CT + CT_PATTERN_ADDR)
  * PlcServo — the Modbus TCP client: D124 gate sequence, Follow streaming
    with velocity feed-forward, classic point_move (ladder section 15) and
    the v1.3 Continuous-Trajectory positioning engine (ladder section 22)
  * PlcRegisterTable — the live register monitor widget
  * Shared joint constants (NUM_JOINTS, JOINT_NAMES, JOINT_LIMITS, ...)

DO NOT re-enable any J3/J5 register swapping here - that was a confirmed
misdiagnosis bug (registers map straight through; only the per-joint
direction sign differs).
"""

import math
import struct
import threading
import time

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

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QWidget, QGroupBox, QVBoxLayout, QGridLayout, QLabel, QPushButton,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView,
)

# ---- global UI scale (auto-fit to the real screen; see gui_main.main) ------
# One factor drives every hard-coded pixel size + px font across the GUI so a
# UI laid out for a 21" desktop shrinks onto a 10.1" panel. main() reads the
# actual screen and calls set_ui_scale() BEFORE any widget is built, so sx()/
# fpx() below return already-scaled values at construction time.
UI_SCALE = 1.0


def set_ui_scale(f):
    global UI_SCALE
    UI_SCALE = max(0.4, min(1.5, float(f)))
    return UI_SCALE


def sx(n):
    """Scale a pixel dimension by UI_SCALE (>=1 so nothing collapses to 0)."""
    return max(1, int(round(n * UI_SCALE)))


def fpx(n):
    """Scale a stylesheet font-size (px), floored so text stays legible."""
    return max(7, int(round(n * UI_SCALE)))


# ---- shared joint constants (used by Jog_controll.py and gui_main.py too) --
RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0
NUM_JOINTS = 6
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
JN = ["J1", "J2", "J3", "J4", "J5", "J6"]
# must match the Setup-Assistant-era URDF <limit> values (radians)
JOINT_LIMITS = [
    (-3.2289, 3.2289),
    (-1.3265, 1.0472),
    (-3.8397, 2.6180),   # joint3 upper: 132deg -> 150deg (2026-08-01)
    (-6.2832, 6.2832),
    (-2.1817, 2.1817),
    (-6.2832, 6.2832),
]

# Per-joint direction vs URDF: servo J2 and J5 run opposite to the URDF
# convention (matches the proven reference GUI's dir=[1,-1,1,1,-1,1]).
# Adjustable live from the UI checkboxes (while Follow is off).
DEFAULT_INVERT = [False, True, False, True, True, True]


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
_B = dict(SERVO=0, START=1, STOP=2, RESET=3, MODE=4, FOLLOW=5, CT=6,
          PAUSE=7, RESUME=8)            # v3.0 ladder section 25 (Plc_ST_v3_0)
CT_PATTERN_ADDR = 156               # Ct_Pattern_1..6, 6 DINTs D156-D167

# v1.3: Continuous-Trajectory engine registers (ladder section 22), absolute
# D-addresses. The point's 6 joint angles reuse the point_move regs D100-D111.
_CT = dict(CMD=150, SEQ=152, SLOT=154, PATTERN=156, SPEED=168, ACK=180, START_OK=182)
_CT_SPD_SCALE = 60000.0             # [Da.8] seg speed = deg/s * 60000 (-> 1e-3 deg/min)
_CT_MAX_SLOTS = 99                  # positioning data No.1..99 usable
_CT_MIN_SPEED_DPS = 0.01            # floor so a near-stationary segment never gets speed 0

# v2.3: the servo's 100% reference speed, derived from the ladder itself
# ("Speed Scale Change v2.1": Common_Speed 100% = 2,000,000 command units)
# and the CT unit scale (1 deg/s = 60,000 CU). This makes Speed% mean the
# SAME thing on every path: jog/point_move let the ladder scale D112 by
# this max; CT blocks (cartesian jog / MOVEL) pace their segments so the
# bottleneck axis runs at pct% of this very same max.
SERVO_MAX_DPS = 2_000_000.0 / _CT_SPD_SCALE      # = 33.33 deg/s per axis


def set_servo_max_dps(dps):
    """Change the 100% reference speed used by ct_seg_times (PC-side only -
    nothing is written to the PLC; the CT engine receives raw per-segment
    speeds in CU, so raising this simply sends bigger Da.8 values). The
    servo's real ceiling is the Simple Motion [Pr.8] speed-limit parameter:
    segments asking for more than [Pr.8] are clamped (or error) in the
    module, so speeds beyond it won't actually run faster."""
    global SERVO_MAX_DPS
    SERVO_MAX_DPS = max(1.0, float(dps))


def ct_seg_times(pts_deg, start_deg, pct):
    """Per-segment durations for a CT block so that in every segment the
    BOTTLENECK axis (largest joint delta) runs at `pct`% of SERVO_MAX_DPS -
    i.e. Speed% keeps its ladder meaning ('% of servo max', like D112) on
    the CT path too. Returns a list matching pts_deg."""
    v = max(0.1, min(100.0, float(pct))) / 100.0 * SERVO_MAX_DPS
    times, prev = [], list(start_deg)
    for p in pts_deg:
        dmax = max(abs(p[j] - prev[j]) for j in range(NUM_JOINTS))
        times.append(max(1e-3, dmax / v))
        prev = list(p)
    return times


def ct_seg_times_cart(pts_deg, start_deg, nominal_s):
    """v2.6 Cartesian-jog pacing: per-segment durations for a CT block whose
    segments are EQUALLY spaced in Cartesian space (the jog line's waypoint
    spacing). Every segment nominally takes `nominal_s` seconds (= Cartesian
    spacing / the requested tool-tip speed, so the TIP moves at a constant
    mm/s or deg/s regardless of pose), stretched per segment whenever the
    nominal time would push any joint past SERVO_MAX_DPS - near a
    singularity the tip slows down instead of a joint over-speeding.
    Returns (times, peak_pct): times matches pts_deg; peak_pct is the
    block's fastest joint speed as % of SERVO_MAX_DPS, so the caller can
    keep D112/Common_Speed consistent with what the segments actually ask."""
    times, prev, peak = [], list(start_deg), 0.0
    for p in pts_deg:
        dmax = max(abs(p[j] - prev[j]) for j in range(NUM_JOINTS))
        t = max(1e-3, float(nominal_s), dmax / SERVO_MAX_DPS)
        times.append(t)
        peak = max(peak, dmax / t)
        prev = list(p)
    return times, max(1.0, min(100.0, 100.0 * peak / SERVO_MAX_DPS))

# _stream_tick (50 Hz) and joint Jog call PLC I/O straight from the Qt main
# thread (only the CT block runs it on a worker thread). pymodbus's own
# defaults (timeout=3, retries=3) let one stalled transaction block that
# thread for up to (retries+1) x timeout =~ 12 s - with no repaint or
# close-event processing - which reads as a full GUI freeze during any PLC/
# network hiccup. Keep both small so a stalled call costs at most one short
# stutter instead of a multi-second (or repeated) freeze.
MODBUS_TIMEOUT_S = 0.3
MODBUS_RETRIES = 0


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
        self._mode = None                # 'position'/'follow'/'ct' - which gate sequence
                                          # is currently armed on the PLC, so arm_position()
                                          # can skip redundant re-writes (see arm_position())
        self._jog_bits = 0               # shadow of D126 (continuous hold-to-jog, see jog_bit())
        self._lock = threading.Lock()
        self._sim_regs = {}
        self._sim_coils = {}            # v2.2: Y-coil loopback (digital I/O sim)
        self.last_error = ""
        self._last_target_deg = None     # model-frame target of the most recent
                                          # stream_point/point_move/CT waypoint,
                                          # for the motion-analysis log's "cmd" column
        self.event_log = None            # optional callable(event, detail) - the GUI
                                          # plugs its motion-analysis event logger in
                                          # here so CT comms (point loads, arm/start
                                          # gate, stream results) land on the same
                                          # timeline as the track/path pages
        self.last_ack_ms = None          # latency of the most recent Ct_Seq->Ct_Ack
                                          # handshake (ms), None until the first one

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
            self._cli = ModbusTcpClient(self.ip, port=self.port,
                                        timeout=MODBUS_TIMEOUT_S,
                                        retries=MODBUS_RETRIES)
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

    def _ev(self, event, detail=""):
        """Motion-analysis event hook - no-op unless the GUI attached its
        logger. Never lets a logging problem break a motion command."""
        cb = self.event_log
        if cb is not None:
            try:
                cb(event, detail)
            except Exception:
                pass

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
    def stop(self):
        """Pulse the STOP request (D124.2). The ladder acts on it and clears
        the REGISTER bit itself (section 13: `D124.2 := FALSE`), so clear the
        local shadow too - otherwise every later D124 write (servo/mode/
        follow toggles) would silently re-assert STOP and re-fire an axis
        stop pulse. v1.8: this shadow leak also had to be fixed for the held
        Cartesian jog, which STOPs on every button release."""
        ok = self._wr_d124(_B['STOP'], True)
        # v3.0: ladder section 13 also cancels a pause on STOP and clears
        # D124.7/.8 itself - clear those shadows too, or the next D124
        # write would silently re-assert a Pause Request on the PLC.
        self._d124 &= ~((1 << _B['STOP']) | (1 << _B['PAUSE']) | (1 << _B['RESUME']))
        return ok
    def reset_alarm(self):      return self._wr_d124(_B['RESET'], True)

    # ---- v3.0 pause/resume (ladder section 25) ----------------------------
    def pause_hold(self):
        """Freeze an in-flight move: set the Pause Request (D124.7, LEVEL).
        The ladder latches it, holds each moving axis's [Cd.180] stop bit
        until that axis decelerates, and reports back on the status word:
        bit 8 = pause latched (freezing), bit 9 = all axes stopped, the
        interrupted positioning is restartable. Only call while a move is
        actually running (ladder defers during a CT start-hold window; a
        pause latched with nothing moving makes resume a no-op)."""
        return self._wr_d124(_B['PAUSE'], True)
    
    def pause_off(self):
        """Freeze an in-flight move: set the Pause Request (D124.7, LEVEL).
        The ladder latches it, holds each moving axis's [Cd.180] stop bit
        until that axis decelerates, and reports back on the status word:
        bit 8 = pause latched (freezing), bit 9 = all axes stopped, the
        interrupted positioning is restartable. Only call while a move is
        actually running (ladder defers during a CT start-hold window; a
        pause latched with nothing moving makes resume a no-op)."""
        return self._wr_d124(_B['PAUSE'], False)
    
    def resume_on(self):
        return self._wr_d124(_B['RESUME'], True)
    
    def resume_off(self):
        return self._wr_d124(_B['RESUME'], False)

    def resume_move(self):
        """Resume a paused move: set Resume Request (D124.8). On its rising
        edge the ladder pulses [Cd.6] Restart (one scan) on the axes that
        were moving when the pause engaged, then clears BOTH request bits
        itself - so clear the local shadows here, like stop(). Call only
        when pause_state() reports ready=True (bit 9)."""
        ok = self._wr_d124(_B['RESUME'], True)
        self._d124 &= ~((1 << _B['PAUSE']) | (1 << _B['RESUME']))
        return ok

    def pause_state(self, st=None):
        """-> (latched, ready) from status-word bits 8/9, or (False, False)
        when the status read fails. SIM has no ladder: report an ideal
        instant freeze whenever the pause shadow bit is set."""
        if self.sim:
            on = bool(self._d124 & (1 << _B['PAUSE']))
            return on, on
        st = st if st is not None else self.read_status()
        if not st:
            return False, False
        bits = st['status']
        return bool(bits & (1 << 8)), bool(bits & (1 << 9))

    def jog_stop(self):
        # clear all D126 JOG bits; a leftover jog bit blocks the Follow gate
        self._jog_bits = 0
        return self._write_regs(self.jog_bits_addr, [0])

    def jog_speed(self, speed_pct):
        """Set Common_Speed (D112-113, 0-100%) - the SAME register
        point_move/CT use, also consumed as JOG speed (ladder section 7:
        DMOV(Common_Speed_Cmd, ...JOG speed) for all axes). Call once
        before/while a jog_bit() hold starts."""
        return self._wr_dint(_T['SPEED'], int(max(1, min(100, speed_pct))))

    def jog_bit(self, index, sign, on):
        """Set/clear ONE D126 continuous hold-to-jog bit (ladder sections
        2/7/8/9 - the module's native velocity-mode JOG, accelerates while
        held and decelerates on release, driven entirely in hardware with
        no PC-side re-triggering needed).

        `sign` is in MODEL frame (+1/-1, matches the UI's +/- buttons and
        JOINT_LIMITS convention) and gets translated to the physical WIRE
        bit via self.dir() - exactly like target writes - so an inverted
        axis's UI '+' still activates the correct physical D126 bit.
        D126 bit layout (Plc_ST_v1_1.txt D126 map): axis i's '+' is bit
        2*i, '-' is bit 2*i+1.

        This replaces repeatedly firing point_move() every JOG_REPEAT_MS
        while a button is held: each point_move is a discrete, complete
        accel-cruise-decel-to-a-full-stop move, so chaining them produced
        a stutter (full brake every ~150 ms) instead of continuous motion -
        see the jog-jerk report from 2026-07-07. JOG-bit mode has no such
        seam: motion is continuous for as long as the bit stays set."""
        wire_positive = (sign * self.dir()[index]) > 0
        bit = index * 2 + (0 if wire_positive else 1)
        if on:
            self._jog_bits |= (1 << bit)
        else:
            self._jog_bits &= ~(1 << bit)
        return self._write_regs(self.jog_bits_addr, [self._jog_bits & 0xFFFF])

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
        self._mode = 'follow'

    def arm_position(self, force=False):
        """v1.3: gate sequence for CT/positioning moves - like arm_follow but
        Follow is OFF (M501/CT positioning trigger requires NOT M211): clear
        jog bits -> Manual Mode -> servo on -> Follow OFF.

        Servo ON / Manual Mode / Follow-off are LEVEL bits (D124.0/.4/.5) -
        unlike Start Move/Stop/Reset Alarm (D124.1/.2/.3), the ladder never
        resets them on its own (see Plc_ST_v1_1.txt: only D124.1-3 have a
        matching `D124.x := FALSE` write-back). So once the PLC is confirmed
        armed for positioning, re-sending all 4 writes on every jog tap was
        pure Modbus round-trip overhead - skip them unless the mode actually
        changed (Follow/CT engaged, fresh connect) or force=True."""
        if not force and self._mode == 'position':
            return
        self.jog_stop()
        for bit, on in ((_B['FOLLOW'], False), (_B['MODE'], True), (_B['SERVO'], True)):
            if on:
                self._d124 |= (1 << bit)
            else:
                self._d124 &= ~(1 << bit)
        self._write_regs(self.cmd_bits_addr, [self._d124 & 0xFFFF])
        self._mode = 'position'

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
        self._last_target_deg = list(model_deg6)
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
        see section 15's Cmd_Ack placement inside the gated IF).

        J1-J6 target + Speed/Accel/Decel/MoveType/Cmd_Seq/Heartbeat (D100-
        D123) are contiguous target-block slots 0-11, so they go out as ONE
        Modbus write instead of 6 separate round trips - the PLC only reads
        this range (unlike D124.1, it never writes back into it), so batching
        is both faster and race-free (Cmd_Seq can never land before target).
        D124.1 (Start Move) is written on its own right after: the PLC
        auto-clears that bit once it triggers (Plc_ST_v1_1.txt:838), so
        unlike the level bits in arm_position() it must be re-sent every
        call - it cannot be skipped based on the cached shadow value."""
        if not self._connected:
            return None
        wire = self.model_to_wire(model_deg6)
        self._last_target_deg = list(model_deg6)
        self._seq = (self._seq + 1) & 0x7FFFFFFF
        self._hb = (self._hb + 1) & 0x7FFFFFFF
        regs = []
        for v in wire:
            regs += enc_float32(v, self.word_order)
        regs += enc_dint(int(max(1, min(100, speed_pct))), self.word_order)
        regs += enc_dint(int(max(1, min(100, accel_pct))), self.word_order)
        regs += enc_dint(int(max(1, min(100, decel_pct))), self.word_order)
        regs += enc_dint(int(move_type), self.word_order)
        regs += enc_dint(self._seq, self.word_order)
        regs += enc_dint(self._hb, self.word_order)
        self._write_regs(self.target_base, regs)   # D100-D123 in one transaction
        self._wr_d124(_B['START'], True)            # D124.1 Start Move Request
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
        the classic point_move trigger so the two can't fight.

        Releasing ALSO force-resets positioning-data slot #2's identifier
        back to non-continuous. Root cause (confirmed against
        Plc_ST_v1_1.txt:1268, Z0 := 10*(Ct_Slot-1) from base 6000/7000/../
        11000): classic point_move (ladder section 15, 'Positioning Data
        No.2') and the CT engine's Ct_Slot=2 are the SAME physical Simple
        Motion registers. ct_point() rewrites a slot's identifier/pattern
        word every time it loads one, but classic point_move never does -
        it only touches slot 2's speed+target fields. So any CT trajectory
        with >=2 waypoints leaves slot 2's identifier at 'continuous'
        (H0103) permanently; the NEXT jog lands on its near-zero-delta hold
        target, and because the identifier still says 'continuous' the
        Simple Motion module auto-flows into slot 3's stale leftover target
        - every axis twitches, and whichever axis's old slot-3 waypoint was
        furthest away jumps hard. Symptom reported/confirmed 2026-07-07:
        jogging J1 dragged J2-J6 along, J6 worst. Re-arming CT (ct_point)
        always rewrites the identifier it uses, so cleansing slot 2 here -
        the one moment CT is known to be done touching it - is sufficient;
        classic point_move never needs slot 3+, so nothing else can leak
        the same way."""
        if on:
            self._mode = 'ct'
        else:
            self.cleanse_slot2()
        return self._wr_d124(_B['CT'], on)

    def cleanse_slot2(self):
        """Force positioning-data slot #2's identifier to pattern=0 (stop)
        at the current actual position. Safe to call any time (writes a
        zero-delta target), and is the one-time fix for a PLC where an
        earlier CT run already left slot 2 stuck 'continuous' - toggle
        'CT position mode' on then off once (or call this directly) to
        apply it. See ct_owner() for the full mechanism."""
        if not self._connected:
            return False
        st = self.read_status()
        current = st['actual_model_deg'] if st else [0.0] * NUM_JOINTS
        return self.ct_point(2, 0, current, [1.0] * NUM_JOINTS)

    def _ct_handshake(self, timeout=1.0):
        """Bump Ct_Seq and wait for the PLC to echo it in Ct_Ack. Records
        the round-trip in self.last_ack_ms for the event log."""
        self._ct_seq = (self._ct_seq + 1) & 0x7FFFFFFF
        t0 = time.time()
        self._write_regs(_CT['SEQ'], enc_dint(self._ct_seq, self.word_order))
        if self.sim:
            self._write_regs(_CT['ACK'], enc_dint(self._ct_seq, self.word_order))
            self.last_ack_ms = 0.0
            return True
        while time.time() - t0 < timeout:
            r = self._read_regs(_CT['ACK'], 2)
            if r and dec_dint(r, self.word_order) == self._ct_seq:
                self.last_ack_ms = (time.time() - t0) * 1000.0
                return True
            time.sleep(0.005)
        self.last_ack_ms = (time.time() - t0) * 1000.0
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
        wr_ok = self._write_regs(self.target_base, regs)      # D100-D111 (like point_move)
        wr_ok &= self._write_regs(_CT['CMD'], enc_dint(1, self.word_order))
        wr_ok &= self._write_regs(_CT['SLOT'], enc_dint(int(slot), self.word_order))
        pregs = []
        for p in pattern6:
            pregs += enc_dint(3 if p else 0, self.word_order)
        wr_ok &= self._write_regs(_CT['PATTERN'], pregs)
        sregs = []
        for v in speed_dps6:
            sregs += enc_dint(max(1, int(round(max(v, _CT_MIN_SPEED_DPS) * _CT_SPD_SCALE))),
                              self.word_order)
        wr_ok &= self._write_regs(_CT['SPEED'], sregs)
        ok = self._ct_handshake()
        self._ev('ct_point',
                 f"slot={slot} pat={pattern6[0]} wr_ok={int(bool(wr_ok))} "
                 f"ack_ok={int(ok)} ack_ms={self.last_ack_ms:.0f} "
                 f"spd_max_dps={max(speed_dps6):.2f}")
        return ok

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
            self._ev('ct_arm', f"ack_ok=0 ack_ms={self.last_ack_ms:.0f}")
            return False
        if self.sim:
            self._ev('ct_arm', "ack_ok=1 start_ok=1 gate=sim")
            return True
        r = self._read_regs(_CT['START_OK'], 2)
        start_ok = dec_dint(r, self.word_order) if r else None
        # one extra status read per block: snapshot the arm/start gate bits
        # the ladder checked, so a refused/ignored start is attributable
        gate_ok, missing = self.ct_arm_ready()
        self._ev('ct_arm',
                 f"ack_ok=1 ack_ms={self.last_ack_ms:.0f} start_ok={start_ok} "
                 f"gate_ok={int(gate_ok)}"
                 + (f" missing={'|'.join(missing)}" if missing else ""))
        return start_ok == 1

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
        if n > _CT_MAX_SLOTS - 1:              # slot n+1 = guard terminator
            raise ValueError(f"CT block needs {n}+guard slots > {_CT_MAX_SLOTS}; "
                             f"downsample the trajectory further")
        self._ev('ct_block_start', f"n={n} plan_s={sum(seg_times):.2f}")
        self.ct_owner(True)
        prev = list(start_model_deg6)
        speed = [1.0] * NUM_JOINTS
        for k, wp in enumerate(waypoints_model):
            dt = max(1e-3, seg_times[k])
            speed = [abs(wp[j] - prev[j]) / dt for j in range(NUM_JOINTS)]
            pattern6 = [0] * NUM_JOINTS if k == n - 1 else [3] * NUM_JOINTS
            self.ct_point(k + 1, pattern6, wp, speed)
            prev = list(wp)
        # guard slot: second terminator at the same final target (see
        # ct_jog_stream) so a stale-identifier overrun stops at the goal.
        self.ct_point(n + 1, 0, waypoints_model[-1], speed)
        self._ct_final = self.model_to_wire(waypoints_model[-1])
        if not self.ct_arm():
            # gate refused the start (or handshake failed) - see ct_arm().
            # Clear the pending target so ct_done() doesn't wait forever
            # for a move that never began.
            self._ct_final = None
            return None
        if self.sim:
            # loopback: pretend the servo flowed through the whole block and
            # reached the final target instantly - same instant-arrival
            # convention as stream_point/point_move. Without this the actual
            # regs never move, so ct_done() only "finishes" via timeout and
            # the /joint_states mux (v1.5) shows a robot that never moved.
            regs = []
            for v in self._ct_final:
                regs += enc_float32(v, self.word_order)
            for i, r in enumerate(regs):
                self._sim_regs[self.status_base + i] = r
        return self._ct_final

    def _pause_stall(self, pause, abort, where):
        """v3.0: block while the GUI's pause Event is set (program Pause).
        Returns the seconds spent stalled so timed loops can extend their
        deadlines - a pause must never be able to burn the CT timeout
        budget and trigger the settle/rehome retry machinery."""
        if pause is None or not pause.is_set():
            return 0.0
        t = time.time()
        self._ev('ct_stream_pause', f"phase={where}")
        while pause.is_set() and not abort.is_set():
            time.sleep(0.05)
        dt = time.time() - t
        self._ev('ct_stream_resume', f"phase={where} paused_s={dt:.1f}")
        return dt

    def ct_jog_stream(self, waypoints_model, seg_times, start_model_deg6, abort,
                      prefill=6, pause=None, on_started=None):
        """v1.8 held Cartesian jog: quick-start a CT line, then keep loading
        the remaining points MID-RUN - ladder section 22 allows slot writes
        while BUSY (the drip-feed the engine was designed for). Every point
        is pattern 3 except the true last one (pattern 0), so holding the
        button to the end of the line decelerates and stops there on its own.
        `abort` (threading.Event) is set on button release; the CALLER also
        sends stop() itself for the fastest reaction - this loop just quits.
        BLOCKING (handshake per point + done-wait) -> run on a worker thread.
        Returns 'done' | 'timeout' | 'aborted' | None (start refused / load
        failed). 'timeout' means the block's segments were all sent but the
        servo never reported reaching the final target within seg-times+5s -
        the caller must NOT treat this as success (see 2026-07-10 log
        analysis: a silent 'done' here let the program sequencer advance
        past a step the arm never actually reached).

        `prefill` = points loaded BEFORE the start (each is one ~40 ms
        handshake, so it is also the start latency): held cart jog keeps
        the small default for responsiveness; MOVEL passes a larger value
        because the drip-feed races the module's continuous-path PREFETCH
        (it analyzes the next slot while executing the current one) - the
        motion_20260711_093816 stale-slot executions all began at slot >=
        prefill+1, never in the prefilled range.

        v3.0 pause support:
          `pause`      = threading.Event set by the GUI Pause button. While
                         set, this loop stalls (stops feeding slots / stops
                         the done-wait clock). BEFORE the block is armed the
                         stall is purely local (nothing is moving, the PLC
                         pause bit must NOT be set or the arm gate would
                         refuse the start); after arming the caller also
                         freezes the axes in hardware via pause_hold() /
                         resume_move() - see program_ui._toggle_pause.
          `on_started` = optional callable fired right after the module
                         accepts the start (arm OK): from then on a pause
                         needs the HARDWARE freeze, and the caller uses this
                         to know that pause_hold() is now the right tool."""
        if not self._connected or not waypoints_model:
            return None
        n = min(len(waypoints_model), _CT_MAX_SLOTS - 1)   # slot n+1 = guard
        pts, times = waypoints_model[:n], seg_times[:n]
        t_start = time.time()
        self._ev('ct_stream_start',
                 f"n={n} plan_s={sum(times):.2f} "
                 f"j1={start_model_deg6[0]:.2f}->{pts[-1][0]:.2f}")
        self.ct_owner(True)
        prev = list(start_model_deg6)

        def load(k):
            nonlocal prev
            dt = max(1e-3, times[k])
            speed = [abs(pts[k][j] - prev[j]) / dt for j in range(NUM_JOINTS)]
            pattern = 0 if k == n - 1 else 3
            ok = self.ct_point(k + 1, pattern, pts[k], speed)
            self._last_target_deg = list(pts[k])
            prev = list(pts[k])
            return ok

        def result(res, extra=""):
            self._ev('ct_stream_result',
                     f"res={res} elapsed_s={time.time() - t_start:.2f}"
                     + (" " + extra if extra else ""))
            return res

        prefill = min(max(1, prefill), n) # ~40 ms handshake each, then GO
        for k in range(prefill):
            self._pause_stall(pause, abort, f"prefill k={k}")   # local stall only
            if abort.is_set() or not load(k):
                return result('aborted' if abort.is_set() else None,
                              f"phase=prefill k={k}")
        # guard slot: a SECOND terminator at slot n+1 - same final target,
        # pattern 0 (stop). If an axis's prefetch beats a drip-fed write and
        # it flows past slot n on a stale 'continuous' identifier left by an
        # earlier longer block (motion_20260711_093816: J2 ran old L001
        # slots out to -24 deg), it lands here and stops AT the commanded
        # final target instead of chasing the previous block's table.
        gprev = pts[-2] if n >= 2 else list(start_model_deg6)
        gdt = max(1e-3, times[-1])
        gspeed = [abs(pts[-1][j] - gprev[j]) / gdt for j in range(NUM_JOINTS)]
        if abort.is_set() or not self.ct_point(n + 1, 0, pts[-1], gspeed):
            return result('aborted' if abort.is_set() else None, "phase=guard")
        # last chance to pause WITHOUT hardware: once armed, the axes move.
        self._pause_stall(pause, abort, "pre-arm")
        if abort.is_set():
            return result('aborted', "phase=pre-arm")
        self._ct_final = self.model_to_wire(pts[-1])
        if not self.ct_arm():
            self._ct_final = None
            return result(None, "phase=arm")
        if on_started is not None:
            on_started()                  # motion is live - pauses now need pause_hold()
        for k in range(prefill, n):       # drip-feed the rest while flowing
            # paused = axes frozen by the ladder; stop feeding until resume
            # (the module isn't consuming slots while stopped, so the feed's
            # lead over the prefetch is preserved across the pause).
            self._pause_stall(pause, abort, f"drip k={k}")
            if abort.is_set():
                self._ct_final = None
                return result('aborted', f"phase=drip k={k}")
            if not load(k):
                self._ct_final = None
                return result(None, f"phase=drip k={k}")
        if self.sim:
            # loopback: walk the actuals along the line at segment pace so a
            # held jog visibly moves and a release stops mid-line.
            for k in range(n):
                self._pause_stall(pause, abort, f"sim-walk k={k}")
                if abort.is_set():
                    self._ct_final = None
                    return result('aborted', "phase=sim-walk")
                regs = []
                for v in self.model_to_wire(pts[k]):
                    regs += enc_float32(v, self.word_order)
                for i, r in enumerate(regs):
                    self._sim_regs[self.status_base + i] = r
                time.sleep(min(max(1e-3, times[k]), 0.5))
            self._ct_final = None
            return result('done')
        t0, timeout = time.time(), sum(times) + 5.0
        while time.time() - t0 < timeout:
            if abort.is_set():
                self._ct_final = None
                return result('aborted', "phase=wait")
            # a pause freezes the axes - freeze the timeout clock with them,
            # or a pause longer than the remaining budget would fake a CT
            # timeout and fire the settle/rehome/re-plan retry mid-pause.
            t0 += self._pause_stall(pause, abort, "wait")
            if self.ct_done():
                self._ct_final = None
                return result('done')
            time.sleep(0.05)
        # timeout: snapshot how far off the servo still is, so the event log
        # can tell "never moved at all" from "stopped just short"
        st = self.read_status()
        gap = (max(abs(a - f) for a, f in
                   zip(st['actual_wire_deg'], self._ct_final))
               if st else float('nan'))
        self._ct_final = None
        return result('timeout', f"budget_s={timeout:.2f} gap_deg={gap:.2f}")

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

    def write_word(self, addr, value):
        """Write ONE signed 16-bit word to D{addr} (public raw write, used by
        the program's D-variable mirror - see gui/variables.py). Mitsubishi D
        is 16-bit, so the value is two's-complemented into the register;
        anything outside -32768..32767 is a caller bug and is rejected rather
        than silently wrapping into a wrong count.
        CAUTION: the ladder owns D100-D221 (targets/command bits/CT/status) -
        writing there from here would fight it. Variables live at D1000+."""
        v = int(value)
        if not -32768 <= v <= 32767:
            self.last_error = f"write_word: {v} out of 16-bit range"
            return False
        return self._write_regs(addr, [v & 0xFFFF])

    def last_target_deg(self):
        """Model-frame target of the most recent stream_point/point_move/CT
        waypoint (deg6), or None if nothing has been commanded yet. Used by
        the motion-analysis log's "cmd" column - the actual servo target at
        that instant, as opposed to the MoveIt plan's desired setpoint."""
        return self._last_target_deg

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

    # ---- v2.2: digital I/O (X/Y), FX5 dedicated Modbus device pattern -----
    # FX5U built-in Modbus/TCP server, factory-default device allocation
    # (Plc_ST_v1_1.txt PLC = FX5U): Modbus Discrete Input address N = Xn,
    # Modbus Coil address N = Yn (Appendix "Initial values of MODBUS device
    # allocation", FX5 dedicated pattern, 0000H = X0/Y0). Confirmed against
    # this PLC's parameter settings before enabling output writes.
    def read_inputs(self, count=16, address=0):
        """-> [bool] X{address}..X{address+count-1}, or None on read error.
        Discrete Inputs (function code 02) are read-only at the protocol
        level, so this can never accidentally write to X."""
        if self.sim:
            return [False] * count
        try:
            with self._lock:
                r = self._cli.read_discrete_inputs(address, count=count,
                                                    **{_UNIT_KW: self.unit_id})
            return None if r.isError() else list(bool(b) for b in r.bits[:count])
        except Exception as e:
            self.last_error = str(e)
            return None

    def read_outputs(self, count=16, address=0):
        """-> [bool] Y{address}..Y{address+count-1} current coil state, or
        None on read error."""
        if self.sim:
            return [self._sim_coils.get(address + i, False) for i in range(count)]
        try:
            with self._lock:
                r = self._cli.read_coils(address, count=count,
                                         **{_UNIT_KW: self.unit_id})
            return None if r.isError() else list(bool(b) for b in r.bits[:count])
        except Exception as e:
            self.last_error = str(e)
            return None

    def write_output(self, index, on, address=0):
        """Set/clear ONE Y coil: Y{address+index}. index is clamped to
        0-15 (the panel/program-step UI only offers Y0-Y15)."""
        index = max(0, min(15, int(index)))
        if self.sim:
            self._sim_coils[address + index] = bool(on)
            return True
        try:
            with self._lock:
                r = self._cli.write_coil(address + index, bool(on),
                                         **{_UNIT_KW: self.unit_id})
            return not r.isError()
        except Exception as e:
            self.last_error = str(e)
            return False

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
# Live PLC register monitor table
# ═══════════════════════════════════════════════════════════════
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
        ('B', 6,  "CT owner (M212)", "W", "BIT",    "D124.6"),
        ('B', 7,  "Pause Req",      "W", "BIT",     "D124.7"),
        ('B', 8,  "Resume Req",     "W", "BIT",     "D124.8"),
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
        # All columns are fixed pixel widths (user-draggable via Interactive,
        # but never auto-resized) so the table's total width is constant -
        # neither live values (Raw/Value change every refresh tick) nor
        # ResizeToContents recompute can make the table (and the PLC column
        # next to it) grow/jitter while jogging or right after Connect. The
        # widths below are tuned to fit the whole table in the PLC panel's
        # 1/4-of-window share without a horizontal scrollbar.
        for c in range(7):
            hh.setSectionResizeMode(c, QHeaderView.Interactive)
        self._tbl.setColumnWidth(0, sx(90))   # Parameter
        self._tbl.setColumnWidth(1, sx(26))   # Dir
        self._tbl.setColumnWidth(2, sx(70))   # Address
        self._tbl.setColumnWidth(3, sx(58))   # Type
        self._tbl.setColumnWidth(4, sx(55))   # Unit
        self._tbl.setColumnWidth(5, sx(62))   # Raw
        self._tbl.setColumnWidth(6, sx(60))   # Value
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setAlternatingRowColors(True)
        self._tbl.verticalHeader().setVisible(False)
        self._tbl.verticalHeader().setDefaultSectionSize(sx(20))
        mono = QFont("monospace", max(6, int(round(9 * UI_SCALE))))
        clr = {'W': '#1a5fa8', 'R': '#2a7050'}
        for r, (blk, idx, name, d, typ, unit) in enumerate(self._ROWS):
            name_it = QTableWidgetItem(name)
            name_it.setToolTip(name)   # columns are narrow now - full text on hover
            self._tbl.setItem(r, 0, name_it)
            di = QTableWidgetItem(d)
            di.setForeground(QColor(clr.get(d, '#333')))
            self._tbl.setItem(r, 1, di)
            self._tbl.setItem(r, 3, QTableWidgetItem(typ))
            unit_it = QTableWidgetItem(unit)
            unit_it.setToolTip(unit)
            self._tbl.setItem(r, 4, unit_it)
            for c in (2, 5, 6):
                it = QTableWidgetItem("—")
                it.setFont(mono)
                self._tbl.setItem(r, c, it)

        # Let the table EXPAND to fill the column and scroll only when it
        # can't fit: a big desktop screen shows all ~30 rows with no
        # scrollbar (the column is tall enough), a 10.1" panel gives it less
        # room so it scrolls - instead of forcing the whole column taller than
        # the screen (the old setMinimumHeight(all rows) did exactly that).
        self._tbl.setMinimumHeight(sx(140))
        self._tbl.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        v.addWidget(self._tbl, 1)

    def clear_values(self):
        for r in range(len(self._ROWS)):
            self._tbl.item(r, 5).setText("—")
            self._tbl.item(r, 6).setText("—")

    def refresh(self, plc: PlcServo):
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
                    # v3.0: status word now has 10 bits (8/9 = pause latched/ready)
                    val = bin(x & 0x3FF) if name == "Status word" else str(x)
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


# ═══════════════════════════════════════════════════════════════
# v2.2: Digital I/O monitor - X0-15 read / Y0-15 command, 8x4 light grid
# ═══════════════════════════════════════════════════════════════
class _Led(QLabel):
    """Small read-only status light (used for X inputs)."""

    def __init__(self, text):
        super().__init__(text)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedSize(sx(34), sx(24))
        self.set_on(False)

    def set_on(self, on):
        bg = "#2ecc40" if on else "#3a3a3a"
        self.setStyleSheet(
            f"QLabel{{background:{bg};color:white;border:1px solid #222;"
            f"border-radius:4px;font-size:{fpx(9)}px;font-weight:bold;}}")


class _OutBtn(QPushButton):
    """Clickable status light (used for Y outputs) - click toggles the coil."""

    def __init__(self, text):
        super().__init__(text)
        self.setFixedSize(sx(34), sx(24))
        self.setCheckable(True)
        self.toggled.connect(lambda _: self._apply())
        self._apply()

    def _apply(self):
        bg = "#cc4400" if self.isChecked() else "#3a3a3a"
        self.setStyleSheet(
            f"QPushButton{{background:{bg};color:white;border:1px solid #222;"
            f"border-radius:4px;font-size:{fpx(9)}px;font-weight:bold;}}"
            f"QPushButton:disabled{{color:#777;border-color:#333;}}")


class IOMonitorPanel(QGroupBox):
    """Digital I/O monitor: X0-15 (read-only) + Y0-15 (click to command),
    an 8-column x 4-row light grid. Uses PlcServo.read_inputs/read_outputs/
    write_output (FX5 dedicated Modbus device pattern - see PLC.py comment
    above read_inputs())."""

    def __init__(self, parent=None):
        super().__init__("Digital I/O  (X0-15 / Y0-15)", parent)
        grid = QGridLayout(self)
        grid.setSpacing(3)

        self._x_leds = [_Led(f"X{i}") for i in range(16)]
        self._y_btns = [_OutBtn(f"Y{i}") for i in range(16)]
        for col in range(8):
            grid.addWidget(self._x_leds[col], 0, col)
            grid.addWidget(self._x_leds[col + 8], 1, col)
            grid.addWidget(self._y_btns[col], 2, col)
            grid.addWidget(self._y_btns[col + 8], 3, col)

        for i, btn in enumerate(self._y_btns):
            btn.clicked.connect(lambda checked, i=i: self._on_y_clicked(i, checked))
        self._plc = None
        self.refresh(None)

    def _on_y_clicked(self, index, checked):
        if self._plc is None or not self._plc.connected \
                or not self._plc.write_output(index, checked):
            self._y_btns[index].setChecked(not checked)   # PLC lost/refused - revert

    def refresh(self, plc):
        self._plc = plc
        connected = plc is not None and plc.connected
        for btn in self._y_btns:
            btn.setEnabled(connected)
        if not connected:
            for led in self._x_leds:
                led.set_on(False)
            return
        xs = plc.read_inputs(16)
        if xs is not None:
            for led, v in zip(self._x_leds, xs):
                led.set_on(v)
        ys = plc.read_outputs(16)
        if ys is not None:
            for btn, v in zip(self._y_btns, ys):
                btn.setChecked(v)      # setChecked() emits toggled (harmless
                                        # style refresh) but never clicked, so
                                        # this can't re-trigger a coil write
