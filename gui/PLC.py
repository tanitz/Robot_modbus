#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/PLC.py — PLC (Modbus TCP) connection layer + register table widget.

Split out of plc_gui_v1_3.py (v1.3, CT position mode). Contains:
  * Modbus register encode/decode helpers (DINT / Float32, word order)
  * The full register map (_T/_S/_B/_CT)
  * PlcServo — the Modbus TCP client: D124 gate sequence, classic
    point_move (ladder section 15) and the v1.3 Continuous-Trajectory
    positioning engine (ladder section 22). (Follow streaming was removed
    with ladder v3.4 set D; D124.5 is a reserved bit the PC always writes 0.)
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

# set C: the same limits in degrees (model frame) + the tolerance the central
# target check allows on top (float32 / rad->deg rounding of a taught pose
# sitting exactly on a limit). The ladder checks again in the WIRE frame with
# a 1 deg margin, so the PC always refuses first, with a readable message.
JOINT_LIMITS_DEG = [(lo * RAD2DEG, hi * RAD2DEG) for lo, hi in JOINT_LIMITS]
TARGET_TOL_DEG = 0.05


def check_target_deg(model_deg6, limits=True):
    """set C: THE target check - six finite numbers, each inside its
    JOINT_LIMITS_DEG range (+- TARGET_TOL_DEG) unless limits=False.
    -> (clean6, "") with -0.0 normalised to 0.0, or (None, reason) where the
    reason names the joint, the value and the limit. Pure function: used by
    PlcServo (every point_move / CT point), the MoveIt-plan guard and the
    program / point file validators."""
    try:
        vals = [float(v) for v in model_deg6]
    except (TypeError, ValueError):
        return None, "target is not a list of numbers"
    if len(vals) != NUM_JOINTS:
        return None, f"target has {len(vals)} values, needs {NUM_JOINTS}"
    for i, v in enumerate(vals):
        if not math.isfinite(v):
            return None, f"{JN[i]} target is not a finite number ({v})"
        if limits:
            lo, hi = JOINT_LIMITS_DEG[i]
            if v < lo - TARGET_TOL_DEG:
                return None, (f"{JN[i]} target {v:.2f} deg is below its "
                              f"limit {lo:.2f} deg")
            if v > hi + TARGET_TOL_DEG:
                return None, (f"{JN[i]} target {v:.2f} deg is above its "
                              f"limit {hi:.2f} deg")
    return [v + 0.0 for v in vals], ""     # -0.0 + 0.0 == +0.0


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
_T = dict(SPEED=6, ACCEL=7, DECEL=8, MOVETYPE=9, SEQ=10, HEARTBEAT=11)
_S = dict(STATUS=6, ALARM=7, ACK=8, HEARTBEAT=9, SCAN_CTR=10)
_B = dict(SERVO=0, START=1, STOP=2, RESET=3, MODE=4, FOLLOW=5, CT=6,
          PAUSE=7, RESUME=8)            # v3.0 ladder section 25 (Plc_ST_v3_0)

# v1.3: Continuous-Trajectory engine registers (ladder section 22), absolute
# D-addresses. The point's 6 joint angles reuse the point_move regs D100-D111.
_CT = dict(CMD=150, SEQ=152, SLOT=154, PATTERN=156, SPEED=168, ACK=180, START_OK=182,
           REJECT=184)             # set C: Last_Reject (D184-185, PLC -> PC)
_CT_SPD_SCALE = 60000.0             # [Da.8] seg speed = deg/s * 60000 (-> 1e-3 deg/min)
_CT_MAX_SLOTS = 99                  # positioning data No.1..99 usable
CT_MAX_POINTS = _CT_MAX_SLOTS - 1   # waypoints one CT block can hold: the slot
                                    # after the last point is the guard terminator
_CT_MIN_SPEED_DPS = 0.01            # floor so a near-stationary segment never gets speed 0
_F32_MIN_NORMAL = 2.0 ** -126       # set C: smallest NORMAL float32 magnitude; a
                                    # target below it is sent as +0.0 (_target_regs)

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


def ct_keep_indices(n, cap=CT_MAX_POINTS):
    """set C: which of `n` waypoints to keep so that at most `cap` remain -
    evenly spread and ALWAYS ending on the true last point (index n-1)."""
    if n <= cap:
        return list(range(n))
    return [((i + 1) * n + cap - 1) // cap - 1 for i in range(cap)]


def ct_downsample(pts_deg, seg_times, cap=CT_MAX_POINTS):
    """set C: thin a CT path (waypoints + per-segment durations, start point
    excluded) down to <= `cap` points for one CT block. The true endpoint is
    kept and every merged segment takes the SUM of the durations it replaces,
    so the total time is unchanged and no joint is asked to go faster than
    before. Returns (pts, times) - the inputs themselves when already short
    enough."""
    n = len(pts_deg)
    if n <= cap:
        return pts_deg, seg_times
    pts, times, prev = [], [], -1
    for i in ct_keep_indices(n, cap):
        pts.append(pts_deg[i])
        times.append(sum(seg_times[prev + 1:i + 1]))
        prev = i
    return pts, times

# _stream_tick (50 Hz) and joint Jog call PLC I/O straight from the Qt main
# thread (only the CT block runs it on a worker thread). pymodbus's own
# defaults (timeout=3, retries=3) let one stalled transaction block that
# thread for up to (retries+1) x timeout =~ 12 s - with no repaint or
# close-event processing - which reads as a full GUI freeze during any PLC/
# network hiccup. Keep both small so a stalled call costs at most one short
# stutter instead of a multi-second (or repeated) freeze.
MODBUS_TIMEOUT_S = 0.3
MODBUS_RETRIES = 0

# set A (safety): Status_Word (D212) bits the ladder raises around a stop.
# Against a ladder that predates them the bits simply never set, so every
# check below is a no-op there.
ST_ESTOP_BIT = 10                   # physical E-stop (X0, NC) is pressed
ST_STOPPING_BIT = 11                # stop latch held until all axes are at rest
ST_HB_TRIP_BIT = 12                 # set B: PC heartbeat lost / trip not acked
# sets C/D (ladder v3.4): bit 14 is the PROTOCOL MARKER - always TRUE in a
# ladder that implements Last_Reject (D184), the pause feedback bits 8/9 and
# PLC-consumed pause/resume requests. The old ladder never sets it, and every
# set C/D code path below then behaves exactly as it did before.
ST_PAUSE_LATCH_BIT = 8              # set D: pause latched (axis stop held)
ST_PAUSE_READY_BIT = 9              # set D: paused AND at rest -> Resume accepted
ST_PROTO34_BIT = 14                 # sets C/D protocol marker
ST_ANY_BUSY_BIT = 13                # v3.4: any axis BUSY (D212.D); only with the marker
CT_ARM_BUSY_WAIT_S = 0.5            # ct_arm: bounded wait for D212.D to clear
# set C: Last_Reject (D184-185) codes - why the ladder refused the last
# CT command / classic point_move. 0 = accepted.
REJECT_MOVE_TARGET = 7              # the one code point_move_rejected() acts on
REJECT_TEXT = {
    1: "Ct_Slot out of range",
    2: "Ct_Pattern is not 0 or 3",
    3: "Ct_Speed below 1",
    4: "target is not a valid number or outside the axis range",
    5: "CT arm refused by the start gate",
    6: "unknown Ct_Cmd",
    7: "point_move target is not a valid number or outside the axis range",
    8: "point_move refused: servo OFF / manual mode off / module not ready / JOG button held",
}
REJECT_MOVE_CODES = (REJECT_MOVE_TARGET, 8)   # refusals of a classic point_move
HB_PERIOD_S = 0.05                  # set B: heartbeat write period (ladder trips
                                    # after HB_Stale_Limit scans, ~500 ms)
HB_UI_STALE_JOG_S = 0.4             # same, while a joint-jog bit is held (the
                                    # GUI thread does nothing slow then)
HB_UI_STALE_S = 1.5                 # set B: heartbeat is withheld when the GUI
                                    # thread has not called ui_alive() for this
                                    # long - a frozen GUI must trip the ladder
                                    # watchdog too (held jog button = deadman)
HB_ACK_AFTER_TICKS = 6              # set B: on connect, acknowledge the ladder's
                                    # stale-heartbeat trip after this many beats
STATUS_FRESH_S = 0.25               # start_blocked(): re-read status if older
STOP_SETTLE_S = 0.05                # wait_stopped(): min time after our own
                                    # stop() before "not stopping" is believed
                                    # (the latch bit needs a scan to appear)
STOP_WAIT_S = 5.0                   # wait_stopped(): bounded wait for the latch


class PlcServo:
    """Modbus TCP client for the robot PLC (Float32 joint registers,
    D124 command bits, classic point_move + CT blocks). sim=True is a
    loopback."""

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
        self._ct_seq = 0                 # v1.3: CT handshake counter (PC side)
        self._ct_final = None            # v1.3: robot-frame final target of the running CT block
        self._seq = 0                    # classic point_move Cmd_Seq counter (PC side)
        self._mode = None                # 'position'/'ct' - which gate sequence
                                          # is currently armed on the PLC, so arm_position()
                                          # can skip redundant re-writes (see arm_position())
        self._jog_bits = 0               # shadow of D126 (continuous hold-to-jog, see jog_bit())
        self._lock = threading.Lock()
        # set A: guards the read-modify-write of the _d124/_jog_bits shadows
        # TOGETHER with their register write, so two threads (Qt + a CT
        # worker) can't interleave and send a stale word. Re-entrant, and
        # separate from the per-transaction _lock; held for one write only,
        # never across a handshake.
        self._cmd_lock = threading.RLock()
        self._alarm = 0                  # set A: Alarm_Code of the last status read
        self._estop = False              # set A: Status_Word bit 10 of the last read
        self._stopping = False           # set A: Status_Word bit 11 of the last read
        self._status_t = 0.0             # time.time() of the last good status read
        self._stop_t = 0.0               # time.time() of our last stop()
        # set B: heartbeat thread (ladder watchdog guards ALL motion)
        self._hb_trip = False            # Status_Word bit 12 of the last read
        # sets C/D: protocol marker (Status_Word bit 14) of the last read and
        # the Last_Reject word seen by the last CT handshake
        self._proto34 = False
        self._ct_reject = 0
        self._ct_start_ok = None         # Ct_Start_OK of the read that saw the ack
        self._ct_seeded = False          # _ct_seq taken over from the PLC (_ct_seed)
        self._pause_latched = False      # set D: Status_Word bit 8 of the last read
        self._hb_lock = threading.Lock()  # guards the _hb counter
        self._hb_stop = threading.Event()
        self._hb_thread = None
        self._hb_ack_pending = False     # one STOP after connect acks the trip
        self._hb_ack_tries = 0
        self._hb_ack_t = 0.0
        self._connect_t = 0.0
        self._d124_seeded = False        # shadow seeded from the PLC at connect
        self._ui_t = None                # monotonic stamp of the last ui_alive()
        self._sim_regs = {}
        self._sim_coils = {}            # v2.2: Y-coil loopback (digital I/O sim)
        self.last_error = ""
        self._last_target_deg = None     # model-frame target of the most recent
                                          # point_move/CT waypoint, for the
                                          # motion-analysis log's "cmd" column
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

    # ---- set C: central target check + encoding ---------------------------
    def _check_target(self, where, model_deg6, limits=True):
        """-> the checked target (model deg, -0.0 normalised) or None with
        last_error naming the joint, the value and the limit. EVERY target
        that goes to D100-D111 passes through here (point_move, ct_point and
        with it every CT path). limits=False keeps only the finite check
        (cleanse_slot2 re-writes the ACTUAL position, which may sit past a
        soft limit after a jog)."""
        clean, why = check_target_deg(model_deg6, limits)
        if clean is None:
            self.last_error = f"{where}: {why}"
            self._ev('target_refused', self.last_error)
        return clean

    def _target_regs(self, model_deg6):
        """D100-D111 register words for a CHECKED model-frame target. The
        value is rounded to float32 first so that a negative zero (an
        inverted axis at 0, or an underflow) is sent as plain +0.0 - and so
        is every value below the float32 normal range: a denormal (exponent
        bits 0, mantissa not 0) passes the ladder's raw NaN/INF test and
        would reach its REAL compares like -0.0 would."""
        regs = []
        for v in self.model_to_wire(model_deg6):
            v = struct.unpack('>f', struct.pack('>f', float(v)))[0]
            regs += enc_float32(0.0 if abs(v) < _F32_MIN_NORMAL else v,
                                self.word_order)
        return regs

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
            if self._connected:
                # set B: seed the D124 shadow with the level bits the PLC
                # already holds, so our first D124 write (the trip ack STOP,
                # or any button) does not drop Servo ON / Manual Mode on an
                # energised arm just because a new GUI session started at 0.
                r = self._read_regs(self.cmd_bits_addr, 1)
                if r is not None:
                    with self._cmd_lock:
                        self._d124 = r[0] & ((1 << _B['SERVO']) | (1 << _B['MODE']))
                    self._d124_seeded = True
                # continue the classic Cmd_Seq where the PLC stands (it keeps
                # Cmd_Seq / Cmd_Ack across GUI sessions): a first move whose
                # number equals the stale one would be acked without running.
                rs = self._read_regs(self.target_base + _T['SEQ'] * 2, 2)
                ra = self._read_regs(self.status_base + _S['ACK'] * 2, 2)
                if rs is not None and ra is not None:
                    self._seq = max(0, dec_dint(rs, self.word_order),
                                    dec_dint(ra, self.word_order)) & 0x7FFFFFFF
                self._connect_t = time.time()
                self._hb_start()
            return self._connected
        except Exception as e:
            self.last_error = str(e)
            self._connected = False
            return False

    # ---- set B: heartbeat (ladder watchdog) ------------------------------
    def ui_alive(self):
        """Called from the GUI thread's periodic tick. Once the GUI has
        called this at least once, the heartbeat thread only keeps beating
        while the calls keep coming (HB_UI_STALE_S) - so a frozen GUI (a held
        jog button whose release can no longer be delivered) trips the
        ladder watchdog exactly like a dead PC or a pulled cable."""
        self._ui_t = time.monotonic()

    def _hb_start(self):
        self._hb_stop.clear()
        self._hb_ack_pending = True
        self._hb_ack_tries = 0
        self._ui_t = None
        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True,
                                           name="plc-heartbeat")
        self._hb_thread.start()

    def _hb_loop(self):
        """Write a new Heartbeat (D122) every HB_PERIOD_S while connected.
        The ladder (v3.4 set B) stops every motion and refuses new starts
        when the value stops changing. Runs on its own thread so a slow Qt
        slot does not starve it; each write is one short locked transaction.
        After the first few beats of a connection it sends ONE STOP: at that
        moment nothing can be moving on our behalf, and the ladder takes it
        as the acknowledgement of the trip latched while no PC was there."""
        beats = 0
        while not self._hb_stop.wait(HB_PERIOD_S):
            if not self._connected:
                continue
            ui_t = self._ui_t
            limit = HB_UI_STALE_JOG_S if self._jog_bits else HB_UI_STALE_S
            if ui_t is not None and time.monotonic() - ui_t > limit:
                continue                  # GUI thread frozen -> let the PLC trip
            try:
                if self.tick_heartbeat():
                    beats += 1
                if self._hb_ack_pending and beats >= HB_ACK_AFTER_TICKS:
                    self._hb_ack_connect()
            except Exception as e:        # noqa: BLE001 - never kill the beat
                self.last_error = str(e)

    def _hb_ack_connect(self):
        """Acknowledge the trip the ladder latched while no PC was beating.
        Only when a status read taken on THIS connection really shows the
        trip (an older ladder never sets the bit -> nothing is ever sent),
        only with a seeded D124 shadow, and re-sent (max 10x, 0.5 s apart)
        until the bit is seen clear - the ladder ignores an ack that lands
        before it has seen the heartbeat alive."""
        if self._status_t <= self._connect_t or time.time() - self._status_t > 0.5:
            if self.read_status() is None:
                return
        if not self._hb_trip:
            self._hb_ack_pending = False
            return
        if not self._d124_seeded or self._hb_ack_tries >= 10:
            self._hb_ack_pending = False  # operator acks with STOP / Reset
            return
        if time.time() - self._hb_ack_t >= 0.5:
            self._hb_ack_t = time.time()
            self._hb_ack_tries += 1
            self.stop()

    def _hb_halt(self):
        self._hb_stop.set()
        t = self._hb_thread
        if t is not None and t is not threading.current_thread():
            t.join(timeout=1.0)
        self._hb_thread = None

    def disconnect(self):
        self._connected = False           # heartbeat loop stops writing first
        self._hb_halt()                   # before the socket goes away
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
        with self._cmd_lock:
            if on:
                self._d124 |= (1 << bit)
            else:
                self._d124 &= ~(1 << bit)
            return self._write_regs(self.cmd_bits_addr, [self._d124 & 0xFFFF])

    # ---- command bits / gates --------------------------------------------
    def servo(self, on):        return self._wr_d124(_B['SERVO'], on)
    def manual_mode(self, on):  return self._wr_d124(_B['MODE'], on)
    def stop(self):
        """Pulse the STOP request (D124.2). The ladder acts on it and clears
        the REGISTER bit itself (section 13: `D124.2 := FALSE`), so clear the
        local shadow too - otherwise every later D124 write (servo/mode
        toggles) would silently re-assert STOP and re-fire an axis
        stop pulse. v1.8: this shadow leak also had to be fixed for the held
        Cartesian jog, which STOPs on every button release."""
        with self._cmd_lock:
            ok = self._wr_d124(_B['STOP'], True)
            self._stop_t = time.time()
            # v3.0: ladder section 13 also cancels a pause on STOP and clears
            # D124.7/.8 itself - clear those shadows too, or the next D124
            # write would silently re-assert a Pause Request on the PLC.
            # set A: a stop also cancels any pending Start Move (D124.1) -
            # drop that shadow as well; point_move() re-sends it every call.
            self._d124 &= ~((1 << _B['STOP']) | (1 << _B['PAUSE']) | (1 << _B['RESUME'])
                            | (1 << _B['START']))
        return ok
    def reset_alarm(self):
        """Pulse Reset Alarm (D124.3). The ladder clears the REGISTER bit
        itself (`D124.3 := FALSE`), so clear the shadow too - same leak as
        stop(): a latched shadow re-asserted Reset on every later D124 write."""
        with self._cmd_lock:
            ok = self._wr_d124(_B['RESET'], True)
            self._d124 &= ~(1 << _B['RESET'])
        return ok

    def safe_stop(self):
        """set A safe shutdown: STOP pulse (D124.2) + clear every JOG bit
        (D126) + forget the pending CT target. Returns True only when BOTH
        writes went through. Short (two Modbus writes, no handshake), so it
        is callable from the Qt thread, an excepthook or a close event. The
        caller is responsible for telling worker threads to quit (abort
        Events) - see MainWindow._safe_stop."""
        if not self._connected:
            return False
        ok = bool(self.stop())
        ok = bool(self.jog_stop()) and ok
        self._ct_final = None
        self._ev('safe_stop', f"ok={int(ok)}")
        return ok

    # ---- set A: alarm / E-stop / stop-latch state --------------------------
    @property
    def estop(self):
        """E-stop active at the last status read (Status_Word bit 10)."""
        return self._estop

    @property
    def hb_trip(self):
        """Ladder heartbeat watchdog tripped and not yet acknowledged
        (Status_Word bit 12) at the last status read."""
        return self._hb_trip

    @property
    def stopping(self):
        """Stop latch active at the last status read (Status_Word bit 11)."""
        return self._stopping

    @property
    def proto34(self):
        """sets C/D: True when the last status read carried the protocol
        marker (Status_Word bit 14) - the ladder implements Last_Reject,
        the pause feedback bits 8/9 and consumes pause/resume requests.
        False on the old ladder (and before the first status read): every
        caller must then behave exactly as before sets C/D."""
        return self._proto34

    @property
    def pause_latched(self):
        """set D: pause latched on the PLC (Status_Word bit 8) at the last
        status read. Always False without the protocol marker."""
        return self._pause_latched

    @property
    def alarm_code(self):
        """Alarm_Code (D214) of the last status read."""
        return self._alarm

    def start_blocked(self, stopping=True):
        """-> '' when a motion start is allowed, else the reason (text for
        the operator). Uses the flags cached by read_status(); re-reads only
        when they are older than STATUS_FRESH_S (the GUI's 25 Hz status tick
        normally keeps them fresh, so this costs no extra round trip). A
        failed read falls back to the last known flags."""
        if time.time() - self._status_t > STATUS_FRESH_S:
            self.read_status()
        if self._estop:
            return "E-STOP active - release it, then request Servo ON again"
        if self._alarm:
            return f"PLC alarm {self._alarm} - Reset the alarm first"
        if self._hb_trip:
            return ("PLC watchdog tripped (PC heartbeat was lost) - press "
                    "STOP or Reset to acknowledge")
        if stopping and self._stopping:
            return "PLC is still stopping (stop latch active) - retry"
        if self._pause_latched:
            # the ladder locks JOG, drops a point_move (but acks it) and
            # refuses a CT arm while a pause is latched - say so up front
            return ("PLC holds a paused move (D212.8) - press Resume, or "
                    "STOP to cancel it")
        return ""

    def _refuse_start(self, where, stopping=True):
        """True (and last_error set) when `where` must not start now."""
        why = self.start_blocked(stopping)
        if why:
            self.last_error = why
            self._ev('start_refused', f"{where}: {why}")
        return bool(why)

    def wait_stopped(self, timeout=STOP_WAIT_S, abort=None):
        """After a stop(), wait (bounded) until the ladder reports the stop
        latch released, so the next start doesn't race it and get refused.
        BLOCKING (polls status) -> worker threads only, never the Qt thread.
        Returns False on timeout / abort / unreadable status."""
        t0 = time.time()
        while True:
            if time.time() - self._stop_t >= STOP_SETTLE_S:
                st = self.read_status()
                if st is not None and not st['stopping']:
                    return True
            if abort is not None and abort.is_set():
                return False
            if time.time() - t0 >= timeout:
                self.last_error = "PLC is still stopping (stop latch active)"
                return False
            time.sleep(0.02)

    # ---- pause/resume ------------------------------------------------------
    # Two protocols, picked by the marker (self.proto34):
    #   ladder v3.4 set D - a request is ONE write. The ladder consumes the
    #     bit (clears D124.7 / D124.8 itself), latches the pause, and
    #     reports on the status word: bit 8 = latched, bit 9 = latched AND
    #     every axis at rest (a Resume will be accepted).
    #   old ladder - no latch, no feedback: the PC holds D124.7 for ~100 ms
    #     and clears it again (pause_hold + pause_off), and pulses D124.8
    #     the same way (resume_on + resume_off). See program_ui._toggle_pause.
    def pause_hold(self):
        """Request a pause of the in-flight move (D124.7). With the marker
        the ladder consumes the request - also when it ignores it because
        no axis is BUSY - so the shadow is cleared right away, like stop():
        a later D124 write must not re-assert it. Without the marker the bit
        stays set until pause_off()."""
        with self._cmd_lock:
            ok = self._wr_d124(_B['PAUSE'], True)
            if self._proto34:
                self._d124 &= ~(1 << _B['PAUSE'])
        return ok

    def pause_off(self):
        """Old ladder only: release the Pause Request level (D124.7) that
        pause_hold() set."""
        return self._wr_d124(_B['PAUSE'], False)

    def resume_on(self):
        """Old ladder only: raise the Resume Request (D124.8)..."""
        return self._wr_d124(_B['RESUME'], True)

    def resume_off(self):
        """...and release it again ~100 ms later."""
        return self._wr_d124(_B['RESUME'], False)

    def resume_move(self):
        """Ladder v3.4 set D: request a resume (D124.8), ONE write. The
        ladder acts on it only while the pause is latched and ready (it then
        writes [Cd.6] Restart to the six axes and drops the latch) and
        clears the request bit itself - so clear the local shadows here,
        like stop(). Call when pause_state() reports ready=True (bit 9)."""
        with self._cmd_lock:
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
        return (bool(bits & (1 << ST_PAUSE_LATCH_BIT)),
                bool(bits & (1 << ST_PAUSE_READY_BIT)))

    def jog_stop(self):
        # clear all D126 JOG bits; a leftover jog bit blocks the start gates
        with self._cmd_lock:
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
        if on and self._refuse_start('jog'):
            return False                 # set A: alarm / E-stop / stop latch
        wire_positive = (sign * self.dir()[index]) > 0
        bit = index * 2 + (0 if wire_positive else 1)
        with self._cmd_lock:
            if on:
                self._jog_bits |= (1 << bit)
            else:
                self._jog_bits &= ~(1 << bit)
            return self._write_regs(self.jog_bits_addr, [self._jog_bits & 0xFFFF])

    def arm_position(self, force=False):
        """v1.3: gate sequence for CT/positioning moves: clear jog bits ->
        Manual Mode -> servo on -> D124.5 OFF. (D124.5 was the Follow request;
        Follow is gone from the ladder since v3.4 set D, but the bit stays
        decoded as M211 in the "NOT M211" start gates, so the PC keeps
        writing it 0 here.)

        Servo ON / Manual Mode / D124.5 are LEVEL bits (D124.0/.4/.5) -
        unlike Start Move/Stop/Reset Alarm (D124.1/.2/.3), the ladder never
        resets them on its own (see Plc_ST_v1_1.txt: only D124.1-3 have a
        matching `D124.x := FALSE` write-back). So once the PLC is confirmed
        armed for positioning, re-sending all 4 writes on every jog tap was
        pure Modbus round-trip overhead - skip them unless the mode actually
        changed (CT engaged, fresh connect) or force=True.

        set A: returns True when armed, False (last_error = reason) when
        refused because an alarm or the E-stop is active - Servo ON must
        never be requested behind either. Callers must check it."""
        # refuse during the stop latch too: the ladder keeps clearing D124.0
        # until a pending E-stop/alarm servo-off completes, so a Servo ON
        # written inside that window is lost while the shadow/_mode would
        # still say 'armed' (later arms then skip -> silent dead jog).
        if self._refuse_start('arm_position'):
            return False
        if not force and self._mode == 'position':
            return True
        self.jog_stop()
        with self._cmd_lock:
            for bit, on in ((_B['FOLLOW'], False), (_B['MODE'], True), (_B['SERVO'], True)):
                if on:
                    self._d124 |= (1 << bit)
                else:
                    self._d124 &= ~(1 << bit)
            self._write_regs(self.cmd_bits_addr, [self._d124 & 0xFFFF])
            self._mode = 'position'
        return True

    def _next_hb(self):
        with self._hb_lock:               # heartbeat thread vs point_move
            self._hb = (self._hb + 1) & 0x7FFFFFFF
            return self._hb

    def tick_heartbeat(self):
        return self._wr_dint(_T['HEARTBEAT'], self._next_hb())

    def point_move(self, model_deg6, speed_pct=30, accel_pct=80, decel_pct=80, move_type=0):
        """Classic discrete positioning move (ladder section 15, M501): write
        the target + Speed/Accel/Decel/MoveType, bump Cmd_Seq, hold the
        Start Move Request bit (D124.1) - the ladder triggers once per new
        Cmd_Seq value and is tolerant of the bit being held (see the ladder's
        v1.1 changelog), so it does not need to be pulsed/cleared here.
        Requires Manual Mode + Servo ON armed (arm_position()) and BOTH
        D124.5 (M211, reserved) and CT (M212) off - M501 excludes both, so a move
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
        call - it cannot be skipped based on the cached shadow value.

        set A: returns None with last_error set when refused (not connected,
        alarm, E-stop, or the stop latch still active).
        set C: also when the target is not six finite values inside
        JOINT_LIMITS (nothing is written then). The ladder checks again and
        answers Last_Reject = 7 without acking - see point_move_rejected().
        Also None when the D100-D123 write is not confirmed; the Start
        request is then withdrawn. An unconfirmed Start write still returns
        the sequence number (last_error set) - only Cmd_Ack can tell whether
        the move started."""
        if not self._connected:
            self.last_error = "PLC not connected"
            return None
        if self._refuse_start('point_move'):
            return None
        model = self._check_target('point_move', model_deg6)
        if model is None:
            return None
        self._last_target_deg = list(model)
        self._seq = (self._seq + 1) & 0x7FFFFFFF
        hb = self._next_hb()
        regs = self._target_regs(model)
        regs += enc_dint(int(max(1, min(100, speed_pct))), self.word_order)
        regs += enc_dint(int(max(1, min(100, accel_pct))), self.word_order)
        regs += enc_dint(int(max(1, min(100, decel_pct))), self.word_order)
        regs += enc_dint(int(move_type), self.word_order)
        regs += enc_dint(self._seq, self.word_order)
        regs += enc_dint(hb, self.word_order)
        if not self._write_regs(self.target_base, regs):   # D100-D123, one transaction
            # A write reported as failed may still have ARRIVED (reply lost
            # or late): the PLC then holds this target with a Cmd_Seq it has
            # not acknowledged. The move is reported as refused, so take the
            # Start request away - from the shadow (an earlier point_move
            # left it set there) and, best effort, from the register - or
            # the next D124 write (Reset, Pause, arm_position) would start it.
            self._wr_d124(_B['START'], False)
            self.last_error = "point_move: target write failed"
            return None
        if not self._wr_d124(_B['START'], True):    # D124.1 Start Move Request
            # Same doubt for the Start write itself. If it arrived, the move
            # runs and is acknowledged as usual, so the sequence number is
            # still returned and the caller's Cmd_Ack wait decides. If it did
            # not, nothing may re-assert it later: drop it from the shadow.
            with self._cmd_lock:
                self._d124 &= ~(1 << _B['START'])
            self.last_error = "point_move: start request write not confirmed"
        if self.sim:
            # loopback: pretend the servo reached the target instantly and
            # acked this Cmd_Seq
            for i in range(NUM_JOINTS * 2):
                self._sim_regs[self.status_base + i] = self._sim_regs.get(self.target_base + i, 0)
            ack_regs = enc_dint(self._seq, self.word_order)
            for i, v in enumerate(ack_regs):
                self._sim_regs[self.status_base + _S['ACK'] * 2 + i] = v
        return self._seq

    def point_move_rejected(self):
        """set C: "" or the reason the ladder REFUSED the last point_move
        because of its target (Last_Reject = 7). The ladder does not advance
        Cmd_Ack for such a request, so without this the caller would only
        find out by its ack timeout. Call it while the ack is overdue (one
        read of D124-D185, never on the normal path). A refusal is believed
        only when the ladder has also consumed the Start request (D124.1 =
        0) - a move that is merely waiting on its gate keeps the bit set, so
        an old code 7 left in D184 is not mistaken for this request.
        Always "" on the old ladder (no marker)."""
        if not self._proto34 or self.sim or not self._connected:
            return ""
        r = self._read_regs(self.cmd_bits_addr,
                            _CT['REJECT'] + 2 - self.cmd_bits_addr)
        if r is None:
            return ""
        code = dec_dint(r[-2:], self.word_order)
        if code not in REJECT_MOVE_CODES or (r[0] >> _B['START']) & 1:
            return ""
        with self._cmd_lock:
            # the request is dead on the PLC but its Cmd_Seq was never
            # acked: a re-asserted Start bit would re-submit it
            self._d124 &= ~(1 << _B['START'])
        self.last_error = (f"PLC refused the move: {REJECT_TEXT[code]} "
                           f"(Last_Reject {code})")
        self._ev('move_rejected', self.last_error)
        return self.last_error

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
        apply it. See ct_owner() for the full mechanism.
        set C: the write is SKIPPED when the status read fails (it used to
        fall back to an all-zero target = a real pose). The actual position
        is not range-checked on the PC (the arm may have been jogged past a
        soft limit and this must still work), only for finite values."""
        if not self._connected:
            return False
        st = self.read_status()
        if st is None:
            self.last_error = "cleanse_slot2 skipped: cannot read the actual position"
            self._ev('cleanse_skip', self.last_error)
            return False
        return self.ct_point(2, 0, st['actual_model_deg'], [1.0] * NUM_JOINTS,
                             limits=False)

    def _ct_seed(self):
        """Continue the CT sequence where the PLC stands. The PLC keeps
        Ct_Seq / Ct_Ack (D152 / D180) across GUI sessions while this counter
        starts at 0 with every connection: a handshake whose number EQUALS
        the value already in D152 is no new command for the ladder (Ct_Seq =
        Ct_Ack, nothing is executed), yet the first poll would read the old
        ack - and the old Last_Reject / Ct_Start_OK - as the answer. One
        read before the first handshake of a connection; retried on the
        next handshake when it fails."""
        r = self._read_regs(_CT['SEQ'], _CT['ACK'] + 2 - _CT['SEQ'])   # D152-D181
        if r is None:
            return
        self._ct_seq = max(dec_dint(r[0:2], self.word_order),
                           dec_dint(r[-2:], self.word_order),
                           self._ct_seq) & 0x7FFFFFFF
        self._ct_seeded = True

    def _ct_handshake(self, timeout=1.0):
        """Bump Ct_Seq and wait for the PLC to echo it in Ct_Ack. Records
        the round-trip in self.last_ack_ms for the event log.
        set C: the poll reads D180-D185 in ONE transaction - Ct_Ack,
        Ct_Start_OK and Last_Reject - and keeps the Last_Reject of the very
        read that saw the ack (self._ct_reject), so the verdict costs no
        extra round trip. The ladder must write Last_Reject no later than
        Ct_Ack in the scan. (On the old ladder D184-185 are unused; the
        value is only acted on with the marker, see _ct_rejected.)
        Ct_Start_OK of that same read is kept too (self._ct_start_ok, for
        ct_arm): both ladders write it before Ct_Ack in the scan."""
        if not self._ct_seeded:
            self._ct_seed()
        self._ct_seq = (self._ct_seq + 1) & 0x7FFFFFFF
        self._ct_reject = 0
        self._ct_start_ok = None
        t0 = time.time()
        self._write_regs(_CT['SEQ'], enc_dint(self._ct_seq, self.word_order))
        if self.sim:
            self._write_regs(_CT['ACK'], enc_dint(self._ct_seq, self.word_order))
            self.last_ack_ms = 0.0
            return True
        while time.time() - t0 < timeout:
            r = self._read_regs(_CT['ACK'], _CT['REJECT'] + 2 - _CT['ACK'])
            if r and dec_dint(r[0:2], self.word_order) == self._ct_seq:
                self._ct_start_ok = dec_dint(r[2:4], self.word_order)
                self._ct_reject = dec_dint(r[4:6], self.word_order)
                self.last_ack_ms = (time.time() - t0) * 1000.0
                return True
            time.sleep(0.005)
        self.last_ack_ms = (time.time() - t0) * 1000.0
        return False

    def _ct_rejected(self, what):
        """set C: True (last_error = the reason) when the ladder answered the
        CT command just handshaken with a non-zero Last_Reject. Only with
        the protocol marker - the old ladder has no such register."""
        code = self._ct_reject if self._proto34 and not self.sim else 0
        if not code:
            return False
        self.last_error = (f"PLC rejected {what}: "
                           f"{REJECT_TEXT.get(code, 'unknown reason')} "
                           f"(Last_Reject {code})")
        return True

    def ct_point(self, slot, pattern6, targ_model_deg6, speed_dps6, limits=True):
        """Load ONE trajectory point (all 6 axes) into positioning slot `slot`.
        pattern6: per-axis 3=continuous / 0=stop. Angles reuse D100-D111.
        set C: returns False with last_error set - and sends NOTHING - when
        the slot, the target (finite + JOINT_LIMITS, see _check_target) or a
        speed is invalid; False as well when a register write failed (the
        handshake is then not started, so the ladder cannot latch a half-
        written point) or when the ladder itself rejected the point
        (Last_Reject <> 0; Ct_Ack still echoes, so the ack alone means
        nothing). limits=False is for cleanse_slot2 only."""
        if not self._connected:
            return False
        if isinstance(pattern6, int):
            pattern6 = [pattern6] * NUM_JOINTS
        if not 1 <= int(slot) <= _CT_MAX_SLOTS:
            self.last_error = f"ct_point: slot {slot} outside 1..{_CT_MAX_SLOTS}"
            self._ev('target_refused', self.last_error)
            return False
        model = self._check_target(f"CT slot {slot}", targ_model_deg6, limits)
        if model is None:
            return False
        if len(speed_dps6) != NUM_JOINTS or \
                not all(math.isfinite(v) for v in speed_dps6):
            self.last_error = f"CT slot {slot}: segment speed is not 6 finite numbers"
            self._ev('target_refused', self.last_error)
            return False
        wr_ok = self._write_regs(self.target_base,
                                 self._target_regs(model))    # D100-D111 (like point_move)
        wr_ok &= self._write_regs(_CT['CMD'], enc_dint(1, self.word_order))
        wr_ok &= self._write_regs(_CT['SLOT'], enc_dint(int(slot), self.word_order))
        pregs = []
        for p in pattern6:
            pregs += enc_dint(3 if p else 0, self.word_order)
        wr_ok &= self._write_regs(_CT['PATTERN'], pregs)
        sregs = []
        for v in speed_dps6:
            sregs += enc_dint(max(1, min(0x7FFFFFFF, int(round(
                max(v, _CT_MIN_SPEED_DPS) * _CT_SPD_SCALE)))), self.word_order)
        wr_ok &= self._write_regs(_CT['SPEED'], sregs)
        if not wr_ok:
            self.last_error = f"CT slot {slot}: register write failed"
            self._ev('ct_point', f"slot={slot} pat={pattern6[0]} wr_ok=0 ack_ok=0")
            return False
        ok = self._ct_handshake()
        if not ok:
            self.last_error = f"CT slot {slot}: no Ct_Ack from the PLC"
        elif self._ct_rejected(f"CT slot {slot}"):
            ok = False
        self._ev('ct_point',
                 f"slot={slot} pat={pattern6[0]} wr_ok=1 "
                 f"ack_ok={int(ok)} ack_ms={self.last_ack_ms:.0f} "
                 f"spd_max_dps={max(speed_dps6):.2f}"
                 + (f" reject={self._ct_reject}" if self._ct_reject else ""))
        return ok

    def ct_arm(self):
        """Start all 6 axes flowing through their tables from data No.1.
        Returns False if the handshake itself fails OR the ladder's arm/
        start gate refused the start (Ct_Start_OK == 0, D182-183) - Ct_Ack
        alone acks unconditionally even on a refused start (ladder section
        22), so it cannot be trusted by itself to mean the axes moved."""
        if not self._connected:
            return False
        if self._refuse_start('ct_arm'):  # set A: alarm / E-stop / stop latch
            return False
        if self._proto34 and not self.sim:
            # v3.4 final round: the ladder refuses an arm (code 5) while any
            # axis is still BUSY (D212.D) - an axis BUSY at the arm used to be
            # left out of the new block. Wait a moment for the previous move
            # to finish. Old ladder (no marker): unchanged, no wait.
            t_end = time.time() + CT_ARM_BUSY_WAIT_S
            while True:
                st = self.read_status()
                if st is None or not st['any_busy']:
                    break                 # unreadable: the ladder's gate decides
                if time.time() >= t_end:
                    self.last_error = "axes still BUSY (D212.D)"
                    self._ev('ct_arm', "any_busy=1 not armed")
                    return False
                time.sleep(0.02)
        if not self._write_regs(_CT['CMD'], enc_dint(2, self.word_order)):
            # set C: without this the handshake would re-run the previous
            # Ct_Cmd and a Ct_Start_OK left at 1 by an earlier block would
            # read as "started"
            self.last_error = "CT arm: command write failed"
            self._ev('ct_arm', "wr_ok=0")
            return False
        if not self._ct_handshake():
            # The start command may have reached the ladder although no ack
            # was read back: the block may be flowing with nobody feeding or
            # watching it. It is reported as not started, so stop the axes
            # (same as a failed point load mid-run in ct_jog_stream).
            self.stop()
            self.last_error = "CT arm: no Ct_Ack from the PLC (STOP sent)"
            self._ev('ct_arm', f"ack_ok=0 ack_ms={self.last_ack_ms:.0f} stop sent")
            return False
        if self.sim:
            self._ev('ct_arm', "ack_ok=1 start_ok=1 gate=sim")
            return True
        # Ct_Start_OK (D182-183) of the SAME read that saw the ack - a second
        # read could fail and turn a block that did start into "refused"
        start_ok = self._ct_start_ok
        # one extra status read per block: snapshot the arm/start gate bits
        # the ladder checked, so a refused/ignored start is attributable
        gate_ok, missing = self.ct_arm_ready()
        # set C: with the marker the ladder also says so in Last_Reject (5 =
        # gate refused, same moment Ct_Start_OK = 0; 6 = unknown Ct_Cmd)
        rejected = self._ct_rejected("the CT start")
        self._ev('ct_arm',
                 f"ack_ok=1 ack_ms={self.last_ack_ms:.0f} start_ok={start_ok} "
                 f"gate_ok={int(gate_ok)}"
                 + (f" missing={'|'.join(missing)}" if missing else "")
                 + (f" reject={self._ct_reject}" if self._ct_reject else ""))
        if start_ok != 1 and not rejected:
            self.last_error = ("CT start refused by the PLC gate"
                               + (": " + ", ".join(missing) if missing else ""))
        return start_ok == 1 and not rejected

    def ct_run_trajectory(self, waypoints_model, seg_times, start_model_deg6,
                          abort=None):
        """Load a whole trajectory as a CT block and start it. waypoints_model:
        list of [6 deg] model-frame points (excluding the start). seg_times:
        matching list of per-segment durations (s) from time_from_start deltas.
        Per-axis per-segment speed = |dtheta|/dt so the 6 axes finish each
        segment together. BLOCKING (handshake per point) -> call off the UI
        thread. Returns wire-frame final target (for done-detection).
        set A: `abort` (optional threading.Event, set by STOP / shutdown)
        is checked between point loads and right before the start, so a
        block still being loaded can never start AFTER the STOP it lost to.
        set C: returns None (last_error = why) instead of starting when the
        block does not fit (more than CT_MAX_POINTS waypoints - the caller
        downsamples, see ct_downsample), when any waypoint fails the target
        check (ALL are checked before the first one is sent) or when any
        point load fails / is rejected by the ladder."""
        if not self._connected or not waypoints_model:
            self.last_error = ("PLC not connected" if not self._connected
                               else "CT block refused: empty path")
            return None
        if self._refuse_start('ct_run_trajectory'):
            return None
        n = len(waypoints_model)
        if n > CT_MAX_POINTS or len(seg_times) < n:   # slot n+1 = guard terminator
            self.last_error = (f"CT block refused: {n} waypoints / "
                               f"{len(seg_times)} segment times (max "
                               f"{CT_MAX_POINTS} waypoints, one time each)")
            self._ev('ct_block_refused', self.last_error)
            return None
        for k, wp in enumerate(waypoints_model):
            if self._check_target(f"CT block point {k + 1}/{n}", wp) is None:
                return None
        self._ev('ct_block_start', f"n={n} plan_s={sum(seg_times):.2f}")
        self.ct_owner(True)
        prev = list(start_model_deg6)
        speed = [1.0] * NUM_JOINTS
        for k, wp in enumerate(waypoints_model):
            if abort is not None and abort.is_set():
                self.last_error = "stopped before the CT block started"
                return None
            dt = max(1e-3, seg_times[k])
            speed = [abs(wp[j] - prev[j]) / dt for j in range(NUM_JOINTS)]
            pattern6 = [0] * NUM_JOINTS if k == n - 1 else [3] * NUM_JOINTS
            if not self.ct_point(k + 1, pattern6, wp, speed):
                # set C: a point that did not load would leave an OLD point
                # in that slot - never start the block over it
                self._ev('ct_block_refused', f"k={k} {self.last_error}")
                return None
            prev = list(wp)
        # guard slot: second terminator at the same final target (see
        # ct_jog_stream) so a stale-identifier overrun stops at the goal.
        if not self.ct_point(n + 1, 0, waypoints_model[-1], speed):
            self._ev('ct_block_refused', f"guard {self.last_error}")
            return None
        if abort is not None and abort.is_set():
            self.last_error = "stopped before the CT block started"
            return None
        final = self._ct_final = self.model_to_wire(waypoints_model[-1])
        if not self.ct_arm():
            # gate refused the start (or handshake failed) - see ct_arm().
            # Clear the pending target so ct_done() doesn't wait forever
            # for a move that never began.
            self._ct_final = None
            return None
        if self.sim:
            # loopback: pretend the servo flowed through the whole block and
            # reached the final target instantly - same instant-arrival
            # convention as point_move. Without this the actual
            # regs never move, so ct_done() only "finishes" via timeout and
            # the /joint_states mux (v1.5) shows a robot that never moved.
            regs = []
            for v in final:
                regs += enc_float32(v, self.word_order)
            for i, r in enumerate(regs):
                self._sim_regs[self.status_base + i] = r
        return final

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
        Returns 'done' | 'timeout' | 'aborted' | 'stopped' | None (start
        refused / load failed BEFORE the start). 'stopped' (set C) = the
        block was running, a point could not be loaded mid-run and a STOP
        was sent; last_error says which point and why. 'timeout' means the block's segments were all sent but the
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
            self.last_error = ("PLC not connected" if not self._connected
                               else "CT stream refused: empty path")
            return None
        if self._refuse_start('ct_jog_stream'):   # set A: alarm/E-stop/latch
            return None
        n = len(waypoints_model)
        # set C: a path that does not fit one block is REFUSED, no longer
        # cut short and reported 'done' somewhere before its end - callers
        # thin it with ct_downsample() first. Every waypoint is checked
        # before the first one is sent, so the target check can never fail
        # in the middle of a running block.
        if n > CT_MAX_POINTS or len(seg_times) < n:   # slot n+1 = guard
            self.last_error = (f"CT stream refused: {n} waypoints / "
                               f"{len(seg_times)} segment times (max "
                               f"{CT_MAX_POINTS} waypoints, one time each)")
            self._ev('ct_stream_refused', self.last_error)
            return None
        for k, wp in enumerate(waypoints_model):
            if self._check_target(f"CT stream point {k + 1}/{n}", wp) is None:
                return None
        pts, times = waypoints_model, seg_times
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
                # set C: slot k+1 still holds an OLD point and the block is
                # flowing towards it - stop the axes. (With the marker the
                # ladder has already latched the stop for a point it
                # rejected; this covers a lost write / missing ack and the
                # old ladder.) stop() does not touch last_error.
                self._ct_final = None
                self.stop()
                return result('stopped', f"phase=drip k={k} stop sent")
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
        seen_busy, idle_t = False, None
        while time.time() - t0 < timeout:
            if abort.is_set():
                self._ct_final = None
                return result('aborted', "phase=wait")
            # a pause freezes the axes - freeze the timeout clock with them,
            # or a pause longer than the remaining budget would fake a CT
            # timeout and fire the settle/rehome/re-plan retry mid-pause.
            stalled = self._pause_stall(pause, abort, "wait")
            t0 += stalled
            if stalled:
                idle_t = None             # restarted block: BUSY needs a moment
            # Field test 2026-11-20 (ladder v3.4): a block that was running
            # and now has NO axis BUSY for 0.5 s short of the target is dead
            # (stopped mid-line) - report it now instead of idling out the
            # whole budget (the caller waited seconds after a Resume).
            st = self.read_status() if self._proto34 else None
            if st is not None:
                if st['any_busy']:
                    seen_busy, idle_t = True, None
                elif seen_busy and not self.ct_done():
                    idle_t = idle_t or time.time()
                    if time.time() - idle_t > 0.5:
                        final = self._ct_final
                        gap = (max(abs(a - f) for a, f in
                                   zip(st['actual_wire_deg'], final))
                               if final is not None else float('nan'))
                        self._ct_final = None
                        return result('timeout',
                                      f"stalled (no axis BUSY) gap_deg={gap:.2f}")
            if self.ct_done():
                self._ct_final = None
                if abort.is_set():        # safe_stop() cleared _ct_final -> "done"
                    return result('aborted', "phase=wait")
                return result('done')
            # set A: ct_done() just refreshed the status flags - an alarm or
            # E-stop means this block is dead (the ladder cancelled it); quit
            # now instead of idling to the timeout and tripping the caller's
            # settle/rehome retry, which would re-request Servo ON by itself.
            if self._estop or self._alarm or self._hb_trip:
                self._ct_final = None
                self.last_error = self.start_blocked()
                return result(None, "phase=wait " + self.last_error)
            time.sleep(0.05)
        # timeout: snapshot how far off the servo still is, so the event log
        # can tell "never moved at all" from "stopped just short"
        st = self.read_status()
        final = self._ct_final      # ONE read: safe_stop() may clear it meanwhile
        gap = (max(abs(a - f) for a, f in zip(st['actual_wire_deg'], final))
               if st and final is not None else float('nan'))
        self._ct_final = None
        return result('timeout', f"budget_s={timeout:.2f} gap_deg={gap:.2f}")

    def ct_done(self, tol_deg=0.1):
        """True once the servo has reached the CT block's final target."""
        final = self._ct_final      # ONE read: safe_stop() may clear it meanwhile
        if final is None:
            return True
        st = self.read_status()
        if not st:
            return False
        return all(abs(a - f) <= tol_deg
                   for a, f in zip(st['actual_wire_deg'], final))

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
        """Model-frame target of the most recent point_move/CT
        waypoint (deg6), or None if nothing has been commanded yet. Used by
        the motion-analysis log's "cmd" column - the actual servo target at
        that instant, as opposed to the MoveIt plan's desired setpoint."""
        return self._last_target_deg

    def read_status(self):
        """-> dict(actual_model_deg, actual_wire_deg, status, alarm, cmd_ack,
        estop, stopping, hb_trip, proto34, any_busy) or None. set A: estop/stopping =
        Status_Word bits 10/11; also keeps the D124 shadow honest - see
        below. sets C/D: proto34 = the protocol marker (bit 14), cached for
        the proto34 property; the pause bits 8/9 are read with pause_state()."""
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
        estop = bool(status & (1 << ST_ESTOP_BIT))
        stopping = bool(status & (1 << ST_STOPPING_BIT))
        self._alarm, self._estop, self._stopping = alarm, estop, stopping
        hb_trip = bool(status & (1 << ST_HB_TRIP_BIT))
        self._hb_trip = hb_trip
        proto34 = bool(status & (1 << ST_PROTO34_BIT))
        self._proto34 = proto34
        self._pause_latched = proto34 and bool(status & (1 << ST_PAUSE_LATCH_BIT))
        if hb_trip:
            # set B: on a heartbeat trip the ladder cancels pending commands
            # and zeroes D126 but leaves Servo ON alone - mirror exactly that
            with self._cmd_lock:
                self._d124 &= ~((1 << _B['START']) | (1 << _B['PAUSE'])
                                | (1 << _B['RESUME']))
                self._jog_bits = 0
        self._status_t = time.time()
        if alarm or estop:
            # set A: the ladder drops Servo ON (D124.0) and cancels pending
            # commands on an alarm / E-stop. Drop the same bits from the
            # SHADOW (no register write) and forget the armed mode, so an
            # unrelated D124 write - e.g. Reset Alarm - can no longer
            # silently re-assert Servo ON / Start; the next arm_position()
            # then re-sends the whole gate, explicitly.
            with self._cmd_lock:
                self._d124 &= ~((1 << _B['SERVO']) | (1 << _B['START'])
                                | (1 << _B['PAUSE']) | (1 << _B['RESUME']))
                self._jog_bits = 0      # ladder zeroes D126 as well
                self._mode = None
        return {
            'actual_wire_deg': wire,
            'actual_model_deg': self.wire_to_model(wire),
            'status': status,
            'alarm': alarm,
            'cmd_ack': cmd_ack,
            'estop': estop,
            'hb_trip': hb_trip,
            'stopping': stopping,
            'proto34': proto34,
            'any_busy': proto34 and bool(status & (1 << ST_ANY_BUSY_BIT)),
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
        """Set/clear ONE Y coil: Y{address+index}. set C: an index outside
        0-15 (the panel/program-step UI only offers Y0-Y15) is REFUSED
        (False + last_error) - it used to be clamped, so a bad program file
        silently switched Y0 or Y15 instead."""
        if isinstance(index, bool) or not isinstance(index, int) \
                or not 0 <= index <= 15:
            self.last_error = f"write_output: Y index {index!r} outside 0-15"
            return False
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
        # set A: the ladder also refuses the CT start (Ct_Start_OK = 0)
        # while the E-stop or the stop latch is active, and on any alarm
        if st.get('estop'):
            missing.append("E-STOP active")
        if st.get('stopping'):
            missing.append("STOP latch active (still stopping)")
        if st.get('hb_trip'):
            missing.append("PLC watchdog tripped (press STOP or Reset)")
        if st.get('alarm'):
            missing.append(f"Alarm {st['alarm']}")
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
        ('B', 5,  "Reserved (M211)", "W", "BIT",    "D124.5"),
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
                    val = bin(x & 0x7FFF) if name == "Status word" else str(x)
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
