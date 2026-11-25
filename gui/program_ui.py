#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/program_ui.py — v2.1 program (teach & run) page, the LEFT column.

UI ported from the old Robot_newgui_v2_3.py ProgramWidget (step table,
record / edit / reorder / loop / save-load JSON); the EXECUTION engine is
rewritten for the current architecture instead of the old in-GUI
interpolation:

  * MOVEJ / HOME -> PlcServo.point_move (ladder section 15) - the module
    interpolates in hardware; done = actuals reach the target (diagram's
    "MOVE J: target joint -> send position to PLC -> in position").
  * MOVEL -> /compute_cartesian_path from the CURRENT pose to the step's
    absolute pose ("use cartesian path = true"), then ONE smooth CT block
    via PlcServo.ct_jog_stream (diagram's MOVE L path). fraction < 100% =
    target unreachable in a straight line -> program error-stops.
  * BEND (v2.9) -> sheet-metal press-brake bend: orbit link6 around the
    die/bend line (a remote pivot = current pose + a tool-frame offset,
    snapshotted at run time) by a commanded angle about World-Y, via
    GuiNode.plan_cartesian_pivot -> the SAME CT block + retry path as MOVEL.
  * DELAY / COMMENT / LABEL / JUMP -> pure sequencer steps.
  * CALL (v3.2) -> run another saved program as a sub-program, optionally
    N times in a row. The sequencer keeps a CALL STACK (_frames): a CALL
    pushes the caller's step list/index/labels, switches to the callee's
    steps, and the end of the callee pops back and continues on the next
    line. Labels therefore stay LOCAL to each program (a JUMP inside a
    sub-program can only see its own labels), recursion is impossible, and
    Loop/finish only ever happen with the stack empty. Sub-programs are
    read from PROGRAMS_DIR and validated (missing file / empty target /
    recursion / depth) BEFORE the run starts, so a broken CALL can never
    stop the program mid-motion.
  * IF / SET_OUT / WAIT_IN (v2.2) -> digital-IO conditions, teach-pendant
    style: IF reads one X input and jumps to a label when true (skip/branch
    pattern, same idiom as an unconditional JUMP); SET_OUT writes one Y
    coil; WAIT_IN blocks the sequencer until an X input reaches the wanted
    level or a timeout elapses. All three read/write PLC.PlcServo's
    read_inputs/write_output (FX5 dedicated Modbus device pattern).
  (MOVEC of the old GUI is not ported. set C: a program file is validated as
  a whole when it is loaded - see parse_program - and a file holding an
  unknown step type or a bad field is REFUSED with a message naming the
  file, the step and the field, instead of loading with steps missing.)

Run/▷To require the PLC connected AND the v2.0 AUTO mode (AUTO = execute,
MANUAL = jog only). While a program runs, MainWindow._prog_running gates
the RViz auto-run edge detector so a stray Plan+Execute can't inject a CT
block mid-program. Teach (record) buttons work any time - they just read
the live /joint_states + TF, which mirror the real robot since v1.5.
"""

import math
import os
import re
import threading
import time
from dataclasses import dataclass, field, asdict

import transforms3d

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QWidget, QGroupBox, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel,
    QPushButton, QSpinBox, QDoubleSpinBox, QLineEdit, QComboBox,
    QTableWidget, QTableWidgetItem, QAbstractItemView, QHeaderView,
    QDialog, QDialogButtonBox, QMessageBox,
    QListWidget,
)

try:
    from .PLC import (RAD2DEG, DEG2RAD, NUM_JOINTS, JN, JOINT_LIMITS_DEG,
                      check_target_deg, ct_seg_times, ct_downsample, sx, fpx)
    from .Jog_controll import CARTJOG_STEP_M, CARTJOG_STEP_RAD
    from .points import (PointPicker, PROGRAMS_DIR, LAST_REF, DIE_KIND, ask_text,
                         DataFileError, load_json_strict, atomic_write_json,
                         num_list, int_in)
    from .variables import VAR_COUNT, VAR_NAMES, VAR_OPS, CMP_OPS, VAR_MIN, VAR_MAX
except ImportError:                       # run as a plain script (no package)
    from PLC import (RAD2DEG, DEG2RAD, NUM_JOINTS, JN, JOINT_LIMITS_DEG,
                     check_target_deg, ct_seg_times, ct_downsample, sx, fpx)
    from Jog_controll import CARTJOG_STEP_M, CARTJOG_STEP_RAD
    from points import (PointPicker, PROGRAMS_DIR, LAST_REF, DIE_KIND, ask_text,
                        DataFileError, load_json_strict, atomic_write_json,
                        num_list, int_in)
    from variables import VAR_COUNT, VAR_NAMES, VAR_OPS, CMP_OPS, VAR_MIN, VAR_MAX

PROG_MOVEJ_TOL_DEG = 0.3      # MOVEJ done when every axis is this close
PROG_MOVEJ_ACK_S = 2.0        # point_move must be acked by the PLC within this
PROG_MOVEJ_TIMEOUT_S = 120.0  # hard cap per MOVEJ
PROG_TICK_MS = 100            # sequencer poll period
PROG_MOVEL_RETRIES = 2        # CT-timeout auto-retries per MOVEL step. The CT
                              # start gate can silently refuse a block (Ct_Ack
                              # echoes even when the gate fails - see
                              # PLC._CT_GATE_BITS) which shows up as a
                              # 'timeout'; a force-re-armed resend recovers it,
                              # so retry before stopping the whole program.
PROG_MOVEL_PREFILL = 12       # CT points loaded before start on the MOVEL path
                              # (vs 6 for held cart jog): a bigger head start
                              # keeps the drip-feed ahead of the module's
                              # continuous-path prefetch - the 20260711 stale-
                              # slot executions all began past the prefilled
                              # range. Costs ~40 ms/point of step start latency.
PROG_SETTLE_TOL_DEG = 0.05    # retry: consecutive ticks closer than this =
                              # the arm has stopped moving
PROG_SETTLE_TIMEOUT_S = 4.0   # retry: give up waiting for settle after this
                              # and rehome anyway
PROG_PLAN_RETRIES = 4         # Cartesian-plan retries per MOVEL step, tracked
                              # separately from CT timeouts: a failed plan
                              # never moves the arm, so retrying costs nothing
                              # mechanically. motion_20260711_133404: pick_ik
                              # (mode: local, 0.05 s budget) failed one L005
                              # waypoint 3x in 0.9 s - a transient the old
                              # shared 2-retry budget couldn't outlast even
                              # though the same line had planned fine 292
                              # cycles in a row.
PROG_PLAN_BACKOFF_S = 2.0     # BASE wait before re-planning after a plan
                              # failure; doubles per attempt (2,4,8,16 s -
                              # ~30 s total). The 133404 failures were
                              # identical because all attempts hit the same
                              # bad window (CPU spike) with the same IK seed;
                              # the follow-up 170613 stop showed a flat
                              # 2 s x 4 ladder (8.4 s) still fits inside a
                              # longer load window - grow the wait instead.
PROG_RESUME_READY_S = 5.0     # v3.1: after Resume is clicked, how long to wait
                              # for the ladder's 'restart ready' (D212.9) before
                              # falling back to PAUSED. Decel takes well under a
                              # second; if bit 9 hasn't come by now it never
                              # will (axis stuck BUSY / ladder issue) - give the
                              # button back instead of hanging in RESUMING...
                              # forever (field test 2026-07-17 14:11).
PROG_PAUSE_LATCH_S = 1.0      # set D (ladder v3.4): how long a hardware pause
                              # request is repeated while the ladder does not
                              # report the latch (D212.8). It ignores - and
                              # consumes - a request while no axis is BUSY,
                              # which is also true for the first scans after
                              # a CT start; past this the pause is treated
                              # as a purely local one (nothing was moving).
                              # VERIFY on the machine: must be longer than
                              # the ladder's Ct_Start_Hold (50 SCANS - 0.2 s
                              # at the assumed 4 ms scan), because the ladder
                              # keeps a request pending that long before it
                              # latches. A latch that still comes later is
                              # picked up again by _late_latch.
PROG_PAUSE_NOSTATUS_S = 3.0   # set D: a hardware pause on the v3.4 ladder
                              # that gets no status read for this long ends
                              # the run ("PLC lost") instead of waiting in
                              # PAUSING / RESUMING without a limit.
PROG_PULSE_MS = 100           # old ladder only: how long the PC holds the
                              # pause (D124.7) / resume (D124.8) request
PROG_STOP_WAIT_S = 5.0        # set A: how long the sequencer holds a step back
                              # while the PLC's stop latch (D212.11) is still
                              # active before giving up on the run - the
                              # ladder refuses new starts during the latch.
PROG_CALL_MAX_DEPTH = 5       # CALL nesting limit (main -> 5 sub-programs
                              # deep). Recursion is already refused by name,
                              # so this only catches an accidentally deep
                              # tree; it is checked BOTH when validating
                              # before the run and when pushing a frame.


@dataclass
class ProgramStep:
    """One program row. Angles are stored in RADIANS (like the old GUI's
    JSON files), Cartesian pos in metres + euler in radians (sxyz)."""
    type: str
    name: str
    joints: list = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    pos: list = field(default_factory=lambda: [0.0] * 3)
    euler: list = field(default_factory=lambda: [0.0] * 3)
    speed: int = 50
    delay_ms: int = 1000
    target: str = ""              # LABEL name / JUMP / IF jump destination
    io_index: int = 0             # IF/WAIT_IN: X0-15 ; SET_OUT: Y0-15
    io_state: bool = True         # desired/wanted level (True=ON)
    timeout_ms: int = 5000        # WAIT_IN: give up after this long
    offset: list = field(default_factory=lambda: [0.0] * 3)   # BEND: link6->die (m, tool frame)
    bend_angle: float = 0.0       # BEND: angle to swing about the die, rad (sign=dir)
    point_ref: str = ""           # MOVEJ/MOVEL: global-point name (resolved at run time)
    off_pos: list = field(default_factory=lambda: [0.0] * 3)   # MOVEL: pose offset xyz (m)
    off_rot: list = field(default_factory=lambda: [0.0] * 3)   # MOVEL: pose offset rx/ry/rz (rad)
    off_frame: str = "world"      # MOVEL offset frame: 'world' | 'tool'
    repeat: int = 1               # CALL: run the sub-program this many times
    var_index: int = 0            # SET_VAR/IF(var): which variable (D0-D15)
    var_op: str = "="             # SET_VAR: '=' | '+=' | '-='
    var_value: int = 0            # SET_VAR operand / IF(var) right-hand side
    if_src: str = "input"         # IF condition source: 'input' (X) | 'var' (D)
    cmp_op: str = ">"             # IF(var): '>' '<' '>=' '<=' '==' '!='

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        known = {k: d[k] for k in
                 ('type', 'name', 'joints', 'pos', 'euler', 'speed',
                  'delay_ms', 'target', 'io_index', 'io_state', 'timeout_ms',
                  'offset', 'bend_angle', 'point_ref', 'off_pos', 'off_rot',
                  'off_frame', 'repeat', 'var_index', 'var_op', 'var_value',
                  'if_src', 'cmp_op')
                 if k in d}
        return cls(**known)


# ── set C: program files - names, validation, loading ────────────────────
STEP_TYPES = ('MOVEJ', 'MOVEL', 'HOME', 'DELAY', 'COMMENT', 'LABEL', 'JUMP',
              'IF', 'SET_OUT', 'WAIT_IN', 'BEND', 'CALL', 'SET_VAR')
_MAX_MS = 24 * 3600 * 1000    # sanity cap for delay_ms / timeout_ms (one day)


class ProgramFileError(DataFileError):
    """A program name or program file the GUI refuses. str() is the text for
    the operator: it names the file, the step number and the field."""


def program_path(name):
    """-> the absolute path of saved program `name`. The name is used for
    Save, Load and as a CALL target and comes from a text box or from a
    file. It must not be empty, start with '.', or contain '/', '\\' or a
    control / non-printable character - any other text is fine (letters of
    any language, brackets, '+', ','...). What keeps it inside PROGRAMS_DIR
    is the check below: the resolved file must sit directly in that folder
    (no '../x', no absolute path, no link pointing elsewhere).
    Raises ProgramFileError otherwise."""
    if not isinstance(name, str) or not name or name.startswith('.') \
            or not all(ch.isprintable() and ch not in '/\\' for ch in name):
        raise ProgramFileError(
            f"program name {name!r} is not allowed - it must not be empty, "
            "start with '.', or contain '/', '\\' or control characters")
    root = os.path.realpath(PROGRAMS_DIR)
    path = os.path.realpath(os.path.join(root, name + ".json"))
    if os.path.dirname(path) != root:
        raise ProgramFileError(f"program {name!r} is not a file inside {root}")
    return path


def _is_num(v):
    try:
        return (isinstance(v, (int, float)) and not isinstance(v, bool)
                and math.isfinite(v))
    except OverflowError:             # an int too large for a float (see
        return False                  # points.is_num) - not a usable number


# field -> (check, what a valid value is). A field is checked whenever it is
# present, whatever the step type (to_dict writes every field of every step);
# a missing field takes the ProgramStep default, as it always did - older
# files simply lack the newer fields.
_STEP_FIELDS = {
    'name':       (lambda v: isinstance(v, str), "a text"),
    'joints':     (lambda v: num_list(v, NUM_JOINTS),
                   f"{NUM_JOINTS} finite numbers (rad)"),
    'pos':        (lambda v: num_list(v, 3), "3 finite numbers (m)"),
    'euler':      (lambda v: num_list(v, 3), "3 finite numbers (rad)"),
    'offset':     (lambda v: num_list(v, 3), "3 finite numbers (m)"),
    'off_pos':    (lambda v: num_list(v, 3), "3 finite numbers (m)"),
    'off_rot':    (lambda v: num_list(v, 3), "3 finite numbers (rad)"),
    'speed':      (lambda v: int_in(v, 1, 100), "a whole number 1..100"),
    'delay_ms':   (lambda v: int_in(v, 0, _MAX_MS), f"a whole number 0..{_MAX_MS}"),
    'timeout_ms': (lambda v: int_in(v, 0, _MAX_MS), f"a whole number 0..{_MAX_MS}"),
    'target':     (lambda v: isinstance(v, str), "a text"),
    'io_index':   (lambda v: int_in(v, 0, 15), "a whole number 0..15"),
    'io_state':   (lambda v: isinstance(v, bool), "true or false"),
    'bend_angle': (lambda v: _is_num(v) and abs(v) <= 2 * math.pi,
                   "a finite number within +-2*pi (rad)"),
    'point_ref':  (lambda v: isinstance(v, str), "a text"),
    'off_frame':  (lambda v: v in ('world', 'tool'), "'world' or 'tool'"),
    'repeat':     (lambda v: int_in(v, 1, 9999), "a whole number 1..9999"),
    'var_index':  (lambda v: int_in(v, 0, VAR_COUNT - 1),
                   f"a whole number 0..{VAR_COUNT - 1}"),
    'var_op':     (lambda v: isinstance(v, str) and v in VAR_OPS,
                   "one of " + " ".join(VAR_OPS)),
    'var_value':  (lambda v: int_in(v, VAR_MIN, VAR_MAX),
                   f"a whole number {VAR_MIN}..{VAR_MAX}"),
    'if_src':     (lambda v: v in ('input', 'var'), "'input' or 'var'"),
    'cmp_op':     (lambda v: isinstance(v, str) and v in CMP_OPS,
                   "one of " + " ".join(CMP_OPS)),
}
# fields a step of that type cannot run without (a default would be a pose)
_STEP_REQUIRED = {'MOVEJ': ('joints',), 'HOME': ('joints',),
                  'MOVEL': ('pos', 'euler')}


def parse_program(data):
    """Validate the content of a program file and build its steps.
    -> [ProgramStep]. Raises ProgramFileError "step N (TYPE 'name'): field
    'x' must be ..." on the first problem: wrong top-level shape, a step
    that is not an object, an unknown step type, a field of the wrong type /
    length / range, NaN or Infinity anywhere, or MOVEJ/HOME joints outside
    the joint limits (when the step is not bound to a global point - a bound
    step takes its joints from the registry at run time, where PlcServo
    checks them). Nothing is skipped or patched: the file loads completely
    or not at all."""
    raw = data.get('steps') if isinstance(data, dict) else data
    if not isinstance(raw, list):
        raise ProgramFileError("top level must be an object with a 'steps' list")
    steps = []
    for n, d in enumerate(raw, 1):
        if not isinstance(d, dict):
            raise ProgramFileError(f"step {n}: not an object")
        t = d.get('type')
        if not isinstance(t, str) or t not in STEP_TYPES:
            raise ProgramFileError(f"step {n}: field 'type' = {t!r} is not a "
                                   "known step type")
        where = f"step {n} ({t} {d.get('name')!r})"
        for key in ('name',) + _STEP_REQUIRED.get(t, ()):
            if key not in d:
                raise ProgramFileError(f"{where}: field '{key}' is missing")
        for key, (ok, want) in _STEP_FIELDS.items():
            if key in d and not ok(d[key]):
                raise ProgramFileError(
                    f"{where}: field '{key}' must be {want}, not {d[key]!r}")
        if t in ('MOVEJ', 'HOME') and not d.get('point_ref'):
            _clean, why = check_target_deg([a * RAD2DEG for a in d['joints']])
            if why:
                raise ProgramFileError(f"{where}: field 'joints': {why}")
        steps.append(ProgramStep.from_dict(d))
    return steps


def load_program_file(name):
    """Read + validate saved program `name` -> [ProgramStep]. Raises
    ProgramFileError (a ValueError) whose text starts with the file name.
    Used by Load AND by CALL resolution, so a sub-program is checked exactly
    like the program on screen - before the run starts."""
    path = program_path(name)
    fname = os.path.basename(path)
    try:
        data = load_json_strict(path)
    except OSError as ex:
        raise ProgramFileError(f"{fname}: cannot read ({ex.strerror or ex})") from None
    except (ValueError, RecursionError) as ex:
        raise ProgramFileError(f"{fname}: not valid JSON ({ex})") from None
    try:
        return parse_program(data)
    except ProgramFileError as ex:
        raise ProgramFileError(f"{fname}: {ex}") from None


class StepEditDialog(QDialog):
    """Edit one step - ported (trimmed) from the v2_3 StepEditDialog."""

    def __init__(self, step: ProgramStep, parent=None, registry=None,
                 programs=None):
        super().__init__(parent)
        self._step = step
        self._reg = registry
        self.setWindowTitle(f"Edit  {step.type}  —  {step.name}")
        self.setMinimumWidth(sx(380))
        bold = QFont()
        bold.setBold(True)
        lay = QVBoxLayout(self)
        lay.setSpacing(8)

        row = QHBoxLayout()
        row.addWidget(QLabel("Name:"))
        self._name = QLineEdit(step.name)
        row.addWidget(self._name)
        lay.addLayout(row)

        t = step.type
        self._j_spins = self._c_spins = None
        self._delay = self._speed_sp = self._target = None
        self._io_combo = self._io_state_combo = self._timeout = None
        self._b_off = self._b_angle = None       # BEND offset spins / angle
        self._b_picker = None                     # BEND die-point picker
        self._picker = None                       # MOVEJ/MOVEL global-point picker
        self._off_spins = self._off_frame = None  # MOVEL pose-offset spins / frame
        self._call_combo = self._repeat = None    # CALL sub-program / repeat count
        self._var_combo = self._var_op = self._var_val = None   # SET_VAR / IF(var)
        self._cmp_combo = self._if_src = None

        # v2.9: MOVEJ/MOVEL can bind a GLOBAL point by name - resolved fresh at
        # run time, so editing that point later moves every program using it.
        if t in ('MOVEJ', 'MOVEL') and registry is not None:
            pr = QHBoxLayout()
            pr.addWidget(QLabel("Global point:"))
            self._picker = PointPicker(registry, step.point_ref,
                                       allow_last=(t == 'MOVEL'))
            self._picker.setToolTip(
                "Bind a global point (type to search): empty = use the raw\n"
                "coordinates below. With a point, the pose is resolved from the\n"
                "registry at RUN time (edit the point once, every program follows).\n"
                f"{LAST_REF} = base on the CURRENT pose, so the offset becomes a\n"
                "relative move continuing from the last step (Z−30 then Z+30 = back)")
            pr.addWidget(self._picker, 1)
            lay.addLayout(pr)

        if t in ('MOVEJ', 'HOME'):
            grp = QGroupBox("Joint Angles")
            grid = QGridLayout(grp)
            self._j_spins = []
            for i, jn in enumerate(JN):
                lbl = QLabel(jn)
                lbl.setFont(bold)
                grid.addWidget(lbl, i, 0)
                sp = QDoubleSpinBox()
                # set C: the joint's own limits (was +-360 for every joint) -
                # a value PlcServo would refuse cannot be typed in
                sp.setRange(*JOINT_LIMITS_DEG[i])
                sp.setDecimals(2)
                sp.setSuffix(" °")
                sp.setValue(step.joints[i] * RAD2DEG if i < len(step.joints) else 0.0)
                grid.addWidget(sp, i, 1)
                self._j_spins.append(sp)
            lay.addWidget(grp)
            self._add_speed(lay, step)

        elif t == 'MOVEL':
            grp = QGroupBox("Target pose (world)  — straight line from the current pose")
            grid = QGridLayout(grp)
            axes = [("X", " m", -2.0, 2.0, 4, step.pos[0]),
                    ("Y", " m", -2.0, 2.0, 4, step.pos[1]),
                    ("Z", " m", -2.0, 2.0, 4, step.pos[2]),
                    ("Rx", " °", -180.0, 180.0, 2, step.euler[0] * RAD2DEG),
                    ("Ry", " °", -180.0, 180.0, 2, step.euler[1] * RAD2DEG),
                    ("Rz", " °", -180.0, 180.0, 2, step.euler[2] * RAD2DEG)]
            self._c_spins = []
            for i, (nm, suf, lo, hi, dec, val) in enumerate(axes):
                lbl = QLabel(nm)
                lbl.setFont(bold)
                grid.addWidget(lbl, i, 0)
                sp = QDoubleSpinBox()
                sp.setRange(lo, hi)
                sp.setDecimals(dec)
                sp.setSuffix(suf)
                sp.setValue(val)
                grid.addWidget(sp, i, 1)
                self._c_spins.append(sp)
            lay.addWidget(grp)

            # v2.9: pose offset applied to the (point or raw) target - approach/
            # depart poses like "pick01 + Z 50mm". World or Tool axes per step.
            ogrp = QGroupBox("Offset (added to the target/global point)")
            og = QGridLayout(ogrp)
            fr = QHBoxLayout()
            fr.addWidget(QLabel("Frame:"))
            self._off_frame = QComboBox()
            self._off_frame.addItem("World", 'world')
            self._off_frame.addItem("Tool", 'tool')
            self._off_frame.setCurrentIndex(
                self._off_frame.findData(step.off_frame or 'world'))
            self._off_frame.setToolTip(
                "World = world axes (e.g. Z is vertical)\nTool = the tool's own axes at that pose")
            fr.addWidget(self._off_frame)
            fr.addStretch()
            fw = QWidget()
            fw.setLayout(fr)
            og.addWidget(fw, 0, 0, 1, 4)
            self._off_spins = []
            oaxes = [("X", " mm", -2000.0, 2000.0, 1, step.off_pos[0] * 1000.0),
                     ("Y", " mm", -2000.0, 2000.0, 1, step.off_pos[1] * 1000.0),
                     ("Z", " mm", -2000.0, 2000.0, 1, step.off_pos[2] * 1000.0),
                     ("Rx", " °", -180.0, 180.0, 1, step.off_rot[0] * RAD2DEG),
                     ("Ry", " °", -180.0, 180.0, 1, step.off_rot[1] * RAD2DEG),
                     ("Rz", " °", -180.0, 180.0, 1, step.off_rot[2] * RAD2DEG)]
            for i, (nm, suf, lo, hi, dec, val) in enumerate(oaxes):
                r, c = divmod(i, 3)
                cell = QHBoxLayout()
                lbl = QLabel(nm)
                lbl.setFont(bold)
                cell.addWidget(lbl)
                sp = QDoubleSpinBox()
                sp.setRange(lo, hi)
                sp.setDecimals(dec)
                sp.setSuffix(suf)
                sp.setValue(val)
                cell.addWidget(sp)
                cw = QWidget()
                cw.setLayout(cell)
                og.addWidget(cw, r + 1, c)
                self._off_spins.append(sp)
            lay.addWidget(ogrp)
            self._add_speed(lay, step)

        elif t == 'BEND':
            grp = QGroupBox("Sheet-metal bend — rotate about the die line (World-Y)")
            grid = QGridLayout(grp)
            lbl = QLabel("Die point (⌖)")
            lbl.setFont(bold)
            grid.addWidget(lbl, 0, 0)
            self._b_picker = PointPicker(registry, step.point_ref,
                                         kinds=(DIE_KIND,)) \
                if registry is not None else None
            if self._b_picker is not None:
                self._b_picker.setToolTip(
                    "Bind a CALIBRATED die-centre point (made with Points →\n"
                    "⌖ Die centre…): the bend pivots about that world position,\n"
                    "the same pivot every run regardless of where the gripper\n"
                    "is. Empty = use the tool-frame offset below instead.")
                grid.addWidget(self._b_picker, 0, 1)
            grid.addWidget(QLabel("Offset link6 → die (tool frame):"), 1, 0, 1, 2)
            self._b_off = []
            for i, nm in enumerate(("X", "Y", "Z")):
                lbl = QLabel(nm)
                lbl.setFont(bold)
                grid.addWidget(lbl, i + 2, 0)
                sp = QDoubleSpinBox()
                sp.setRange(-2000.0, 2000.0)
                sp.setDecimals(1)
                sp.setSuffix(" mm")
                sp.setValue((step.offset[i] if i < len(step.offset) else 0.0) * 1000.0)
                grid.addWidget(sp, i + 2, 1)
                self._b_off.append(sp)
            lbl = QLabel("Bend angle")
            lbl.setFont(bold)
            grid.addWidget(lbl, 5, 0)
            self._b_angle = QDoubleSpinBox()
            self._b_angle.setRange(-180.0, 180.0)
            self._b_angle.setDecimals(1)
            self._b_angle.setSuffix(" °")
            self._b_angle.setValue(step.bend_angle * RAD2DEG)
            self._b_angle.setToolTip("Bend angle (about the die line); +/− sign = direction")
            grid.addWidget(self._b_angle, 5, 1)
            lay.addWidget(grp)
            self._add_speed(lay, step)
            if self._b_picker is not None:
                # a bound die point supersedes the manual offset - grey the
                # spins out so it's obvious which source the pivot comes from
                def _b_mode(_txt=None):
                    manual = not self._b_picker.value()
                    for sp in self._b_off:
                        sp.setEnabled(manual)
                self._b_picker.currentTextChanged.connect(_b_mode)
                _b_mode()

        elif t == 'DELAY':
            r = QHBoxLayout()
            r.addWidget(QLabel("Duration:"))
            self._delay = QSpinBox()
            self._delay.setRange(50, 600000)
            self._delay.setSuffix(" ms")
            self._delay.setValue(step.delay_ms)
            r.addWidget(self._delay)
            r.addStretch()
            lay.addLayout(r)

        elif t == 'COMMENT':
            pass                          # name field above IS the text

        elif t in ('LABEL', 'JUMP'):
            r = QHBoxLayout()
            r.addWidget(QLabel("Label name:" if t == 'LABEL' else "Go to label:"))
            self._target = QLineEdit(step.target)
            r.addWidget(self._target)
            lay.addLayout(r)

        elif t == 'IF':
            # v3.3: one IF, two condition sources - an X input (as before) or
            # a D variable compared with a number. Picking the source swaps
            # which group is shown; both keep their own settings so flipping
            # back and forth loses nothing.
            sr = QHBoxLayout()
            sr.addWidget(QLabel("Condition on:"))
            self._if_src = QComboBox()
            self._if_src.addItem("X input", 'input')
            self._if_src.addItem("Variable (D)", 'var')
            self._if_src.setCurrentIndex(
                self._if_src.findData(step.if_src or 'input'))
            sr.addWidget(self._if_src)
            sr.addStretch()
            lay.addLayout(sr)

            self._if_io_grp = QGroupBox("Input is (jump to label when true)")
            grid = QGridLayout(self._if_io_grp)
            grid.addWidget(QLabel("Input:"), 0, 0)
            self._io_combo = QComboBox()
            self._io_combo.addItems([f"X{i}" for i in range(16)])
            self._io_combo.setCurrentIndex(step.io_index)
            grid.addWidget(self._io_combo, 0, 1)
            grid.addWidget(QLabel("Is:"), 1, 0)
            self._io_state_combo = QComboBox()
            self._io_state_combo.addItems(["ON", "OFF"])
            self._io_state_combo.setCurrentIndex(0 if step.io_state else 1)
            grid.addWidget(self._io_state_combo, 1, 1)
            lay.addWidget(self._if_io_grp)

            self._if_var_grp = QGroupBox("Variable is (jump to label when true)")
            vg = QHBoxLayout(self._if_var_grp)
            self._var_combo = QComboBox()
            self._var_combo.addItems(VAR_NAMES)
            self._var_combo.setCurrentIndex(
                max(0, min(VAR_COUNT - 1, step.var_index)))
            vg.addWidget(self._var_combo)
            self._cmp_combo = QComboBox()
            self._cmp_combo.addItems(list(CMP_OPS))
            if step.cmp_op in CMP_OPS:
                self._cmp_combo.setCurrentIndex(list(CMP_OPS).index(step.cmp_op))
            vg.addWidget(self._cmp_combo)
            self._var_val = QSpinBox()
            self._var_val.setRange(VAR_MIN, VAR_MAX)
            self._var_val.setValue(step.var_value)
            vg.addWidget(self._var_val, 1)
            lay.addWidget(self._if_var_grp)

            def _swap():
                is_var = self._if_src.currentData() == 'var'
                self._if_io_grp.setVisible(not is_var)
                self._if_var_grp.setVisible(is_var)
                self.adjustSize()
            self._if_src.currentIndexChanged.connect(lambda _i: _swap())
            _swap()

            r = QHBoxLayout()
            r.addWidget(QLabel("Jump to label:"))
            self._target = QLineEdit(step.target)
            r.addWidget(self._target)
            lay.addLayout(r)
            note = QLabel("True → jump to the label. False → the next line "
                          "(that line is your 'else').")
            note.setWordWrap(True)
            note.setStyleSheet("color:#666;")
            lay.addWidget(note)

        elif t == 'SET_VAR':
            grp = QGroupBox("Set / count a variable")
            vg = QHBoxLayout(grp)
            self._var_combo = QComboBox()
            self._var_combo.addItems(VAR_NAMES)
            self._var_combo.setCurrentIndex(
                max(0, min(VAR_COUNT - 1, step.var_index)))
            vg.addWidget(self._var_combo)
            self._var_op = QComboBox()
            self._var_op.addItems(list(VAR_OPS))
            if step.var_op in VAR_OPS:
                self._var_op.setCurrentIndex(list(VAR_OPS).index(step.var_op))
            self._var_op.setToolTip("=  set to the value\n"
                                    "+= add the value (count up)\n"
                                    "-= subtract the value")
            vg.addWidget(self._var_op)
            self._var_val = QSpinBox()
            self._var_val.setRange(VAR_MIN, VAR_MAX)
            self._var_val.setValue(step.var_value)
            vg.addWidget(self._var_val, 1)
            lay.addWidget(grp)

        elif t == 'CALL':
            grp = QGroupBox("Sub-program")
            grid = QGridLayout(grp)
            grid.addWidget(QLabel("Program:"), 0, 0)
            self._call_combo = QComboBox()
            names = list(programs or [])
            if step.target and step.target not in names:
                # the bound program was deleted/renamed on disk - keep the
                # name visible (and red at run time) instead of silently
                # rebinding this step to whatever happens to be first
                names.insert(0, step.target)
            self._call_combo.addItems(names)
            if step.target in names:
                self._call_combo.setCurrentIndex(names.index(step.target))
            self._call_combo.setToolTip(
                "The saved program to run here. It runs to its end, then this\n"
                "program continues on the next line. Labels are local: a JUMP\n"
                "inside the sub-program cannot jump out of it.")
            grid.addWidget(self._call_combo, 0, 1)
            grid.addWidget(QLabel("Repeat:"), 1, 0)
            self._repeat = QSpinBox()
            self._repeat.setRange(1, 9999)
            self._repeat.setSuffix(" ×")
            self._repeat.setValue(max(1, step.repeat))
            self._repeat.setToolTip("Run the sub-program this many times in a row")
            grid.addWidget(self._repeat, 1, 1)
            lay.addWidget(grp)
            if not names:
                warn = QLabel("No saved programs yet — save one first.")
                warn.setStyleSheet("color:#aa2222;")
                lay.addWidget(warn)

        elif t == 'SET_OUT':
            grp = QGroupBox("Output")
            grid = QGridLayout(grp)
            grid.addWidget(QLabel("Output:"), 0, 0)
            self._io_combo = QComboBox()
            self._io_combo.addItems([f"Y{i}" for i in range(16)])
            self._io_combo.setCurrentIndex(step.io_index)
            grid.addWidget(self._io_combo, 0, 1)
            grid.addWidget(QLabel("Set:"), 1, 0)
            self._io_state_combo = QComboBox()
            self._io_state_combo.addItems(["ON", "OFF"])
            self._io_state_combo.setCurrentIndex(0 if step.io_state else 1)
            grid.addWidget(self._io_state_combo, 1, 1)
            lay.addWidget(grp)

        elif t == 'WAIT_IN':
            grp = QGroupBox("Wait for input")
            grid = QGridLayout(grp)
            grid.addWidget(QLabel("Input:"), 0, 0)
            self._io_combo = QComboBox()
            self._io_combo.addItems([f"X{i}" for i in range(16)])
            self._io_combo.setCurrentIndex(step.io_index)
            grid.addWidget(self._io_combo, 0, 1)
            grid.addWidget(QLabel("Until:"), 1, 0)
            self._io_state_combo = QComboBox()
            self._io_state_combo.addItems(["ON", "OFF"])
            self._io_state_combo.setCurrentIndex(0 if step.io_state else 1)
            grid.addWidget(self._io_state_combo, 1, 1)
            lay.addWidget(grp)
            r = QHBoxLayout()
            r.addWidget(QLabel("Timeout:"))
            self._timeout = QSpinBox()
            self._timeout.setRange(100, 600000)
            self._timeout.setSuffix(" ms")
            self._timeout.setValue(step.timeout_ms)
            r.addWidget(self._timeout)
            r.addStretch()
            lay.addLayout(r)

        # v2.9.1: a bound global point drives the target pose/joints - show
        # its live values and lock the fields so they can't drift out of
        # sync with the point (edit the point itself to move it instead).
        if self._picker is not None:
            def _sync_target(_text=None):
                name = self._picker.value()
                pt = (self._reg.get(name)
                      if name and name != LAST_REF else None)
                locked = pt is not None
                if self._j_spins is not None:
                    if pt is not None:
                        for sp, v in zip(self._j_spins, pt.joints):
                            sp.blockSignals(True)
                            sp.setValue(v * RAD2DEG)
                            sp.blockSignals(False)
                    for sp in self._j_spins:
                        sp.setEnabled(not locked)
                if self._c_spins is not None:
                    if pt is not None:
                        vals = list(pt.pos) + list(pt.euler)
                        for sp, v, is_ang in zip(
                                self._c_spins, vals,
                                (False, False, False, True, True, True)):
                            sp.blockSignals(True)
                            sp.setValue(v * RAD2DEG if is_ang else v)
                            sp.blockSignals(False)
                    for sp in self._c_spins:
                        sp.setEnabled(not locked)
            self._picker.currentTextChanged.connect(_sync_target)
            _sync_target(step.point_ref)

        btns = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        lay.addWidget(btns)

    def _add_speed(self, lay, step):
        r = QHBoxLayout()
        r.addWidget(QLabel("Speed:"))
        self._speed_sp = QSpinBox()
        self._speed_sp.setRange(1, 100)
        self._speed_sp.setSuffix(" %")
        self._speed_sp.setValue(step.speed)
        r.addWidget(self._speed_sp)
        r.addStretch()
        lay.addLayout(r)

    def get_step(self):
        s = self._step
        s.name = self._name.text().strip() or s.name
        if self._j_spins is not None:
            s.joints = [sp.value() * DEG2RAD for sp in self._j_spins]
        if self._c_spins is not None:
            s.pos = [sp.value() for sp in self._c_spins[:3]]
            s.euler = [sp.value() * DEG2RAD for sp in self._c_spins[3:]]
        if self._delay is not None:
            s.delay_ms = self._delay.value()
        if self._speed_sp is not None:
            s.speed = self._speed_sp.value()
        if self._target is not None:
            s.target = self._target.text().strip()
        if self._io_combo is not None:
            s.io_index = self._io_combo.currentIndex()
            s.io_state = (self._io_state_combo.currentText() == "ON")
        if self._timeout is not None:
            s.timeout_ms = self._timeout.value()
        if self._b_off is not None:
            s.offset = [sp.value() / 1000.0 for sp in self._b_off]
            s.bend_angle = self._b_angle.value() * DEG2RAD
            if self._b_picker is not None:
                s.point_ref = self._b_picker.value()
        if self._picker is not None:
            s.point_ref = self._picker.value()
        if self._off_spins is not None:
            s.off_pos = [sp.value() / 1000.0 for sp in self._off_spins[:3]]
            s.off_rot = [sp.value() * DEG2RAD for sp in self._off_spins[3:]]
            s.off_frame = self._off_frame.currentData()
        if self._call_combo is not None:
            s.target = self._call_combo.currentText()
            s.repeat = self._repeat.value()
        # IF keeps BOTH condition sources filled in (the hidden one is not
        # cleared), so switching source back and forth is lossless
        if self._var_combo is not None:
            s.var_index = self._var_combo.currentIndex()
            s.var_value = self._var_val.value()
        if self._var_op is not None:
            s.var_op = self._var_op.currentText()
        if self._cmp_combo is not None:
            s.cmp_op = self._cmp_combo.currentText()
        if self._if_src is not None:
            s.if_src = self._if_src.currentData()
        return s


class ProgramPickDialog(QDialog):
    """Open-file-style program picker: every program in PROGRAMS_DIR listed at
    once (plain names - the .json suffix is never shown), click one and press
    OK, or just double-click it."""

    def __init__(self, names, current="", parent=None):
        super().__init__(parent)
        self.setWindowTitle("Load Program")
        self.setMinimumSize(sx(320), sx(400))
        self._new = False
        self._deleted = set()          # names removed from disk in this dialog
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("Select program:"))
        self._list = QListWidget()
        self._list.addItems(names)
        if current in names:
            self._list.setCurrentRow(names.index(current))
        elif names:
            self._list.setCurrentRow(0)
        self._list.itemDoubleClicked.connect(lambda _i: self.accept())
        lay.addWidget(self._list, 1)
        btns = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        new_btn = btns.addButton("🆕 New", QDialogButtonBox.ActionRole)
        new_btn.setToolTip("Start a blank program")
        new_btn.clicked.connect(self._pick_new)
        del_btn = btns.addButton("🗑 Delete", QDialogButtonBox.ActionRole)
        del_btn.setToolTip("Delete the selected program file")
        del_btn.clicked.connect(self._delete_selected)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        for b in btns.buttons():
            b.setMinimumWidth(sx(90))
            b.setFixedHeight(sx(32))
        lay.addWidget(btns)

    def _pick_new(self):
        self._new = True
        self.accept()

    def _delete_selected(self):
        it = self._list.currentItem()
        if it is None:
            return
        name = it.text()
        if QMessageBox.question(
                self, "Delete Program",
                f"Delete program '{name}' permanently?\n"
                "This cannot be undone.",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No) != QMessageBox.Yes:
            return
        try:
            os.remove(os.path.join(PROGRAMS_DIR, name + ".json"))
        except OSError as ex:
            QMessageBox.critical(self, "Delete Error", str(ex))
            return
        self._deleted.add(name)
        self._list.takeItem(self._list.row(it))

    def is_new(self):
        return self._new

    def deleted(self):
        return self._deleted

    def name(self):
        it = self._list.currentItem()
        return it.text() if it is not None else ""


class _StatusRelay:
    """Drop-in stand-in for the old footer 'Ready' QLabel: the text is
    invisible state now, and every CHANGE is announced ONCE in Messages
    (via status.showMessage, which the touch layout mirrors there).
    Repeated setText with the same string stays silent."""

    def __init__(self, main):
        self._main = main
        self._text = "Ready"

    def text(self):
        return self._text

    def setText(self, t):
        if t == self._text:
            return
        self._text = t
        self._main.status.showMessage(f"Program: {t}", 6000)


class ProgramPanel(QGroupBox):
    """v2.1 teach & run page (left column). `main` is the MainWindow -
    provides .plc, .node, .auto_btn/._ct_mode (AUTO), .status and the
    ._prog_running flag this panel owns while executing."""

    _CLR = {'MOVEJ': '#1a5fa8', 'MOVEL': '#2a7050', 'DELAY': '#8a5020',
            'HOME': '#555555', 'COMMENT': '#888888', 'LABEL': '#7a3a8a',
            'JUMP': '#aa2266', 'IF': '#b8860b', 'SET_OUT': '#0b8793',
            'WAIT_IN': '#5a8f29', 'BEND': '#8a2a6a', 'CALL': '#4b0082',
            'SET_VAR': '#0b7a4b'}

    def __init__(self, main, parent=None):
        super().__init__("Program (teach && run)", parent)
        self.main = main
        self._steps = []
        self._prog_name = ""           # last saved/loaded name (Save/Load default)
        self._running = False
        self._idx = 0
        self._loop_iter = 0
        self._labels = {}
        self._single = False           # ▷ To : run one step then stop
        self._state = 'idle'           # movej_wait / movel_plan / movel_run / delay
        self._paused = False           # holds the sequencer between steps
        self._pause_t0 = 0.0           # time.time() when the pause began
        self._pre_pause_lbl = ""       # status text to restore on resume
        self._pause_plc = threading.Event()  # v3.0: stalls the MOVEL worker
        self._plc_paused = False       # v3.0: hardware freeze sent (D124.7)
        self._resume_pending = False   # v3.0: resume clicked, waiting on D212.9
        self._resume_req_t = 0.0       # v3.1: when Resume was clicked (timeout)
        # set D: which pause protocol the CURRENT hardware pause uses (the
        # ladder's marker, sampled when the request is sent) + its progress
        self._pause_proto = False      # True = ladder v3.4 (latch + feedback)
        self._pause_req_t = 0.0        # when the hardware pause was requested
        self._pause_seen = False       # D212.8 (latched) has been seen
        self._movel_paused = False     # Pause hit this MOVEL step mid-line
        self._continue_here = False    # settle -> re-plan in place, no rehome
        self._movel_tgt = None         # MOVEL target resolved at the last dispatch
        self._continue_tgt = None      # ... handed to the in-place re-plan
        self._pause_fell_back = False  # request never latched -> local pause
        self._pause_st_t = 0.0         # last good status read of this pause
        self._pulse_busy = False      # old ladder: 100 ms request pulse held
        self._deadline = 0.0
        self._movej_target = None      # deg6
        self._movej_seq = None
        self._movej_t0 = 0.0
        self._movel = {}               # worker <-> tick mailbox
        self._movel_home = None        # deg6 actual at the step's FIRST dispatch -
                                       # retries MOVEJ back here before re-planning
        self._settle_prev = None       # previous-tick actual (settle detection)
        self._settle_deadline = 0.0
        self._plan_retry = 0           # plan-failure retries (separate budget from
                                       # the CT-timeout _movel_retry)
        self._backoff_until = 0.0      # movel_backoff: earliest re-plan time
        self._abort = threading.Event()
        self._stopwait_t0 = None       # set A: since when a step is held back by
                                       # the PLC stop latch (None = not waiting)
        self._wait_step = None         # WAIT_IN: step currently being waited on
        self._wait_deadline = 0.0
        # v3.2 CALL: the sequencer runs `_cur` (frame 0 IS _steps, the edited
        # program), and _frames is the stack of suspended callers. Everything
        # in the run engine indexes _cur/_idx, never _steps directly, so a
        # sub-program's steps, labels and JUMPs are self-contained.
        self._cur = self._steps
        self._frames = []              # [{steps, idx, labels, name, rep_left}]
        self._frame_name = ""          # program whose steps are in _cur
        self._sub_cache = {}           # name -> [ProgramStep], loaded at run start

        lay = QVBoxLayout(self)
        lay.setSpacing(3)

        def btn(parent_lay, label, tip, cb, bg=None, checkable=False, w=None,
                h=28, fs=11):
            b = QPushButton(label)
            b.setFixedHeight(sx(h))
            b.setToolTip(tip)
            if w:
                b.setFixedWidth(sx(w))
            b.setCheckable(checkable)
            if bg:
                b.setStyleSheet(
                    f"QPushButton{{background:{bg};color:white;font-weight:bold;"
                    f"font-size:{fpx(fs)}px;border-radius:4px;padding:0 4px;}}"
                    f"QPushButton:checked{{background:#cc7700;}}"
                    f"QPushButton:disabled{{background:#9a9a9a;color:#e0e0e0;}}")
            else:
                b.setStyleSheet(
                    f"QPushButton{{font-size:{fpx(fs)}px;border-radius:3px;padding:0 4px;"
                    "border:1px solid #bbb;background:#ffffff;}"
                    "QPushButton:checked{background:#1a5fa8;color:white;}")
            b.clicked.connect(cb)
            if parent_lay is not None:
                parent_lay.addWidget(b)
            return b

        # ── table (top, pendant-style) ───────────────────────────
        self._tbl = QTableWidget(0, 5)
        self._tbl.setHorizontalHeaderLabels(["#", "Type", "Name", "Data", "Spd"])
        hh = self._tbl.horizontalHeader()
        hh.setStyleSheet(
            "QHeaderView::section{background:#1a7a3a;color:#ffffff;"
            "border:1px solid #b0b0b0;padding:2px 4px;font-weight:bold;}")
        hh.setSectionResizeMode(3, QHeaderView.Stretch)
        for c in (0, 1, 2, 4):
            hh.setSectionResizeMode(c, QHeaderView.ResizeToContents)
        self._tbl.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setAlternatingRowColors(True)
        self._tbl.verticalHeader().setDefaultSectionSize(sx(22))
        self._tbl.cellDoubleClicked.connect(lambda r, _c: self._edit_step(r))
        lay.addWidget(self._tbl, 1)

        # ── control grid: Run/Pause/Stop | Load/Save+Loop | record/insert/speed ──
        g = QGridLayout()
        g.setSpacing(4)
        g.setColumnStretch(0, 1)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(2, 1)

        self._run_btn = btn(None, "▶ Run",
                            "Run the whole program (AUTO mode required)",
                            self._run, "#1a7a3a", h=38, fs=13)
        g.addWidget(self._run_btn, 0, 0)
        self._pause_btn = btn(None, "⏸ Pause",
                              "Pause - holds after the current step finishes; "
                              "press again to resume", self._toggle_pause,
                              "#cc7700", h=38, fs=13)
        self._pause_btn.setEnabled(False)
        g.addWidget(self._pause_btn, 1, 0)
        g.addWidget(btn(None, "■ Stop", "Stop immediately (STOP)",
                        self._stop, "#aa2222", h=38, fs=13), 3, 0)

        g.addWidget(btn(None, "📂 Load", "Load program from JSON",
                        self._load_program, "#2a5a8a", h=38, fs=13), 0, 1)
        g.addWidget(btn(None, "💾 Save", "Save program to JSON",
                        self._save_program, "#5a3a8a", h=38, fs=13), 1, 1)

        rec = QHBoxLayout()
        rec.setSpacing(4)
        btn(rec, "● MOVEJ", "Record current joint angles as MOVEJ", self._rec_j)
        btn(rec, "↗ MOVEL", "Record current tool pose as MOVEL (straight line)",
            self._rec_l)
        g.addLayout(rec, 0, 2)

        insr = QHBoxLayout()
        insr.setSpacing(4)
        self._ins = QComboBox()
        self._ins.addItems(["offsetP", "offset", "DELAY", "HOME", "BEND",
                            "COMMENT", "LABEL", "JUMP", "IF", "SET_OUT",
                            "WAIT_IN", "CALL", "SET_VAR"])
        self._ins.setToolTip(
            "offsetP = move offset from a chosen GLOBAL point (always measured\n"
            "          from that fixed point)\n"
            "offset  = move offset from the LAST point (the current pose), so\n"
            "          offsets accumulate: Z−30 then Z+30 = back where it was\n"
            "CALL    = run another saved program here (optionally N times),\n"
            "          then carry on with the next line\n"
            "SET_VAR = set/count a variable D0-D15 (IF can then compare it)")
        self._ins.setFixedHeight(sx(26))
        insr.addWidget(self._ins, 1)
        bins = QPushButton("＋")
        bins.setFixedSize(sx(26), sx(26))
        bins.setToolTip("Insert the selected step type")
        bins.clicked.connect(self._add_logic)
        insr.addWidget(bins)
        g.addLayout(insr, 1, 2)

        # last grid row: ■ Stop (col 0) + the 6 step-operation buttons
        # beside it (cols 1-2) + the bare speed % box at the far right
        ops = QHBoxLayout()
        ops.setSpacing(4)
        btn(ops, "▷ To", "Run to the selected step (single step)", self._move_to)
        btn(ops, "✏ Edit", "Edit the step (or double-click it)", self._edit_step)
        btn(ops, "⎘ Dup", "Duplicate the selected step(s) (inserted below)", self._duplicate)
        btn(ops, "✕ Del", "Delete the selected step(s)", self._delete)
        btn(ops, "↑", "Move up", self._up, w=28)
        btn(ops, "↓", "Move down", self._down, w=28)
        ops.addStretch()
        self._speed = QSpinBox()
        self._speed.setRange(1, 100)
        self._speed.setValue(50)
        self._speed.setSuffix("%")
        self._speed.setFixedWidth(sx(66))
        self._speed.setFixedHeight(sx(28))
        self._speed.setToolTip("Speed % stamped onto newly recorded steps")
        ops.addWidget(self._speed)
        g.addLayout(ops, 3, 1, 1, 2)
        lay.addLayout(g)

        # loop widgets live on HIDDEN (the sequencer reads them at program
        # end) - the pendant layout has no loop UI, so looping is off
        self._loop_btn = QPushButton("🔁 Loop", self)
        self._loop_btn.setCheckable(True)
        self._loop_btn.hide()
        self._loop_spin = QSpinBox(self)
        self._loop_spin.setRange(0, 9999)
        self._loop_spin.hide()
        # status text goes to the Messages box (once per change), not a label
        self._lbl = _StatusRelay(main)

        self._timer = QTimer(self)
        self._timer.setInterval(PROG_TICK_MS)
        self._timer.timeout.connect(self._tick)

    # ── live state helpers ───────────────────────────────────────
    def _cur_joints_rad(self):
        return self.main.node.current_joints()          # mux -> real robot

    def _cur_ee(self):
        tf = self.main.node.current_tip_pose()
        if tf is None:
            return None
        t, q = tf.translation, tf.rotation
        eul = transforms3d.euler.quat2euler([q.w, q.x, q.y, q.z], 'sxyz')
        return [t.x, t.y, t.z], list(eul)

    # ── record ───────────────────────────────────────────────────
    def _rec_j(self):
        q = self._cur_joints_rad()
        if q is None:
            self._lbl.setText("no /joint_states yet")
            return
        # set C: a MOVEJ outside the joint limits could never run (PlcServo
        # refuses it) and the saved file would be refused on load
        _clean, why = check_target_deg([a * RAD2DEG for a in q])
        if why:
            self._lbl.setText(f"MOVEJ not recorded: {why}")
            return
        self._push(ProgramStep('MOVEJ', f"P{len(self._steps) + 1:03d}",
                               joints=list(q), speed=self._speed.value()))

    def _rec_l(self):
        ee = self._cur_ee()
        q = self._cur_joints_rad()
        if ee is None or q is None:
            self._lbl.setText("no TF/joint_states yet")
            return
        pos, euler = ee
        self._push(ProgramStep('MOVEL', f"L{len(self._steps) + 1:03d}",
                               joints=list(q), pos=pos, euler=euler,
                               speed=self._speed.value()))

    def _mk_offset_step(self, n, ref, tag):
        """Insert 'offsetP'/'offset': a MOVEL whose target is a base pose plus
        the step's offset. ref="" -> pick a GLOBAL point in the dialog (offset
        always measured from that fixed point); ref=LAST_REF -> the CURRENT
        pose (offset accumulates from wherever the previous step ended).
        Seeded with the live pose so an unbound step is still a valid target."""
        ee = self._cur_ee()
        pos, euler = ee if ee is not None else ([0.0] * 3, [0.0] * 3)
        return ProgramStep('MOVEL', f"{tag}{n:03d}", pos=pos, euler=euler,
                           point_ref=ref, speed=self._speed.value())

    def _add_logic(self):
        n = len(self._steps) + 1
        sel = self._ins.currentText()
        mk = {'offsetP': lambda: self._mk_offset_step(n, "", "OP"),
              'offset': lambda: self._mk_offset_step(n, LAST_REF, "OF"),
              'DELAY': lambda: ProgramStep('DELAY', f"D{n:03d}"),
              'HOME': lambda: ProgramStep('HOME', f"HOME{n}",
                                          joints=[0.0] * NUM_JOINTS,
                                          speed=self._speed.value()),
              'BEND': lambda: ProgramStep('BEND', f"B{n:03d}",
                                          speed=self._speed.value()),
              'COMMENT': lambda: ProgramStep('COMMENT', "comment"),
              'LABEL': lambda: ProgramStep('LABEL', f"LBL{n}", target=f"L{n}"),
              'JUMP': lambda: ProgramStep('JUMP', f"JMP{n}", target=""),
              'IF': lambda: ProgramStep('IF', f"IF{n}", target=""),
              'SET_OUT': lambda: ProgramStep('SET_OUT', f"OUT{n}"),
              'WAIT_IN': lambda: ProgramStep('WAIT_IN', f"WAIT{n}"),
              'CALL': lambda: ProgramStep('CALL', f"CALL{n}", target=""),
              'SET_VAR': lambda: ProgramStep('SET_VAR', f"SET{n}",
                                             var_op='+=', var_value=1)}
        dlg = StepEditDialog(mk[sel](), self, registry=self.main.points,
                             programs=self._program_names())
        if dlg.exec_() == QDialog.Accepted:
            self._push(dlg.get_step())

    # ── table plumbing (ported from v2_3) ────────────────────────
    def _push(self, s):
        sel = self._sel()
        ins = (sel[-1] + 1) if sel else len(self._steps)
        self._steps.insert(ins, s)
        self._tbl.insertRow(ins)
        self._fill_row(ins, s)
        self._renum()
        self._tbl.selectRow(ins)

    def _fill_row(self, r, s):
        for c, txt in enumerate([str(r + 1), s.type, s.name,
                                 self._data_str(s), self._spd_str(s)]):
            item = QTableWidgetItem(txt)
            if c == 1:
                item.setForeground(QColor(self._CLR.get(s.type, '#333')))
                f = item.font()
                f.setBold(True)
                item.setFont(f)
            item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            self._tbl.setItem(r, c, item)

    @staticmethod
    def _var_name(i):
        """VAR_NAMES[i] for display, tolerant of a hand-edited/corrupt JSON
        index - the table must never raise while drawing a row."""
        return VAR_NAMES[i] if 0 <= i < VAR_COUNT else f"D?{i}"

    @staticmethod
    def _off_str(s):
        """' +off[world] Z50 Rx10' when a MOVEL offset is nonzero, else ''."""
        if not any(s.off_pos) and not any(s.off_rot):
            return ""
        parts = []
        for nm, v in zip(("X", "Y", "Z"), s.off_pos):
            if abs(v) > 1e-9:
                parts.append(f"{nm}{v * 1000:+.0f}")
        for nm, v in zip(("Rx", "Ry", "Rz"), s.off_rot):
            if abs(v) > 1e-9:
                parts.append(f"{nm}{v * RAD2DEG:+.0f}°")
        return f"  +off[{s.off_frame}] " + " ".join(parts)

    def _data_str(self, s):
        if s.type in ('MOVEJ', 'HOME'):
            if s.point_ref:
                return f"→ {s.point_ref}"
            return "  ".join(f"J{i + 1}:{a * RAD2DEG:+.1f}" for i, a in enumerate(s.joints))
        if s.type == 'MOVEL':
            base = (f"→ {s.point_ref}" if s.point_ref else
                    f"X:{s.pos[0]:.3f} Y:{s.pos[1]:.3f} Z:{s.pos[2]:.3f}  "
                    f"Rx:{s.euler[0] * RAD2DEG:.1f}° Ry:{s.euler[1] * RAD2DEG:.1f}° "
                    f"Rz:{s.euler[2] * RAD2DEG:.1f}°")
            return base + self._off_str(s)
        if s.type == 'BEND':
            if s.point_ref:
                return f"⌖ {s.point_ref}  ∠{s.bend_angle * RAD2DEG:+.1f}°"
            return (f"die off X:{s.offset[0] * 1000:.0f} Y:{s.offset[1] * 1000:.0f} "
                    f"Z:{s.offset[2] * 1000:.0f} mm  ∠{s.bend_angle * RAD2DEG:+.1f}°")
        if s.type == 'DELAY':
            return f"{s.delay_ms} ms"
        if s.type == 'COMMENT':
            return f"// {s.name}"
        if s.type == 'LABEL':
            return f"label: {s.target}"
        if s.type == 'JUMP':
            return f"jump → {s.target}"
        if s.type == 'IF':
            if s.if_src == 'var':
                return (f"IF {self._var_name(s.var_index)} {s.cmp_op} "
                        f"{s.var_value} → jump {s.target}")
            return (f"IF X{s.io_index}={'ON' if s.io_state else 'OFF'} "
                    f"→ jump {s.target}")
        if s.type == 'SET_VAR':
            return f"{self._var_name(s.var_index)} {s.var_op} {s.var_value}"
        if s.type == 'SET_OUT':
            return f"SET Y{s.io_index} = {'ON' if s.io_state else 'OFF'}"
        if s.type == 'WAIT_IN':
            return (f"WAIT X{s.io_index}={'ON' if s.io_state else 'OFF'} "
                    f"(≤{s.timeout_ms} ms)")
        if s.type == 'CALL':
            if not s.target:
                return "call → (no program selected)"
            rep = f"  ×{s.repeat}" if s.repeat > 1 else ""
            return f"call → {s.target}{rep}"
        return ""

    def _spd_str(self, s):
        if s.type == 'DELAY':
            return f"{s.delay_ms}ms"
        if s.type in ('MOVEJ', 'MOVEL', 'HOME', 'BEND'):
            return f"{s.speed}%"
        return "—"

    def _sel(self):
        return sorted({i.row() for i in self._tbl.selectedIndexes()})

    def _edit_step(self, row=-1):
        rows = [row] if isinstance(row, int) and row >= 0 else self._sel()
        if not rows or self._running:
            return
        dlg = StepEditDialog(self._steps[rows[0]], self, registry=self.main.points,
                             programs=self._program_names())
        if dlg.exec_() == QDialog.Accepted:
            self._steps[rows[0]] = dlg.get_step()
            self._fill_row(rows[0], self._steps[rows[0]])

    # ── global-point reference maintenance (called by PointsPanel) ────────
    def count_point_ref(self, name):
        """How many steps in the OPEN program reference global point `name`."""
        return sum(1 for s in self._steps if s.point_ref == name)

    def rename_point_ref(self, old, new):
        """Rewrite point refs old->new in the OPEN program (points on disk in
        other files aren't touched). Returns how many steps changed."""
        n = 0
        for i, s in enumerate(self._steps):
            if s.point_ref == old:
                s.point_ref = new
                self._fill_row(i, s)
                n += 1
        return n

    @staticmethod
    def _dup_name(name, taken):
        """Next free '<base>_<n>': P001 -> P001_1 -> P001_2 ... An existing
        _<digits> tail IS the counter, so duplicating a copy keeps counting up
        instead of nesting (P001_1_1). `taken` = names already in use."""
        base = re.sub(r'_\d+$', '', name)
        n = 1
        while f"{base}_{n}" in taken:
            n += 1
        return f"{base}_{n}"

    def _duplicate(self):
        """Copy the selected step(s) and insert the copies right after the
        selection block (deep copy via dict round-trip so list fields aren't
        shared)."""
        if self._running:
            return
        rows = self._sel()
        if not rows:
            return
        ins = rows[-1] + 1
        taken = {s.name for s in self._steps}
        copies = [ProgramStep.from_dict(self._steps[r].to_dict()) for r in rows]
        for k, c in enumerate(copies):
            c.name = self._dup_name(c.name, taken)
            taken.add(c.name)
            self._steps.insert(ins + k, c)
        self._refill()
        self._tbl.selectRow(ins)

    def _delete(self):
        if self._running:
            return
        for r in reversed(self._sel()):
            self._tbl.removeRow(r)
            del self._steps[r]
        self._renum()

    def _up(self):
        rows = self._sel()
        if self._running or not rows or rows[0] == 0:
            return
        for r in rows:
            self._steps[r - 1], self._steps[r] = self._steps[r], self._steps[r - 1]
        self._refill()
        self._tbl.selectRow(rows[0] - 1)

    def _down(self):
        rows = self._sel()
        if self._running or not rows or rows[-1] >= len(self._steps) - 1:
            return
        for r in reversed(rows):
            self._steps[r], self._steps[r + 1] = self._steps[r + 1], self._steps[r]
        self._refill()
        self._tbl.selectRow(rows[-1] + 1)

    def _refill(self):
        self._tbl.setRowCount(0)
        for i, s in enumerate(self._steps):
            self._tbl.insertRow(i)
            self._fill_row(i, s)

    def _renum(self):
        for r in range(self._tbl.rowCount()):
            self._tbl.item(r, 0).setText(str(r + 1))

    # ── save / load (named programs in PROGRAMS_DIR, .json hidden) ─────────
    def _program_names(self):
        """Program names in PROGRAMS_DIR with the .json extension stripped -
        the user picks/saves by plain name, never sees the file suffix."""
        try:
            return sorted(f[:-5] for f in os.listdir(PROGRAMS_DIR)
                          if f.endswith('.json'))
        except OSError:
            return []

    def _save_program(self):
        name, ok = ask_text(self, "Save Program", "Program name:",
                            text=self._prog_name)
        name = name.strip()
        if not ok or not name:
            return
        # set C: the name becomes a file name - refuse path tricks; and never
        # write a file the loader would refuse (parse_program is the one
        # definition of a valid program), so a bad step is found NOW, while
        # it can still be edited, not at the next Load
        data = {'version': 21, 'steps': [s.to_dict() for s in self._steps]}
        try:
            path = program_path(name)
            parse_program(data)
        except ProgramFileError as ex:
            QMessageBox.warning(self, "Save Program", f"Not saved: {ex}")
            return
        if os.path.exists(path) and name != self._prog_name \
                and QMessageBox.question(self, "Overwrite",
                                         f"'{name}' already exists - overwrite?") \
                != QMessageBox.Yes:
            return
        try:
            atomic_write_json(path, data)  # temp file + fsync + os.replace
            self._prog_name = name
            self._lbl.setText(f"Saved: {name}")
        except (OSError, ValueError, TypeError) as ex:
            QMessageBox.critical(self, "Save Error",
                                 f"'{name}' was NOT saved: {ex}")

    def _load_program(self):
        names = self._program_names()
        dlg = ProgramPickDialog(names, self._prog_name, self)
        res = dlg.exec_()
        # files deleted inside the dialog are gone even on Cancel - a later
        # Save must not silently skip the overwrite prompt via a stale name
        if self._prog_name in dlg.deleted():
            self._prog_name = ""
        if res != QDialog.Accepted:
            return
        if dlg.is_new():
            self._steps = []
            self._cur = self._steps        # frame 0 follows the rebind
            self._prog_name = ""
            self._refill()
            self._lbl.setText("New program")
            return
        name = dlg.name()
        if not name:
            return
        try:
            steps = load_program_file(name)    # set C: validated as a whole
        except ProgramFileError as ex:
            QMessageBox.critical(self, "Load Error", str(ex))
            return
        self._steps = steps
        self._cur = self._steps        # frame 0 follows the rebind
        self._prog_name = name
        self._refill()
        self._lbl.setText(f"Loaded: {name}  ({len(steps)} steps)")

    # ── CALL: sub-program loading + pre-run validation ───────────────────
    def _load_sub(self, name):
        """Steps of a saved program, straight off disk - the same name
        check and validation as _load_program (load_program_file), minus
        the UI. Raises ProgramFileError."""
        return load_program_file(name)

    def _resolve_calls(self, steps, chain, depth):
        """Load every program reachable by CALL into _sub_cache and check the
        whole tree BEFORE the arm moves - a CALL that fails mid-program would
        error-stop the run somewhere unpredictable. Returns an error string,
        or None when the tree is sound. `chain` is the path of program names
        currently being expanded, so a name reappearing in it = recursion."""
        for s in steps:
            if s.type != 'CALL':
                continue
            name = s.target.strip()
            if not name:
                return f"CALL '{s.name}': no program selected"
            if name in chain:
                return (f"CALL '{name}': recursive call "
                        f"({' → '.join(chain + [name])})")
            if depth + 1 > PROG_CALL_MAX_DEPTH:
                return (f"CALL '{name}': nested deeper than "
                        f"{PROG_CALL_MAX_DEPTH} levels")
            if name not in self._sub_cache:
                try:
                    self._sub_cache[name] = self._load_sub(name)
                except ProgramFileError as ex:
                    return f"CALL '{name}': cannot load ({ex})"
            err = self._resolve_calls(self._sub_cache[name],
                                      chain + [name], depth + 1)
            if err:
                return err
        return None

    @staticmethod
    def _mk_labels(steps):
        return {s.target: i for i, s in enumerate(steps)
                if s.type == 'LABEL' and s.target}

    # ── run engine ───────────────────────────────────────────────
    def _ready_to_run(self):
        main = self.main
        if main.plc is None or not main.plc.connected:
            self._lbl.setText("PLC not connected")
            return False
        if not main._ct_mode:
            self._lbl.setText("AUTO mode required before Run (Mode button on the PLC card)")
            return False
        if main._ct_running or self._running:
            self._lbl.setText("Motion still in flight - wait for it to finish")
            return False
        if main.plc.pause_latched:
            # set D: a pause latch left on the ladder (D212.8, flag cached by
            # the status tick; never set on the old ladder) would drop every
            # start of the new run. Only a STOP clears it - no program is
            # running that could resume it.
            self._lbl.setText("PLC still holds a paused move (D212.8) - "
                              "press Stop, then Run again")
            return False
        return True

    def _run(self):
        if not self._steps or not self._ready_to_run():
            return
        self._start_run(0, single=False)

    def _move_to(self):
        rows = self._sel()
        if not rows or not self._ready_to_run():
            return
        self._start_run(rows[0], single=True)

    def _start_run(self, idx, single):
        # v3.2: expand + check the CALL tree first. Refusing here costs the
        # user a dialog; refusing at the CALL line would leave the arm parked
        # mid-program. '▷ To' only ever runs the selected step, so only that
        # step's sub-tree has to be sound.
        self._sub_cache = {}
        roots = [self._steps[idx]] if single else self._steps
        err = self._resolve_calls(roots,
                                  [self._prog_name] if self._prog_name else [], 0)
        if err:
            self._lbl.setText(err)
            QMessageBox.warning(self, "CALL", err)
            return
        self._cur = self._steps
        self._frames = []
        self._frame_name = self._prog_name or "(unsaved)"
        self._labels = self._mk_labels(self._steps)
        self._idx = idx
        self._single = single
        self._loop_iter = 0
        self._movel_retry = 0
        self._plan_retry = 0
        self._running = True
        self.main._prog_running = True     # gates the RViz auto-run detector
        self._abort.clear()
        self._stopwait_t0 = None
        self._paused = False
        self._pause_plc.clear()
        self._plc_paused = False
        self._resume_pending = False
        self._pause_seen = False
        self._pause_fell_back = False
        self._movel_paused = False
        self._continue_here = False
        self._continue_tgt = None
        self._state = 'next'
        self._run_btn.setEnabled(False)
        self._pause_btn.setEnabled(True)
        self._pause_btn.setText("⏸ Pause")
        self._lbl.setText("Running..." if not single else "Step...")
        self._timer.start()

    def _toggle_pause(self):
        """v3.0: Pause now also freezes an in-flight MOVEJ/MOVEL MID-motion
        (ladder v3.0 section 25: held [Cd.180] axis stop; resume = [Cd.6]
        restart pulse continuing the SAME interrupted positioning). What a
        pause does depends on where the sequencer is:

          * MOVEJ running / MOVEL with the CT block armed -> pause_hold()
            (D124.7): axes decelerate and freeze in place; D212.8 reports
            the latch, D212.9 reports 'stopped, restart ready'. The MOVEL
            worker also stalls on self._pause_plc (stops drip-feeding and
            freezes its timeout clock - see PLC.ct_jog_stream).
          * MOVEL still planning/prefilling (nothing moving yet) -> the
            worker just stalls locally before arming; no PLC bit (a pause
            latched while idle would make the CT arm gate refuse the start).
          * between steps / DELAY / WAIT_IN -> classic behavior: the tick
            loop stops advancing; deadlines shift by the pause duration.

        Resume is asynchronous when hardware is frozen: the click arms
        _resume_pending and the tick completes it. STOP while paused still
        aborts everything (the ladder cancels the pause on any stop).

        set D - two protocols, chosen by the ladder's marker (plc.proto34)
        when the request is sent (see _hw_pause / _tick_paused_34):
          * ladder v3.4: ONE pause request, consumed by the ladder; the tick
            follows D212.8 (latched) / D212.9 (at rest, resume accepted) and
            sends ONE resume request when ready. Nothing sleeps.
          * old ladder: unchanged sequence - D124.7 held ~100 ms then
            cleared, D124.8 pulsed ~100 ms on Resume - but the hold is a
            QTimer now, not a time.sleep on the Qt thread."""
        if not self._running or self._pulse_busy:
            return
        plc = self.main.plc
        if not self._paused:
            self._paused = True
            self._pause_t0 = time.time()
            self._pre_pause_lbl = self._lbl.text()
            self._pause_seen = False
            self._pause_fell_back = False
            self._pause_btn.setText("▶ Resume")
            hw = False
            if plc is not None and plc.connected:
                if self._state == 'movel_run':
                    hw = bool(self._movel.get('moving'))
                    if hw:
                        # this step's block was paused mid-line: if it ends
                        # short of the target, continue from where the arm
                        # stopped instead of rehoming (see movel_run tick)
                        self._movel_paused = True
                    # Field test 2026-11-20 (ladder v3.4): stalling the drip
                    # feed at the click starved a FLOWING block - the module
                    # ran into unfed slots and stopped by itself (BUSY off)
                    # before the pause request reached the PLC, so the ladder
                    # dropped the request (nothing BUSY), the PC fell back to
                    # a local pause and the step ended in CT timeout + rehome.
                    # With the v3.4 ladder keep feeding until the hardware
                    # latch (D212.8) is seen; _tick_paused_34 stalls the feed
                    # then. Not moving yet (prefill) or the old ladder: stall
                    # at once as before.
                    if not (hw and plc.proto34):
                        self._pause_plc.set()
                elif self._state in ('movej_wait', 'movel_rehome'):
                    hw = True
            if hw:
                self._hw_pause(plc)                # hardware freeze mid-trajectory
                self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSING…")
            else:
                self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSED")
            self.main.log_event('pause', f"{self.current_step_label()} "
                                         f"state={self._state} hw={hw}")
        elif not self._resume_pending:
            self._late_latch(plc)          # set D: latched after the fall-back?
            if self._plc_paused:
                # hardware frozen: the tick finishes the job (or falls back
                # to PAUSED after PROG_RESUME_READY_S).
                self._resume_pending = True
                self._resume_req_t = time.time()
                self._lbl.setText(self._pre_pause_lbl + "   ▶ RESUMING…")
                if not self._pause_proto and plc is not None and plc.connected:
                    # old ladder: no latch to wait for - pulse the restart
                    plc.resume_on()
                    self._pulse_release(plc, 'resume_off')
            else:
                self._do_resume()

    def _hw_pause(self, plc):
        """Send the hardware pause request for the move in flight.
        Ladder v3.4 (marker): pause_hold() is one write that the ladder
        consumes; _tick_paused_34 then follows the latch. Old ladder: the PC
        holds D124.7 for PROG_PULSE_MS and clears it again."""
        self._plc_paused = True
        self._pause_proto = plc.proto34
        self._pause_req_t = self._pause_st_t = time.time()
        self._pause_seen = False
        plc.pause_hold()
        if not self._pause_proto:
            self._pulse_release(plc, 'pause_off')

    def _late_latch(self, plc):
        """set D, ladder v3.4: the hardware pause fell back to a local one
        (no D212.8 within PROG_PAUSE_LATCH_S) but the ladder latched it
        AFTERWARDS - it keeps a request pending while its CT start hold runs,
        and that hold is counted in scans, not in seconds. Without this the
        PLC would stay paused while the PC resumes locally and never sends
        the resume request. Uses the latch flag cached by the status tick
        (no Modbus read); _pause_seen stays False so that _tick_paused_34
        confirms the latch on a fresh read before anything is concluded
        from it. -> True when the pause is a hardware pause again."""
        if not self._pause_fell_back or plc is None or not plc.connected \
                or not plc.pause_latched:
            return False
        self._plc_paused = True
        self._pause_fell_back = False
        self._pause_seen = False
        self._pause_st_t = time.time()
        if self._state == 'movel_run':
            self._pause_plc.set()          # axes are frozen: stall the feed again
        self.main.log_event('pause_late', f"{self.current_step_label()} "
                                          "latch seen after the local fall-back")
        return True

    def _pulse_release(self, plc, release):
        """Old ladder only: call plc.<release>() PROG_PULSE_MS from now
        (replaces time.sleep(0.1) on the Qt thread). While the pulse is held
        the Pause button is disabled and the paused tick waits, so the
        order of the D124 writes is exactly what the blocking version
        produced. The release is sent even if the run ended meanwhile - a
        request bit must never stay set."""
        self._pulse_busy = True
        self._pause_btn.setEnabled(False)

        def done():
            self._pulse_busy = False
            if plc.connected:
                getattr(plc, release)()
            if self._running:
                self._pause_btn.setEnabled(True)
        QTimer.singleShot(PROG_PULSE_MS, done)

    def _tick_paused_34(self, main):
        """set D, ladder v3.4: one tick of a hardware pause. The ladder owns
        the pause (latch, axis stop, restart); the PC only asks and watches:
          D212.8 never appears  -> the request was ignored (no axis BUSY).
              Asked again every tick for PROG_PAUSE_LATCH_S - a CT block
              that was just started is not BUSY yet for a few scans - then
              the pause becomes a local one: the MOVEL worker is released
              (a block that might still flow must keep being fed) and only
              the sequencer holds.
          D212.8 seen, then gone -> a stop trigger cancelled the pause; the
              interrupted move is dead - end the run, never restart it.
          D212.9 + Resume clicked -> ONE resume request, then carry on.
        A failed status read decides nothing about the latch (the old 'not
        latched' default of pause_state() would look like a cancelled
        pause) - but PlcServo stays 'connected' on a comms error, so reads
        that keep failing for PROG_PAUSE_NOSTATUS_S end the run instead of
        waiting here without a limit."""
        st = main.plc.read_status()
        now = time.time()
        if st is None:
            if now - self._pause_st_t > PROG_PAUSE_NOSTATUS_S:
                self._abort.set()
                self._finish("PLC lost (no status while paused) - program stopped")
            return
        self._pause_st_t = now
        latched, ready = main.plc.pause_state(st)
        if latched:
            if not self._pause_seen and self._state == 'movel_run':
                self._pause_plc.set()   # axes frozen by the ladder: stall the feed now
            self._pause_seen = True
        elif self._pause_seen:
            self._abort.set()
            self._finish("pause cancelled by the PLC (stop) - program stopped")
            return
        elif now - self._pause_req_t < PROG_PAUSE_LATCH_S:
            main.plc.pause_hold()
            return
        else:
            self._plc_paused = False
            self._pause_fell_back = True
            self._pause_plc.clear()
            main.log_event('pause_local', f"{self.current_step_label()} "
                                          "no latch (nothing was moving)")
            if not self._resume_pending:
                self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSED")
            return                      # a pending Resume completes next tick
        if self._resume_pending:
            if ready and main.plc.resume_move():   # ladder restarts the axes
                self._do_resume()
            elif now - self._resume_req_t > PROG_RESUME_READY_S:
                # 'paused and ready' (D212.9 = every axis feedrate 0) never
                # came, or the request could not be written: give the button
                # back instead of hanging in RESUMING...
                self._resume_pending = False
                self._lbl.setText(self._pre_pause_lbl
                                  + "   ⏸ PAUSED (restart not ready - see log)")
                main.log_event('resume_not_ready',
                               f"{self.current_step_label()} latched={latched} "
                               f"ready={ready} waited_s={PROG_RESUME_READY_S}")
                main.status.showMessage(
                    "Resume: PLC never reported 'paused and ready' (D212.9) - "
                    "press Resume again, or Stop to abort", 8000)
        elif ready and self._lbl.text().endswith("PAUSING…"):
            self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSED")

    def _do_resume(self):
        """Complete a resume: shift every armed deadline by the time spent
        paused (remaining DELAY/WAIT_IN/MOVEJ-timeout budget is preserved),
        release the worker stall, and restore the UI."""
        paused_for = time.time() - self._pause_t0
        self._deadline += paused_for
        self._wait_deadline += paused_for
        self._movej_t0 += paused_for
        self._settle_deadline += paused_for
        self._backoff_until += paused_for
        self._paused = False
        self._resume_pending = False
        self._plc_paused = False
        self._pause_seen = False
        self._pause_fell_back = False
        self._pause_plc.clear()
        self._pause_btn.setText("⏸ Pause")
        self._lbl.setText(self._pre_pause_lbl)
        self.main.log_event('resume', f"{self.current_step_label()} "
                                      f"paused_s={paused_for:.1f}")

    def _stop(self):
        self._abort.set()
        if self.main.plc is not None and self.main.plc.connected:
            self.main.plc.safe_stop()      # set A: STOP + clear D126 jog bits
        if self._running:
            self._finish("stopped")

    def _finish(self, msg):
        # log BEFORE tearing state down, while current_step_label() is valid
        self.main.log_event('program_finish', msg)
        self._timer.stop()
        self._running = False
        self.main._prog_running = False
        self._state = 'idle'
        self._paused = False
        self._pause_plc.clear()      # release a worker stalled in _pause_stall
        self._plc_paused = False
        self._resume_pending = False
        self._pause_seen = False
        self._pause_fell_back = False
        self._movel_paused = False
        self._continue_here = False
        self._continue_tgt = None
        self._movej_target = None
        self._movel = {}
        self._frames = []                # drop any suspended callers
        self._cur = self._steps
        self._run_btn.setEnabled(True)
        self._pause_btn.setEnabled(False)
        self._pause_btn.setText("⏸ Pause")
        self._lbl.setText(msg)                 # relays "Program: msg" once

    def _highlight(self, idx):
        # the table only ever shows the OPEN program, so a sub-program's
        # steps have no row to point at - leave the CALL line highlighted
        if self._frames:
            return
        if 0 <= idx < self._tbl.rowCount():
            self._tbl.selectRow(idx)

    def current_step_label(self):
        """"<row>:<name>" of the step in flight, or "" when idle - read by
        MainWindow's motion-analysis logger so a program run's log rows can
        be sliced per taught waypoint."""
        if not self._running or not (0 <= self._idx < len(self._cur)):
            return ""
        # inside a CALL, name the whole path ("3:CALL2 > 2:L002") so the log
        # still identifies one taught waypoint uniquely
        parts = [f"{fr['idx'] + 1}:{fr['steps'][fr['idx']].name}"
                 for fr in self._frames]
        parts.append(f"{self._idx + 1}:{self._cur[self._idx].name}")
        return " > ".join(parts)

    # one 100 ms tick of the sequencer state machine
    def _tick(self):
        if self._abort.is_set():
            self._finish("stopped")
            return
        main = self.main
        if main.plc is None or not main.plc.connected:
            self._finish("PLC lost")
            return
        # set A: an alarm or E-stop kills the run outright (flags are the
        # ones cached by the 25 Hz status tick - no extra Modbus read). The
        # ladder has already cancelled the motion; aborting here stops the
        # MOVEL worker and, above all, keeps the timeout -> settle -> rehome
        # retry from requesting Servo ON again by itself once the E-stop is
        # released. Running again takes an explicit Run press.
        if main.plc.estop or main.plc.alarm_code or main.plc.hb_trip:
            self._abort.set()
            self._finish("E-STOP active - program aborted" if main.plc.estop
                         else f"PLC alarm {main.plc.alarm_code} - program aborted"
                         if main.plc.alarm_code
                         else "PLC watchdog tripped (heartbeat lost) - program aborted")
            return
        if self._paused:
            if self._pulse_busy:
                # old ladder: the 100 ms request pulse (QTimer, was a sleep)
                # is still held - nothing is decided before its release
                return
            # v3.0 race catch-up: the pause click can land just as the
            # worker arms the CT block (box['moving'] flips true right
            # after _toggle_pause sampled it false). The worker is now
            # stalled but the axes are FLOWING - and a stalled drip-feed
            # lets the module catch up to unfed (stale) slots. Freeze the
            # hardware as soon as the tick sees it; the ~100 ms window
            # costs 1-2 of the 12 prefilled segments, well within margin.
            if (not self._plc_paused and not self._pause_fell_back
                    and self._state == 'movel_run'
                    and self._movel.get('moving')):
                # set D: same request as the click path (_hw_pause) - on the
                # old ladder that includes RELEASING D124.7 after the pulse,
                # which this path used to forget (the bit stayed set)
                self._hw_pause(main.plc)
                self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSING…")
                main.log_event('pause', 'hw catch-up (armed during click)')
                return
            # while hardware-frozen, track the ladder's feedback -
            # D212.8 = latch engaged, D212.9 = axes fully stopped.
            if self._plc_paused and self._pause_proto:
                self._tick_paused_34(main)
            elif self._plc_paused:
                latched, ready = main.plc.pause_state()
                if self._resume_pending:
                    if ready:
                        main.plc.resume_move()     # [Cd.6] restart (held by ladder)
                        self._do_resume()
                    elif not latched:
                        # ladder never engaged (nothing was moving) or the
                        # pause was cancelled PLC-side - nothing to restart
                        self._do_resume()
                    elif time.time() - self._resume_req_t > PROG_RESUME_READY_S:
                        # v3.1: 'restart ready' (D212.9) never came - an axis
                        # still reports BUSY while frozen, or the ladder's
                        # ready check is wrong for this module. Don't hang in
                        # RESUMING... with a dead button: fall back to PAUSED
                        # so Resume can be pressed again (or Stop to abort),
                        # and leave a trace for the log analysis.
                        self._resume_pending = False
                        self._lbl.setText(self._pre_pause_lbl
                                          + "   ⏸ PAUSED (restart not ready - see log)")
                        main.log_event('resume_not_ready',
                                       f"{self.current_step_label()} latched={latched} "
                                       f"waited_s={PROG_RESUME_READY_S}")
                        main.status.showMessage(
                            "Resume: PLC never reported 'restart ready' (D212.9) - "
                            "axis busy stuck? Check U1\\G31501 in GX Works3", 8000)
                elif ready and self._lbl.text().endswith("PAUSING…"):
                    self._lbl.setText(self._pre_pause_lbl + "   ⏸ PAUSED")
            elif self._late_latch(main.plc):
                pass                        # hardware pause again - next tick
            elif self._resume_pending:
                self._do_resume()
            return

        # set A: never dispatch a move into an active stop latch (the ladder
        # would refuse it) - hold the step back, non-blocking, until the
        # latch clears; bounded by PROG_STOP_WAIT_S.
        if self._state in ('next', 'movel_backoff', 'movel_settle'):
            if main.plc.stopping:
                if self._stopwait_t0 is None:
                    self._stopwait_t0 = time.time()
                    self._lbl.setText("STOPPING - waiting for the PLC stop latch...")
                elif time.time() - self._stopwait_t0 > PROG_STOP_WAIT_S:
                    self._finish("PLC still stopping (stop latch never cleared)")
                return
            self._stopwait_t0 = None

        if self._state == 'next':
            if self._idx >= len(self._cur) and self._frames:
                # end of a sub-program: another pass, or pop back to the
                # caller and carry on at the line after its CALL
                self._pop_frame()
                return
            if self._idx >= len(self._cur):
                if self._single:
                    self._finish("done")
                    return
                self._loop_iter += 1
                want = self._loop_spin.value()
                if self._loop_btn.isChecked() and (want == 0 or self._loop_iter < want):
                    self._idx = 0
                    self._lbl.setText(f"Loop {self._loop_iter + 1}...")
                else:
                    self._finish("done")
                    return
            s = self._cur[self._idx]
            self._highlight(self._idx)
            self._dispatch(s)
            return

        if self._state == 'movej_wait':
            st = main.plc.read_status()
            if st is None:
                return
            now = time.time()
            if self._movej_seq is not None and st['cmd_ack'] != self._movej_seq:
                # set C: the ladder (v3.4) does not ack a move whose target
                # it refused - it answers Last_Reject = 7. Ask while the ack
                # is overdue and stop NOW with the reason, not after
                # PROG_MOVEJ_ACK_S with a guess. ("" on the old ladder.)
                why = main.plc.point_move_rejected()
                if why:
                    self._finish(f"MOVEJ refused: {why}")
                    return
                if now - self._movej_t0 > PROG_MOVEJ_ACK_S:
                    self._finish("MOVEJ refused by PLC (check servo/mode)")
                    return
            if all(abs(a - t) <= PROG_MOVEJ_TOL_DEG
                   for a, t in zip(st['actual_model_deg'], self._movej_target)):
                self._advance()
            elif now - self._movej_t0 > PROG_MOVEJ_TIMEOUT_S:
                self._finish("MOVEJ timeout")
            return

        if self._state == 'movel_run':
            res = self._movel.get('result')
            s = self._cur[self._idx]
            paused_here, self._movel_paused = (
                self._movel_paused and res is not None, self._movel_paused and res is None)
            if res == 'done':
                self._movel_retry = 0
                self._plan_retry = 0
                self._advance()
            elif res == 'timeout' and paused_here and s.type == 'MOVEL':
                # Field test 2026-11-20 (ladder v3.4): a Pause mid-MOVEL stops
                # the arm ON the taught line, but the block cannot always be
                # restarted ([Cd.6]) - it then ends in a CT timeout after the
                # Resume. Rehoming to the step start here drove the arm BACK
                # along the line before going on. A MOVEL re-planned from the
                # stop point to the same target is the rest of the same line,
                # so: settle, then re-plan in place. Does not use the retry
                # budget; a later genuine timeout still rehomes (to the step
                # start snapshot, kept). BEND is excluded - its arc is relative
                # to the start pose, so it keeps the rehome.
                main.log_event('movel_continue',
                               f"{s.name} paused mid-line - re-plan from the stop point")
                main.status.showMessage(
                    f"MOVEL {s.name}: continuing from where the arm stopped", 6000)
                self._continue_here = True
                self._settle_prev = None
                self._settle_deadline = time.time() + PROG_SETTLE_TIMEOUT_S
                self._state = 'movel_settle'
            elif res == 'timeout' and self._movel_retry < PROG_MOVEL_RETRIES:
                # CT timeout: an axis missed its start / ran a stale slot.
                # 20260711_093816 analysis: the old "re-plan from wherever
                # the arm is" retry planned while a stale-slot axis was
                # STILL CREEPING and from poses up to 54 deg off the taught
                # line - each recovery was a different unplanned sweep. New
                # flow: wait for the arm to settle, MOVEJ back to the step's
                # own start, then re-plan - the recovery is the SAME taught
                # line every time.
                self._movel_retry += 1
                s = self._cur[self._idx]
                main.log_event('movel_retry',
                               f"{s.name} {self._movel_retry}/{PROG_MOVEL_RETRIES} "
                               f"after timeout")
                main.status.showMessage(
                    f"MOVEL {s.name}: timeout - retry "
                    f"{self._movel_retry}/{PROG_MOVEL_RETRIES}", 6000)
                self._settle_prev = None
                self._settle_deadline = time.time() + PROG_SETTLE_TIMEOUT_S
                self._state = 'movel_settle'
            elif res == 'plan':
                # plan failure: the arm never moved, so this costs nothing to
                # retry - but retrying INSTANTLY re-asks the exact question
                # that just failed (same pose -> same pick_ik local-descent
                # seed, same CPU window: motion_20260711_133404 failed one
                # L005 waypoint at 62.068966% three times in 0.9 s while the
                # same line had planned clean for 292 cycles). Log why, then
                # back off past the bad window before re-planning (the
                # re-plan also shrinks max_step - see _dispatch - so a
                # deterministic fail like 170613's 12%x5 gets a genuinely
                # different question, not just a later identical one); own
                # budget, separate from CT timeouts.
                s = self._cur[self._idx]
                main.log_event('movel_plan_fail',
                               f"{s.name} {self._movel.get('msg', res)}")
                if self._plan_retry < PROG_PLAN_RETRIES:
                    self._plan_retry += 1
                    # exponential: 2, 4, 8, 16 s - each retry waits twice as
                    # long, so the ladder outlasts load windows an order of
                    # magnitude longer than the first one it clears
                    backoff = PROG_PLAN_BACKOFF_S * (2 ** (self._plan_retry - 1))
                    main.log_event('movel_retry',
                                   f"{s.name} plan {self._plan_retry}/"
                                   f"{PROG_PLAN_RETRIES} backoff "
                                   f"{backoff:.0f}s")
                    main.status.showMessage(
                        f"MOVEL {s.name}: plan failed - waiting "
                        f"{backoff:.0f}s then retrying "
                        f"{self._plan_retry}/{PROG_PLAN_RETRIES}", 6000)
                    self._backoff_until = time.time() + backoff
                    self._state = 'movel_backoff'
                else:
                    self._movel_retry = 0
                    self._plan_retry = 0
                    self._finish(f"MOVEL failed: {self._movel.get('msg', res)}")
            elif res is not None:          # retries spent / 'aborted' / error
                self._movel_retry = 0
                self._plan_retry = 0
                self._finish(f"MOVEL failed: {self._movel.get('msg', res)}")
            return

        if self._state == 'movel_backoff':
            # waiting out a transient plan failure; the arm is parked at the
            # step start the whole time, so just re-dispatch when the clock
            # runs out (no settle/rehome needed - nothing moved).
            if time.time() >= self._backoff_until:
                self._dispatch(self._cur[self._idx])
            return

        if self._state == 'movel_settle':
            # retry phase 1: wait until two consecutive ticks read the same
            # actual position - a stale-slot axis may still be creeping and
            # planning from a moving pose is what produced the fraction-97%
            # program kill. Bounded: rehome anyway once the deadline passes.
            st = main.plc.read_status()
            if st is None:
                return
            act = st['actual_model_deg']
            prev, self._settle_prev = self._settle_prev, act
            still_moving = (prev is None or
                            max(abs(a - b) for a, b in zip(act, prev))
                            > PROG_SETTLE_TOL_DEG)
            if still_moving and time.time() < self._settle_deadline:
                return
            s = self._cur[self._idx]
            if self._continue_here or self._movel_home is None:
                # paused mid-line (see movel_run) / no snapshot: re-plan in place
                if self._continue_here:
                    self._continue_tgt = self._movel_tgt
                self._continue_here = False
                home = self._movel_home
                self._dispatch(s)             # re-snapshots _movel_home ...
                if home is not None:
                    self._movel_home = home   # ... keep the step's TRUE start
                return
            # retry phase 2: MOVEJ back to where this step originally began,
            # so the re-planned MOVEL is the taught line, not a one-off
            # recovery sweep from wherever the failed axis wandered to.
            main.log_event('movel_rehome', f"{s.name} back to step start")
            if not main.plc.arm_position(force=True):  # stale/failed gate is a prime
                                                       # suspect - re-send it whole
                self._finish(f"MOVEL rehome refused: {main.plc.last_error}")
                return
            seq = main.plc.point_move(self._movel_home, speed_pct=s.speed)
            if seq is None:
                self._finish("MOVEL rehome refused: "
                             + (main.plc.last_error or "point_move write failed"))
                return
            self._movej_target = self._movel_home
            self._movej_seq = seq
            self._movej_t0 = time.time()
            self._state = 'movel_rehome'
            return

        if self._state == 'movel_rehome':
            # retry phase 3: same ack/tolerance/timeout logic as movej_wait,
            # but arrival re-dispatches the SAME MOVEL step instead of
            # advancing to the next one.
            st = main.plc.read_status()
            if st is None:
                return
            now = time.time()
            if self._movej_seq is not None and st['cmd_ack'] != self._movej_seq:
                why = main.plc.point_move_rejected()     # set C, see movej_wait
                if why:
                    self._finish(f"MOVEL rehome refused: {why}")
                    return
                if now - self._movej_t0 > PROG_MOVEJ_ACK_S:
                    self._finish("MOVEL rehome refused by PLC (check servo/mode)")
                    return
            if all(abs(a - t) <= PROG_MOVEJ_TOL_DEG
                   for a, t in zip(st['actual_model_deg'], self._movej_target)):
                self._dispatch(self._cur[self._idx])
            elif now - self._movej_t0 > PROG_MOVEJ_TIMEOUT_S:
                self._finish("MOVEL rehome timeout")
            return

        if self._state == 'delay':
            if time.time() >= self._deadline:
                self._advance()
            return

        if self._state == 'wait_in':
            xs = main.plc.read_inputs(16)
            if xs is None:
                self._finish("WAIT_IN: PLC read failed")
                return
            idx = self._wait_step.io_index     # 0-15, checked at dispatch
            if xs[idx] == self._wait_step.io_state:
                self._advance()
            elif time.time() >= self._wait_deadline:
                self._finish(f"WAIT_IN: timeout waiting on X{idx}")
            return

    def _advance(self):
        # '▷ To' stops after ONE step of the open program - but a CALL is one
        # step, so while a sub-program is on the stack its steps must advance
        # normally; the stop happens when the CALL itself returns (_pop_frame
        # -> _advance with the stack empty).
        if self._single and not self._frames:
            self._finish("done")
            return
        self._idx += 1
        self._state = 'next'

    def _pop_frame(self):
        """End of the callee's step list: run it again if repeats are left,
        else restore the caller and continue after its CALL line."""
        top = self._frames[-1]
        if top['rep_left'] > 0:
            top['rep_left'] -= 1
            self._idx = 0
            self._state = 'next'
            done = top['repeat'] - top['rep_left']
            self._lbl.setText(f"CALL {self._frame_name} "
                              f"{done + 1}/{top['repeat']}...")
            return
        self._frames.pop()
        self._cur = top['steps']
        self._idx = top['idx']
        self._labels = top['labels']
        self._frame_name = top['name']
        self.main.log_event('call_return', f"{top['call_name']} → {top['name']}")
        self._highlight(self._idx)
        self._advance()

    # ── global-point + offset resolution (fresh each dispatch) ────────────
    def _resolve_joints(self, s):
        """MOVEJ target joints (rad): from the bound global point if set, else
        the step's own. None = point_ref names a point not in the registry."""
        if s.point_ref:
            pt = self.main.points.get(s.point_ref)
            return list(pt.joints) if pt is not None else None
        return list(s.joints)

    def _at_pose(self, pos, euler, tol_m=0.001, tol_deg=0.5):
        """True when the tool tip (TF) is already within tol of pos/euler."""
        tf = self.main.node.current_tip_pose()
        if tf is None:
            return False
        t, r = tf.translation, tf.rotation
        if math.dist([t.x, t.y, t.z], pos) > tol_m:
            return False
        q = transforms3d.euler.euler2quat(*euler, 'sxyz')        # w,x,y,z
        dot = abs(q[0] * r.w + q[1] * r.x + q[2] * r.y + q[3] * r.z)
        return math.degrees(2 * math.acos(min(1.0, dot))) <= tol_deg

    def _resolve_movel_target(self, s):
        """MOVEL target (pos_m, euler_rad). The base pose is either
          LAST_REF    -> the pose the robot is at RIGHT NOW, so the offset is a
                         RELATIVE move continuing from the previous step (Z-30
                         then Z+30 lands back where it started),
          a point name -> that global point's stored pose (offset measured from
                         the FIXED point - Z-30 then Z+30 ends 30 ABOVE it),
          empty       -> the step's own taught pose.
        Then s.off_pos/off_rot are applied in World or Tool axes.
        None = the bound point is missing / no TF yet for LAST_REF."""
        if s.point_ref == LAST_REF:
            tf = self.main.node.current_tip_pose()
            if tf is None:
                return None
            t, r = tf.translation, tf.rotation
            base_pos = [t.x, t.y, t.z]
            base_euler = list(transforms3d.euler.quat2euler(
                [r.w, r.x, r.y, r.z], 'sxyz'))
        elif s.point_ref:
            pt = self.main.points.get(s.point_ref)
            if pt is None:
                return None
            base_pos, base_euler = list(pt.pos), list(pt.euler)
        else:
            base_pos, base_euler = list(s.pos), list(s.euler)
        if not any(s.off_pos) and not any(s.off_rot):
            return base_pos, base_euler
        q = transforms3d.euler.euler2quat(*base_euler, 'sxyz')       # w,x,y,z
        dq = transforms3d.euler.euler2quat(*s.off_rot, 'sxyz')
        if s.off_frame == 'tool':
            dp = transforms3d.quaternions.rotate_vector(s.off_pos, q)
            nq = transforms3d.quaternions.qmult(q, dq)               # post = tool
        else:                                                         # world
            dp = s.off_pos
            nq = transforms3d.quaternions.qmult(dq, q)               # pre = world
        pos = [base_pos[i] + dp[i] for i in range(3)]
        return pos, list(transforms3d.euler.quat2euler(nq, 'sxyz'))

    def _io_index_ok(self, s, dev):
        """set C: an X/Y index outside 0-15 stops the run with a message - it
        used to be clamped, so a bad step silently read/switched X15/Y15.
        (Load already refuses such a file; this guards steps built in
        memory.)"""
        i = s.io_index
        if isinstance(i, int) and not isinstance(i, bool) and 0 <= i <= 15:
            return True
        self._finish(f"{s.type} {s.name}: {dev} index {i!r} is outside 0-15")
        return False

    def _dispatch(self, s):
        self.main.log_event('step_dispatch', f"{s.type} {s.name}")
        if s.type in ('MOVEJ', 'HOME'):
            joints = self._resolve_joints(s)
            if joints is None:
                self._finish(f"MOVEJ: global point '{s.point_ref}' not in the registry")
                return
            target_deg = [a * RAD2DEG for a in joints]
            self.main.log_path_points(self.current_step_label(), [target_deg])
            # set A: both refuse (falsy + last_error) on alarm / E-stop
            if not self.main.plc.arm_position():
                self._finish(f"{s.type} refused: {self.main.plc.last_error}")
                return
            seq = self.main.plc.point_move(target_deg, speed_pct=s.speed)
            if seq is None:
                self._finish(f"{s.type} refused: "
                             + (self.main.plc.last_error or "point_move write failed"))
                return
            self._movej_target = target_deg
            self._movej_seq = seq
            self._movej_t0 = time.time()
            self._state = 'movej_wait'
            self._lbl.setText(f"{self._idx + 1}: {s.type} {s.name}")

        elif s.type == 'MOVEL':
            # continue-after-pause re-uses the target resolved at the step's
            # start: a LAST_REF (relative) target re-resolved at the stop
            # point would add its offset a second time
            tgt, self._continue_tgt = (self._continue_tgt
                                       or self._resolve_movel_target(s)), None
            self._movel_tgt = tgt
            if tgt is None:
                self._finish(
                    f"MOVEL: no current pose (TF) yet for {LAST_REF}"
                    if s.point_ref == LAST_REF else
                    f"MOVEL: global point '{s.point_ref}' not in the registry")
                return
            tgt_pos, tgt_euler = tgt
            if self._at_pose(tgt_pos, tgt_euler):
                # Field test 2026-11-20: a MOVEL whose target is where the arm
                # already is (program re-run from step 1 after a stop at that
                # point) plans a 2-point path whose end IK may land on another
                # joint branch -> flip guard -> 'plan' x4 -> program stopped.
                # Nothing to move: the step is done.
                self.main.log_event('movel_skip', f"{s.name} already at target")
                self._movel_retry = 0
                self._plan_retry = 0
                self._advance()
                return
            if self._movel_retry == 0 and self._plan_retry == 0:
                # snapshot the step's true start pose - a retry MOVEJs back
                # here (movel_rehome) so its re-plan is the taught line
                st = self.main.plc.read_status()
                self._movel_home = st['actual_model_deg'] if st else None
            self._movel = {}
            self._state = 'movel_run'
            self._lbl.setText(f"{self._idx + 1}: MOVEL {s.name}")
            # v2.3 unified speed: step speed% = % of the servo max (same
            # meaning as D112) - the CT segments are timed so the bottleneck
            # axis runs at that percentage (PLC.ct_seg_times).
            pct = max(1, s.speed)
            box = self._movel

            def on_path(ok, pts, msg, frac=0.0, pct=pct, box=box):
                # ROS executor thread - no Qt access here
                if self._abort.is_set():
                    box['result'] = 'aborted'
                    return
                if not ok or len(pts) < 2:
                    box['result'] = 'plan'
                    box['msg'] = msg or 'no path'
                    return
                if frac < 0.999:           # programmed MOVEL must reach 100%
                    box['result'] = 'plan'
                    box['msg'] = f'straight line falls short of the target ({msg})'
                    return
                threading.Thread(target=self._movel_worker,
                                 args=(pts, pct, box), daemon=True).start()

            # plan retries: backoff alone re-asks the exact question that
            # just failed (motion_20260711_170613: L005 stuck at fraction
            # 12% through all 5 attempts - parked arm -> same start state ->
            # same pick_ik seed at the same waypoints). Shrinking max_step
            # per retry moves EVERY waypoint along the line and brings
            # consecutive IK seeds closer, so the one marginal solve lands
            # somewhere else. 0.75^4 -> ~66 pts worst case, still well
            # under the 98-slot CT stream cap.
            step = CARTJOG_STEP_M * (0.75 ** self._plan_retry)
            self.main.node.plan_cartesian_to_pose(tgt_pos, tgt_euler,
                                                  step, on_path)

        elif s.type == 'BEND':
            # Sheet-metal bend: orbit link6 around the die/bend line by
            # s.bend_angle about World-Y. The pivot is either a CALIBRATED
            # die-centre global point (s.point_ref, kind=DIE_KIND -> absolute
            # world position, identical every run) or, with no point bound,
            # current pose + s.offset snapshotted at plan time. Runs on the
            # SAME CT path + retry machinery as MOVEL (movel_run state,
            # _movel_worker, settle/rehome/backoff) - only the planner
            # differs. A retry rehomes to _movel_home (this step's start) so
            # re-planning recomputes the IDENTICAL pivot, not one offset from
            # a drifted pose.
            pivot = None
            if s.point_ref:
                pt = self.main.points.get(s.point_ref)
                if pt is None:
                    self._finish(f"BEND: die point '{s.point_ref}' not in the registry")
                    return
                if pt.kind != DIE_KIND:
                    self._finish(f"BEND: '{s.point_ref}' is not a die-centre "
                                 "point (teach it with Points → ⌖ Die centre…)")
                    return
                pivot = list(pt.pos)
            if self._movel_retry == 0 and self._plan_retry == 0:
                st = self.main.plc.read_status()
                self._movel_home = st['actual_model_deg'] if st else None
            self._movel = {}
            self._state = 'movel_run'
            self._lbl.setText(f"{self._idx + 1}: BEND {s.name}")
            pct = max(1, s.speed)
            box = self._movel

            def on_path(ok, pts, msg, frac=0.0, pct=pct, box=box):
                if self._abort.is_set():
                    box['result'] = 'aborted'
                    return
                if not ok or len(pts) < 2:
                    box['result'] = 'plan'
                    box['msg'] = msg or 'no path'
                    return
                if frac < 0.999:               # bend must complete the full arc
                    box['result'] = 'plan'
                    box['msg'] = f'bend arc incomplete - reach/collision limit ({msg})'
                    return
                threading.Thread(target=self._movel_worker,
                                 args=(pts, pct, box), daemon=True).start()

            # shrink the orbit-chord step per plan-retry (same rationale as
            # MOVEL: moves every waypoint so a marginal IK seed lands elsewhere)
            step = CARTJOG_STEP_M * (0.75 ** self._plan_retry)
            self.main.node.plan_cartesian_pivot(s.offset, s.bend_angle,
                                                step, CARTJOG_STEP_RAD, on_path,
                                                pivot_world=pivot)

        elif s.type == 'DELAY':
            self._deadline = time.time() + s.delay_ms / 1000.0
            self._state = 'delay'
            self._lbl.setText(f"{self._idx + 1}: DELAY {s.delay_ms} ms")

        elif s.type == 'JUMP':
            if s.target in self._labels:
                self._idx = self._labels[s.target]
                self._state = 'next'
            else:
                self._finish(f"JUMP: label '{s.target}' not found")

        elif s.type == 'IF':
            if s.if_src == 'var':
                # v3.3: variables are read from the GUI-side registry, not the
                # PLC mirror - no Modbus round-trip, and the mirror is only a
                # view (see variables.py)
                i = max(0, min(VAR_COUNT - 1, s.var_index))
                cur = self.main.vars.get(i)
                hit = CMP_OPS.get(s.cmp_op, CMP_OPS['>'])(cur, s.var_value)
                self._lbl.setText(
                    f"{self._idx + 1}: IF {VAR_NAMES[i]}({cur}) {s.cmp_op} "
                    f"{s.var_value} → {'jump' if hit else 'next'}")
            else:
                if not self._io_index_ok(s, 'X'):
                    return
                xs = self.main.plc.read_inputs(16)
                if xs is None:
                    self._finish("IF: PLC read failed")
                    return
                hit = (xs[s.io_index] == s.io_state)
            if hit:
                if s.target in self._labels:
                    self._idx = self._labels[s.target]
                    self._state = 'next'
                else:
                    self._finish(f"IF: label '{s.target}' not found")
            else:
                self._advance()

        elif s.type == 'SET_VAR':
            i = max(0, min(VAR_COUNT - 1, s.var_index))
            new = self.main.vars.apply(i, s.var_op, s.var_value)
            self.main.log_event('set_var',
                                f"{VAR_NAMES[i]} {s.var_op} {s.var_value} → {new}")
            self._lbl.setText(f"{self._idx + 1}: {VAR_NAMES[i]} = {new}")
            self._advance()

        elif s.type == 'SET_OUT':
            if not self._io_index_ok(s, 'Y'):
                return
            idx = s.io_index
            if not self.main.plc.write_output(idx, s.io_state):
                self._finish(f"SET_OUT: write Y{idx} failed")
                return
            self._lbl.setText(
                f"{self._idx + 1}: SET Y{idx} = {'ON' if s.io_state else 'OFF'}")
            self._advance()

        elif s.type == 'CALL':
            sub = self._sub_cache.get(s.target.strip())
            if sub is None:                # pre-run validation should prevent
                self._finish(f"CALL: program '{s.target}' not loaded")
                return
            if len(self._frames) >= PROG_CALL_MAX_DEPTH:
                self._finish(f"CALL: nested deeper than {PROG_CALL_MAX_DEPTH} levels")
                return
            rep = max(1, int(s.repeat))
            self._frames.append({'steps': self._cur, 'idx': self._idx,
                                 'labels': self._labels, 'name': self._frame_name,
                                 'call_name': s.name, 'repeat': rep,
                                 'rep_left': rep - 1})
            self._cur = sub
            self._idx = 0
            self._labels = self._mk_labels(sub)
            self._frame_name = s.target.strip()
            self._state = 'next'
            self.main.log_event('call_enter',
                                f"{s.name} → {self._frame_name} ×{rep} "
                                f"({len(sub)} steps)")
            self._lbl.setText(f"CALL {self._frame_name}"
                              + (f" 1/{rep}..." if rep > 1 else "..."))

        elif s.type == 'WAIT_IN':
            if not self._io_index_ok(s, 'X'):
                return
            self._wait_step = s
            self._wait_deadline = time.time() + s.timeout_ms / 1000.0
            self._state = 'wait_in'
            self._lbl.setText(
                f"{self._idx + 1}: WAIT X{s.io_index}="
                f"{'ON' if s.io_state else 'OFF'}")

        else:                              # COMMENT / LABEL -> no-op
            self._advance()

    def _movel_worker(self, pts_rad, pct, box):
        plc = self.main.plc
        try:
            if plc is None or not plc.connected:
                box['result'] = 'plc'
                box['msg'] = 'PLC disconnected'
                return
            start_deg = [p * RAD2DEG for p in pts_rad[0]]
            rest_deg = [[p * RAD2DEG for p in pt] for pt in pts_rad[1:]]
            times = ct_seg_times(rest_deg, start_deg, pct)
            # set C: a long line / wide bend arc plans more waypoints than
            # one CT block holds. ct_jog_stream used to cut the path short
            # and report 'done' before the target; it refuses now, so thin
            # the path here - true endpoint and total time are kept.
            n_plan = len(rest_deg)
            rest_deg, times = ct_downsample(rest_deg, times)
            if len(rest_deg) < n_plan:
                self.main.log_event('movel_downsample',
                                    f"{n_plan} -> {len(rest_deg)} waypoints")
            self.main.log_path_points(self.current_step_label(),
                                      [start_deg] + rest_deg, [0.0] + times)
            # set A: a Run pressed right behind a STOP must not race the
            # ladder's stop latch - wait (bounded) for it to clear first
            if not plc.wait_stopped(abort=self._abort):
                box['msg'] = 'PLC still stopping (stop latch)'
                box['result'] = 'aborted' if self._abort.is_set() else 'ct'
                return
            plc.jog_speed(int(round(pct)))     # keep D112 = the same pct
            # on a CT-timeout retry, re-send the whole gate sequence even if
            # the cached mode says it's already armed - a stale/failed gate
            # is the prime suspect for the block never starting.
            if not plc.arm_position(force=self._movel_retry > 0):
                box['msg'] = plc.last_error    # alarm / E-stop
                box['result'] = 'ct'
                return
            # v3.0: pause -> the worker stalls (feed + timeout clock) while
            # the Pause button holds it; box['moving'] tells _toggle_pause
            # that the CT block is armed, i.e. a pause now needs the
            # hardware freeze (pause_hold), not just this local stall.
            res = plc.ct_jog_stream(
                rest_deg, times, start_deg, self._abort,
                prefill=PROG_MOVEL_PREFILL, pause=self._pause_plc,
                on_started=lambda: box.__setitem__('moving', True))
            if res == 'stopped':
                # set C: a point load failed while the block was running and
                # ct_jog_stream sent STOP - say which point and why (the
                # gate would only say "STOP latch active" now)
                box['msg'] = ('CT block stopped ('
                              + (plc.last_error or 'point load failed') + ')')
                res = 'ct'
            elif res not in ('done', 'aborted', 'timeout'):
                # set C: the reason PlcServo recorded comes first (target
                # outside a limit, Last_Reject code, no ack, ...) - taken
                # BEFORE the status read below can replace it - then the
                # gate conditions it does not name already
                why = plc.last_error
                ok, missing = plc.ct_arm_ready()
                parts = ([why] if why else []) + [m for m in missing if m not in why]
                box['msg'] = ('CT start refused ('
                              + ("; ".join(parts) or 'check servo/gate') + ')')
                res = 'ct'
            elif res == 'timeout':
                box['msg'] = 'servo never reached the target (CT timeout)'
            box['result'] = res       # last: the tick acts on 'result' and
                                       # must find the message already there
        except Exception as e:             # noqa: BLE001
            box['result'] = 'err'
            box['msg'] = str(e)
        finally:
            if plc is not None and plc.connected:
                plc.ct_owner(False)
