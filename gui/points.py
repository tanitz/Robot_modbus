#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/points.py — v2.9 GLOBAL point registry (teach points reusable across
EVERY program), plus the widgets that edit/pick them.

Why a registry instead of coordinates baked into each MOVEJ/MOVEL step: a
program references a point by NAME (ProgramStep.point_ref); the coordinates
are resolved from this shared registry at RUN time, so re-teaching e.g.
`pick01` once updates every program that uses it (the industrial P-variable
idiom). The step still caches the last-known coordinates so a program opened
on a machine without the registry file still displays and can run.

Pieces:
  * GlobalPoint  — one named pose (joints rad + Cartesian pos m / euler rad).
                   Both are stored so a point drives MOVEJ (joints) OR MOVEL
                   (pose) equally.
  * GlobalPoints — the registry: an ordered name->GlobalPoint map persisted to
                   ws_moveit2/global_points.json, auto-saved on every edit,
                   `changed` signalled so open pickers/tables refresh live.
  * PointPicker  — editable combo with a case-insensitive filter (type to
                   narrow the popup) for choosing a point by name.
  * PointsPanel  — the "Points" tab (shares the left column with the PLC
                   register table): teach / update / rename / delete / go-to.
  * solve_pivot / DieCalibDialog — pivot calibration: touch one physical
                   point (e.g. the press-brake die centre) with a pointer tip
                   in 3-4 orientations to solve the centre + tip offset.

MainWindow owns the single GlobalPoints instance (self.points) so the program
panel and the jog side both read the same set.
"""

import filecmp
import json
import math
import os
import shutil
import stat
from dataclasses import dataclass, field, asdict

import numpy as np
import transforms3d

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal, QPointF, QRectF
from PyQt5.QtGui import (QPainter, QPainterPath, QPen, QColor, QPolygonF,
                         QFont, QBrush)
from PyQt5.QtWidgets import (
    QWidget, QGroupBox, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QComboBox, QCompleter, QSpinBox, QTableWidget, QTableWidgetItem,
    QAbstractItemView, QHeaderView, QInputDialog, QMessageBox, QDialog,
)

try:
    from .PLC import RAD2DEG, DEG2RAD, NUM_JOINTS, JN, sx, check_target_deg
except ImportError:                       # run as a plain script (no package)
    from PLC import RAD2DEG, DEG2RAD, NUM_JOINTS, JN, sx, check_target_deg

# ws_moveit2/ = the gui package's parent. Global variables live in variable/,
# programs in programs/.
_WS_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VARIABLE_DIR = os.path.join(_WS_ROOT, 'variable')
POINTS_FILE = os.path.join(VARIABLE_DIR, 'global_points.json')
PROGRAMS_DIR = os.path.join(_WS_ROOT, 'programs')


# ---- set C: data-file helpers (programs / points / variables) -----------
# One strict reader, one atomic writer and one "keep the bad file" helper,
# shared by program_ui.py and variables.py (both already import this module
# for the directory constants).
class DataFileError(ValueError):
    """A program / points / variables file is not what the GUI wrote. The
    message names the file and the offending entry and field."""


def _reject_constant(name):
    raise ValueError(f"non-finite number {name} is not allowed")


def load_json_strict(path):
    """json.load that refuses NaN / Infinity / -Infinity (plain json.load
    accepts them). Raises OSError (cannot read) or ValueError (not JSON).
    A number such as 1e999 still parses to inf - the validators therefore
    check every number with math.isfinite as well (num_list / int_in)."""
    with open(path) as f:
        return json.load(f, parse_constant=_reject_constant)


def is_num(x):
    """True when x is a finite int / float (bool is not a number here). An
    int too large for a float - JSON allows any number of digits - makes
    math.isfinite raise OverflowError: that is "not a usable number", not a
    crash of the loader."""
    try:
        return (isinstance(x, (int, float)) and not isinstance(x, bool)
                and math.isfinite(x))
    except OverflowError:
        return False


def num_list(v, n):
    """True when v is a list of exactly n finite numbers (bool is not one)."""
    return isinstance(v, list) and len(v) == n and all(is_num(x) for x in v)


def int_in(v, lo, hi):
    """True when v is a real int (not bool, not float) with lo <= v <= hi."""
    return isinstance(v, int) and not isinstance(v, bool) and lo <= v <= hi


def atomic_write_json(path, data):
    """Write `data` as JSON so that `path` always holds either the old or
    the complete new content - never a truncated file after a crash or a
    power cut: temp file in the SAME directory, flush, fsync, os.replace.
    Raises OSError / ValueError (e.g. a NaN in the data); the old file is
    then untouched and the temp file removed. A `path` that is a symbolic
    link is followed: the file it points to is replaced, the link stays
    (os.replace on the link itself would turn it into a regular file)."""
    path = os.path.realpath(path)
    folder = os.path.dirname(path) or '.'
    os.makedirs(folder, exist_ok=True)
    tmp = os.path.join(folder, f".{os.path.basename(path)}.tmp-{os.getpid()}")
    try:
        with open(tmp, 'w') as f:
            json.dump(data, f, indent=1, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        try:                              # keep the file's permission bits
            os.chmod(tmp, stat.S_IMODE(os.stat(path).st_mode))
        except OSError:
            pass                          # no old file yet
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    try:                                  # make the rename itself durable
        dfd = os.open(folder, os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
    except OSError:
        pass


def backup_corrupt(path):
    """Keep a copy of an unusable data file next to it as
    <path>.corrupt-<n> (first free n; an identical earlier copy is reused,
    so restarting on the same bad file does not pile copies up).
    -> the backup's path, or "" when it could not be written."""
    n = 1
    while os.path.exists(f"{path}.corrupt-{n}"):
        try:
            if filecmp.cmp(path, f"{path}.corrupt-{n}", shallow=False):
                return f"{path}.corrupt-{n}"
        except OSError:
            pass
        n += 1
    try:
        shutil.copy2(path, f"{path}.corrupt-{n}")
        return f"{path}.corrupt-{n}"
    except OSError:
        return ""


def corrupt_file_warning(path, why, what_now):
    """Back a bad data file up and build the operator message for it."""
    kept = backup_corrupt(path)
    return (f"{os.path.basename(path)} is not usable: {why}\n"
            + (f"A copy was kept as {os.path.basename(kept)}.\n" if kept else
               "A backup copy could NOT be written.\n")
            + what_now)

# ---- text-entry indirection --------------------------------------------
# Everywhere a NAME must be typed (save program / teach / rename) goes
# through ask_text(). Desktop = a plain QInputDialog; the touch layout
# (gui_main_v1) installs its on-screen keyboard here via set_text_provider,
# so a panel with no physical keyboard can still type names.
_TEXT_PROVIDER = None


def set_text_provider(fn):
    """fn(parent, title, label, text) -> (str, ok_bool)"""
    global _TEXT_PROVIDER
    _TEXT_PROVIDER = fn


def ask_text(parent, title, label, text=""):
    if _TEXT_PROVIDER is not None:
        return _TEXT_PROVIDER(parent, title, label, text)
    return QInputDialog.getText(parent, title, label, text=text)


# Reserved point_ref meaning "base the move on the pose the robot is AT right
# now" instead of a stored point, so the step's offset becomes a RELATIVE move
# that continues from wherever the previous step ended (e.g. Z-30 then Z+30
# returns to the start, unlike offsets measured from a fixed global point).
# The angle brackets keep it from ever colliding with a real point name.
LAST_REF = '<last point>'

GOTO_REJECT_CHECK_MS = 200   # set C: Go to -> look for Last_Reject after this

# GlobalPoint.kind for points produced by the die-centre pivot calibration.
# The kind key is what lets BEND (and any picker filtered to it) tell a
# calibrated die centre apart from an ordinary teach point: for a die point
# `pos` is the COMPUTED centre while joints/euler are the last touch pose,
# so pos != FK(joints) - ordinary steps must not silently pick one up.
DIE_KIND = 'die'


@dataclass
class GlobalPoint:
    """One named teach point. joints in RADIANS (model/JOINT_NAMES order),
    Cartesian pos in metres, euler in radians (sxyz) - same conventions as
    ProgramStep so a point can fill either kind of move. kind = '' for an
    ordinary taught point, DIE_KIND for a calibrated die centre."""
    name: str
    joints: list = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    pos: list = field(default_factory=lambda: [0.0] * 3)
    euler: list = field(default_factory=lambda: [0.0] * 3)
    kind: str = ""

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        known = {k: d[k] for k in ('name', 'joints', 'pos', 'euler', 'kind')
                 if k in d}
        return cls(**known)


def parse_points(data):
    """set C: validate the content of a global-points file. -> (points,
    notes): the GlobalPoint list plus soft remarks (a point whose joints lie
    outside JOINT_LIMITS still loads - it may have been taught past a soft
    limit - but a move to it will be refused by PlcServo). Raises
    DataFileError naming the point and field for anything malformed."""
    if not isinstance(data, dict) or not isinstance(data.get('points'), list):
        raise DataFileError("top level must be an object with a 'points' list")
    pts, notes, seen = [], [], set()
    for n, d in enumerate(data['points'], 1):
        if not isinstance(d, dict):
            raise DataFileError(f"point {n}: not an object")
        name = d.get('name')
        if not isinstance(name, str) or not name.strip():
            raise DataFileError(f"point {n}: field 'name' must be a non-empty text")
        where = f"point {n} ('{name}')"
        if name in seen:
            raise DataFileError(f"{where}: field 'name' is used twice")
        seen.add(name)
        for key, cnt in (('joints', NUM_JOINTS), ('pos', 3), ('euler', 3)):
            if not num_list(d.get(key), cnt):
                raise DataFileError(
                    f"{where}: field '{key}' must be {cnt} finite numbers")
        if not isinstance(d.get('kind', ''), str):
            raise DataFileError(f"{where}: field 'kind' must be a text")
        _clean, why = check_target_deg([a * RAD2DEG for a in d['joints']])
        if why:
            notes.append(f"{where}: {why}")
        pts.append(GlobalPoint.from_dict(d))
    return pts, notes


class GlobalPoints(QObject):
    """Ordered name->GlobalPoint registry, persisted to POINTS_FILE. Every
    mutation auto-saves and emits `changed` so any open PointPicker / program
    table can refresh. Name is the key (rename = re-key).
    set C: `load_warning` holds the text to show the operator when the file
    could not be used (it is then backed up and the registry starts empty)
    or holds a point outside the joint limits; `save_failed` carries the
    reason a save did not reach the disk."""
    changed = pyqtSignal()
    save_failed = pyqtSignal(str)

    def __init__(self, path=POINTS_FILE):
        super().__init__()
        self._path = path
        self._pts = {}                    # name -> GlobalPoint (insertion order)
        self.load_warning = ""
        self.load()

    # ---- queries ----------------------------------------------------------
    def names(self):
        return list(self._pts.keys())

    def get(self, name):
        return self._pts.get(name)

    def has(self, name):
        return name in self._pts

    def __len__(self):
        return len(self._pts)

    # ---- mutations (all auto-save + signal) -------------------------------
    def set(self, pt: GlobalPoint):
        """Add a new point or overwrite an existing one of the same name
        (Teach / Update both land here). -> False when the file could not be
        written (the point is then held in memory only; save_failed fired)."""
        self._pts[pt.name] = pt
        return self._commit()

    def rename(self, old, new):
        """Re-key old->new, preserving insertion order. Returns False if the
        source is missing or the target name already exists."""
        if old not in self._pts or not new or new in self._pts:
            return False
        rebuilt = {}
        for k, v in self._pts.items():
            if k == old:
                v.name = new
                rebuilt[new] = v
            else:
                rebuilt[k] = v
        self._pts = rebuilt
        self._commit()
        return True

    def delete(self, name):
        if name in self._pts:
            del self._pts[name]
            self._commit()

    def _commit(self):
        ok = self.save()
        self.changed.emit()
        return ok

    # ---- persistence ------------------------------------------------------
    def load(self):
        """set C: the file is validated as a whole (parse_points). A file
        that cannot be read or is malformed is NOT half-loaded and NOT
        ignored silently: a copy is kept as <file>.corrupt-<n>, the registry
        starts empty and load_warning tells the operator (MainWindow shows
        it at startup). No file at all = first run, empty, no warning."""
        self._pts = {}
        self.load_warning = ""
        if not os.path.exists(self._path):
            return
        try:
            pts, notes = parse_points(load_json_strict(self._path))
        except (OSError, ValueError, RecursionError) as ex:
            self.load_warning = corrupt_file_warning(
                self._path, str(ex),
                "Starting with NO global points - programs that use one will "
                "stop with 'not in the registry'. Repair the file and restart; "
                "the next Teach/Update overwrites it.")
            return
        for pt in pts:
            self._pts[pt.name] = pt
        if notes:
            self.load_warning = (
                f"{os.path.basename(self._path)}: joints outside the limits "
                "(moves to these points will be refused):\n" + "\n".join(notes))

    def save(self):
        """-> True when the file was written. set C: atomic (see
        atomic_write_json), and a failure is no longer swallowed - the
        registry keeps the change in memory and save_failed(reason) fires so
        the operator hears that it will not survive a restart."""
        try:
            atomic_write_json(self._path,
                              {'version': 1,
                               'points': [p.to_dict() for p in self._pts.values()]})
            return True
        except (OSError, ValueError, TypeError) as ex:
            self.save_failed.emit(
                f"Global points were NOT saved ({ex}).\n"
                f"File: {self._path}\n"
                "The change is only in memory and will be lost on restart.")
            return False


class PointPicker(QComboBox):
    """Editable combo for choosing a global point by name, with a
    case-insensitive filter: type and the popup narrows to matches (P == p).
    An empty entry means 'no point' (raw coordinates). Refreshes itself when
    the registry changes."""

    def __init__(self, registry: GlobalPoints, current="", parent=None,
                 allow_last=False, kinds=None):
        super().__init__(parent)
        self._reg = registry
        self._allow_last = allow_last     # offer LAST_REF (relative moves)
        self._kinds = kinds               # only list points whose kind is in
                                          # this set (None = every point)
        self.setEditable(True)
        self.setInsertPolicy(QComboBox.NoInsert)
        self.setMinimumWidth(sx(150))
        comp = self.completer()
        comp.setCaseSensitivity(Qt.CaseInsensitive)
        comp.setCompletionMode(QCompleter.PopupCompletion)
        self._reload(current)
        registry.changed.connect(lambda: self._reload(self.value()))

    def _reload(self, keep=""):
        self.blockSignals(True)
        self.clear()
        self.addItem("")                  # 'no point' sentinel
        if self._allow_last:
            self.addItem(LAST_REF)        # 'current pose' -> relative move
        self.addItems([n for n in self._reg.names()
                       if self._kinds is None
                       or self._reg.get(n).kind in self._kinds])
        self.setCurrentText(keep or "")
        self.blockSignals(False)

    def value(self):
        return self.currentText().strip()


def solve_pivot(samples):
    """Pivot calibration. A pointer tip is fixed to the last axis at an
    UNKNOWN offset p from TIP_LINK; the same physical point C (die centre)
    is touched with several different tool orientations. Every sample i
    gives the TIP_LINK pose (R_i, t_i) in the base frame and must satisfy

        t_i + R_i @ p = C

    Stacking [R_i | -I] [p; C] = -t_i and least-squares-solving recovers
    BOTH the tip offset p and the centre C (base frame, metres).

    samples: list of (R 3x3 ndarray, t len-3 ndarray).
    Returns (p, C, residuals, rank): residuals[i] = |t_i + R_i p - C| in
    metres (touch repeatability check); rank < 6 means the orientations
    were too similar to separate p from C (e.g. only J6 was rotated, which
    spins about the pointer axis and adds no information)."""
    n = len(samples)
    A = np.zeros((3 * n, 6))
    b = np.zeros(3 * n)
    for i, (R, t) in enumerate(samples):
        A[3 * i:3 * i + 3, 0:3] = R
        A[3 * i:3 * i + 3, 3:6] = -np.eye(3)
        b[3 * i:3 * i + 3] = -np.asarray(t)
    sol, _res, rank, _sv = np.linalg.lstsq(A, b, rcond=None)
    p, C = sol[:3], sol[3:]
    resid = [float(np.linalg.norm(np.asarray(t) + R @ p - C))
             for R, t in samples]
    return p, C, resid, rank


def _pairwise_max_angle_deg(rots):
    """Largest relative rotation (deg) between any two sample orientations -
    a live 'did you actually re-orient the tool?' indicator."""
    worst = 0.0
    for i in range(len(rots)):
        for j in range(i + 1, len(rots)):
            c = (np.trace(rots[i].T @ rots[j]) - 1.0) / 2.0
            worst = max(worst, float(np.degrees(np.arccos(np.clip(c, -1, 1)))))
    return worst


class _PivotDiagram(QWidget):
    """The 'touch ONE point in several orientations' fan diagram painted with
    QPainter (no QtSvg dependency): a press-brake die with a V groove, four
    pointer/tool silhouettes rotated about the single contact point C, and a
    dashed arc marking the required orientation spread. Sits beside the
    sample table in DieCalibDialog as the at-a-glance instruction."""
    W, H = 300, 232                       # design space; painter scales to fit

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(sx(self.W), sx(self.H))

    def paintEvent(self, _ev):
        acc = QColor('#1a7a3a')           # same green as the touch-tab accent
        ink = QColor('#5a6a66')
        red = QColor('#a83428')
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.scale(self.width() / self.W, self.height() / self.H)

        def font(px, bold=False):
            f = QFont()
            f.setPixelSize(px)
            f.setBold(bold)
            return f

        # card background so the drawing reads the same on any dialog theme
        p.setPen(QPen(QColor('#c8cec9'), 1))
        p.setBrush(QColor('#ffffff'))
        p.drawRoundedRect(QRectF(0.5, 0.5, self.W - 1, self.H - 1), 6, 6)

        # ── left: SIDE VIEW - fan of tool poses about the contact point ──
        cx, cy = 100.0, 140.0             # contact point (V-groove bottom)
        die = QPainterPath(QPointF(20, 120))
        for x, y in ((80, 120), (cx, cy), (120, 120), (186, 120),
                     (186, 172), (20, 172)):
            die.lineTo(x, y)
        die.closeSubpath()
        p.setPen(QPen(ink, 2.0, Qt.SolidLine, Qt.SquareCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        p.drawPath(die)
        p.setFont(font(9))
        p.drawText(QPointF(160, 165), "die")

        num_font = font(10, bold=True)
        for i, (ang, col) in enumerate(zip(
                (-34, -11, 13, 36),
                ('#a2aaa6', '#7f8a86', '#5a6a66', '#1a7a3a')), 1):
            c = QColor(col)
            p.save()
            p.translate(cx, cy)
            p.rotate(ang)
            p.setPen(Qt.NoPen)
            p.setBrush(c)
            p.drawPolygon(QPolygonF([QPointF(0, -2),
                                     QPointF(-3.5, -46), QPointF(3.5, -46)]))
            p.drawRoundedRect(QRectF(-11, -64, 22, 16), 3, 3)
            p.setPen(c)
            p.setFont(num_font)
            p.drawText(QRectF(-11, -77, 22, 11), Qt.AlignCenter, str(i))
            p.restore()

        # orientation-spread arc + label (label ABOVE the fan - never overlaps)
        pen = QPen(acc, 1.4)
        pen.setDashPattern([4, 3])
        p.setPen(pen)
        p.drawArc(QRectF(cx - 78, cy - 78, 156, 156), 54 * 16, 70 * 16)
        p.setFont(font(11, bold=True))
        p.setPen(acc)
        p.drawText(QRectF(0, 12, 200, 14), Qt.AlignHCenter, "กางมุมรวม ≥ 15°")

        p.setPen(Qt.NoPen)
        p.setBrush(red)
        p.drawEllipse(QPointF(cx, cy), 4.0, 4.0)
        p.setPen(red)
        p.setFont(num_font)
        p.drawText(QPointF(cx + 9, cy + 16), "C")
        p.setPen(ink)
        p.setFont(font(10))
        p.drawText(QRectF(0, 178, 200, 13), Qt.AlignHCenter, "มองด้านข้าง")

        # ── right: TOP VIEW - the die bar from above; the groove centre
        # line and the mid-length line cross exactly at C ─────────────────
        p.setPen(QPen(ink, 2.0, Qt.SolidLine, Qt.SquareCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(206, 40, 84, 118))          # die outline from above
        p.setPen(QPen(ink, 1.2))
        p.drawLine(QPointF(222, 40), QPointF(222, 158))   # V-groove edges
        p.drawLine(QPointF(274, 40), QPointF(274, 158))
        dash = QPen(acc, 1.3)
        dash.setDashPattern([4, 3])
        p.setPen(dash)
        p.drawLine(QPointF(248, 34), QPointF(248, 164))   # groove centre line
        p.drawLine(QPointF(200, 99), QPointF(296, 99))    # mid-length line

        # sample tool-tip positions seen from above: the same 4 poses lean in
        # different plan directions but their needles all converge on C
        top_num = font(9, bold=True)
        for i, (ang, col) in enumerate(zip(
                (-60, -20, 20, 60),
                ('#a2aaa6', '#7f8a86', '#5a6a66', '#1a7a3a')), 1):
            c = QColor(col)
            p.save()
            p.translate(248, 99)
            p.rotate(ang)
            p.setPen(Qt.NoPen)
            p.setBrush(c)
            p.drawPolygon(QPolygonF([QPointF(0, -1.5),
                                     QPointF(-2.5, -28), QPointF(2.5, -28)]))
            p.drawRoundedRect(QRectF(-7, -42, 14, 14), 2, 2)
            p.setPen(c)
            p.setFont(top_num)
            p.drawText(QRectF(-7, -53, 14, 10), Qt.AlignCenter, str(i))
            p.restore()

        p.setPen(Qt.NoPen)
        p.setBrush(red)
        p.drawEllipse(QPointF(248, 99), 4.0, 4.0)
        p.setPen(red)
        p.setFont(num_font)
        p.drawText(QPointF(254, 114), "C")
        p.setPen(ink)
        p.setFont(font(9))
        p.drawText(QPointF(210, 52), "die")
        p.setFont(font(10))
        p.drawText(QRectF(196, 178, 104, 13), Qt.AlignHCenter, "มองจากด้านบน")

        # shared caption
        p.setPen(ink)
        p.setFont(font(10))
        p.drawText(QRectF(0, 210, self.W, 14), Qt.AlignHCenter,
                   "● C = จุดกึ่งกลาง die — ปลายแหลมต้องแตะจุดเดิมทุกครั้ง")


class DieCalibDialog(QDialog):
    """Modeless 'find the die centre' dialog. Modeless on purpose: the user
    must keep jogging in the main window between samples. Flow: touch the
    same physical point with the pointer tip, Add sample, re-orient (J4/J5,
    not just J6), repeat 3-4x, Compute -> solve_pivot -> save centre as a
    global point. joints/euler of the saved point are the LAST sample's
    (a real, reachable touch pose) so Go to / MOVEJ stay safe; pos is the
    computed centre C, which is what MOVEL/BEND offsets reference."""

    MIN_SAMPLES = 3
    WARN_ANGLE_DEG = 15.0     # below this the fit is ill-conditioned
    WARN_RMS_M = 0.0015       # 1.5 mm touch scatter -> probably re-touch

    def __init__(self, panel):
        super().__init__(panel)
        self.setWindowTitle("Die centre calibration")
        self.setModal(False)
        self._panel = panel
        self._samples = []            # (joints, pos, euler, R, t)
        h = QHBoxLayout(self)
        h.setSpacing(sx(10))

        # ── left: the fan diagram + numbered how-to ─────────────────────
        left = QVBoxLayout()
        left.setSpacing(sx(6))
        left.addWidget(_PivotDiagram(self))
        steps = QLabel(
            "<b>1.</b> Jog ปลายแหลมแตะจุดกึ่งกลาง die แล้วกด <b>Add sample</b><br>"
            "<b>2.</b> บิด <b>J4/J5</b> ให้เอียงต่างจากเดิม "
            "(หมุน J6 อย่างเดียวไม่นับ)<br>"
            "<b>3.</b> แตะ<b>จุดเดิม</b>ซ้ำ + Add sample รวม 3–4 ครั้ง<br>"
            "<b>4.</b> กด <b>Compute &amp; Save</b> ตรวจค่าแล้วตั้งชื่อจุด")
        steps.setWordWrap(True)
        steps.setMaximumWidth(sx(300))
        left.addWidget(steps)
        left.addStretch()
        h.addLayout(left)

        # ── right: sample table + controls ──────────────────────────────
        v = QVBoxLayout()
        v.setSpacing(4)
        h.addLayout(v, 1)

        self._tbl = QTableWidget(0, 2)
        self._tbl.setHorizontalHeaderLabels(["TIP pos (mm)", "Euler (°)"])
        hh = self._tbl.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.Stretch)
        hh.setSectionResizeMode(1, QHeaderView.Stretch)
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._tbl.verticalHeader().setDefaultSectionSize(sx(22))
        self._tbl.setMinimumHeight(sx(110))
        v.addWidget(self._tbl, 1)

        row = QHBoxLayout()
        for label, cb in (("＋ Add sample", self._add),
                          ("↶ Remove last", self._pop),
                          ("✕ Clear", self._clear)):
            b = QPushButton(label)
            b.clicked.connect(cb)
            row.addWidget(b)
        v.addLayout(row)

        self._diag = QLabel("No samples yet.")
        self._diag.setWordWrap(True)
        v.addWidget(self._diag)

        row2 = QHBoxLayout()
        self._compute_btn = QPushButton("⌖ Compute && Save point")
        self._compute_btn.setEnabled(False)
        self._compute_btn.clicked.connect(self._compute)
        row2.addWidget(self._compute_btn)
        close_btn = QPushButton("Close")
        close_btn.clicked.connect(self.close)
        row2.addWidget(close_btn)
        v.addLayout(row2)
        self.resize(sx(760), sx(480))

    # ---- sample management ------------------------------------------------
    def _add(self):
        snap = self._panel._snapshot()
        if snap is None:
            self._diag.setText("No /joint_states/TF yet - is the robot up?")
            return
        j, p, e = snap
        R = transforms3d.euler.euler2mat(*e, 'sxyz')
        self._samples.append((j, p, e, R, np.asarray(p)))
        self._refresh()

    def _pop(self):
        if self._samples:
            self._samples.pop()
            self._refresh()

    def _clear(self):
        self._samples = []
        self._refresh()

    def _refresh(self):
        self._tbl.setRowCount(0)
        for _j, p, e, _R, _t in self._samples:
            r = self._tbl.rowCount()
            self._tbl.insertRow(r)
            self._tbl.setItem(r, 0, QTableWidgetItem(
                f"X{p[0] * 1000:.1f}  Y{p[1] * 1000:.1f}  Z{p[2] * 1000:.1f}"))
            self._tbl.setItem(r, 1, QTableWidgetItem(
                f"{e[0] * RAD2DEG:.0f} / {e[1] * RAD2DEG:.0f} / {e[2] * RAD2DEG:.0f}"))
        n = len(self._samples)
        self._compute_btn.setEnabled(n >= self.MIN_SAMPLES)
        if n < 2:
            self._diag.setText(f"{n} sample(s). Need at least {self.MIN_SAMPLES}.")
            return
        ang = _pairwise_max_angle_deg([s[3] for s in self._samples])
        hint = (" ⚠ re-orient the tool more (J4/J5) before the next sample!"
                if ang < self.WARN_ANGLE_DEG else " - orientation spread OK.")
        self._diag.setText(f"{n} sample(s), max orientation spread {ang:.0f}°{hint}")

    # ---- solve + save -----------------------------------------------------
    def _compute(self):
        p, C, resid, rank = solve_pivot([(s[3], s[4]) for s in self._samples])
        rms = float(np.sqrt(np.mean(np.square(resid))))
        ang = _pairwise_max_angle_deg([s[3] for s in self._samples])
        lines = [f"Centre (base frame):  X{C[0] * 1000:.1f}  "
                 f"Y{C[1] * 1000:.1f}  Z{C[2] * 1000:.1f} mm",
                 f"Pointer tip offset from TIP_LINK: "
                 f"[{p[0] * 1000:.1f}, {p[1] * 1000:.1f}, {p[2] * 1000:.1f}] mm "
                 f"(len {np.linalg.norm(p) * 1000:.1f} mm)",
                 "Touch errors: " + "  ".join(f"{r * 1000:.2f}" for r in resid)
                 + f" mm (rms {rms * 1000:.2f} mm)"]
        self._diag.setText("\n".join(lines))
        # Degenerate geometry -> HARD block, no override: with too little
        # orientation change the residuals still look perfect (the equations
        # fit each other), but C is meaningless (identical samples solve to
        # t/2 - halfway between base and flange - and a few degrees of spread
        # amplify 0.3 mm touch noise into metres of centre error).
        if rank < 6 or ang < self.WARN_ANGLE_DEG:
            QMessageBox.warning(
                self, "Cannot save - degenerate samples",
                f"⚠ Orientation spread is only {ang:.0f}° "
                f"(need ≥ {self.WARN_ANGLE_DEG:.0f}°).\n"
                "The centre cannot be determined from these samples, even\n"
                "though the touch errors look small.\n\n"
                "Re-orient the tool (J4/J5 - not just J6), touch the same\n"
                "point again and add more samples.")
            return
        if rms > self.WARN_RMS_M and QMessageBox.question(
                self, "Low-quality fit",
                f"⚠ Touch scatter {rms * 1000:.1f} mm - the tip may have "
                "slipped / the pointer may be loose.\n\nSave the point anyway?") \
                != QMessageBox.Yes:
            return

        name, ok = ask_text(self, "Save die centre", "Point name:")
        name = name.strip()
        if not ok or not name:
            return
        if self._panel.reg.has(name) and QMessageBox.question(
                self, "Overwrite", f"'{name}' already exists - overwrite?") \
                != QMessageBox.Yes:
            return
        # pos = the computed centre (what MOVEL/BEND offsets reference);
        # joints/euler = the LAST touch pose, i.e. a real reachable pose with
        # the pointer on the centre, so Go to / MOVEJ never drive to a
        # made-up configuration.
        j, _p, e = self._samples[-1][0], self._samples[-1][1], self._samples[-1][2]
        if not self._panel.reg.set(GlobalPoint(name, list(j), [float(x) for x in C],
                                               list(e), kind=DIE_KIND)):
            return                        # save_failed already told the operator
        self._panel.main.status.showMessage(
            f"Die centre '{name}' saved (rms {rms * 1000:.2f} mm)", 6000)
        self._diag.setText(self._diag.text()
                           + f"\nSaved as '{name}'. You can Close now.")


class PointsPanel(QGroupBox):
    """The 'Points' tab: a table of global teach points + teach/update/
    rename/delete/go-to. `main` is the MainWindow (provides .node, .plc,
    mode flags). Go-to is a MANUAL positioning move (arm_position +
    point_move), gated exactly like the jog so it can never fight AUTO/CT."""

    def __init__(self, main, registry: GlobalPoints, parent=None):
        super().__init__("Global Points", parent)
        self.main = main
        self.reg = registry
        v = QVBoxLayout(self)
        v.setSpacing(4)

        row = QHBoxLayout()
        for label, tip, cb in (
                ("＋ Teach", "Save the current pose as a new named point", self._teach),
                ("↻ Update", "Re-teach the selected point to the current pose (all programs follow)", self._update),
                ("✎ Rename", "Rename the selected point", self._rename),
                ("✕ Delete", "Delete the selected point", self._delete)):
            b = QPushButton(label)
            b.setToolTip(tip)
            b.clicked.connect(cb)
            row.addWidget(b)
        v.addLayout(row)

        row2 = QHBoxLayout()
        self._goto_btn = QPushButton("▷ Go to")
        self._goto_btn.setToolTip(
            "Move the robot to the selected point to verify (MANUAL mode + PLC connected)")
        self._goto_btn.clicked.connect(self._goto)
        row2.addWidget(self._goto_btn)
        row2.addWidget(QLabel("Speed:"))
        self._speed = QSpinBox()
        self._speed.setRange(1, 100)
        self._speed.setValue(30)
        self._speed.setSuffix(" %")
        row2.addWidget(self._speed)
        self._calib_btn = QPushButton("⌖ Die centre…")
        self._calib_btn.setToolTip(
            "Find a die/machine centre by touching one physical point with a\n"
            "pointer tip in 3-4 different orientations (pivot calibration)")
        self._calib_btn.clicked.connect(self._die_calib)
        row2.addWidget(self._calib_btn)
        row2.addStretch()
        v.addLayout(row2)
        self._calib_dlg = None

        self._tbl = QTableWidget(0, 3)
        self._tbl.setHorizontalHeaderLabels(["Name", "Joints (°)", "Pose (mm / °)"])
        hh = self._tbl.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.Stretch)
        hh.setSectionResizeMode(2, QHeaderView.Stretch)
        self._tbl.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setAlternatingRowColors(True)
        self._tbl.verticalHeader().setDefaultSectionSize(sx(22))
        v.addWidget(self._tbl, 1)

        registry.changed.connect(self._refill)
        self._refill()

    # ---- table ------------------------------------------------------------
    def _refill(self):
        self._tbl.setRowCount(0)
        for name in self.reg.names():
            pt = self.reg.get(name)
            r = self._tbl.rowCount()
            self._tbl.insertRow(r)
            joints = "  ".join(f"{a * RAD2DEG:+.1f}" for a in pt.joints)
            pose = (f"X{pt.pos[0] * 1000:.0f} Y{pt.pos[1] * 1000:.0f} "
                    f"Z{pt.pos[2] * 1000:.0f}  "
                    f"{pt.euler[0] * RAD2DEG:.0f}/{pt.euler[1] * RAD2DEG:.0f}/"
                    f"{pt.euler[2] * RAD2DEG:.0f}")
            # die-centre points show a ⌖ marker + green name; the REAL name
            # lives in UserRole so rename/delete/goto never see the marker
            disp = f"⌖ {name}" if pt.kind == DIE_KIND else name
            for c, txt in enumerate((disp, joints, pose)):
                it = QTableWidgetItem(txt)
                if c == 0:
                    it.setData(Qt.UserRole, name)
                    if pt.kind == DIE_KIND:
                        it.setForeground(QBrush(QColor('#1a7a3a')))
                        it.setToolTip("Calibrated die centre (pivot calibration)")
                self._tbl.setItem(r, c, it)

    def _sel_name(self):
        rows = sorted({i.row() for i in self._tbl.selectedIndexes()})
        if not rows:
            return None
        it = self._tbl.item(rows[0], 0)
        return it.data(Qt.UserRole) or it.text()

    # ---- live pose helpers (same taps the program's teach buttons use) ----
    def _snapshot(self):
        """Current (joints_rad, pos_m, euler_rad) from the real robot mux, or
        None if TF/joint_states aren't up yet."""
        node = self.main.node
        q = node.current_joints()
        tf = node.current_tip_pose()
        if q is None or tf is None:
            return None
        t, r = tf.translation, tf.rotation
        eul = transforms3d.euler.quat2euler([r.w, r.x, r.y, r.z], 'sxyz')
        return list(q), [t.x, t.y, t.z], list(eul)

    # ---- actions ----------------------------------------------------------
    def _teach(self):
        snap = self._snapshot()
        if snap is None:
            self.main.status.showMessage("Teach: no /joint_states/TF yet", 3000)
            return
        name, ok = ask_text(self, "Teach point", "Point name:")
        name = name.strip()
        if not ok or not name:
            return
        if self.reg.has(name) and QMessageBox.question(
                self, "Overwrite", f"'{name}' already exists - overwrite?") \
                != QMessageBox.Yes:
            return
        j, p, e = snap
        if self.reg.set(GlobalPoint(name, j, p, e)):
            self.main.status.showMessage(f"Teach: saved '{name}'", 3000)

    def _update(self):
        name = self._sel_name()
        if name is None:
            return
        snap = self._snapshot()
        if snap is None:
            self.main.status.showMessage("Update: no /joint_states/TF yet", 3000)
            return
        j, p, e = snap
        if self.reg.set(GlobalPoint(name, j, p, e)):
            self.main.status.showMessage(
                f"Update: '{name}' = current pose (every program using it follows)", 4000)

    def _rename(self):
        name = self._sel_name()
        if name is None:
            return
        new, ok = ask_text(self, "Rename point", "New name:", text=name)
        new = new.strip()
        if not ok or not new or new == name:
            return
        if not self.reg.rename(name, new):
            QMessageBox.warning(self, "Rename", f"Cannot rename ('{new}' already exists?)")
            return
        # keep the currently-loaded program's references valid
        n = self.main.program.rename_point_ref(name, new)
        note = f" - updated {n} step ref(s) in the open program" if n else ""
        self.main.status.showMessage(
            f"Rename: '{name}' → '{new}'{note} (other files on disk must be edited manually)", 6000)

    def _delete(self):
        name = self._sel_name()
        if name is None:
            return
        used = self.main.program.count_point_ref(name)
        warn = (f"\n\n⚠ used by {used} step(s) in the open program - "
                "those steps will error at run time") if used else ""
        if QMessageBox.question(self, "Delete point",
                                f"Delete '{name}'?{warn}") != QMessageBox.Yes:
            return
        self.reg.delete(name)
        self.main.status.showMessage(f"Deleted '{name}'", 3000)

    def _die_calib(self):
        if self._calib_dlg is None:
            self._calib_dlg = DieCalibDialog(self)
        self._calib_dlg.show()
        self._calib_dlg.raise_()
        self._calib_dlg.activateWindow()

    def _goto(self):
        name = self._sel_name()
        if name is None:
            return
        pt = self.reg.get(name)
        main = self.main
        if main.plc is None or not main.plc.connected:
            main.status.showMessage("Go to: PLC not connected", 3000)
            return
        if main._follow or main._ct_mode or main._ct_running \
                or getattr(main, '_prog_running', False):
            main.status.showMessage(
                "Go to: needs MANUAL mode with no motion/program in flight", 4000)
            return
        target_deg = [a * RAD2DEG for a in pt.joints]
        # set A: both refuse (falsy + last_error) on alarm / E-stop / stop latch
        if not main.plc.arm_position():
            main.status.showMessage(f"Go to refused: {main.plc.last_error}", 6000)
            return
        plc = main.plc
        seq = plc.point_move(target_deg, speed_pct=self._speed.value())
        if seq is None:
            main.status.showMessage(
                "Go to refused: "
                + (plc.last_error or "point_move write failed"), 6000)
            return
        main.status.showMessage(f"Go to '{name}'...", 4000)

        # set C: the ladder (v3.4) refuses an invalid target WITHOUT acking
        # it and says why in Last_Reject - look once, a few scans later, and
        # tell the operator instead of leaving a silent non-move. No-op on
        # the old ladder (point_move_rejected() is "" without the marker).
        def _check_reject():
            if main.plc is plc and plc.connected:
                why = plc.point_move_rejected()
                if why:
                    main.status.showMessage(f"Go to '{name}' refused: {why}", 8000)
        QTimer.singleShot(GOTO_REJECT_CHECK_MS, _check_reject)
