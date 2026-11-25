#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/variables.py — v3.3 program variables (D0-D15) + the "Vars" tab.

Integer variables a program can count with: SET_VAR writes/adds, IF compares
("IF D0 > 1 -> jump END"). Teach-pendant idiom, same as the X-input IF that
was already there.

WHO OWNS THE VALUE: the GUI does. Every variable lives in this registry and
is MIRRORED to the PLC at D{VAR_PLC_BASE + n} on every change, so the ladder
and GX Works3 can watch (or use) the same counter without the program paying
a Modbus round-trip on every IF - conditions are evaluated from memory, only
writes go to the wire.
  * The mirror is BEST-EFFORT: a failed write is logged/announced but does
    NOT stop the program, because the GUI-side value stays correct. If the
    ladder ever CONSUMES a variable, that trade-off has to be revisited.
  * The mirror is one-way (GUI -> PLC). A value written to D1000+ from GX
    Works3 is overwritten by the next SET_VAR, never read back.

WHERE THEY LIVE ON THE PLC: D1000+. The ladder (Plc_ST_v3_01) claims
D100-D221 - targets, D124 command bits, D126 jog, D128-145 CT/Follow,
D200-221 status - and D300-999 is left as a gap for it to grow into.

LIFETIME: values persist across Run and across GUI restarts (variable/
variables.json, next to global_points.json) - a shift counter has to survive
a restart. Zero them explicitly with a `SET_VAR D0 = 0` step at the top of
the program, or the Vars tab's Reset button.
"""

import os

from PyQt5.QtCore import QObject, Qt, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QGroupBox, QVBoxLayout, QHBoxLayout, QPushButton, QTableWidget,
    QTableWidgetItem, QAbstractItemView, QHeaderView, QLabel, QInputDialog,
    QMessageBox,
)

try:
    from .PLC import sx, fpx
    from .points import (VARIABLE_DIR, DataFileError, load_json_strict,
                         atomic_write_json, corrupt_file_warning, int_in)
except ImportError:                       # run as a plain script (no package)
    from PLC import sx, fpx
    from points import (VARIABLE_DIR, DataFileError, load_json_strict,
                        atomic_write_json, corrupt_file_warning, int_in)

VAR_COUNT = 16                # D0..D15
VAR_PLC_BASE = 1000           # variable n mirrors to PLC D{1000+n}
VAR_MIN, VAR_MAX = -32768, 32767          # one 16-bit D register
VARS_FILE = os.path.join(VARIABLE_DIR, 'variables.json')

VAR_NAMES = [f"D{i}" for i in range(VAR_COUNT)]

# SET_VAR operators: label -> how to fold (old, operand) into the new value
VAR_OPS = {
    '=':  lambda old, v: v,
    '+=': lambda old, v: old + v,
    '-=': lambda old, v: old - v,
}
# IF comparators
CMP_OPS = {
    '>':  lambda a, b: a > b,
    '<':  lambda a, b: a < b,
    '>=': lambda a, b: a >= b,
    '<=': lambda a, b: a <= b,
    '==': lambda a, b: a == b,
    '!=': lambda a, b: a != b,
}


def parse_variables(data):
    """set C: validate the content of a variables file -> the value list
    (padded with 0 to VAR_COUNT). Raises DataFileError naming the entry for
    anything that is not what save() writes: {'values': [ints]} (or the bare
    list), at most VAR_COUNT whole numbers inside the 16-bit range."""
    vals = data.get('values') if isinstance(data, dict) else data
    if not isinstance(vals, list):
        raise DataFileError("top level must be an object with a 'values' list")
    if len(vals) > VAR_COUNT:
        raise DataFileError(f"'values' has {len(vals)} entries, at most "
                            f"{VAR_COUNT} (D0-D{VAR_COUNT - 1}) are allowed")
    for i, v in enumerate(vals):
        if not int_in(v, VAR_MIN, VAR_MAX):
            raise DataFileError(f"value {i} (D{i}) = {v!r} is not a whole "
                                f"number in {VAR_MIN}..{VAR_MAX}")
    return list(vals) + [0] * (VAR_COUNT - len(vals))


class Variables(QObject):
    """D0..D{VAR_COUNT-1} integer registry, persisted to VARS_FILE and
    mirrored to the PLC. `changed` fires on every mutation so the Vars tab
    refreshes itself. set C: `load_warning` = text for the operator when the
    file could not be used (backed up, all variables start at 0);
    `save_failed` carries the reason a save did not reach the disk."""
    changed = pyqtSignal()
    save_failed = pyqtSignal(str)

    def __init__(self, path=VARS_FILE, main=None):
        super().__init__()
        self._path = path
        self._main = main                 # for plc + log_event; set later if None
        self._v = [0] * VAR_COUNT
        self.load_warning = ""
        self.load()

    def attach(self, main):
        self._main = main

    # ---- queries ----------------------------------------------------------
    def get(self, i):
        return self._v[i] if 0 <= i < VAR_COUNT else 0

    def all(self):
        return list(self._v)

    # ---- mutations --------------------------------------------------------
    def set(self, i, value):
        """Set D{i}; clamps to the 16-bit range the mirror can hold (a
        counter that silently wrapped to -32768 would be worse than one that
        sticks at the top). -> the value actually stored."""
        if not 0 <= i < VAR_COUNT:
            return 0
        v = max(VAR_MIN, min(VAR_MAX, int(value)))
        self._v[i] = v
        self._mirror(i, v)
        self.save()
        self.changed.emit()
        return v

    def apply(self, i, op, operand):
        """SET_VAR: fold `operand` into D{i} with VAR_OPS[op]. -> new value."""
        fn = VAR_OPS.get(op, VAR_OPS['='])
        return self.set(i, fn(self.get(i), int(operand)))

    def reset_all(self):
        for i in range(VAR_COUNT):
            self._v[i] = 0
            self._mirror(i, 0)
        self.save()
        self.changed.emit()

    def mirror_all(self):
        """Push every variable to the PLC - called right after a (re)connect
        so D1000+ matches the GUI instead of holding a stale/zero value."""
        for i, v in enumerate(self._v):
            self._mirror(i, v)

    def _mirror(self, i, v):
        main = self._main
        plc = getattr(main, 'plc', None) if main else None
        if plc is None or not plc.connected:
            return                        # offline: variables still work
        if not plc.write_word(VAR_PLC_BASE + i, v):
            # best-effort by design (see module docstring): say so loudly,
            # but the GUI-side value is authoritative so the program runs on
            if hasattr(main, 'log_event'):
                main.log_event('var_mirror_fail',
                               f"D{i}={v} -> PLC D{VAR_PLC_BASE + i}: "
                               f"{getattr(plc, 'last_error', '')}")
            if hasattr(main, 'status'):
                main.status.showMessage(
                    f"Variable D{i}: PLC mirror write failed (value is still "
                    f"correct in the GUI)", 5000)

    # ---- persistence ------------------------------------------------------
    def load(self):
        """set C: all-or-nothing (parse_variables). A file that cannot be
        read or is malformed used to be skipped/patched silently - a shift
        counter then restarted from a wrong value without a word. Now a copy
        is kept as <file>.corrupt-<n>, every variable starts at 0 and
        load_warning tells the operator (MainWindow shows it at startup).
        No file at all = first run, all zero, no warning."""
        self._v = [0] * VAR_COUNT
        self.load_warning = ""
        if not os.path.exists(self._path):
            return
        try:
            self._v = parse_variables(load_json_strict(self._path))
        except (OSError, ValueError, RecursionError) as ex:
            self.load_warning = corrupt_file_warning(
                self._path, str(ex),
                f"ALL variables D0-D{VAR_COUNT - 1} start at 0 - check any "
                "counter a program relies on (Vars tab) before pressing Run.")

    def save(self):
        """-> True when written. set C: atomic (see points.atomic_write_json);
        a failure fires save_failed(reason) instead of being swallowed - the
        value stays correct in memory but will not survive a restart."""
        try:
            atomic_write_json(self._path, {'version': 1, 'values': self._v})
            return True
        except (OSError, ValueError, TypeError) as ex:
            self.save_failed.emit(
                f"Variables were NOT saved ({ex}). File: {self._path} - the "
                "values are only in memory and will be lost on restart.")
            return False


class VarsPanel(QGroupBox):
    """The 'Vars' tab: live D0-D15 with manual edit + reset."""

    def __init__(self, main, variables: Variables, parent=None):
        super().__init__("Variables (D0-D15)", parent)
        self.main = main
        self._vars = variables

        lay = QVBoxLayout(self)
        lay.setSpacing(4)

        hint = QLabel(f"Program counters. Mirrored to PLC "
                      f"D{VAR_PLC_BASE}-D{VAR_PLC_BASE + VAR_COUNT - 1} "
                      f"(read-only there). Values survive Run and restart.")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color:#666;font-size:{fpx(10)}px;")
        lay.addWidget(hint)

        self._tbl = QTableWidget(VAR_COUNT, 3)
        self._tbl.setHorizontalHeaderLabels(["Var", "Value", "PLC"])
        hh = self._tbl.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.Stretch)
        hh.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        self._tbl.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._tbl.setAlternatingRowColors(True)
        self._tbl.verticalHeader().hide()
        self._tbl.verticalHeader().setDefaultSectionSize(sx(22))
        self._tbl.cellDoubleClicked.connect(lambda r, _c: self._edit(r))
        lay.addWidget(self._tbl, 1)

        row = QHBoxLayout()
        row.setSpacing(4)
        for label, tip, cb in (
                ("✏ Edit", "Set the selected variable (or double-click it)",
                 self._edit),
                ("0 Zero", "Set the selected variable to 0", self._zero),
                ("↺ Reset all", "Set every variable to 0", self._reset_all)):
            b = QPushButton(label)
            b.setFixedHeight(sx(28))
            b.setToolTip(tip)
            b.clicked.connect(cb)
            row.addWidget(b)
        row.addStretch()
        lay.addLayout(row)

        self._refresh()
        variables.changed.connect(self._refresh)

    def _refresh(self):
        for i in range(VAR_COUNT):
            for c, txt in enumerate([VAR_NAMES[i], str(self._vars.get(i)),
                                     f"D{VAR_PLC_BASE + i}"]):
                item = QTableWidgetItem(txt)
                item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
                if c == 2:                # the mirror address is a reference,
                    item.setForeground(QColor('#888888'))   # not a live read
                self._tbl.setItem(i, c, item)

    def _row(self):
        r = self._tbl.currentRow()
        return r if 0 <= r < VAR_COUNT else -1

    def _edit(self, row=-1):
        i = row if isinstance(row, int) and 0 <= row < VAR_COUNT else self._row()
        if i < 0:
            return
        v, ok = QInputDialog.getInt(self, f"Set {VAR_NAMES[i]}",
                                    f"{VAR_NAMES[i]} =", self._vars.get(i),
                                    VAR_MIN, VAR_MAX)
        if ok:
            self._vars.set(i, v)

    def _zero(self):
        i = self._row()
        if i >= 0:
            self._vars.set(i, 0)

    def _reset_all(self):
        if QMessageBox.question(self, "Reset variables",
                                "Set every variable D0-D15 to 0?") \
                == QMessageBox.Yes:
            self._vars.reset_all()
