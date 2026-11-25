#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/gui_main_v1.py — v1 TOUCH layout for the 10.1" panel (1280x800).

Same brain, new face: MainWindowV1 subclasses gui_main.MainWindow, lets it
build every widget + all the PLC/program/jog logic exactly as before, then
RE-PARENTS the live widgets into a 2-column touch layout (the old 3-column
central widget is kept alive but hidden, so every timer/signal/controller
keeps talking to the same objects - zero logic was forked):

  ┌───────────────────────────┬──────────────────────────────┐
  │ Program (teach & run)     │ PLC connect card (always on) │
  │   ... step table ...      ├──────────────────────────────┤
  │ [▶Run ] [📂Load] [MOVEJ…] │ [ PLC ][ Points ][ Jog ]     │
  │ [⏸Pause] [💾Save] [ins ＋]│   Jog tab: Mode + Speed/Step │
  │ [■Stop ] [🔁 ∞ ] [Speed] │   Monitor+I/O | 6 big −/+    │
  └───────────────────────────┴──────────────────────────────┘

Jog tab: ONE shared 6-row −/+ grid. Switching Joint/Cartesian swaps only the
axis labels (J1..J6 <-> X..Rz) and where the press lands (JointJogPanel's
jog_start/jog_stop signals = D126 hold-jog, or GoToPosePanel's tap/hold state
machine = CT line jog) - the geometry never moves. Bend swaps the grid side
for the BendPanel; Monitor + Digital I/O stay put in every mode.

The UI scale reference here is 1280x800 (the panel itself), not the desktop
1920x1080 gui_main uses - this layout is DESIGNED for the small screen, so it
runs at ~1:1 there and grows on bigger monitors. ROBOT_UI_SCALE still
overrides.

Run:  python3 gui_main_v1.py   (gui_main.py remains the desktop layout)
"""

import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from PyQt5.QtCore import Qt, QTimer, QEvent
from PyQt5.QtGui import QPalette, QColor, QKeySequence
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel,
    QPushButton, QTabWidget, QScrollArea, QSizePolicy, QGroupBox,
    QPlainTextEdit, QMessageBox, QShortcut, QFrame, QDialog, QLineEdit,
    QAbstractSpinBox, QComboBox,
)
from PyQt5.QtCore import QObject

try:
    from . import gui_main as gm
    from .PLC import sx, fpx
    from .Jog_controll import _FixedSizeStack, MonitorPanel
    from .points import set_text_provider
except ImportError:                       # run as a plain script (no package)
    import gui_main as gm
    from PLC import sx, fpx
    from Jog_controll import _FixedSizeStack, MonitorPanel
    from points import set_text_provider

# program column width at the 1280x800 design size (minus the 4px central
# margins and the 6px column gap, halved) - see _rebuild_touch_layout
_LEFT_COL_W = 630

# axis keys/labels for the shared 6-row jog grid
_CART_KEYS = ('x', 'y', 'z', 'rx', 'ry', 'rz')
_CART_LBLS = ('X', 'Y', 'Z', 'Rx', 'Ry', 'Rz')
_JOINT_LBLS = ('J1', 'J2', 'J3', 'J4', 'J5', 'J6')

# program-panel button background colors (same palette as program_ui.btn)
_BTN_BG = {'▶ Run': '#1a7a3a', '⏸ Pause': '#cc7700', '▶ Resume': '#cc7700',
           '■ Stop': '#aa2222', '💾 Save': '#5a3a8a', '📂 Load': '#2a5a8a'}


def _touch_style(bg, font_px):
    return (f"QPushButton{{background:{bg};color:white;font-weight:bold;"
            f"font-size:{font_px}px;border-radius:{sx(6)}px;}}"
            f"QPushButton:disabled{{background:#999;color:#ddd;}}")


def _find_btn(parent, text):
    for b in parent.findChildren(QPushButton):
        if b.text() == text:
            return b
    raise LookupError(f"button '{text}' not found")


class TouchKeyboardDialog(QDialog):
    """On-screen QWERTY keyboard for naming programs/points on the touch
    panel (no physical keyboard). English letters + digits + - _ are all a
    file/point name needs. Installed as the points.ask_text provider, so
    every name prompt in the app opens THIS instead of QInputDialog."""

    _ROWS = ("1234567890", "qwertyuiop", "asdfghjkl", "zxcvbnm")

    def __init__(self, title, label, text="", parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        v = QVBoxLayout(self)
        v.setSpacing(sx(6))
        lb = QLabel(label)
        lb.setStyleSheet(f"font-size:{fpx(15)}px;font-weight:bold;")
        v.addWidget(lb)
        self.edit = QLineEdit(text)
        self.edit.setMinimumHeight(sx(46))
        self.edit.setStyleSheet(f"font-size:{fpx(18)}px;")
        v.addWidget(self.edit)

        key_css = (f"QPushButton{{font-size:{fpx(20)}px;font-weight:bold;"
                   f"background:#f2f2f2;border:1px solid #b0b0b0;"
                   f"border-radius:{sx(6)}px;}}"
                   f"QPushButton:pressed{{background:#c8dcf0;}}"
                   f"QPushButton:checked{{background:#cc8800;color:white;}}")

        def key(txt, w=60, h=58, cb=None, autorepeat=False, checkable=False):
            b = QPushButton(txt)
            b.setFixedSize(sx(w), sx(h))
            b.setStyleSheet(key_css)
            b.setCheckable(checkable)
            b.setFocusPolicy(Qt.NoFocus)     # keep focus in the line edit
            if autorepeat:
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(400)
                b.setAutoRepeatInterval(80)
            if cb is not None:
                b.clicked.connect(cb)
            return b

        self._letters = []
        for r, row in enumerate(self._ROWS):
            h = QHBoxLayout()
            h.setSpacing(sx(4))
            h.addStretch()
            if r == 3:                        # bottom letter row: shift left
                self._shift = key("⇧", 90, checkable=True)
                self._shift.toggled.connect(self._relabel)
                h.addWidget(self._shift)
            for ch in row:
                b = key(ch, cb=lambda _c=False, c=ch: self._type(c))
                if ch.isalpha():
                    self._letters.append(b)
                h.addWidget(b)
            if r == 3:
                h.addWidget(key("⌫", 90, cb=self._backspace, autorepeat=True))
            h.addStretch()
            v.addLayout(h)

        h = QHBoxLayout()
        h.setSpacing(sx(4))
        h.addStretch()
        h.addWidget(key("-", 74, cb=lambda: self._type('-')))
        h.addWidget(key("_", 74, cb=lambda: self._type('_')))
        h.addWidget(key("space", 240, cb=lambda: self._type(' ')))
        h.addWidget(key("Clear", 110, cb=self.edit.clear))
        h.addStretch()
        v.addLayout(h)

        h = QHBoxLayout()
        cancel = key("Cancel", 170, 62, cb=self.reject)
        ok = key("OK", 170, 62, cb=self.accept)
        ok.setStyleSheet(_touch_style('#1a7a3a', fpx(19)))
        h.addStretch()
        h.addWidget(cancel)
        h.addWidget(ok)
        v.addLayout(h)

    def _type(self, ch):
        if self._shift.isChecked() and ch.isalpha():
            ch = ch.upper()
            self._shift.setChecked(False)     # one-shot shift, pendant style
        self.edit.insert(ch)

    def _backspace(self):
        self.edit.backspace()

    def _relabel(self, on):
        for b in self._letters:
            b.setText(b.text().upper() if on else b.text().lower())

    @staticmethod
    def ask(parent, title, label, text=""):
        """Drop-in for QInputDialog.getText -> (text, ok)."""
        d = TouchKeyboardDialog(title, label, text, parent)
        ok = d.exec_() == QDialog.Accepted    # run FIRST, then read the text
        return d.edit.text().strip(), ok


class TouchNumpadDialog(QDialog):
    """Numeric keypad twin of TouchKeyboardDialog for spin-box fields (Speed,
    offsets, ...): digits, sign, decimal point, hold-to-repeat backspace.
    Values are clamped to the spin box's own min/max by setValue."""

    def __init__(self, title, hint, text="0", allow_dot=True, allow_neg=True,
                 parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        pad_w = sx(64) * 3 + sx(4) * 2      # width of one keypad row -
        v = QVBoxLayout(self)               # everything else matches it
        v.setSpacing(sx(6))
        lb = QLabel(hint)
        lb.setStyleSheet(f"font-size:{fpx(14)}px;")
        lb.setWordWrap(True)
        lb.setFixedWidth(pad_w)
        lb.setAlignment(Qt.AlignHCenter)
        v.addWidget(lb, 0, Qt.AlignHCenter)
        self.edit = QLineEdit(text)
        self.edit.setMinimumHeight(sx(46))
        self.edit.setFixedWidth(pad_w)      # no wider than the keys below
        self.edit.setAlignment(Qt.AlignCenter)
        self.edit.setStyleSheet(f"font-size:{fpx(20)}px;")
        v.addWidget(self.edit, 0, Qt.AlignHCenter)

        key_css = (f"QPushButton{{font-size:{fpx(19)}px;"
                   f"background:#f2f2f2;border:1px solid #b0b0b0;"
                   f"border-radius:{sx(6)}px;}}"
                   f"QPushButton:pressed{{background:#c8dcf0;}}"
                   f"QPushButton:disabled{{color:#bbb;}}")

        def key(txt, cb, w=64, h=52, autorepeat=False):
            b = QPushButton(txt)
            b.setFixedSize(sx(w), sx(h))
            b.setStyleSheet(key_css)
            b.setFocusPolicy(Qt.NoFocus)
            if autorepeat:
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(400)
                b.setAutoRepeatInterval(80)
            b.clicked.connect(cb)
            return b

        for row in ("789", "456", "123"):
            h = QHBoxLayout()
            h.setSpacing(sx(4))
            h.addStretch()
            for ch in row:
                h.addWidget(key(ch, lambda _c=False, c=ch: self.edit.insert(c)))
            h.addStretch()
            v.addLayout(h)
        h = QHBoxLayout()
        h.setSpacing(sx(4))
        h.addStretch()
        neg = key("±", self._negate)
        neg.setEnabled(allow_neg)
        h.addWidget(neg)
        h.addWidget(key("0", lambda: self.edit.insert('0')))
        dot = key(".", lambda: '.' not in self.edit.text()
                  and self.edit.insert('.'))
        dot.setEnabled(allow_dot)
        h.addWidget(dot)
        h.addStretch()
        v.addLayout(h)
        h = QHBoxLayout()
        h.setSpacing(sx(4))
        h.addStretch()
        h.addWidget(key("⌫", self.edit.backspace, w=98, autorepeat=True))
        h.addWidget(key("Clear", self.edit.clear, w=98))
        h.addStretch()
        v.addLayout(h)
        h = QHBoxLayout()
        h.setSpacing(sx(4))
        ok = key("OK", self.accept, w=98)
        ok.setStyleSheet(_touch_style('#1a7a3a', fpx(17)))
        h.addStretch()
        h.addWidget(key("Cancel", self.reject, w=98))
        h.addWidget(ok)
        h.addStretch()
        v.addLayout(h)
        self.setFixedWidth(pad_w + sx(28))  # kill the leftover side gaps

    def _negate(self):
        t = self.edit.text()
        self.edit.setText(t[1:] if t.startswith('-') else '-' + t)

    @staticmethod
    def ask_spin(spin):
        """Open for a Q(Double)SpinBox and write the value back (setValue
        clamps to the box's min/max). Returns True if applied."""
        dec = spin.decimals() if hasattr(spin, 'decimals') else 0
        d = TouchNumpadDialog(
            "Enter value",
            f"Range {spin.minimum():g} … {spin.maximum():g} {spin.suffix()}",
            text=f"{spin.value():g}",
            allow_dot=dec > 0, allow_neg=spin.minimum() < 0,
            parent=spin.window())
        if d.exec_() != QDialog.Accepted:
            return False
        try:
            val = float(d.edit.text())
        except ValueError:
            return False
        spin.setValue(val if dec > 0 else int(round(val)))
        return True


class _TouchTextFilter(QObject):
    """App-wide: TAPPING any editable QLineEdit opens the on-screen keyboard
    (the panel has no physical keys), covering every text field everywhere -
    step editor Name/Label, IP address, ... - without touching their code.
    Excluded: spin boxes and combo boxes (their internal line edits already
    have steppers/dropdowns) and the keyboard dialog's own entry field."""

    def eventFilter(self, obj, ev):
        if (ev.type() != QEvent.MouseButtonRelease
                or not isinstance(obj, QLineEdit)
                or not obj.isEnabled() or obj.isReadOnly()
                or isinstance(obj.window(), (TouchKeyboardDialog,
                                             TouchNumpadDialog))):
            return False
        par = obj.parent()
        if isinstance(par, QComboBox):
            return False                   # pickers select from the dropdown
        if isinstance(par, QAbstractSpinBox):
            TouchNumpadDialog.ask_spin(par)   # numeric field -> num pad
            return True
        title = obj.window().windowTitle() or "Enter text"
        text, ok = TouchKeyboardDialog.ask(obj.window(), title,
                                           "Text:", obj.text())
        if ok:
            obj.setText(text)
        return True                        # swallow the click


class MainWindowV1(gm.MainWindow):
    """Touch re-layout over the stock MainWindow (see module docstring)."""

    def __init__(self, node):
        # monitor text = same size as the big jog-axis labels (fpx(19));
        # must be set BEFORE super() builds the MonitorPanel
        MonitorPanel.VALUE_PX = 19
        super().__init__(node)
        self.setWindowTitle("Robot SNC")
        self._touch_held = None          # (row, sign, mode) while a ± is down
        self._rebuild_touch_layout()
        # fullscreen escape hatch: with no title bar there is no ✕, so
        # F11 = fullscreen <-> maximized, Ctrl+Q = confirm-then-quit
        QShortcut(QKeySequence("F11"), self, self._toggle_fullscreen)
        QShortcut(QKeySequence("Ctrl+Q"), self, self._confirm_quit)
        # every name prompt (save program / teach / rename point) uses the
        # on-screen keyboard - the panel has no physical keyboard
        set_text_provider(TouchKeyboardDialog.ask)
        # ...and tapping ANY text field (step editor Name/Label, IP, ...)
        # pops the same keyboard, via an app-level event filter
        self._touch_text_filter = _TouchTextFilter(self)
        QApplication.instance().installEventFilter(self._touch_text_filter)
        # auto-connect the PLC on startup (same as pressing Connect, with the
        # saved IP/port) - a beat after the UI is up so the window paints
        # first; failure just logs to Messages and Connect stays available
        QTimer.singleShot(800, self._auto_connect)

    def _auto_connect(self):
        if self.plc is None or not self.plc.connected:
            self._on_connect()

    def _toggle_fullscreen(self):
        if self.isFullScreen():
            self.showMaximized()          # title bar (−/◻/✕) comes back
        else:
            self.showFullScreen()

    def changeEvent(self, ev):
        """The window only exists in TWO sizes: fullscreen, or maximized
        (title bar with ✕ available). Restoring to a small floating window
        (double-click on the title bar / ◻ restore button) snaps straight
        back to maximized. Minimize is still allowed."""
        super().changeEvent(ev)
        if ev.type() == QEvent.WindowStateChange:
            st = self.windowState()
            if not (st & (Qt.WindowMaximized | Qt.WindowFullScreen
                          | Qt.WindowMinimized)):
                QTimer.singleShot(0, self.showMaximized)

    def _confirm_quit(self):
        if getattr(self, '_prog_running', False):
            QMessageBox.warning(self, "Exit",
                                "A program is running - press ■ Stop first")
            return
        if QMessageBox.question(self, "Exit", "Exit the program?") == QMessageBox.Yes:
            self.close()

    # ---- layout surgery -----------------------------------------------------
    def _rebuild_touch_layout(self):
        # Keep the old central alive but hidden: every handler/controller
        # still points at widgets inside it (cart_jog pose spins, jog_mode
        # stack, ...) - deleting it would leave dangling references.
        old = self.takeCentralWidget()
        old.hide()
        self._legacy_central = old

        # ── left column: program (Run/Pause/Stop stay in its grid) ────
        lw = QWidget()
        # capped at its 1280x800 design width (half the layout): on a bigger
        # screen every extra pixel goes to the tabs on the right instead of
        # stretching the step table, and below that width both columns still
        # share 50/50 as before
        lw.setMaximumWidth(sx(_LEFT_COL_W))
        left = QVBoxLayout(lw)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(sx(4))
        self.program.setTitle("")                  # drop the "Program (teach & run)" title
        # the program's own '#' column already numbers the rows - drop Qt's
        # duplicate row-number strip on the far left
        self.program._tbl.verticalHeader().hide()
        left.addWidget(self.program, 1)

        # Run/Pause/Stop keep their pendant-style spots in the program
        # grid's left column - just grow to touch size in place
        touched = set()
        for b in (self.program._run_btn, self.program._pause_btn,
                  _find_btn(self.program, "■ Stop")):
            self._make_touch(b, h=48, font_px=fpx(16))
            touched.add(b)

        # Save/Load stay in the program header but grow to touch size
        for name in ("💾 Save", "📂 Load"):
            b = _find_btn(self.program, name)
            self._make_touch(b, h=48, font_px=fpx(15))
            touched.add(b)

        # every remaining program button (MOVEJ/MOVEL/DELAY/HOME, To/Edit/
        # Dup/Del/arrows, Loop, insert +) grows 20% for finger targets
        for b in self.program.findChildren(QPushButton):
            if b in touched:
                continue
            mh = b.maximumHeight()
            if mh < 16777215:                      # had a fixed height
                b.setFixedHeight(round(mh * 1.2))
            mw = b.maximumWidth()
            if mw < 16777215:                      # had a fixed width
                b.setFixedWidth(round(mw * 1.2))
            b.setStyleSheet(b.styleSheet().replace(
                f"font-size:{fpx(11)}px", f"font-size:{fpx(13)}px"))

        # the 1.2x grow above only reaches QPushButtons - the two non-button
        # widgets sitting on those rows must follow their neighbour's FINAL
        # height or their borders land a step off
        self.program._ins.setFixedHeight(
            _find_btn(self.program, "＋").maximumHeight())
        self.program._speed.setFixedHeight(
            _find_btn(self.program, "▷ To").maximumHeight())

        # ── right column: PLC connect card + [PLC|Points|Jog] tabs ────
        rw = QWidget()
        right = QVBoxLayout(rw)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(sx(4))
        # right column is tabs only - the MANUAL/AUTO + Stop/Reset/Log bar
        # lives at the top of the Jog tab (see _build_jog_tab)
        self.touch_tabs = QTabWidget()
        self.touch_tabs.setStyleSheet(
            f"QTabBar::tab{{height:{sx(36)}px;min-width:{sx(105)}px;"
            f"font-size:{fpx(15)}px;font-weight:bold;"
            f"background:#ffffff;border:1px solid #b0b0b0;"
            f"border-bottom:none;color:#000000;}}"
            f"QTabBar::tab:selected{{background:#1a7a3a;color:#ffffff;"
            f"border:1px solid #b0b0b0;}}"
            f"QTabWidget::pane{{border:1px solid #b0b0b0;}}")
        self.touch_tabs.addTab(self._build_plc_tab(), "PLC")
        self.touch_tabs.addTab(self.points_panel, "Points")
        self.touch_tabs.addTab(self.vars_panel, "Vars")
        jog_tab = self._build_jog_tab()
        self.touch_tabs.addTab(jog_tab, "Jog")
        self.touch_tabs.setCurrentWidget(jog_tab)   # by widget: adding a tab
                                                    # must not change the
                                                    # default page (v3.3)
        # leaving the Jog tab with a ± still held would latch the jog on
        self.touch_tabs.currentChanged.connect(lambda _i: self._force_release())
        right.addWidget(self.touch_tabs, 1)

        central = QWidget()
        h = QHBoxLayout(central)
        h.setContentsMargins(sx(4), sx(4), sx(4), sx(4))
        h.setSpacing(sx(6))
        h.addWidget(lw, 1)
        h.addWidget(rw, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(central)
        self.setCentralWidget(scroll)

        # no permanent "move_group: ..." LED in the touch layout - the
        # overridden _on_mg_ready logs connect/lost edges to Messages instead
        self.status.removeWidget(self._mg_led)
        self._mg_led.hide()
        # and the status bar itself goes too: every showMessage() is already
        # mirrored into the Messages box (messageChanged still fires on a
        # hidden bar), so reclaim its row for the content
        self.status.hide()

    def _make_touch(self, b, h, font_px):
        """Blow a program-panel button up to touch size, keeping its color."""
        b.setMinimumSize(sx(90), sx(h))
        b.setMaximumSize(16777215, 16777215)       # undo btn()'s setFixed*
        b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        b.setStyleSheet(_touch_style(_BTN_BG.get(b.text(), '#555'), font_px))

    # ---- PLC tab -------------------------------------------------------------
    def _build_plc_tab(self):
        """Connect line + CT max spd + servo status stacked above the
        register table (Mode/Stop/Reset/Log stay on the always-visible top
        bar). Same widget objects, so all existing logic drives them."""
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(sx(4), sx(4), sx(4), sx(4))
        v.setSpacing(sx(3))
        r1 = QHBoxLayout()
        for w in (self.conn_led, self.ip_edit, QLabel(":"), self.port_spin,
                  QLabel("ID"), self.unit_spin, self.connect_btn):
            r1.addWidget(w)
        self.connect_btn.setMinimumHeight(sx(38))
        r1.addStretch()
        v.addLayout(r1)
        r2 = QHBoxLayout()
        r2.addWidget(QLabel("CT max spd:"))
        for w in (self.ctmax_spin, self.ctmax_btn, self.ctmax_lbl):
            r2.addWidget(w)
        r2.addStretch()
        v.addLayout(r2)
        r3 = QHBoxLayout()
        for w in (self.servo_lbl, self.alarm_lbl, self.src_lbl):
            r3.addWidget(w)
        r3.addStretch()
        v.addLayout(r3)
        v.addWidget(self.reg_table, 1)
        # coming out of the old QTabWidget the table carries an explicit-
        # hidden state (stacked-widget page management) - clear it, or the
        # tab shows three floating rows and no table
        self.reg_table.show()
        return page

    # ---- Jog tab -------------------------------------------------------------
    def _build_jog_tab(self):
        """Two columns: LEFT = mode + speed/step + Monitor + I/O (fixed, never
        moves between Joint/Cartesian), RIGHT = the shared 6-row −/+ grid at
        full tab height, so the buttons stretch big (Bend swaps the grid for
        the BendPanel)."""
        page = QWidget()
        body = QHBoxLayout(page)
        # equal breathing room top and bottom (the bar and the jog frame
        # start level, just not glued to the tab edge anymore)
        body.setContentsMargins(sx(4), sx(4), sx(4), sx(4))
        body.setSpacing(sx(6))

        # ── left column: mode dropdown + params + monitor + I/O ────────
        mon_col = QWidget()
        mv = QVBoxLayout(mon_col)
        mv.setContentsMargins(0, 0, 0, 0)
        mv.setSpacing(sx(4))

        # MANUAL/AUTO toggle + Stop/Reset/Log (added to the column BOTTOM below).
        # auto_btn carries a setFixedWidth from gui_main - clear it, or its
        # width jacks up the whole column's minimum and crushes the program
        # column beside the tabs. All four share the row width instead.
        mb = QHBoxLayout()
        mb.setSpacing(sx(6))
        # white pill look (rounded corners) for Stop/Reset/Log; the mode
        # button keeps its green/orange state color via _style_auto_btn
        # below but shares the same rounded shape
        pill = (f"QPushButton{{background:#ffffff;border:1px solid #b0b0b0;"
                f"border-radius:{sx(10)}px;font-size:{fpx(13)}px;"
                f"font-weight:bold;padding:0 {sx(2)}px;}}"
                f"QPushButton:pressed{{background:#dbe9f7;}}"
                f"QPushButton:disabled{{color:#aaaaaa;background:#fbfbfb;}}")
        for b in (self.auto_btn, self.stop_btn, self.reset_btn, self.log_btn):
            b.setMinimumHeight(sx(40))
            b.setMinimumWidth(sx(56))
            b.setMaximumWidth(16777215)
            b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            if b is not self.auto_btn:
                b.setStyleSheet(pill)
            # mode button gets a double share - "MANUAL (jog)"/"AUTO
            # (execute)" is much longer than Stop/Reset/Log
            mb.addWidget(b, 2 if b is self.auto_btn else 1)
        self._style_auto_btn(self.auto_btn.isChecked())

        self.touch_mode = self.jog_mode.mode_combo.__class__()  # plain QComboBox
        self.touch_mode.addItems(["Joint (J1-J6)", "Cartesian (Tool Tip)",
                                  "Bend (Pivot-Y)"])
        self.touch_mode.setMinimumHeight(sx(40))
        self.touch_mode.setStyleSheet(
            f"QComboBox{{font-size:{fpx(15)}px;background:#ffffff;color:#000000;"
            f"border:1px solid #b0b0b0;border-radius:{sx(4)}px;"
            f"padding-left:{sx(8)}px;}}"
            f"QComboBox QAbstractItemView{{background:#ffffff;color:#000000;"
            f"selection-background-color:#dbe9f7;selection-color:#000000;}}")

        # speed/step block: same spot in every mode (fixed-size stack), only
        # the relevant controls show. The widgets are the ORIGINALS
        # re-parented from the hidden panels, so existing logic reads them
        # unchanged. Cart controls wrap to two rows to fit the column.
        self.touch_params = _FixedSizeStack()
        jw = QWidget()
        jv = QVBoxLayout(jw)
        jv.setContentsMargins(0, 0, 0, 0)
        jl = QHBoxLayout()
        jl.addWidget(QLabel("Speed:"))
        jl.addWidget(self.jog_mode.speed_spin)     # Joint jog D112 Speed%
        jl.addStretch()
        jv.addLayout(jl)
        jv.addStretch()        # pin to the TOP of the stack's reserved area
        self.touch_params.addWidget(jw)
        cw = QWidget()
        cg = QGridLayout(cw)
        cg.setContentsMargins(0, 0, 0, 0)
        cg.setVerticalSpacing(sx(3))
        cg.addWidget(QLabel("Speed:"), 0, 0)
        cg.addWidget(self.cart_jog.speed_mms, 0, 1)      # TCP mm/s
        cg.addWidget(self.cart_jog.rot_speed_lbl, 0, 2, 1, 2)
        cg.addWidget(QLabel("Step:"), 1, 0)
        cg.addWidget(self.cart_jog.step_combo, 1, 1)
        cg.addWidget(self.cart_jog.rot_combo, 1, 2)
        cg.addWidget(self.cart_jog.frame_combo, 1, 3)
        cg.setColumnStretch(4, 1)
        cg.setRowStretch(2, 1)  # pin both rows to the TOP of the reserved area
        self.touch_params.addWidget(cw)
        self.touch_params.addWidget(QWidget())     # Bend: panel has its own
        for w in (self.jog_mode.speed_spin, self.cart_jog.speed_mms,
                  self.cart_jog.step_combo, self.cart_jog.rot_combo,
                  self.cart_jog.frame_combo):
            w.setMinimumHeight(sx(36))
            w.setStyleSheet(f"font-size:{fpx(14)}px;")

        # +20% line spacing inside the monitor readout (rows ~24px tall, so
        # widening the grid's vertical gaps 2->7px adds about a fifth)
        self.monitor.layout().setVerticalSpacing(sx(7))
        # touch spec: no card frames on Monitor / Digital I/O, and the
        # monitor readout in regular (non-bold) weight. Borderless group
        # boxes stop reserving space for their title, so give it back with
        # margin-top or the title overprints the first content row.
        # frameless cards; their titles move OUT into standalone full-width
        # soft-green strip labels (band behind the TITLE only, not the card)
        self.monitor.setStyleSheet("QGroupBox{border:none;margin-top:0;}")
        self.io_panel.setStyleSheet("QGroupBox{border:none;margin-top:0;}")

        def _strip(text):
            l = QLabel(text)
            l.setStyleSheet(
                f"background:#e3f3e3;border-radius:{sx(4)}px;"
                f"padding:{sx(4)}px {sx(6)}px;font-size:{fpx(14)}px;")
            return l

        mon_strip = _strip(self.monitor.title())
        io_strip = _strip(self.io_panel.title())
        self.monitor.setTitle("")
        self.io_panel.setTitle("")
        # no separator line between the pose rows and J1-J6 either
        # (type check: QLabel also inherits QFrame - only hide the real one)
        for fr in self.monitor.findChildren(QFrame):
            if type(fr) is QFrame:
                fr.hide()
        for lbl in self.monitor.findChildren(QLabel):
            t = lbl.text()
            if '<b>' in t:                 # headers are <b>...</b> rich text
                lbl.setText(t.replace('<b>', '').replace('</b>', ''))
            lbl.setStyleSheet(lbl.styleSheet().replace('font-weight:bold;', ''))
        # zone styles are re-applied on every limit-zone change - strip the
        # bold there too or the joints re-bolden near a limit. Zone 0
        # (inside limits) turns the same blue as the pose numbers; the
        # near/on-limit warning colors (orange/red) stay.
        js = {k: v.replace('font-weight:bold;', '')
              for k, v in self.monitor._JOINT_STYLE.items()}
        js[0] += 'color:#0a58a8;'
        self.monitor._JOINT_STYLE = js
        for lbl in self.monitor.joint_lbls:
            lbl.setStyleSheet(js[0])       # blue immediately, not on 1st tick
        mv.addWidget(mon_strip)
        mv.addWidget(self.monitor)
        mv.addWidget(io_strip)
        mv.addWidget(self.io_panel)

        # message log fills whatever is left under Digital I/O: every status-
        # bar message (jog/program/bend errors all route through it) plus PLC
        # alarm-code changes, timestamped, newest at the bottom
        mv.addWidget(_strip("Messages (error / alarm)"))   # same green band
        self.msg_box = QPlainTextEdit()
        self.msg_box.setReadOnly(True)
        self.msg_box.setMaximumBlockCount(300)     # keep the last 300 lines
        self.msg_box.setStyleSheet(f"font-size:{fpx(12)}px;")
        mv.addWidget(self.msg_box, 1)
        self.status.messageChanged.connect(self._on_status_msg)
        # PLC alarms don't always raise a status message - watch the alarm
        # readout label and log every change away from 'none'
        self._last_alarm = self.alarm_lbl.text()
        wt = QTimer(self)
        wt.timeout.connect(self._watch_alarm)
        wt.start(500)

        # control group at the BOTTOM of the column (user-ordered):
        # Monitor / I/O / Messages on top, then buttons, mode, speed
        mv.addLayout(mb)
        mv.addWidget(self.touch_mode)
        mv.addWidget(self.touch_params)
        mon_col.setMaximumWidth(sx(430))
        body.addWidget(mon_col, 4)

        # borderless button board (plain QFrame, no style = no frame)
        grid_w = QFrame()
        grid = QGridLayout(grid_w)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setVerticalSpacing(sx(4))
        grid.setHorizontalSpacing(sx(6))
        self._axis_lbls = []
        self._jog_btns = []
        for row in range(6):
            al = QLabel(_JOINT_LBLS[row])
            al.setStyleSheet(f"font-size:{fpx(19)}px;font-weight:bold;")
            al.setFixedWidth(sx(44))
            # hug the − button (right-aligned in the label column)
            al.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            grid.addWidget(al, row, 0)
            self._axis_lbls.append(al)
            for col, (sign, txt) in enumerate(((-1, "−"), (+1, "+"))):
                b = QPushButton(txt)
                b.setAutoRepeat(False)
                b.setMinimumHeight(sx(48))
                # Expanding BOTH ways: the grid now owns the tab's full
                # height, so 6 rows stretch into genuinely big touch targets
                b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
                b.setStyleSheet(
                    f"QPushButton{{font-size:{fpx(22)}px;font-weight:bold;"
                    f"background:#ffffff;border:1px solid #9a9a9a;"
                    f"border-radius:{sx(6)}px;}}"
                    f"QPushButton:pressed{{background:#c8dcf0;}}")
                b.pressed.connect(lambda r=row, s=sign: self._tj_press(r, s))
                b.released.connect(self._tj_release)
                grid.addWidget(b, row, col + 1)
                self._jog_btns.append(b)
        self.touch_body = _FixedSizeStack()
        self.touch_body.addWidget(grid_w)
        self.touch_body.addWidget(self._build_bend_page())

        body.addWidget(self.touch_body, 6)

        self.touch_mode.currentIndexChanged.connect(self._tj_mode)
        return page

    def _build_bend_page(self):
        """Touch arrangement of the ORIGINAL BendPanel controls: one row per
        value (X/Y/Z die offset, bend angle, speed), each with big hold-to-
        repeat −/+ steppers beside the spin, sized to fill the grid column.
        The spins/readout/Bend button are the BendPanel's own objects
        re-parented, so its live P/radius math and bend_requested wiring
        keep working; the empty BendPanel shell stays hidden in the legacy
        central."""
        page = QGroupBox("Bend (Pivot-Y)")
        v = QVBoxLayout(page)
        v.setSpacing(sx(8))
        rows = [("X (mm)", self.bend_jog.off['ox']),
                ("Y (mm)", self.bend_jog.off['oy']),
                ("Z (mm)", self.bend_jog.off['oz']),
                ("Bend angle (°)", self.bend_jog.angle),
                ("Speed (°/s)", self.bend_jog.speed_dps)]
        hdr = QLabel("Offset link6 → die (tool axes)")
        hdr.setStyleSheet(f"font-size:{fpx(14)}px;font-weight:bold;")
        v.addWidget(hdr)
        for text, sp in rows:
            r = QHBoxLayout()
            r.setSpacing(sx(6))
            lbl = QLabel(text)
            lbl.setStyleSheet(f"font-size:{fpx(15)}px;font-weight:bold;")
            lbl.setMinimumWidth(sx(110))
            r.addWidget(lbl)
            sp.setMinimumHeight(sx(44))
            sp.setMaximumWidth(16777215)      # clear BendPanel's 110px cap
            sp.setStyleSheet(f"font-size:{fpx(16)}px;")
            for sign, txt, fn in ((-1, "−", sp.stepDown), (+1, "+", sp.stepUp)):
                b = QPushButton(txt)
                b.setAutoRepeat(True)         # hold = keep stepping
                b.setAutoRepeatDelay(400)
                b.setAutoRepeatInterval(80)
                b.setFixedSize(sx(64), sx(44))
                b.setStyleSheet(
                    f"QPushButton{{font-size:{fpx(20)}px;font-weight:bold;"
                    f"background:#e9e9e9;border:1px solid #9a9a9a;"
                    f"border-radius:{sx(6)}px;}}"
                    f"QPushButton:pressed{{background:#c8dcf0;}}")
                b.clicked.connect(fn)
                if sign < 0:
                    r.addWidget(b)
                    r.addWidget(sp, 1)
                else:
                    r.addWidget(b)
            v.addLayout(r)
        self.bend_jog.pivot_lbl.setStyleSheet(
            f"font-weight:bold;font-size:{fpx(14)}px;")
        v.addWidget(self.bend_jog.pivot_lbl)
        self.bend_jog.bend_btn.setMinimumHeight(sx(56))
        self.bend_jog.bend_btn.setStyleSheet(_touch_style('#8a2a6a', fpx(17)))
        v.addWidget(self.bend_jog.bend_btn)
        v.addStretch()
        return page

    # ---- shared-grid behaviour ----------------------------------------------
    def _tj_mode(self, idx):
        """Joint <-> Cartesian swaps ONLY the axis labels + where a press
        lands; Bend swaps the grid for the BendPanel. Any held button is
        force-released FIRST (same reason as jog_mode.mode_changed -> a
        hidden/re-routed button never delivers its release)."""
        self._force_release()
        self.jog_ctl.release_held()                # defensive D126 clear
        self.touch_params.setCurrentIndex(idx)
        self.touch_body.setCurrentIndex(1 if idx == 2 else 0)
        if idx < 2:
            lbls = _JOINT_LBLS if idx == 0 else _CART_LBLS
            for al, t in zip(self._axis_lbls, lbls):
                al.setText(t)

    def _tj_press(self, row, sign):
        mode = self.touch_mode.currentIndex()
        if mode == 2:
            return                                  # Bend page has no grid
        self._touch_held = (row, sign, mode)
        if mode == 0:                               # joint: D126 hold-to-jog
            self.joint_jog.jog_start.emit(row, sign)
        else:                                       # cartesian: tap/hold state
            self.cart_jog._on_btn_pressed(_CART_KEYS[row], sign)

    def _tj_release(self):
        held, self._touch_held = self._touch_held, None
        if held is None:
            return
        row, sign, mode = held
        if mode == 0:
            self.joint_jog.jog_stop.emit(row, sign)
        else:
            self.cart_jog._on_btn_released()

    def _force_release(self):
        if self._touch_held is not None:
            self._tj_release()

    def _style_auto_btn(self, auto):
        """Override: same green/orange state colors as the desktop layout,
        but in the touch bar's rounded-pill shape (the base class rewrites
        the stylesheet on every toggle, which would undo the rounding)."""
        color = '#cc8800' if auto else '#227722'
        self.auto_btn.setText("AUTO (execute)" if auto else "MANUAL (jog)")
        self.auto_btn.setStyleSheet(
            f"QPushButton{{font-weight:bold;color:white;background:{color};"
            f"border:1px solid #b0b0b0;border-radius:{sx(10)}px;"
            f"font-size:{fpx(13)}px;padding:0 {sx(2)}px;}}"
            f"QPushButton:disabled{{background:#fbfbfb;color:#aaaaaa;}}")

    # ---- message log (Jog tab, under Digital I/O) ----------------------------
    # Routine progress/housekeeping chatter that never belongs in the log -
    # the box shows CONNECTION events and ERRORS only. Everything the robot
    # does right stays quiet; everything that blocks or fails shows up.
    _DROP_PREFIX = (
        "Syncing sim to servo",          # post-jog mock-JTC resync (internal)
        "OK: ",                          # ...and its zero-length-move ack
        "CT OK:", "CT: sending",         # CT block progress
        "CT auto", "CT position mode ARMED",
        "Cart jog: released", "Cart jog: line end",   # normal jog session end
        "Logging motion", "Log stopped",
        "Go to '",                       # points-panel action announcements
        "Teach: saved", "Update: '", "Deleted '", "Rename:",
    )

    def _msg_is_noise(self, text):
        if any(text.startswith(p) for p in self._DROP_PREFIX):
            return True
        if "[world]" in text or "[tool]" in text:   # "Cart step 10 mm x+ ..."
            return True
        if text.startswith("Bend ") and not text.startswith("Bend:"):
            return True                             # "Bend +45.0° (...)" announce
        return False

    def _on_mg_ready(self, ready):
        """Override: the readiness poll fires repeatedly - log to Messages
        only when the state actually CHANGES (connected / connection lost),
        instead of the desktop layout's permanent status-bar LED."""
        if ready == getattr(self, '_mg_last', None):
            return
        self._mg_last = ready
        self.msg_box.appendPlainText(
            f"[{time.strftime('%H:%M:%S')}] "
            + ("move_group: connected ✓" if ready
               else "⚠ move_group: NOT connected"))

    def _on_status_msg(self, text):
        text = text.strip()
        if not text:
            return                        # the bar clearing itself, not news
        if self._msg_is_noise(text):
            return
        self.msg_box.appendPlainText(f"[{time.strftime('%H:%M:%S')}] {text}")

    def _watch_alarm(self):
        cur = self.alarm_lbl.text()
        if cur != self._last_alarm:
            self._last_alarm = cur
            if 'none' not in cur and '--' not in cur:
                self.msg_box.appendPlainText(
                    f"[{time.strftime('%H:%M:%S')}] ⚠ PLC {cur}")


def main():
    rclpy.init()
    node = gm.GuiNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    # this layout's design reference IS the 10.1" panel: scale 1.0 at
    # 1280x800, larger on bigger screens (ROBOT_UI_SCALE still overrides)
    gm.UI_REF_W, gm.UI_REF_H = 1280.0, 800.0
    gm._apply_ui_scale(app)
    # white background everywhere (palette roles, so buttons/inputs keep
    # their native look and the explicit colored styles stay untouched)
    pal = app.palette()
    pal.setColor(QPalette.Window, QColor('#ffffff'))
    pal.setColor(QPalette.Base, QColor('#ffffff'))
    app.setPalette(pal)
    win = MainWindowV1(node)
    gm.install_safe_excepthook(win, app)  # set A: uncaught exception -> safe stop
    gm.install_signal_quit(app)           # set A: SIGHUP/SIGTERM -> quit -> safe stop
    win.showMaximized()
    code = app.exec_()

    # set A: closeEvent (inherited) already stopped on a normal quit; repeat
    # for app.quit()/signal exits that skip the close event
    win._safe_stop(ui=False)
    if win.plc is not None and win.plc.connected:
        win.plc.disconnect()
    executor.shutdown()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
