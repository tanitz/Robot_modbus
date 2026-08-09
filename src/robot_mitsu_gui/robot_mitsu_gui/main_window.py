import json
import math

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QSplitter, QScrollArea,
    QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QPushButton, QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox,
    QCheckBox, QTabWidget, QStatusBar, QListWidget, QListWidgetItem,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView,
    QSizePolicy, QFileDialog, QMessageBox, QInputDialog,
)

from .moveit_client import JOINT_NAMES, JOINT_LIMITS, MoveItClient
from .plc_client import PlcClient
from modbus_moveit_action_driver.Modbus_Robot import dec_float32, dec_dint

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0

# how often a held jog button re-fires a jog request. MoveItClient silently
# drops re-fires that arrive while the previous goal is still executing, so
# this just sets the fastest possible repeat rate, not the actual motion rate.
JOG_REPEAT_MS = 150

# SRDF group_states (robot_mitsu_szgh_2.srdf) - quick-add presets for the
# program panel so a step doesn't always have to be taught by hand.
PRESET_POSES = {
    "Zero pose": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "Home pose": [0.0, 0.0, 1.57, 0.0, 1.57, 0.0],
}

# short display names, matching the reference GUI's J1..J6 labels
JN = ["J1", "J2", "J3", "J4", "J5", "J6"]

_NUDGE_SS = ("QPushButton{font-size:18px;font-weight:bold;border-radius:5px;"
             "background:#e8e8e8;border:1px solid #aaa;}"
             "QPushButton:hover{background:#d0d8f0;}"
             "QPushButton:pressed{background:#b8c4e8;}"
             "QPushButton:disabled{background:#f0f0f0;color:#bbb;}")


class HoldButton(QPushButton):
    """Push button that calls `on_fire()` once on press, then again every
    JOG_REPEAT_MS while held (start/stop pattern used for both joint and
    cartesian jog - see JOG_REPEAT_MS docstring above for why the interval
    doesn't equal the real jog rate)."""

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


# ═══════════════════════════════════════════════════════════════
# PLC register-map monitor  (read-only; mirrors the reference GUI table)
# ═══════════════════════════════════════════════════════════════
class PlcRegisterTable(QWidget):
    # (block, index, name, dir, type, unit)   block: 'T'=target 'S'=status 'B'=D124 bit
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
        hh.setSectionResizeMode(0, QHeaderView.Stretch)
        for c in range(1, 7):
            hh.setSectionResizeMode(c, QHeaderView.ResizeToContents)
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
        v.addWidget(self._tbl)

    def update_snapshot(self, snap: dict):
        connected = snap.get('connected', False)
        if not connected:
            for r in range(len(self._ROWS)):
                self._tbl.item(r, 5).setText("—")
                self._tbl.item(r, 6).setText("—")
            return
        tb, sb = snap['target_base'], snap['status_base']
        cmd_addr, wo = snap['cmd_bits_addr'], snap['word_order']
        tregs, sregs, d124 = snap['tregs'], snap['sregs'], snap['d124']
        dirs = snap.get('dir', [1] * 6)
        offs = snap.get('offset', [0.0] * 6)
        swap = snap.get('swap_j3_j5', False)

        # Each J1-J6 row is fully about its LOGICAL joint: Raw shows that
        # joint's own wire value (fetched from wherever it physically lives,
        # following the J3/J5 slot swap) and Value shows the corrected
        # model-side angle, model = (raw - offset)/dir, annotated ×1 / ×-1.
        # The Address column shows the register the value actually came
        # from, with ⇄ marking the crossed J3/J5 pair - so raw values no
        # longer appear swapped between the J3 and J5 rows.
        def logical6(regs):
            v = [dec_float32(regs[i * 2:i * 2 + 2], wo) for i in range(6)]
            if swap:
                v[2], v[4] = v[4], v[2]
            return [(v[i] - offs[i]) / dirs[i] for i in range(6)]

        t6 = logical6(tregs) if tregs is not None else None
        s6 = logical6(sregs) if sregs is not None else None

        def phys_idx(i):
            # register slot where this logical joint's data physically lives
            if swap and i in (2, 4):
                return 6 - i        # 2 <-> 4
            return i

        for r, (blk, idx, name, d, typ, unit) in enumerate(self._ROWS):
            joint_row = typ == 'FLOAT32' and idx < 6
            src = phys_idx(idx) if joint_row else idx
            crossed = " ⇄" if joint_row and src != idx else ""
            if blk == 'T':
                a = tb + src * 2
                self._tbl.item(r, 2).setText(f"D{a}-{a+1}{crossed}")
            elif blk == 'S':
                a = sb + src * 2
                self._tbl.item(r, 2).setText(f"D{a}-{a+1}{crossed}")
            else:
                self._tbl.item(r, 2).setText(f"D{cmd_addr}.{idx}")

            raw, val = "—", "—"
            if blk == 'T' and tregs is not None:
                pair = tregs[src * 2:src * 2 + 2]
                if typ == 'FLOAT32':
                    x = dec_float32(pair, wo); raw = f"{x:.4f}"
                    val = f"{t6[idx]:+.3f}°  (×{dirs[idx]})"
                else:
                    x = dec_dint(pair, wo); raw = str(x); val = str(x)
            elif blk == 'S' and sregs is not None:
                pair = sregs[src * 2:src * 2 + 2]
                if typ == 'FLOAT32':
                    x = dec_float32(pair, wo); raw = f"{x:.4f}"
                    val = f"{s6[idx]:+.3f}°  (×{dirs[idx]})"
                else:
                    x = dec_dint(pair, wo); raw = str(x)
                    val = bin(x & 0xFF) if name == "Status word" else str(x)
            elif blk == 'B' and d124 is not None:
                bit = (d124 >> idx) & 1
                raw = str(bit); val = "ON" if bit else "OFF"
            self._tbl.item(r, 5).setText(raw)
            self._tbl.item(r, 6).setText(val)


# ═══════════════════════════════════════════════════════════════
# Main window
# ═══════════════════════════════════════════════════════════════
class MainWindow(QMainWindow):
    def __init__(self, client: MoveItClient, plc: PlcClient):
        super().__init__()
        self.client = client
        self.plc = plc
        self.setWindowTitle("robot_mitsu_szgh_2  —  Controller  [MoveIt]")
        self.resize(1180, 640)

        self.client.bridge.joint_state_updated.connect(self._on_joint_state)
        self.client.bridge.tip_pose_updated.connect(self._on_tip_pose)
        self.client.bridge.jog_done.connect(self._on_jog_done)
        self.client.bridge.busy_changed.connect(self._on_busy_changed)
        self.client.bridge.move_group_ready.connect(self._on_mg_ready)
        self.plc.bridge.connection_changed.connect(self._on_plc_connection)
        self.plc.bridge.plc_status.connect(self._on_plc_status)
        self.plc.bridge.follow_changed.connect(self._on_follow_changed)
        self.plc.bridge.register_map.connect(self._on_register_map)

        self._program_running = False
        self._program_index = 0

        # toolbar: swap the two halves of a splitter (mirrors reference)
        tb = self.addToolBar("Layout")
        tb.setMovable(False)
        tb.addAction("⇄ Swap  Tabs ↔ Program").triggered.connect(
            lambda: self._swap_split(self._main_split))

        main = QSplitter(Qt.Horizontal)
        self._main_split = main
        self.setCentralWidget(main)

        tabs = QTabWidget()
        tabs.addTab(self._build_jog_tab(), "Joint / XYZ")
        tabs.addTab(self._build_plc_tab(), "PLC & Status")
        main.addWidget(tabs)
        main.addWidget(self._build_program_panel())
        main.setStretchFactor(0, 3)
        main.setStretchFactor(1, 2)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self._mg_led = QLabel("move_group: unknown")
        self.status.addPermanentWidget(self._mg_led)

    # ---- Tab 1: Joint + XYZ jog with a status readout beside it ----------
    def _build_jog_tab(self):
        ctrl = QWidget()
        outer = QHBoxLayout(ctrl)
        outer.setSpacing(6)
        outer.setContentsMargins(6, 6, 6, 6)

        # left = live status readout
        rw = QWidget()
        rv = QVBoxLayout(rw)
        rv.setContentsMargins(0, 0, 0, 0)
        rv.setSpacing(4)
        rv.addWidget(self._build_status_widget())
        rv.addStretch()
        rw.setMinimumWidth(220)
        outer.addWidget(rw, 1)

        # right = jog controls
        lw = QWidget()
        cv = QVBoxLayout(lw)
        cv.setSpacing(4)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.addWidget(self._build_joint_group())
        cv.addWidget(self._build_cartesian_group())
        cv.addWidget(self._build_step_row())

        home_row = QWidget()
        hl = QHBoxLayout(home_row)
        hl.setContentsMargins(0, 0, 0, 0)
        for label, joints in PRESET_POSES.items():
            b = QPushButton(label)
            b.setFixedHeight(30)
            b.clicked.connect(lambda _, j=joints: self.client.move_to_joints(
                j, velocity_scale=self.speed_pct.value() / 100.0))
            hl.addWidget(b)
        cv.addWidget(home_row)
        cv.addStretch()
        lw.setMaximumWidth(500)
        outer.addWidget(lw, 0)

        scroll = QScrollArea()
        scroll.setWidget(ctrl)
        scroll.setWidgetResizable(True)
        return scroll

    def _build_joint_group(self):
        box = QGroupBox("Joint Control  (J1 – J6)")
        grid = QGridLayout(box)
        grid.setSpacing(6)
        bold = QFont()
        bold.setBold(True)
        for col, hdr in enumerate(["Joint", "Value (°)", "−  +"]):
            lbl = QLabel(hdr)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFont(bold)
            grid.addWidget(lbl, 0, col)

        self.joint_spins = []
        for i, (name, (lo, hi)) in enumerate(zip(JN, JOINT_LIMITS), 1):
            n = QLabel(name)
            n.setAlignment(Qt.AlignCenter)
            n.setFont(bold)
            grid.addWidget(n, i, 0)

            sp = QDoubleSpinBox()
            sp.setRange(math.degrees(lo), math.degrees(hi))
            sp.setDecimals(2)
            sp.setSuffix("°")
            sp.setAlignment(Qt.AlignCenter)
            sp.setReadOnly(True)
            sp.setButtonSymbols(QDoubleSpinBox.NoButtons)
            sp.setFocusPolicy(Qt.NoFocus)
            sp.setFixedHeight(38)
            sp.setStyleSheet("font-size:16px;font-weight:bold;padding:2px 4px;")
            grid.addWidget(sp, i, 1)
            self.joint_spins.append(sp)

            grid.addWidget(self._pm_buttons(
                lambda idx=i - 1: self._jog_joint(idx, -1),
                lambda idx=i - 1: self._jog_joint(idx, +1)), i, 2, Qt.AlignCenter)
        return box

    def _build_cartesian_group(self):
        box = QGroupBox("Linear Control  (End-Effector  XYZ / RxRyRz)")
        grid = QGridLayout(box)
        grid.setSpacing(6)
        bold = QFont()
        bold.setBold(True)
        for col, hdr in enumerate(["Axis", "Value", "Unit", "−  +"]):
            lbl = QLabel(hdr)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFont(bold)
            grid.addWidget(lbl, 0, col)

        axes = [("X", "m", 'x'), ("Y", "m", 'y'), ("Z", "m", 'z'),
                ("Rx", "°", 'rx'), ("Ry", "°", 'ry'), ("Rz", "°", 'rz')]
        self.cart_spins = {}
        row = 1
        for name, unit, key in axes:
            if key == 'rx':
                sep = QLabel()
                sep.setFixedHeight(1)
                sep.setStyleSheet("background:#bbb;")
                grid.addWidget(sep, row, 0, 1, 4)
                row += 1
            n = QLabel(name)
            n.setAlignment(Qt.AlignCenter)
            n.setFont(bold)
            grid.addWidget(n, row, 0)

            sp = QDoubleSpinBox()
            if unit == "m":
                sp.setRange(-5.0, 5.0)
                sp.setDecimals(4)
            else:
                sp.setRange(-180.0, 180.0)
                sp.setDecimals(2)
            sp.setAlignment(Qt.AlignCenter)
            sp.setReadOnly(True)
            sp.setButtonSymbols(QDoubleSpinBox.NoButtons)
            sp.setFocusPolicy(Qt.NoFocus)
            sp.setFixedHeight(34)
            sp.setStyleSheet("font-size:13px;font-weight:bold;padding:2px 4px;")
            grid.addWidget(sp, row, 1)
            self.cart_spins[key] = sp

            grid.addWidget(QLabel(unit), row, 2, Qt.AlignCenter)
            grid.addWidget(self._pm_buttons(
                lambda k=key: self._jog_cart(k, -1),
                lambda k=key: self._jog_cart(k, +1)), row, 3, Qt.AlignCenter)
            row += 1
        return box

    def _pm_buttons(self, on_minus, on_plus):
        bm = HoldButton("−", on_minus)
        bm.setFixedSize(46, 34)
        bm.setStyleSheet(_NUDGE_SS)
        bp = HoldButton("+", on_plus)
        bp.setFixedSize(46, 34)
        bp.setStyleSheet(_NUDGE_SS)
        w = QWidget()
        h = QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(2)
        h.addWidget(bm)
        h.addWidget(bp)
        return w

    def _build_step_row(self):
        w = QWidget()
        h = QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(QLabel("Jnt step:"))
        self.joint_step = QDoubleSpinBox()
        self.joint_step.setRange(0.1, 45.0)
        self.joint_step.setValue(2.0)
        self.joint_step.setSuffix("°")
        self.joint_step.setFixedWidth(72)
        h.addWidget(self.joint_step)
        h.addWidget(QLabel("  XYZ step:"))
        self.xyz_step = QDoubleSpinBox()
        self.xyz_step.setRange(0.001, 0.2)
        self.xyz_step.setSingleStep(0.001)
        self.xyz_step.setDecimals(3)
        self.xyz_step.setValue(0.010)
        self.xyz_step.setSuffix(" m")
        self.xyz_step.setFixedWidth(80)
        h.addWidget(self.xyz_step)
        h.addWidget(QLabel("  Speed:"))
        self.speed_pct = QSpinBox()
        self.speed_pct.setRange(1, 100)
        self.speed_pct.setValue(30)
        self.speed_pct.setSuffix(" %")
        self.speed_pct.setFixedWidth(72)
        h.addWidget(self.speed_pct)
        h.addStretch()
        return w

    def _build_status_widget(self):
        box = QGroupBox("Status  (Joint Angles · End-Effector)")
        v = QVBoxLayout(box)
        v.setSpacing(3)
        mono = QFont("monospace", 9)

        jg = QGroupBox("Joint Angles")
        jgl = QGridLayout(jg)
        jgl.setSpacing(2)
        self.status_joint_lbls = []
        for i, nm in enumerate(JN):
            jgl.addWidget(QLabel(nm + ":"), i, 0)
            lab = QLabel("  +0.00°")
            lab.setFont(mono)
            lab.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            jgl.addWidget(lab, i, 1)
            self.status_joint_lbls.append(lab)
        v.addWidget(jg)

        eg = QGroupBox("End-Effector")
        egl = QGridLayout(eg)
        egl.setSpacing(2)
        self.status_ee_lbls = []
        for i, (ax, u) in enumerate(zip(["X:", "Y:", "Z:", "Rx:", "Ry:", "Rz:"],
                                        ["m", "m", "m", "°", "°", "°"])):
            egl.addWidget(QLabel(ax), i, 0)
            lab = QLabel(f"  +0.0000 {u}")
            lab.setFont(mono)
            lab.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            egl.addWidget(lab, i, 1)
            self.status_ee_lbls.append(lab)
        v.addWidget(eg)
        return box

    # ---- Tab 2: PLC connection + register map | move_group status --------
    def _build_plc_tab(self):
        split = QSplitter(Qt.Horizontal)
        lw = QWidget()
        left = QVBoxLayout(lw)
        left.setContentsMargins(4, 4, 4, 4)
        left.setSpacing(4)
        left.addWidget(self._build_connection_panel())
        self.reg_table = PlcRegisterTable()
        left.addWidget(self.reg_table, 1)
        split.addWidget(lw)

        rw = QWidget()
        right = QVBoxLayout(rw)
        right.setContentsMargins(4, 4, 4, 4)
        right.setSpacing(4)
        right.addWidget(self._build_ros_status())
        right.addStretch()
        split.addWidget(rw)
        split.setSizes([680, 360])
        return split

    def _build_connection_panel(self):
        box = QGroupBox("Real Robot  —  Modbus TCP")
        g = QVBoxLayout(box)
        g.setSpacing(4)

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
        self.mode_combo.setFixedWidth(130)
        self.mode_combo.currentTextChanged.connect(self._update_mode_label)
        r1.addWidget(self.mode_combo)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setFixedWidth(96)
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        r1.addWidget(self.connect_btn)
        g.addLayout(r1)

        r2 = QHBoxLayout()
        self.mode_led = QLabel()
        self.mode_led.setStyleSheet("font-weight:bold;padding:2px 6px;")
        r2.addWidget(self.mode_led)
        self._update_mode_label()
        self.follow_check = QCheckBox("Enable Follow (allow motion)")
        self.follow_check.setEnabled(False)
        self.follow_check.toggled.connect(self.plc.set_follow_enabled)
        r2.addWidget(self.follow_check)
        r2.addStretch()
        g.addLayout(r2)

        # direct PLC control row (same buttons as the reference ModbusPanel).
        # Enable Follow already sets Servo+Manual+Follow in one step; these
        # exist for diagnosis/recovery. Servo/Manual checked-state is synced
        # from the real D124 word each register poll, so they show what the
        # PLC actually has, not just what was last clicked.
        rc = QHBoxLayout()
        self.servo_btn = QPushButton("Servo ON")
        self.servo_btn.setCheckable(True)
        self.servo_btn.clicked.connect(self.plc.servo)
        rc.addWidget(self.servo_btn)
        self.manual_btn = QPushButton("Manual")
        self.manual_btn.setCheckable(True)
        self.manual_btn.setToolTip("Manual Mode (D124.4) — the PLC only accepts "
                                   "jog/positioning commands while this is ON")
        self.manual_btn.clicked.connect(self.plc.manual_mode)
        rc.addWidget(self.manual_btn)
        self.stop_btn_plc = QPushButton("■ Stop")
        self.stop_btn_plc.clicked.connect(self.plc.stop_motion)
        rc.addWidget(self.stop_btn_plc)
        self.reset_btn = QPushButton("Reset Alarm")
        self.reset_btn.clicked.connect(self.plc.reset_alarm)
        rc.addWidget(self.reset_btn)
        rc.addStretch()
        g.addLayout(rc)

        # Follow-mode tuning (D128/D130) - if Follow arms but the robot
        # doesn't move, apply these (reference-GUI defaults) first.
        rt = QHBoxLayout()
        rt.addWidget(QLabel("Follow max:"))
        self.tune_fmax = QSpinBox()
        self.tune_fmax.setRange(1, 100)
        self.tune_fmax.setValue(20)
        self.tune_fmax.setSuffix(" %")
        self.tune_fmax.setFixedWidth(70)
        rt.addWidget(self.tune_fmax)
        rt.addWidget(QLabel("Kp:"))
        self.tune_kp = QDoubleSpinBox()
        self.tune_kp.setRange(0.1, 200.0)
        self.tune_kp.setValue(2.0)
        self.tune_kp.setDecimals(1)
        self.tune_kp.setFixedWidth(64)
        rt.addWidget(self.tune_kp)
        self.tune_apply_btn = QPushButton("Apply")
        self.tune_apply_btn.setFixedWidth(64)
        self.tune_apply_btn.setToolTip("Write Follow max / Kp to the PLC now (D128/D130)")
        self.tune_apply_btn.clicked.connect(
            lambda: self.plc.apply_tuning(self.tune_fmax.value(), self.tune_kp.value()))
        rt.addWidget(self.tune_apply_btn)
        rt.addStretch()
        g.addLayout(rt)

        self._plc_ctrl_buttons = [self.servo_btn, self.manual_btn,
                                  self.stop_btn_plc, self.reset_btn,
                                  self.tune_apply_btn]
        for b in self._plc_ctrl_buttons:
            b.setEnabled(False)

        r3 = QHBoxLayout()
        self.servo_led = QLabel("servo: --")
        r3.addWidget(self.servo_led)
        self.alarm_led = QLabel("alarm: --")
        r3.addWidget(self.alarm_led)
        self.backend_led = QLabel("backend: --")
        r3.addWidget(self.backend_led)
        r3.addStretch()
        g.addLayout(r3)

        self.conn_status = QLabel("disconnected")
        self.conn_status.setStyleSheet("font-family:monospace;font-size:10px;color:#555;")
        self.conn_status.setWordWrap(True)
        g.addWidget(self.conn_status)
        return box

    def _build_ros_status(self):
        box = QGroupBox("MoveIt / ROS2")
        v = QVBoxLayout(box)
        self._mg_led2 = QLabel("move_group: unknown")
        self._mg_led2.setStyleSheet("font-weight:bold;")
        v.addWidget(self._mg_led2)
        note = QLabel("Motion is planned & collision-checked by move_group,\n"
                      "then streamed to the PLC via the Follow action.")
        note.setStyleSheet("color:#555;font-size:10px;")
        v.addWidget(note)
        v.addStretch()
        return box

    def _update_mode_label(self):
        sim = self.mode_combo.currentText().startswith("SIM")
        if sim:
            self.mode_led.setText("MODE: SIM (not touching the PLC)")
            self.mode_led.setStyleSheet("font-weight:bold;padding:2px 6px;"
                                        "color:white;background:#cc8800;")
        else:
            self.mode_led.setText("MODE: REAL PLC")
            self.mode_led.setStyleSheet("font-weight:bold;padding:2px 6px;"
                                        "color:white;background:#aa2222;")

    # ---- Program panel (right side of the main splitter) -----------------
    def _build_program_panel(self):
        box = QGroupBox("Robot Program  —  taught / preset joint targets, run via MoveIt")
        v = QVBoxLayout(box)

        self.program_list = QListWidget()
        v.addWidget(self.program_list)

        add_row = QHBoxLayout()
        btn_cur = QPushButton("+ Current Pose")
        btn_cur.clicked.connect(self._add_current_pose_step)
        add_row.addWidget(btn_cur)
        for label, joints in PRESET_POSES.items():
            b = QPushButton("+ " + label)
            b.clicked.connect(lambda _, j=joints, n=label: self._add_step(n, j))
            add_row.addWidget(b)
        v.addLayout(add_row)

        edit_row = QHBoxLayout()
        for label, fn in [("▲ Up", lambda: self._move_step(-1)),
                          ("▼ Down", lambda: self._move_step(+1)),
                          ("Delete", self._delete_step)]:
            b = QPushButton(label)
            b.clicked.connect(fn)
            edit_row.addWidget(b)
        v.addLayout(edit_row)

        run_row = QHBoxLayout()
        self.run_btn = QPushButton("▶ Run Program")
        self.run_btn.clicked.connect(self._run_program)
        self.stop_btn = QPushButton("■ Stop")
        self.stop_btn.clicked.connect(self._stop_program)
        self.stop_btn.setEnabled(False)
        run_row.addWidget(self.run_btn)
        run_row.addWidget(self.stop_btn)
        v.addLayout(run_row)

        io_row = QHBoxLayout()
        btn_save = QPushButton("Save...")
        btn_save.clicked.connect(self._save_program)
        btn_load = QPushButton("Load...")
        btn_load.clicked.connect(self._load_program)
        io_row.addWidget(btn_save)
        io_row.addWidget(btn_load)
        v.addLayout(io_row)
        return box

    # ---- jog helpers ------------------------------------------------------
    def _jog_joint(self, index, sign):
        delta = sign * self.joint_step.value() * DEG2RAD
        self.client.jog_joint(index, delta, velocity_scale=self.speed_pct.value() / 100.0)

    def _jog_cart(self, key, sign):
        vs = self.speed_pct.value() / 100.0
        if key in ('x', 'y', 'z'):
            self.client.jog_cartesian(key, sign * self.xyz_step.value(), velocity_scale=vs)
        else:  # rx / ry / rz share the joint step, converted to radians
            self.client.jog_cartesian(key, sign * self.joint_step.value() * DEG2RAD,
                                      velocity_scale=vs)

    # ---- connection actions ----------------------------------------------
    def _on_connect_clicked(self):
        if self.plc.connected:
            self.plc.disconnect_plc()
            return
        sim = self.mode_combo.currentText().startswith("SIM")
        self.plc.connect_plc(self.ip_edit.text().strip(), self.port_spin.value(),
                             self.unit_spin.value(), sim)

    def _on_plc_connection(self, connected, message):
        self.conn_led.setStyleSheet(
            f"color:{'#22aa44' if connected else '#cc3333'};font-size:16px;")
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        self.follow_check.setEnabled(connected)
        if not connected:
            self.follow_check.setChecked(False)
        for b in self._plc_ctrl_buttons:
            b.setEnabled(connected)
        if not connected:
            self.servo_btn.setChecked(False)
            self.manual_btn.setChecked(False)
        for w in (self.ip_edit, self.port_spin, self.unit_spin, self.mode_combo):
            w.setEnabled(not connected)
        self.conn_status.setText(message)
        self.status.showMessage(message, 4000)

    def _on_plc_status(self, st):
        self.servo_led.setText(f"servo: {'ON' if st['servo_on'] else 'off'}")
        alarm = st['alarm']
        self.alarm_led.setText(f"alarm: {alarm if alarm else 'none'}")
        self.alarm_led.setStyleSheet("color:#cc3333;font-weight:bold;" if alarm else "")
        self.backend_led.setText(f"backend: {st['backend']}")

    def _on_follow_changed(self, enabled):
        self.follow_check.blockSignals(True)
        self.follow_check.setChecked(enabled)
        self.follow_check.blockSignals(False)

    def _on_register_map(self, snap):
        self.reg_table.update_snapshot(snap)
        # reflect the real D124 bits on the Servo/Manual toggles (setChecked
        # does not emit clicked, so this cannot loop back into plc.servo/mode)
        d124 = snap.get('d124')
        if snap.get('connected') and d124 is not None:
            self.servo_btn.setChecked(bool(d124 & 1))          # D124.0
            self.manual_btn.setChecked(bool(d124 >> 4 & 1))    # D124.4

    # ---- program editing --------------------------------------------------
    def _add_current_pose_step(self):
        cur = self.client.current_joint_positions()
        if cur is None:
            QMessageBox.warning(self, "No joint state", "No joint_states received yet.")
            return
        name, ok = QInputDialog.getText(self, "Step name", "Name for this step:",
                                        text=f"point{self.program_list.count() + 1}")
        if not ok:
            return
        self._add_step(name or f"point{self.program_list.count() + 1}", cur)

    def _add_step(self, name, joints_rad):
        item = QListWidgetItem(name)
        item.setData(Qt.UserRole, {'name': name, 'joints': list(joints_rad)})
        self.program_list.addItem(item)

    def _move_step(self, delta):
        row = self.program_list.currentRow()
        if row < 0:
            return
        new_row = row + delta
        if not (0 <= new_row < self.program_list.count()):
            return
        item = self.program_list.takeItem(row)
        self.program_list.insertItem(new_row, item)
        self.program_list.setCurrentRow(new_row)

    def _delete_step(self):
        row = self.program_list.currentRow()
        if row >= 0:
            self.program_list.takeItem(row)

    def _save_program(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save program", "", "JSON (*.json)")
        if not path:
            return
        steps = [self.program_list.item(i).data(Qt.UserRole)
                 for i in range(self.program_list.count())]
        with open(path, 'w') as f:
            json.dump(steps, f, indent=2)

    def _load_program(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load program", "", "JSON (*.json)")
        if not path:
            return
        with open(path) as f:
            steps = json.load(f)
        self.program_list.clear()
        for s in steps:
            self._add_step(s['name'], s['joints'])

    # ---- program run (sequential joint-space moves through MoveIt) --------
    def _run_program(self):
        if self.program_list.count() == 0:
            return
        self._program_running = True
        self._program_index = 0
        self.run_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self._run_next_step()

    def _run_next_step(self):
        if not self._program_running:
            return
        if self._program_index >= self.program_list.count():
            self._program_finished()
            return
        step = self.program_list.item(self._program_index).data(Qt.UserRole)
        self.program_list.setCurrentRow(self._program_index)
        self.client.move_to_joints(step['joints'],
                                   velocity_scale=self.speed_pct.value() / 100.0)

    def _stop_program(self):
        self._program_running = False
        self.client.cancel_current()
        self._program_finished()

    def _program_finished(self):
        self._program_running = False
        self.run_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)

    # ---- feedback slots ---------------------------------------------------
    def _on_joint_state(self, positions: dict):
        for i, name in enumerate(JOINT_NAMES):
            if name in positions:
                deg = positions[name] * RAD2DEG
                self.joint_spins[i].setValue(deg)
                self.status_joint_lbls[i].setText(f"  {deg:+7.2f}°")

    def _on_tip_pose(self, pose: dict):
        pos, euler = pose['pos'], pose['euler']
        for key, val in zip(('x', 'y', 'z'), pos):
            self.cart_spins[key].setValue(val)
        for key, val in zip(('rx', 'ry', 'rz'), euler):
            self.cart_spins[key].setValue(val * RAD2DEG)
        for i, val in enumerate(pos):
            self.status_ee_lbls[i].setText(f"  {val:+8.4f} m")
        for i, val in enumerate(euler):
            self.status_ee_lbls[3 + i].setText(f"  {val * RAD2DEG:+7.2f}°")

    def _on_jog_done(self, success, message):
        self.status.showMessage(("OK: " if success else "FAILED: ") + message, 4000)
        if self._program_running:
            if not success:
                self._program_finished()
                QMessageBox.warning(self, "Program stopped",
                                    f"Step {self._program_index + 1} failed: {message}")
                return
            self._program_index += 1
            self._run_next_step()

    def _on_busy_changed(self, busy):
        # Deliberately NOT disabling the jog buttons here: MoveItClient already
        # silently drops jog calls that arrive while a goal is still in flight,
        # so disabling isn't needed for correctness and would break hold-to-jog
        # (Qt cancels a button's pressed state when it is disabled).
        self.status.showMessage("moving..." if busy else "idle", 1000)

    def _on_mg_ready(self, ready):
        txt = "move_group: connected" if ready else "move_group: NOT connected"
        color = "green" if ready else "red"
        self._mg_led.setText(txt)
        self._mg_led.setStyleSheet(f"color:{color};font-weight:bold;")
        self._mg_led2.setText(txt)
        self._mg_led2.setStyleSheet(f"color:{color};font-weight:bold;")

    # ---- layout util ------------------------------------------------------
    def _swap_split(self, split):
        if split.count() == 2:
            w = split.widget(0)
            split.insertWidget(1, w)
