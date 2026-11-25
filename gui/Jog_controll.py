#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gui/Jog_controll.py — joint jog + Cartesian (tool tip) "Go to pose" control.

v2.6: Cartesian jog speed/steps follow industrial-pendant convention - the
panel gets its OWN Speed spin in TCP mm/s (capped 250 mm/s = ISO 10218-1
manual reduced speed; rotation axes use the paired reorient °/s), fully
DECOUPLED from step size; linear steps become 0.1/1/10/50 mm with a
separate rotation-step dropdown 0.1/1/5° (replacing the old m x 100°
pairing whose 0.2 m entry meant a 20° lurch per tap).

v2.4: Frame dropdown (World/Tool) on the Cartesian jog - the same −/+
buttons jog in base axes or the tool's own axes, teach-pendant COORD style.

Split out of plc_gui_v1_3.py. Contains:
  * MonitorPanel — v1.6 read-only realtime readout: tool-tip pose (world
    frame, via TF - the REAL robot whenever the PLC is connected, thanks to
    the /joint_states mux) + servo actual joint degrees (direct Modbus read)
  * JointJogPanel — the per-joint +/- table (Model / Servo readouts);
    press/release map directly to jog_start/jog_stop (continuous hold-to-jog)
  * GoToPosePanel — world-frame tool-tip pose control (X/Y/Z/Rx/Ry/Rz): each
    field shows the tool tip's LIVE pose (auto-synced, paused while a field
    is focused/being edited) and doubles as the target - edit + "Move to
    pose". v1.8: the per-axis −/+ buttons are HOLD-to-jog: press plans a
    straight line along that world axis via /compute_cartesian_path and runs
    it as ONE smooth CT block (no stops between points); release sends STOP.
    v1.9: a Step dropdown (0.2 / 0.1 / 0.05 / 0.01 m) sets the jog
    resolution - one TAP = exactly one step (rotation axes use the paired
    degree scale = m x 100), run as a tiny self-stopping CT block; HOLDING
    chains steps back-to-back at that resolution (release stops the chain,
    the in-flight step still completes its full size). The continuous
    hold-to-jog path (cart_start/cart_stop) stays wired for a future
    dropdown entry with data None
  * JogModePanel — v1.6 single jog card: a Joint/Cartesian dropdown over a
    QStackedWidget holding the two panels above, so only ONE mode is visible
    (= clickable) at a time; also hosts the shared Speed spin
  * JogController — the jog logic:
      - joint jog writes straight to the PLC's continuous JOG bits (D126,
        ladder sections 2/7/8/9) with NO MoveIt round-trip and NO collision
        check: one D126 bit set on press, cleared on release, so the Simple
        Motion module runs its own accel-cruise-decel motion in hardware -
        no PC re-triggering while held. (Earlier versions repeated a
        discrete point_move (section 15) every JOG_REPEAT_MS while held;
        each point_move fully decelerates to a stop, so chaining them
        stuttered - see JOG_DECEL_GRACE_MS below.) Sim/RViz is resynced a
        fixed grace period after release.
      - Cartesian moves go through MoveIt (compute_ik + plan + execute)

The controller talks to the MainWindow (gui_main.py) for the live PlcServo,
the ROS node, the Follow/CT ownership flags, the status bar and the
"Sync Sim -> Servo" action.
"""

import math
import threading

import transforms3d                          # v2.9: bend-panel live P/radius

from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal, QSize
from PyQt5.QtWidgets import (
    QWidget, QGroupBox, QGridLayout, QHBoxLayout, QVBoxLayout, QLabel,
    QPushButton, QDoubleSpinBox, QSpinBox, QComboBox, QStackedWidget,
    QFrame, QMessageBox, QApplication,
)

try:
    from .PLC import (RAD2DEG, DEG2RAD, NUM_JOINTS, JN, JOINT_LIMITS,
                      ct_seg_times_cart, ct_downsample, sx, fpx)
except ImportError:                       # run as a plain script (no package)
    from PLC import (RAD2DEG, DEG2RAD, NUM_JOINTS, JN, JOINT_LIMITS,
                     ct_seg_times_cart, ct_downsample, sx, fpx)

# v1.8 held Cartesian jog (straight line via /compute_cartesian_path -> one
# CT block; see JogController._cart_start).
# v2.6 speed: the Cartesian jog is paced in TOOL-TIP units, industrial-
# pendant style - the panel's own Speed spin is TCP mm/s, hard-capped at
# CARTJOG_MAX_LIN_MMS (the ISO 10218-1 manual-mode reduced-speed limit of
# 250 mm/s); rotation axes use the paired reorient speed (one override
# scales both, like a pendant: 250 mm/s ↔ CARTJOG_MAX_ROT_DPS). Per-segment
# CT times = Cartesian waypoint spacing / requested speed, stretched per
# segment whenever a joint would exceed SERVO_MAX_DPS (ct_seg_times_cart) -
# near-singularity poses slow the tip down instead of over-speeding a
# joint. Step size no longer affects speed (pre-v2.6 scaled speed by
# step/0.2 m), and the shared Speed% spin no longer drives the Cartesian
# jog (it still drives joint jog D112 and Move-to-pose scaling).
CARTJOG_STEP_M = 0.010              # waypoint spacing (m) - straightness knob
CARTJOG_STEP_RAD = math.radians(2)  # rotation waypoint spacing (upper bound;
                                    # actual = max_rot / ceil(max_rot / this)
                                    # so a tap lands EXACTLY on its step size)
CARTJOG_MAX_DIST_M = 0.60           # line length cap (60 pts, CT slots max 99);
                                    # a hold that reaches the end AUTO-EXTENDS
                                    # with a fresh line (v2.3) - it only truly
                                    # stops at reach/collision limits
CARTJOG_MAX_ROT_RAD = math.radians(90)
CARTJOG_HOLD_MS = 280               # ± held longer than this = smooth line jog,
                                    # released sooner = one step (tap)
CARTJOG_MAX_LIN_MMS = 250.0         # TCP speed cap, manual/teach mode
                                    # (ISO 10218-1 reduced speed)
CARTJOG_MAX_ROT_DPS = 15.0          # reorient speed paired to the 250 mm/s
                                    # end of the Speed spin

JOG_DECEL_GRACE_MS = 400  # wait this long after releasing a JOG bit before
                          # resyncing sim - long enough for the axis to
                          # finish decelerating at typical jog speeds.
                          # Status_Word.7 "JOG Active" (D212.7) is NOT
                          # useful for this: it's a direct echo of D126<>0
                          # (Plc_ST_v1_1.txt:518), so it clears the instant
                          # we write the bit off, before the axis has
                          # actually finished its decel ramp.

# v2.5: joint-limit awareness. The Simple Motion module stops an axis at
# its stroke limit entirely in hardware and says NOTHING back - the GUI
# used to just sit there with the button held and the numbers frozen. Now
# the Monitor/Jog readouts color a joint that gets close to a limit, and
# JogController.notify_limits() announces the stop on the status bar while
# a jog button is held (called from gui_main's status tick).
JOINT_LIMITS_DEG = [(lo * RAD2DEG, hi * RAD2DEG) for lo, hi in JOINT_LIMITS]
LIMIT_WARN_DEG = 5.0    # closer than this to either end -> orange readout
LIMIT_HIT_DEG = 1.0     # closer than this -> red readout + jog notification
                        # (1 deg of slack because the module's hardware
                        # stroke ends need not match the URDF values exactly)


def limit_zone(idx, deg):
    """0 = safely inside, 1 = within LIMIT_WARN_DEG of an end, 2 = within
    LIMIT_HIT_DEG (treat as parked ON the hardware stop)."""
    lo, hi = JOINT_LIMITS_DEG[idx]
    edge = min(deg - lo, hi - deg)
    if edge <= LIMIT_HIT_DEG:
        return 2
    if edge <= LIMIT_WARN_DEG:
        return 1
    return 0


class MonitorPanel(QGroupBox):
    """v1.6 read-only realtime monitor: tool-tip pose X/Y/Z/Rx/Ry/Rz (world
    frame, from TF at the tip-pose readout rate - the REAL robot whenever a
    PLC is connected, because the GUI mux feeds /joint_states from servo
    actuals) + the servo's actual joint degrees (direct Modbus read at the
    status cadence; '--' while disconnected)."""

    # four bands stacked: pose on top, joints below the separator -
    #   X  Y  Z
    #   Rx Ry Rz
    #   ─────────
    #   J1 J2 J3
    #   J4 J5 J6
    # str key -> pose_lbls entry, int key -> joint_lbls index
    _LAYOUT = [
        [("X (m)", 'x'), ("Y (m)", 'y'), ("Z (m)", 'z')],
        [("Rx (°)", 'rx'), ("Ry (°)", 'ry'), ("Rz (°)", 'rz')],
        [("J1 (°)", 0), ("J2 (°)", 1), ("J3 (°)", 2)],
        [("J4 (°)", 3), ("J5 (°)", 4), ("J6 (°)", 5)],
    ]

    # base font size (pre-fpx px) of every label in the card - the touch
    # layout (gui_main_v1) bumps this BEFORE construction to match its big
    # jog-axis labels; the desktop layout keeps 15
    VALUE_PX = 15

    def __init__(self, parent=None):
        # keep the title SHORT - a QGroupBox is never narrower than its
        # title, so long titles inflate the whole right column (details
        # live in the tooltip instead)
        super().__init__("Monitor (realtime)", parent)
        self.setToolTip("Tool-tip pose in the world frame (from TF = the real robot\n"
                        "while the PLC is connected) plus actual joint degrees read\n"
                        "straight from the servos over Modbus.\n"
                        "Joint numbers turn orange near a limit, red on the stop.")
        grid = QGridLayout(self)
        grid.setContentsMargins(sx(5), sx(4), sx(5), sx(4))
        grid.setVerticalSpacing(sx(2))
        px = fpx(self.VALUE_PX)
        # v2.5 per-zone joint styles (limit_zone: 0 inside / 1 near / 2 stop)
        self._JOINT_STYLE = {
            0: f"font-size:{px}px;font-weight:bold;",
            1: f"font-size:{px}px;font-weight:bold;color:#cc8800;",
            2: f"font-size:{px}px;font-weight:bold;color:#cc3333;",
        }
        self.pose_lbls = {}
        self.joint_lbls = [None] * NUM_JOINTS
        self._joint_zone = [None] * NUM_JOINTS
        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setFrameShadow(QFrame.Sunken)
        grid.addWidget(sep, 4, 0, 1, 3)              # between pose and joints
        for band, cells in enumerate(self._LAYOUT):
            base = band * 2 + (1 if band >= 2 else 0)   # row 4 = separator
            for i, (hdr, key) in enumerate(cells):
                col = i
                h = QLabel(f"<b>{hdr}</b>")
                h.setAlignment(Qt.AlignCenter)
                h.setStyleSheet(f"font-size:{px}px;")
                grid.addWidget(h, base, col)
                v = QLabel("--")
                v.setAlignment(Qt.AlignCenter)
                if isinstance(key, str):             # pose cell (blue)
                    v.setStyleSheet(f"font-size:{px}px;font-weight:bold;color:#0a58a8;")
                    self.pose_lbls[key] = v
                else:                                # joint cell
                    v.setStyleSheet(self._JOINT_STYLE[0])
                    lo, hi = JOINT_LIMITS_DEG[key]
                    v.setToolTip(f"limit {lo:+.1f}° … {hi:+.1f}°")
                    self.joint_lbls[key] = v
                grid.addWidget(v, base + 1, col)

    def update_pose(self, pose):
        for k, v in zip(('x', 'y', 'z'), pose['pos']):
            self.pose_lbls[k].setText(f"{v:+.4f}")
        for k, v in zip(('rx', 'ry', 'rz'), pose['euler']):
            self.pose_lbls[k].setText(f"{v * RAD2DEG:+.2f}")

    def update_joints(self, model_deg6):
        for i, (lbl, v) in enumerate(zip(self.joint_lbls, model_deg6)):
            lbl.setText(f"{v:+.2f}")
            z = limit_zone(i, v)
            if z != self._joint_zone[i]:      # restyle only on zone change
                self._joint_zone[i] = z
                lbl.setStyleSheet(self._JOINT_STYLE[z])

    def clear_joints(self):
        for i, lbl in enumerate(self.joint_lbls):
            lbl.setText("--")
            if self._joint_zone[i] != 0:
                self._joint_zone[i] = 0
                lbl.setStyleSheet(self._JOINT_STYLE[0])


class JointJogPanel(QGroupBox):
    """Per-joint +/- jog table with Model / Servo position readouts."""
    jog_start = pyqtSignal(int, int)    # (joint index, sign +1/-1) - button pressed
    jog_stop = pyqtSignal(int, int)     # (joint index, sign +1/-1) - button released

    # v2.5: Servo-column styles per limit_zone (0 inside / 1 near / 2 on stop)
    _SERVO_STYLE = {
        0: "",
        1: "color:#cc8800;font-weight:bold;",
        2: "color:#cc3333;font-weight:bold;",
    }

    def __init__(self, parent=None):
        super().__init__("Joint Jog", parent)
        self.setToolTip("Hold = continuous JOG (D126 straight to the PLC), release = brake.\n"
                        "Model = /joint_states, which follows the real robot when connected.\n"
                        "Servo = read directly over Modbus - the two columns should match.\n"
                        "Servo numbers turn orange near a limit, red on the stop.")
        grid = QGridLayout(self)
        grid.setContentsMargins(sx(5), sx(4), sx(5), sx(4))
        grid.setVerticalSpacing(sx(2))
        # v1.5: the first readout column is /joint_states (the GUI mux) - the
        # REAL robot while a PLC is connected, the mock sim otherwise; the
        # Servo column is the direct Modbus read. Connected, the two should
        # agree - a visible mismatch means the mux/direction mapping is wrong.
        for col, hdr in enumerate(["Joint", "Model (°)", "Servo (°)", "−  +"]):
            lbl = QLabel(f"<b>{hdr}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            grid.addWidget(lbl, 0, col)

        self.sim_lbls, self.servo_lbls = [], []
        self._servo_zone = [None] * NUM_JOINTS
        for i, name in enumerate(JN):
            lo, hi = JOINT_LIMITS_DEG[i]
            jl = QLabel(name)
            jl.setToolTip(f"limit {lo:+.1f}° … {hi:+.1f}°")
            grid.addWidget(jl, i + 1, 0, alignment=Qt.AlignCenter)
            s = QLabel("--")
            s.setAlignment(Qt.AlignCenter)
            s.setStyleSheet(f"font-size:{fpx(15)}px;font-weight:bold;")
            grid.addWidget(s, i + 1, 1)
            self.sim_lbls.append(s)
            p = QLabel("--")
            p.setAlignment(Qt.AlignCenter)
            p.setToolTip(f"limit {lo:+.1f}° … {hi:+.1f}°")
            grid.addWidget(p, i + 1, 2)
            self.servo_lbls.append(p)

            row = QHBoxLayout()
            for sign, label in ((-1, "−"), (+1, "+")):
                btn = QPushButton(label)
                btn.setAutoRepeat(False)
                btn.pressed.connect(lambda idx=i, s=sign: self.jog_start.emit(idx, s))
                btn.released.connect(lambda idx=i, s=sign: self.jog_stop.emit(idx, s))
                row.addWidget(btn)
            w = QWidget()
            w.setLayout(row)
            grid.addWidget(w, i + 1, 3)

    # ---- readout updates (called from gui_main) ---------------------------
    def update_sim(self, pos_rad_by_name, joint_names):
        for i, n in enumerate(joint_names):
            if n in pos_rad_by_name:
                self.sim_lbls[i].setText(f"{pos_rad_by_name[n] * RAD2DEG:+7.2f}")

    def update_servo(self, model_deg6):
        for i, l in enumerate(self.servo_lbls):
            l.setText(f"{model_deg6[i]:+7.2f}")
            z = limit_zone(i, model_deg6[i])
            if z != self._servo_zone[i]:      # restyle only on zone change
                self._servo_zone[i] = z
                l.setStyleSheet(self._SERVO_STYLE[z])

    def clear_servo(self):
        for i, l in enumerate(self.servo_lbls):
            l.setText("--")
            if self._servo_zone[i] != 0:
                self._servo_zone[i] = 0
                l.setStyleSheet(self._SERVO_STYLE[0])


class GoToPosePanel(QGroupBox):
    """Tool-tip absolute-pose control (world frame, via IK + MoveIt).

    Each axis field shows the tool tip's LIVE pose (auto-synced from
    update_pose() on every readout tick) and doubles as the 'Go to pose'
    target: edit one or more fields and press Move, or tap a per-axis −/+ to
    nudge that axis by one step and move there immediately (hold to repeat,
    teach-pendant style) - both paths go through compute_ik + a
    collision-checked MoveGroup goal.

    A field is skipped by the live sync while it has keyboard focus, so
    auto-refresh never overwrites a value the user is mid-typing."""
    move_pose = pyqtSignal(dict)        # {'pos':[x,y,z] m, 'euler':[rx,ry,rz] rad}
    cart_start = pyqtSignal(str, int)   # v1.8: hold-jog pressed (axis key, sign)
    cart_stop = pyqtSignal()            # v1.8: hold-jog released
    cart_step = pyqtSignal(str, int, float)  # v2.6: single step tap (key, sign,
                                        # step: METRES on x/y/z, DEGREES on r*)

    # (label, key, lo, hi, step, decimals, suffix)
    _AXES = [("X", 'x', -2.0, 2.0, 0.005, 4, " m"),
             ("Y", 'y', -2.0, 2.0, 0.005, 4, " m"),
             ("Z", 'z', -2.0, 2.0, 0.005, 4, " m"),
             ("Rx", 'rx', -180.0, 180.0, 1.0, 1, " °"),
             ("Ry", 'ry', -180.0, 180.0, 1.0, 1, " °"),
             ("Rz", 'rz', -180.0, 180.0, 1.0, 1, " °")]

    def __init__(self, parent=None):
        super().__init__("Go to pose (IK)", parent)
        self.setToolTip("Fields show the LIVE pose and double as the target: edit and press Move\n"
                        "(compute_ik + MoveIt, collision-checked)\n"
                        "−/+ buttons = hold to JOG: a straight line along that axis\n"
                        "(cartesian path → one continuous CT block), release = STOP")
        grid = QGridLayout(self)
        grid.setContentsMargins(sx(5), sx(4), sx(5), sx(4))
        grid.setVerticalSpacing(sx(2))

        # v2.6: jog resolution, pendant-style - each TAP of −/+ moves exactly
        # one step of the selected size (linear and rotation steps are now
        # SEPARATE dropdowns, decade values like KUKA/ABB increments);
        # HOLDING past CARTJOG_HOLD_MS switches to the SMOOTH continuous
        # line jog (one long CT block along the axis, no stops) and
        # releasing sends STOP.
        top = QHBoxLayout()
        # v2.4: jog reference frame, pendant COORD-style - the SAME −/+
        # buttons change meaning: World = base axes (X/Y/Z parallel to the
        # floor, Rx/Ry/Rz about world axes through the tip), Tool = the
        # tool's own axes (Z = where the tool points, Rz twists about it).
        top.addWidget(QLabel("Frame:"))
        self.frame_combo = QComboBox()
        self.frame_combo.addItem("World", 'world')
        self.frame_combo.addItem("Tool", 'tool')
        self.frame_combo.setToolTip(
            "Reference frame for the −/+ buttons (translate and rotate):\n"
            "World = world axes: X/Y/Z parallel to the floor, Rx/Ry/Rz about\n"
            "world axes through the tool tip.\n"
            "Tool = the tool's own axes: Z is where the tool points, Rz twists\n"
            "about it (like the COORD key on a teach pendant - the tip stays\n"
            "pinned during rotation either way).")
        top.addWidget(self.frame_combo)
        top.addSpacing(12)
        top.addWidget(QLabel("Step:"))
        self.step_combo = QComboBox()
        for mm in (0.1, 1.0, 10.0, 50.0):
            self.step_combo.addItem(f"{mm:g} mm", mm / 1000.0)
        self.step_combo.setCurrentIndex(self.step_combo.findData(0.01))
        self.step_combo.setToolTip(
            "X/Y/Z step size: one TAP = exactly one step.\n"
            "HOLD = smooth continuous run along the axis (one CT line,\n"
            "no stops); release = STOP.")
        top.addWidget(self.step_combo)
        self.rot_combo = QComboBox()
        for dg in (0.1, 1.0, 5.0):
            self.rot_combo.addItem(f"{dg:g}°", dg)
        self.rot_combo.setCurrentIndex(self.rot_combo.findData(1.0))
        self.rot_combo.setToolTip(
            "Rx/Ry/Rz step size: one TAP = exactly one step\n"
            "(separate from the linear step - real-pendant increments).")
        top.addWidget(self.rot_combo)
        top.addStretch()
        tw = QWidget()
        tw.setLayout(top)
        grid.addWidget(tw, 0, 0, 1, 3)

        # v2.6: the jog's own TCP speed - mm/s capped at the ISO 10218-1
        # manual-mode 250 mm/s; ONE override paces both translation and the
        # paired reorient speed (250 mm/s ↔ CARTJOG_MAX_ROT_DPS), like a
        # pendant's jog-override knob. Independent of step size, and of the
        # shared Speed% spin (that one stays joint-jog/Move-to-pose).
        spd = QHBoxLayout()
        spd.addWidget(QLabel("Speed:"))
        self.speed_mms = QSpinBox()
        self.speed_mms.setRange(1, int(CARTJOG_MAX_LIN_MMS))
        self.speed_mms.setValue(50)
        self.speed_mms.setSuffix(" mm/s")
        self.speed_mms.setToolTip(
            "TCP speed of the Cartesian jog (tap and hold alike).\n"
            f"Cap {CARTJOG_MAX_LIN_MMS:g} mm/s = ISO 10218-1 manual-mode reduced speed.\n"
            "Rotation runs at the paired proportional rate (one override drives\n"
            f"both, real-pendant style: {CARTJOG_MAX_LIN_MMS:g} mm/s ↔ {CARTJOG_MAX_ROT_DPS:g} °/s).\n"
            "Near a singularity the system slows itself to keep joints under servo max.")
        spd.addWidget(self.speed_mms)
        self.rot_speed_lbl = QLabel()
        spd.addWidget(self.rot_speed_lbl)
        spd.addStretch()
        sw = QWidget()
        sw.setLayout(spd)
        grid.addWidget(sw, 1, 0, 1, 3)
        self.speed_mms.valueChanged.connect(self._update_rot_speed_lbl)
        self._update_rot_speed_lbl()

        self._held = None                # (key, sign) while a ± button is down
        self._hold_active = False        # True once the hold threshold fired
        self._hold_token = None          # invalidates stale hold singleShots

        for col, hdr in enumerate(["Axis", "Value (live / target)", "−  +"]):
            lbl = QLabel(f"<b>{hdr}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            grid.addWidget(lbl, 2, col)

        self.spins = {}
        for i, (name, key, lo, hi, step, dec, suf) in enumerate(self._AXES):
            row = i + 3
            grid.addWidget(QLabel(name), row, 0, alignment=Qt.AlignCenter)
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setSingleStep(step)
            sp.setDecimals(dec)
            sp.setSuffix(suf)
            sp.setAlignment(Qt.AlignCenter)
            sp.setMaximumWidth(sx(120))      # v1.8: hug content, don't stretch the card
            grid.addWidget(sp, row, 1)
            self.spins[key] = sp

            # hold-to-jog OR step-tap, decided by the Step dropdown - same
            # press/release pattern as the joint-jog buttons.
            hb = QHBoxLayout()
            for sign, label in ((-1, "−"), (+1, "+")):
                btn = QPushButton(label)
                btn.setAutoRepeat(False)
                btn.setFixedWidth(sx(44))
                btn.pressed.connect(lambda k=key, s=sign: self._on_btn_pressed(k, s))
                btn.released.connect(self._on_btn_released)
                hb.addWidget(btn)
            w = QWidget()
            w.setLayout(hb)
            grid.addWidget(w, row, 2)

        # v1.4: live readout of RViz's "Query Goal State" interactive marker
        # (the drag arrows at the tool tip) - shows where it's aimed WHILE
        # being dragged, so you can check the target before pressing Plan or
        # Execute in RViz. Read-only; fed by GuiNode's marker-feedback sub.
        drag_row = len(self._AXES) + 3
        grid.addWidget(QLabel("<b>RViz drag target (before Plan/Execute):</b>"),
                       drag_row, 0, 1, 3)
        self.goal_lbls = {}
        drag_hb = QHBoxLayout()
        for name, key in [("X", 'x'), ("Y", 'y'), ("Z", 'z'),
                         ("Rx", 'rx'), ("Ry", 'ry'), ("Rz", 'rz')]:
            drag_hb.addWidget(QLabel(name + ":"))
            lbl = QLabel("--")
            lbl.setStyleSheet("font-weight:bold;")
            drag_hb.addWidget(lbl)
            self.goal_lbls[key] = lbl
        dw = QWidget()
        dw.setLayout(drag_hb)
        grid.addWidget(dw, drag_row + 1, 0, 1, 3)

        self.move_btn = QPushButton("▶ Move to pose (IK)")
        self.move_btn.setToolTip(
            "Move the tool tip to the pose above, via IK + MoveIt (collision-checked)")
        self.move_btn.clicked.connect(self._emit_current)
        grid.addWidget(self.move_btn, drag_row + 2, 0, 1, 3)

    # ---- v2.2: ± tap = one step, hold = smooth continuous line jog ---------
    def _on_btn_pressed(self, key, sign):
        """Press: don't act yet - wait CARTJOG_HOLD_MS to see whether this is
        a TAP (release first -> one step of the dropdown size) or a HOLD
        (timer fires first -> start the smooth continuous line jog)."""
        self._held = (key, sign)
        self._hold_active = False
        token = object()                 # invalidates stale singleShots
        self._hold_token = token
        QTimer.singleShot(CARTJOG_HOLD_MS, lambda: self._hold_check(token))

    def _hold_check(self, token):
        if self._hold_token is not token or self._held is None:
            return                       # already released (tap) or superseded
        self._hold_active = True
        self.cart_start.emit(*self._held)   # smooth line jog while held

    def _on_btn_released(self):
        held = self._held
        self._held = None
        self._hold_token = None
        if held is None:
            return
        if self._hold_active:            # was holding -> stop the line jog
            self._hold_active = False
            self.cart_stop.emit()
        else:                            # quick tap -> exactly one step
            key = held[0]                # v2.6: per-axis-type step dropdown
            step = float(self.step_combo.currentData() if key in ('x', 'y', 'z')
                         else self.rot_combo.currentData())
            self.cart_step.emit(key, held[1], step)

    # ---- v2.6: TCP jog speed (mm/s spin + paired reorient °/s) -------------
    def jog_speed_mms(self):
        return float(self.speed_mms.value())

    def jog_rot_dps(self):
        """Reorient speed paired to the linear Speed, pendant-override style:
        the spin's 250 mm/s end maps to CARTJOG_MAX_ROT_DPS."""
        return max(0.05, self.jog_speed_mms()
                   / CARTJOG_MAX_LIN_MMS * CARTJOG_MAX_ROT_DPS)

    def _update_rot_speed_lbl(self, *_):
        self.rot_speed_lbl.setText(f"(rot {self.jog_rot_dps():.1f} °/s)")

    # ---- live readout: keeps the fields = the real robot's current pose ---
    def update_pose(self, pose):
        vals = dict(zip(('x', 'y', 'z'), pose['pos']))
        vals.update({k: v * RAD2DEG for k, v in zip(('rx', 'ry', 'rz'), pose['euler'])})
        for key, sp in self.spins.items():
            if sp.hasFocus():        # don't clobber a value the user is typing
                continue
            sp.blockSignals(True)
            sp.setValue(vals[key])
            sp.blockSignals(False)

    # ---- live readout: RViz "Query Goal State" drag marker (pre-Plan/Execute) --
    def update_goal_marker(self, pose):
        vals = dict(zip(('x', 'y', 'z'), pose['pos']))
        vals.update({k: v * RAD2DEG for k, v in zip(('rx', 'ry', 'rz'), pose['euler'])})
        for key, lbl in self.goal_lbls.items():
            if key in ('x', 'y', 'z'):
                lbl.setText(f"{vals[key]:+.4f} m")
            else:
                lbl.setText(f"{vals[key]:+.1f}°")

    def _emit_current(self):
        self.move_pose.emit({
            'pos': [self.spins['x'].value(),
                    self.spins['y'].value(),
                    self.spins['z'].value()],
            'euler': [self.spins['rx'].value() * DEG2RAD,
                      self.spins['ry'].value() * DEG2RAD,
                      self.spins['rz'].value() * DEG2RAD],
        })


class BendPanel(QGroupBox):
    """v2.9 sheet-metal bend (press brake): swing the gripped sheet UP around
    the machine's die / bend line by a commanded bend angle.

    The die is a fixed remote pivot P offset from the flange; you set the
    link6->die offset (TOOL frame, mm) once per fixture and the bend angle per
    part. Pressing Bend orbits link6 around P about the World-Y axis (P = tip
    + R.offset, snapshotted at the press of Bend), so the offset point stays
    pinned on the bend line and the gripper arcs the sheet up - see
    GuiNode.plan_cartesian_pivot. The live P/radius readout (recomputed from
    the current tool pose every readout tick) lets you sanity-check the offset
    BEFORE moving; radius = the swing radius = how much reach the arc needs.

    Single-shot: one Bend press = one CT block that runs to the target angle,
    unlike the hold-jog Cartesian panel."""
    bend_requested = pyqtSignal(dict)   # {'offset':[x,y,z] m, 'angle': rad, 'speed_dps': float}

    # (label, key, tooltip) for the three tool-frame offset components
    _OFF = [("X", 'ox', "Distance along the tool X axis (link6→die)"),
            ("Y", 'oy', "Distance along the tool Y axis (link6→die)"),
            ("Z", 'oz', "Distance along tool Z = where the tool points (link6→die)")]

    def __init__(self, parent=None):
        super().__init__("Bend (Pivot-Y)", parent)
        self.setToolTip(
            "Sheet-metal bending: swing the sheet up around the press-brake die line.\n"
            "1) Enter the link6 → die offset (tool axes, mm) - once per fixture.\n"
            "2) Enter the bend angle (°), sign = direction, then press Bend.\n"
            "The robot orbits the gripper so the sheet rotates about the die\n"
            "line (World-Y). P/radius update live to sanity-check the offset\n"
            "first (open-loop - not synced to the punch yet).")
        grid = QGridLayout(self)
        grid.setContentsMargins(sx(5), sx(4), sx(5), sx(4))
        grid.setVerticalSpacing(sx(2))
        self._pose = None                # latest tool pose (from update_pose)

        # ---- offset link6 -> die (tool frame, mm) --------------------------
        grid.addWidget(QLabel("<b>Offset link6 → die (tool, mm)</b>"),
                       0, 0, 1, 3)
        self.off = {}
        obox = QHBoxLayout()
        for label, key, tip in self._OFF:
            obox.addWidget(QLabel(label))
            sp = QDoubleSpinBox()
            sp.setRange(-2000.0, 2000.0)
            sp.setDecimals(1)
            sp.setSingleStep(1.0)
            sp.setSuffix(" mm")
            sp.setMaximumWidth(sx(110))
            sp.setToolTip(tip)
            sp.valueChanged.connect(self._refresh_pivot)
            obox.addWidget(sp)
            self.off[key] = sp
        obox.addStretch()
        ow = QWidget()
        ow.setLayout(obox)
        grid.addWidget(ow, 1, 0, 1, 3)

        # ---- bend angle + speed --------------------------------------------
        abox = QHBoxLayout()
        abox.addWidget(QLabel("Bend angle:"))
        self.angle = QDoubleSpinBox()
        self.angle.setRange(-180.0, 180.0)
        self.angle.setDecimals(1)
        self.angle.setSingleStep(1.0)
        self.angle.setValue(0.0)
        self.angle.setSuffix(" °")
        self.angle.setToolTip("Bend angle (about the die line); +/− sign = direction")
        abox.addWidget(self.angle)
        abox.addSpacing(12)
        abox.addWidget(QLabel("Speed:"))
        self.speed_dps = QDoubleSpinBox()
        self.speed_dps.setRange(0.5, CARTJOG_MAX_ROT_DPS)
        self.speed_dps.setDecimals(1)
        self.speed_dps.setSingleStep(0.5)
        self.speed_dps.setValue(5.0)
        self.speed_dps.setSuffix(" °/s")
        self.speed_dps.setToolTip(
            f"Bend speed (cap {CARTJOG_MAX_ROT_DPS:g} °/s, manual mode)")
        abox.addWidget(self.speed_dps)
        abox.addStretch()
        aw = QWidget()
        aw.setLayout(abox)
        grid.addWidget(aw, 2, 0, 1, 3)

        # ---- live pivot / radius readout -----------------------------------
        self.pivot_lbl = QLabel("P: --    radius: --")
        self.pivot_lbl.setStyleSheet("font-weight:bold;")
        self.pivot_lbl.setToolTip(
            "P = the pivot (die line) in world, computed from the current pose + offset.\n"
            "radius = horizontal swing radius from the flange to the pivot axis\n"
            "(bigger = more workspace/reach needed).")
        grid.addWidget(self.pivot_lbl, 3, 0, 1, 3)

        self.bend_btn = QPushButton("⟳ Bend")
        self.bend_btn.setToolTip(
            "Bend: snapshot the pivot from the current pose, then rotate\n"
            "through the full angle (MANUAL mode + PLC connected required)")
        self.bend_btn.clicked.connect(self._emit_bend)
        grid.addWidget(self.bend_btn, 4, 0, 1, 3)

    # ---- offset in metres, tool frame -------------------------------------
    def offset_m(self):
        return [self.off['ox'].value() / 1000.0,
                self.off['oy'].value() / 1000.0,
                self.off['oz'].value() / 1000.0]

    # ---- live readout: recompute P/radius from the current tool pose ------
    def update_pose(self, pose):
        """Fed the live tool pose (world frame) every readout tick, same as
        the other panels. Stored so _refresh_pivot can show where the pivot
        currently sits for the entered offset."""
        self._pose = pose
        self._refresh_pivot()

    def _refresh_pivot(self, *_):
        pose = self._pose
        if pose is None:
            self.pivot_lbl.setText("P: (waiting for pose)    radius: --")
            return
        tip = pose['pos']
        q = transforms3d.euler.euler2quat(*pose['euler'], 'sxyz')   # w,x,y,z
        ow = transforms3d.quaternions.rotate_vector(self.offset_m(), q)
        px, py, pz = tip[0] + ow[0], tip[1] + ow[1], tip[2] + ow[2]
        radius = math.hypot(tip[0] - px, tip[2] - pz)               # about World-Y
        self.pivot_lbl.setText(
            f"P: ({px:+.3f}, {py:+.3f}, {pz:+.3f}) m    radius: {radius * 1000:.0f} mm")

    def _emit_bend(self):
        self.bend_requested.emit({
            'offset': self.offset_m(),
            'angle': self.angle.value() * DEG2RAD,
            'speed_dps': self.speed_dps.value(),
        })


class _FixedSizeStack(QStackedWidget):
    """QStackedWidget sizes itself to the CURRENT page only by default, so
    switching pages resizes the stack - and with it the whole window/column
    layout - whenever the two pages differ in size. Reserve the max size
    across all pages instead so flipping Joint/Cartesian mode never moves
    anything else on screen."""

    def sizeHint(self):
        w = h = 0
        for i in range(self.count()):
            sh = self.widget(i).sizeHint()
            w, h = max(w, sh.width()), max(h, sh.height())
        return QSize(w, h)

    def minimumSizeHint(self):
        w = h = 0
        for i in range(self.count()):
            sh = self.widget(i).minimumSizeHint()
            w, h = max(w, sh.width()), max(h, sh.height())
        return QSize(w, h)


class JogModePanel(QGroupBox):
    """v1.6 single jog card: a Joint / Cartesian dropdown over a
    QStackedWidget holding both jog panels. Only the selected page is
    visible - and therefore clickable - so joint jog and Cartesian moves can
    never be driven at the same time. The shared Speed spin lives up here
    (joint jog sends it as Common_Speed %, Move-to-pose uses it as the
    MoveIt velocity-scaling factor; v2.6: the Cartesian jog instead paces
    itself from the panel's own TCP mm/s spin). mode_changed fires on every
    switch so
    JogController can force-release a still-held jog button (a hidden button
    never receives its mouse-release -> its D126 bit would stay latched)."""
    mode_changed = pyqtSignal(int)      # new QStackedWidget page index

    def __init__(self, joint_panel: 'JointJogPanel',
                 cart_panel: 'GoToPosePanel', bend_panel: 'BendPanel' = None,
                 parent=None):
        super().__init__("Jog Control", parent)
        v = QVBoxLayout(self)
        v.setContentsMargins(sx(5), sx(4), sx(5), sx(4))
        v.setSpacing(sx(3))
        top = QHBoxLayout()
        top.addWidget(QLabel("Mode:"))
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(["Joint jog", "Cartesian (Tool Tip)"])
        if bend_panel is not None:
            self.mode_combo.addItem("Bend (Pivot-Y)")
        top.addWidget(self.mode_combo)
        top.addWidget(QLabel("  Speed:"))
        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(1, 100)
        self.speed_spin.setValue(30)
        self.speed_spin.setSuffix(" %")
        top.addWidget(self.speed_spin)
        top.addStretch()
        v.addLayout(top)
        self.stack = _FixedSizeStack()
        self.stack.addWidget(joint_panel)
        self.stack.addWidget(cart_panel)
        if bend_panel is not None:
            self.stack.addWidget(bend_panel)
        v.addWidget(self.stack)
        self.mode_combo.currentIndexChanged.connect(self._on_mode)

    def _on_mode(self, idx):
        self.stack.setCurrentIndex(idx)
        self.mode_changed.emit(idx)


class JogController(QObject):
    """Owns the jog behaviour for both panels + the joint-jog settle timer.

    `main` (the MainWindow in gui_main.py) must provide:
      .plc (PlcServo | None), .node (GuiNode), ._follow, ._ct_mode,
      .status (QStatusBar), ._sync_sim_to_servo()
    """

    def __init__(self, main, joint_panel: JointJogPanel,
                 cart_panel: GoToPosePanel, speed_spin: QSpinBox,
                 bend_panel: 'BendPanel' = None):
        super().__init__(main)
        self.main = main
        self.joint_panel = joint_panel
        self.cart_panel = cart_panel
        self.bend_panel = bend_panel     # v2.9: sheet-metal bend (pivot-Y), optional
        self.speed_spin = speed_spin     # v1.6: shared spin on the JogModePanel
        self._jog_held = None            # (index, sign) of the currently-held joint jog, or None
        self._cart_abort = None          # v1.8: threading.Event of the active held-cart-jog, or None
        self._limit_notified = False     # v2.5: limit message shown for the current hold

        # v2.3: auto-extend a held line jog - when the planned line runs out
        # while the ± button is STILL held, immediately re-plan a fresh line
        # from the current pose so the hold feels endless.
        main.node.bridge.cart_jog_done.connect(self._on_session_done)

        joint_panel.jog_start.connect(self._jog_start)
        joint_panel.jog_stop.connect(self._jog_stop)
        cart_panel.move_pose.connect(self._move_pose)
        cart_panel.cart_start.connect(self._cart_start)
        cart_panel.cart_stop.connect(self._cart_stop)
        cart_panel.cart_step.connect(self._cart_step)
        if bend_panel is not None:
            bend_panel.bend_requested.connect(self._bend_begin)

    def release_held(self, *_):
        """v1.6: force-release any held joint-jog button. Wired to the mode
        dropdown - switching pages hides the held button, which then never
        receives its mouse-release, so without this the D126 bit would stay
        latched and the axis would jog until e-stop."""
        if self._jog_held is not None:
            idx, sign = self._jog_held
            self._jog_stop(idx, sign)
        elif self.main.plc is not None and self.main.plc.connected:
            self.main.plc.jog_stop()     # defensive: clear all D126 bits

    def abort_all(self):
        """set A: STOP / safe shutdown - tell the Cartesian jog worker to
        quit and forget every held button, so nothing re-starts behind the
        stop (no auto-extend, no re-plan). Only flips flags: thread-safe, no
        Modbus, no widgets - the caller (MainWindow._safe_stop) sends the
        actual stop + D126 clear through PlcServo.safe_stop()."""
        abort = self._cart_abort
        if abort is not None:
            abort.set()
        self._jog_held = None
        self.cart_panel._held = None         # kills tap/hold + auto-extend
        self.cart_panel._hold_token = None
        self.cart_panel._hold_active = False

    # ---- joint jog: continuous hold-to-jog via D126 (ladder sections 2/7/8/9) --
    def _jog_start(self, index, sign):
        """Joint jog button pressed: arm positioning mode, push the selected
        Speed% into Common_Speed (shared with point_move/CT, also read as
        JOG speed), then set ONE D126 bit and let the Simple Motion module
        run its own continuous accel-cruise motion in hardware - no PC-side
        re-triggering while held, so there is no per-tick decel-to-a-stop
        seam (that stutter was the whole reason this replaced the old
        repeated-point_move approach - see JOG_DECEL_GRACE_MS above).
        Blocked while Follow/CT own the axes (ladder's JOG Master Enable,
        section 8, excludes both)."""
        main = self.main
        if main.plc is None or not main.plc.connected:
            main.status.showMessage("Jog: PLC not connected", 3000)
            return
        if main._follow or main._ct_mode or self._cart_abort is not None:
            QMessageBox.warning(
                main, "Jog blocked",
                "AUTO (execute) mode - switch Mode to MANUAL before jogging\n"
                "(or wait for the in-flight Cartesian jog to finish)\n\n"
                "JOG (D126) is blocked by the ladder's JOG Master Enable "
                "while CT (M212) owns the axes.")
            return
        # set A: both refuse (False + last_error) on alarm / E-stop, and
        # jog_bit also while the stop latch is still active
        if not main.plc.arm_position():  # ensure Manual Mode + Servo ON, Follow off
            main.status.showMessage(f"Jog refused: {main.plc.last_error}", 6000)
            return
        main.plc.jog_speed(self.speed_spin.value())
        if not main.plc.jog_bit(index, sign, True):
            main.status.showMessage(
                f"Jog refused: {main.plc.last_error or 'D126 write failed'}", 6000)
            return
        self._jog_held = (index, sign)
        self._limit_notified = False     # v2.5: re-arm the limit announcement

    def _jog_stop(self, index, sign):
        """Joint jog button released: clear that D126 bit (the axis
        decelerates in hardware) and resync sim/RViz once the decel ramp
        has had time to finish - see JOG_DECEL_GRACE_MS."""
        main = self.main
        if main.plc is not None and main.plc.connected:
            # set B: the release write is what stops the axis - verify it.
            # One retry, then a full safe stop; if the link is really gone
            # the ladder's heartbeat watchdog stops the axis on its own.
            if not main.plc.jog_bit(index, sign, False):
                if not main.plc.jog_bit(index, sign, False):
                    ok = main.plc.safe_stop()
                    main.status.showMessage(
                        "⚠ Jog release write FAILED - "
                        + ("STOP sent instead" if ok else
                           "STOP failed too, PLC watchdog must stop the axis"),
                        10000)
        self._jog_held = None
        QTimer.singleShot(JOG_DECEL_GRACE_MS, main._sync_sim_to_servo)

    def notify_limits(self, model_deg6):
        """v2.5: fed the servo actuals from gui_main's status tick. The
        Simple Motion module stops an axis at its stroke limit purely in
        hardware, with no feedback bit - the button stays held and nothing
        happens, which reads as a hang. So while a joint-jog button is held,
        watch the held axis: the moment it parks within LIMIT_HIT_DEG of the
        limit it is jogging TOWARD, beep + announce it (once per hold)."""
        if self._jog_held is None:
            return
        idx, sign = self._jog_held
        lo, hi = JOINT_LIMITS_DEG[idx]
        v = model_deg6[idx]
        at = (v >= hi - LIMIT_HIT_DEG) if sign > 0 else (v <= lo + LIMIT_HIT_DEG)
        if at and not self._limit_notified:
            self._limit_notified = True
            lim = hi if sign > 0 else lo
            QApplication.beep()
            self.main.status.showMessage(
                f"⚠ {JN[idx]} at limit {lim:+.1f}° - axis stopped in hardware "
                f"(only {'−' if sign > 0 else '+'} jog possible)", 8000)
        elif not at:
            self._limit_notified = False    # jogged back off the stop

    # ---- v1.8/2.6: Cartesian jog (straight line -> one CT block) ------------
    def _cart_start(self, key, sign):
        """± button HELD past the tap threshold: smooth continuous line jog
        along world axis `key`; releasing the button STOPs it. Reaching the
        end of the planned line while still held auto-extends (see
        _on_session_done)."""
        self._cart_begin(key, sign, CARTJOG_MAX_DIST_M, CARTJOG_MAX_ROT_RAD,
                         "jog")

    def _cart_step(self, key, sign, step):
        """± button TAPPED: move exactly one step (`step` = METRES on x/y/z,
        DEGREES on rx/ry/rz - v2.6 separate dropdowns) as a tiny CT block
        that decelerates and stops at its own pattern-0 end - no STOP
        needed."""
        if key in ('x', 'y', 'z'):
            self._cart_begin(key, sign, float(step), CARTJOG_MAX_ROT_RAD,
                             f"step {step * 1000:g} mm")
        else:
            self._cart_begin(key, sign, CARTJOG_MAX_DIST_M,
                             math.radians(float(step)), f"step {step:g}°")

    def _cart_begin(self, key, sign, max_dist_m, max_rot_rad, label):
        """Shared head of hold-jog and step-tap: guards, then
        /compute_cartesian_path (async; continues in _on_cart_path). One
        session at a time (_cart_abort). v2.6: pacing comes from the panel's
        TCP Speed - nominal per-segment time = Cartesian waypoint spacing /
        requested mm/s (or the paired reorient °/s); ct_seg_times_cart then
        stretches any segment that would over-speed a joint."""
        main = self.main
        if main.plc is None or not main.plc.connected:
            main.status.showMessage("Cart jog: PLC not connected", 3000)
            return
        if main._follow or main._ct_mode or main._ct_running:
            main.status.showMessage(
                "Cart jog: AUTO mode or CT still running - switch to MANUAL / wait", 4000)
            return
        if self._cart_abort is not None:
            main.status.showMessage("Cart jog: wait for the previous step/jog to finish", 2000)
            return
        if key in ('x', 'y', 'z'):
            # MoveIt spaces the line evenly: ceil(dist/max_step) segments
            n = max(1, math.ceil(max_dist_m / CARTJOG_STEP_M - 1e-9))
            v_mms = self.cart_panel.jog_speed_mms()
            nominal_s = (max_dist_m / n) / (v_mms / 1000.0)
            step_rad = CARTJOG_STEP_RAD
            spd_lbl = f"{v_mms:g} mm/s"
        else:
            # we waypoint rotation ourselves: divide so the last waypoint
            # lands EXACTLY on max_rot (a 5° tap is 5°, not 2 x 2°)
            n = max(1, math.ceil(max_rot_rad / CARTJOG_STEP_RAD - 1e-9))
            step_rad = max_rot_rad / n
            rot_dps = self.cart_panel.jog_rot_dps()
            nominal_s = (step_rad * RAD2DEG) / rot_dps
            spd_lbl = f"{rot_dps:.1f} °/s"
        abort = threading.Event()
        self._cart_abort = abort
        # v2.4: World/Tool frame from the panel's COORD dropdown - read here
        # (Qt thread) so the worker/planner never touches widgets.
        frame = self.cart_panel.frame_combo.currentData()
        main.status.showMessage(
            f"Cart {label} {key}{'+' if sign > 0 else '−'} [{frame}] ({spd_lbl})", 3000)
        main.node.plan_cartesian_line(
            key, sign, CARTJOG_STEP_M, max_dist_m, step_rad, max_rot_rad,
            lambda ok, pts, msg, frac=0.0, a=abort, ns=nominal_s:
                self._on_cart_path(ok, pts, msg, ns, a),
            frame=frame)

    def _on_cart_path(self, ok, pts_rad, msg, nominal_s, abort):
        """Continuation of _cart_start - runs on the ROS executor thread (no
        Qt widget access; feedback via the cart_jog_done bridge signal)."""
        bridge = self.main.node.bridge
        if abort.is_set():                # released before the path arrived
            self._cart_abort = None
            bridge.cart_jog_done.emit(True, "released (before start)")
            return
        if not ok or len(pts_rad) < 2:
            self._cart_abort = None
            bridge.cart_jog_done.emit(False, msg or "no path")
            return
        start_deg = [p * RAD2DEG for p in pts_rad[0]]
        rest_deg = [[p * RAD2DEG for p in pt] for pt in pts_rad[1:]]
        # v2.6: constant TCP speed - every segment takes nominal_s unless a
        # joint would exceed the servo max; pct = the block's actual peak
        # joint speed as Speed%, kept in D112 for consistency
        seg_times, pct = ct_seg_times_cart(rest_deg, start_deg, nominal_s)
        # set C: a wide bend arc (plan_cartesian_pivot subdivides every
        # chord) or a path MoveIt returned denser than asked can exceed what
        # one CT block holds. ct_jog_stream refuses such a path now (it used
        # to cut it short and still report 'done'), so thin it here: the true
        # endpoint and the total time are kept, merged segments only get
        # slower, so `pct` stays a valid peak.
        rest_deg, seg_times = ct_downsample(rest_deg, seg_times)
        threading.Thread(
            target=self._cart_worker,
            args=(start_deg, rest_deg, seg_times, pct, abort, msg),
            daemon=True).start()

    def _cart_worker(self, start_deg, rest_deg, seg_times, pct, abort, path_msg):
        """Worker: blocking Modbus (arm + drip-feed CT + done-wait)."""
        main = self.main
        plc = main.plc
        bridge = main.node.bridge
        try:
            if plc is None or not plc.connected:
                bridge.cart_jog_done.emit(False, "PLC disconnected")
                return
            # set A: a re-press / auto-extend can land right behind the
            # STOP of the previous release - wait (bounded) for the ladder's
            # stop latch to clear instead of racing it into a refused start
            if not plc.wait_stopped(abort=abort):
                bridge.cart_jog_done.emit(
                    abort.is_set(),
                    "released" if abort.is_set() else
                    "start refused: PLC still stopping (stop latch)")
                return
            plc.jog_speed(int(round(max(1, pct))))   # keep D112 = the block's
                                                     # actual peak joint Speed%
            if not plc.arm_position():               # alarm / E-stop
                bridge.cart_jog_done.emit(False, "start refused: " + plc.last_error)
                return
            res = plc.ct_jog_stream(rest_deg, seg_times, start_deg, abort)
            if res == 'done':
                bridge.cart_jog_done.emit(True, f"line end reached ({path_msg})")
            elif res == 'aborted':
                bridge.cart_jog_done.emit(True, "released")
            elif res == 'timeout':
                bridge.cart_jog_done.emit(False, "servo never reached the target (CT timeout)")
            elif res == 'stopped':
                # set C: a point load failed while the block was running and
                # ct_jog_stream sent STOP - show which point and why (the
                # gate would only say "STOP latch active" now)
                bridge.cart_jog_done.emit(
                    False, "CT block stopped: "
                    + (plc.last_error or "point load failed"))
            else:
                # set C: show what PlcServo recorded first (target outside a
                # joint limit, Last_Reject code, no ack, ...), then the gate
                # conditions it does not name already
                why = plc.last_error
                ok, missing = plc.ct_arm_ready()
                parts = ([why] if why else []) + [m for m in missing if m not in why]
                bridge.cart_jog_done.emit(
                    False, "start refused: "
                    + ("; ".join(parts) or "handshake/load failed"))
        except Exception as e:            # noqa: BLE001 - surface any PLC error
            bridge.cart_jog_done.emit(False, str(e))
        finally:
            if plc is not None and plc.connected:
                plc.ct_owner(False)       # + slot-2 cleanse; section 23 cleanup
            self._cart_abort = None

    def _cart_stop(self):
        """± button released: STOP first (fastest reaction - ladder decel-
        stops all axes and clears the register bit itself), then flag the
        worker to quit loading/waiting."""
        main = self.main
        abort = self._cart_abort
        if abort is None:
            return
        if main.plc is not None and main.plc.connected:
            # set B: verify the STOP write; one retry (see _jog_stop)
            if not main.plc.stop() and not main.plc.stop():
                main.status.showMessage(
                    "⚠ Jog STOP write FAILED - PLC watchdog must stop the axes",
                    10000)
        abort.set()

    # ---- v2.3: auto-extend a held line jog --------------------------------
    def _on_session_done(self, ok, msg):
        """cart_jog_done arrives for every session end. If the session ended
        because the planned line RAN OUT while the ± button is still held
        (hold mode), chain a fresh line from the current pose - the hold then
        feels endless and only truly stops at reach/collision limits (where
        the new plan comes back empty -> ok=False -> no refire)."""
        if ok and self.cart_panel._hold_active and self.cart_panel._held is not None:
            QTimer.singleShot(120, self._extend_if_held)

    def _extend_if_held(self):
        panel = self.cart_panel
        if (panel._hold_active and panel._held is not None
                and self._cart_abort is None):
            self._cart_start(*panel._held)

    # ---- v2.9: sheet-metal bend = orbit around the die/bend line -----------
    def _bend_begin(self, req):
        """Bend pressed: snapshot the pivot from the current pose + offset and
        orbit link6 around it by the commanded angle. Same guards + CT worker
        path as the Cartesian jog (MANUAL, direct ct_jog_stream - no CT-Mode
        auto-arm); single-shot, so _on_session_done never auto-extends (the
        cart panel isn't holding). req = {offset[m], angle[rad], speed_dps}."""
        main = self.main
        if main.plc is None or not main.plc.connected:
            main.status.showMessage("Bend: PLC not connected", 3000)
            return
        if main._follow or main._ct_mode or main._ct_running:
            main.status.showMessage(
                "Bend: AUTO mode or CT still running - switch to MANUAL / wait", 4000)
            return
        if self._cart_abort is not None:
            main.status.showMessage("Bend: wait for the previous jog/step to finish", 2000)
            return
        angle = float(req['angle'])
        if abs(angle) < 1e-4:
            main.status.showMessage("Bend: bend angle = 0", 2000)
            return
        # waypoint every CARTJOG_STEP_RAD but land EXACTLY on the target angle
        total = abs(angle)
        n = max(1, math.ceil(total / CARTJOG_STEP_RAD - 1e-9))
        step_rad = total / n
        rot_dps = float(req['speed_dps'])
        nominal_s = (step_rad * RAD2DEG) / rot_dps
        abort = threading.Event()
        self._cart_abort = abort
        main.status.showMessage(
            f"Bend {angle * RAD2DEG:+.1f}° ({rot_dps:.1f} °/s)", 3000)
        main.node.plan_cartesian_pivot(
            req['offset'], angle, CARTJOG_STEP_M, step_rad,
            lambda ok, pts, msg, frac=0.0, a=abort, ns=nominal_s:
                self._on_cart_path(ok, pts, msg, ns, a))

    # ---- Go to absolute pose: type/nudge coordinates -> IK + MoveIt ---------
    def _move_pose(self, target):
        """v1.7: Cartesian jog now delivers to the ROBOT in one press, per the
        design flow (target -> IK -> RobotTrajectory -> PLC -> until reached):
        if a PLC is connected, ct_auto_arm() ticks CT-Mode + Auto-run for THIS
        move only - the plan this Move produces fires as a CT block, then
        gui_main unticks the boxes again on the CT result (or on a failed
        IK/plan), so the auto-armed state is one-shot, never left on.
        (Follow mode is left alone - it already streams the executing
        setpoints to the PLC by itself.)"""
        main = self.main
        # v2.0: in AUTO mode the whole jog card is locked out - Move to pose
        # is an operator (MANUAL) motion; AUTO runs RViz/program executes only.
        if main._ct_mode:
            main.status.showMessage(
                "AUTO mode: jog card locked - switch Mode to MANUAL first", 4000)
            return
        if main.plc is not None and main.plc.connected and not main._follow:
            if main._ct_running or self._cart_abort is not None:
                main.status.showMessage(
                    "Cartesian move: CT block/jog still running - wait, then retry", 4000)
                return
            if not main.ct_auto_arm():       # refused (e.g. Follow race)
                main.status.showMessage(
                    "Cartesian move: one-shot CT arm failed - check the PLC card", 5000)
                return
        vs = self.speed_spin.value() / 100.0
        main.node.move_tip_to_pose(target['pos'], target['euler'], vs)
