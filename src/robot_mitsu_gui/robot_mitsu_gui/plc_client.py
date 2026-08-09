"""Owns the Modbus/PLC connection from inside the GUI process (per user
request: the PLC side lives with the jog UI, not as a separate launch-time
node) and exposes it to the rest of ROS the same way modbus_moveit_action_driver
used to: publishes /joint_states and serves the FollowJointTrajectory action
that move_group's moveit_simple_controller_manager calls
('joint_trajectory_controller/follow_joint_trajectory').

Connecting/disconnecting and enabling motion are now runtime GUI actions
(buttons/checkboxes) instead of launch arguments, so real_robot.launch.py no
longer starts a modbus driver node at all - this node is it.
"""

import math
import threading

from PyQt5.QtCore import QObject, pyqtSignal

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory

from modbus_moveit_action_driver.Modbus_Robot import ModbusRobot, ModbusConfig, NUM_JOINTS

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


class PlcBridge(QObject):
    connection_changed = pyqtSignal(bool, str)   # connected, message
    plc_status = pyqtSignal(dict)                # servo/alarm/moving/backend
    follow_changed = pyqtSignal(bool)
    register_map = pyqtSignal(dict)              # raw register snapshot for the monitor table


class PlcClient(Node):
    def __init__(self):
        super().__init__('robot_mitsu_gui_plc_client')
        self.bridge = PlcBridge()
        self.rb: ModbusRobot | None = None
        self._follow_enabled = False
        self._lock = threading.Lock()

        self._js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self._js_timer = None
        self._reg_timer = None

        cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self, FollowJointTrajectory,
            'joint_trajectory_controller/follow_joint_trajectory',
            execute_callback=self._execute_trajectory,
            callback_group=cb_group,
        )

    # ---- connection management ------------------------------------------
    @property
    def connected(self):
        return self.rb is not None and self.rb.connected

    def connect_plc(self, ip, port, unit_id, sim):
        if self.rb is not None:
            self.disconnect_plc()

        cfg = ModbusConfig(ip=ip, port=port, unit_id=unit_id)
        rb = ModbusRobot(cfg, sim=sim)
        ok = rb.connect()
        if not ok:
            self.bridge.connection_changed.emit(False, rb.last_error or 'connect failed')
            return
        self.rb = rb
        self.bridge.connection_changed.emit(True, f'connected ({rb.backend})')

        # point 2: read current position immediately and publish it, don't
        # wait for the first timer tick
        self._publish_once()
        self._js_timer = self.create_timer(0.05, self._publish_once)   # 20 Hz
        # register-map monitor polls slower - it's just a diagnostics readout.
        # Both timers live in the node's default (mutually-exclusive) callback
        # group, so they never issue Modbus transactions concurrently with
        # each other; the ModbusRobot lock covers the action-server path.
        self._reg_timer = self.create_timer(0.25, self._poll_registers)  # 4 Hz

    def disconnect_plc(self):
        self.set_follow_enabled(False)
        for timer_attr in ('_js_timer', '_reg_timer'):
            t = getattr(self, timer_attr)
            if t is not None:
                t.cancel()
                setattr(self, timer_attr, None)
        self.bridge.register_map.emit({'connected': False})
        if self.rb is not None:
            try:
                self.rb.disconnect()
            except Exception:
                pass
        self.rb = None
        self.bridge.connection_changed.emit(False, 'disconnected')

    def set_follow_enabled(self, enabled: bool):
        with self._lock:
            self._follow_enabled = enabled
        if self.rb is not None and self.rb.connected:
            if enabled:
                # Same gate sequence the reference GUI uses before Follow will
                # actually drive the servos (Robot_newgui_v2_4.py ~L1290):
                #   1. clear any leftover D126 JOG bits, else M_JOG_Active
                #      blocks M_Follow_Active
                #   2. Manual Mode D124.4 - the PLC's Follow gate REQUIRES it;
                #      without this the streamed target positions are ignored
                #      and the robot never moves (even though we report OK)
                #   3. servo on, then arm Follow (D124.5 / M211)
                # The 20 Hz heartbeat in _publish_once then keeps the Follow
                # watchdog (M_HB_Alive) alive so it doesn't drop between jogs.
                self.rb.jog_stop()
                self.rb.mode(True)
                self.rb.servo(True)
                self.rb.follow_enable(True)
            else:
                self.rb.follow_enable(False)
        self.bridge.follow_changed.emit(enabled)

    # ---- direct PLC control (mirrors the reference GUI's ModbusPanel) -----
    # Enable Follow already sets servo+manual+follow as one gate sequence;
    # these standalone controls exist for diagnosis and manual recovery
    # (e.g. reset an alarm, drop servo without disconnecting).
    def servo(self, on: bool):
        if self.rb is not None and self.rb.connected:
            self.rb.servo(on)

    def manual_mode(self, on: bool):
        if self.rb is not None and self.rb.connected:
            self.rb.mode(on)

    def stop_motion(self):
        if self.rb is not None and self.rb.connected:
            self.rb.stop()

    def reset_alarm(self):
        if self.rb is not None and self.rb.connected:
            self.rb.reset_alarm()

    def apply_tuning(self, follow_max, kp):
        """Write Max_Follow_Speed_Pct (D128) and Kp_Follow (D130). The PLC
        only overrides its compiled defaults when these are > 0, so if Follow
        arms but the robot creeps/never moves, pushing e.g. 20% / 2.0 here is
        the first thing to try (same defaults the reference GUI applies)."""
        if self.rb is not None and self.rb.connected:
            self.rb.set_tuning(follow_max=follow_max, kp=kp)

    # ---- joint_states publishing -----------------------------------------
    def _publish_once(self):
        if self.rb is None:
            return

        # Keep the PLC Follow-mode watchdog (M_HB_Alive, watchdog ~500 ms) fed
        # while Follow is armed. stream_point() ticks it during a jog's motion,
        # but between jogs nothing streams, so without this the watchdog would
        # expire and Follow would silently drop - the next jog would then write
        # target registers the PLC ignores. 20 Hz gives a 10x margin.
        with self._lock:
            follow = self._follow_enabled
        if follow:
            self.rb.tick_heartbeat()

        st = self.rb.read_status()
        if not st:
            return

        # undo cfg.dir/cfg.offset (mirror of model_to_robot() applied on the
        # write side in stream_point/point_move) - without this, a dir=-1
        # joint's feedback comes back inverted even though outgoing commands
        # are correctly flipped.
        model_deg = self.rb.robot_to_model(st['actual_deg'])

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = [d * DEG2RAD for d in model_deg]
        self._js_pub.publish(msg)

        self.bridge.plc_status.emit({
            'servo_on': bool(st['status'] & (1 << 1)),
            'alarm': st['alarm'],
            'moving': st['moving'],
            'backend': self.rb.backend,
        })

    # ---- live PLC register-map monitor (read-only diagnostics) ----------
    def _poll_registers(self):
        if self.rb is None or not self.rb.connected:
            return
        cfg = self.rb.cfg
        # NT=12 target slots, NS=11 status slots (2 regs each); +D124 word.
        tregs = self.rb.read_regs(cfg.target_base, 12 * 2)
        sregs = self.rb.read_regs(cfg.status_base, 11 * 2)
        d124 = self.rb.read_word(cfg.cmd_bits_addr)
        self.bridge.register_map.emit({
            'connected': True,
            'target_base': cfg.target_base,
            'status_base': cfg.status_base,
            'cmd_bits_addr': cfg.cmd_bits_addr,
            'word_order': cfg.word_order,
            'tregs': tregs,
            'sregs': sregs,
            'd124': d124,
            # calibration info so the register table can also show the
            # corrected (logical/model-side) value next to the raw register
            'dir': list(cfg.dir),
            'offset': list(cfg.offset),
            'swap_j3_j5': cfg.swap_j3_j5,
        })

    # ---- FollowJointTrajectory action (move_group -> here -> PLC) --------
    def _execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        traj = goal_handle.request.trajectory

        with self._lock:
            follow_ok = self._follow_enabled
        if self.rb is None or not self.rb.connected or not follow_ok:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = 'PLC not connected or follow not enabled'
            goal_handle.abort()
            return result

        if not traj.points:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = 'empty trajectory'
            goal_handle.abort()
            return result

        try:
            idx = [traj.joint_names.index(n) for n in JOINT_NAMES]
        except ValueError as e:
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = str(e)
            goal_handle.abort()
            return result

        points = []
        for pt in traj.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            rad = [float(pt.positions[i]) for i in idx]
            points.append((t, rad))
        points.sort(key=lambda x: x[0])

        control_rate = 100.0
        rate = self.create_rate(control_rate)
        t0 = self.get_clock().now().nanoseconds

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                result.error_string = 'canceled'
                return result

            with self._lock:
                if not self._follow_enabled or self.rb is None or not self.rb.connected:
                    goal_handle.abort()
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    result.error_string = 'follow disabled / PLC disconnected mid-trajectory'
                    return result

            st = self.rb.read_status()
            if st and st.get('alarm'):
                goal_handle.abort()
                result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                result.error_string = f"PLC alarm {st['alarm']} during execution"
                return result

            now = self.get_clock().now().nanoseconds
            t = (now - t0) * 1e-9

            if t >= points[-1][0]:
                target = points[-1][1]
                self.rb.stream_point([q * RAD2DEG for q in target])
                break

            target = points[-1][1]
            for i in range(len(points) - 1):
                t_a, q_a = points[i]
                t_b, q_b = points[i + 1]
                if t_a <= t <= t_b:
                    a = 0.0 if t_b == t_a else (t - t_a) / (t_b - t_a)
                    target = [q_a[j] + a * (q_b[j] - q_a[j]) for j in range(NUM_JOINTS)]
                    break

            self.rb.stream_point([q * RAD2DEG for q in target])

            feedback = FollowJointTrajectory.Feedback()
            feedback.joint_names = list(JOINT_NAMES)
            feedback.desired.positions = list(target)
            feedback.actual.positions = [q * DEG2RAD for q in self.rb.read_status()['actual_deg']]
            goal_handle.publish_feedback(feedback)
            rate.sleep()

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        result.error_string = 'trajectory executed'
        return result
