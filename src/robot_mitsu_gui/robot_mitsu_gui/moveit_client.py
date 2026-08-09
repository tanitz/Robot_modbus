"""ROS2 node wrapping the MoveGroup action + compute_ik service + TF so the
Qt GUI can issue joint jogs and tool-tip (cartesian) jogs, both planned and
collision-checked by MoveIt (move_group), then executed through whatever
controller move_group is configured with (joint_trajectory_controller ->
modbus_moveit_action_driver for the real robot, per real_robot.launch.py).

Threading: this node is spun on a background thread (see gui_main.py). All
public jog_*() calls are non-blocking - callbacks come back on that same
background thread via a Qt signal (PyQt auto-queues cross-thread signal
delivery to the GUI thread, so slots connected to `bridge.jog_done` run
safely on the Qt main thread).
"""

import threading

import transforms3d

from PyQt5.QtCore import QObject, pyqtSignal

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, MotionPlanRequest, PlanningOptions,
    RobotState, PositionIKRequest,
)
from moveit_msgs.srv import GetPositionIK
from builtin_interfaces.msg import Duration as DurationMsg

try:
    from tf2_ros import Buffer, TransformListener
    HAS_TF2 = True
except ImportError:
    HAS_TF2 = False

GROUP_NAME = "arm_group"
BASE_FRAME = "world"
TIP_LINK = "link6"
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
# must match the <limit> values in robot_mitsu_szgh_2.urdf
JOINT_LIMITS = [
    (-3.2289, 3.2289),
    (-1.3265, 1.0472),
    (-3.8397, 2.3038),
    (-6.2832, 6.2832),
    (-2.1817, 2.1817),
    (-6.2832, 6.2832),
]


class Bridge(QObject):
    joint_state_updated = pyqtSignal(dict)          # {name: rad}
    # {'pos': [x,y,z] m, 'euler': [rx,ry,rz] rad} of TIP_LINK in BASE_FRAME
    tip_pose_updated = pyqtSignal(dict)
    jog_done = pyqtSignal(bool, str)                # success, message
    busy_changed = pyqtSignal(bool)
    move_group_ready = pyqtSignal(bool)


class MoveItClient(Node):
    def __init__(self):
        super().__init__('robot_mitsu_gui_moveit_client')
        self.bridge = Bridge()

        self._joint_pos = {}
        self._busy = False
        self._current_goal_handle = None
        self._lock = threading.Lock()

        self.create_subscription(JointState, 'joint_states', self._on_joint_state, 10)

        self._move_client = ActionClient(self, MoveGroup, 'move_action')
        self._ik_client = self.create_client(GetPositionIK, 'compute_ik')

        if HAS_TF2:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(0.2, self._publish_tip_pose)
        else:
            self.get_logger().warn('tf2_ros not available - cartesian jog disabled')

        self.create_timer(1.0, self._check_server_ready)

    # ---- state feedback ------------------------------------------------
    def _on_joint_state(self, msg: JointState):
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._joint_pos[n] = p
            snapshot = dict(self._joint_pos)
        self.bridge.joint_state_updated.emit(snapshot)

    def _publish_tip_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, TIP_LINK, rclpy.time.Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        # transforms3d wants (w, x, y, z); 'sxyz' = fixed-axis roll/pitch/yaw
        rx, ry, rz = transforms3d.euler.quat2euler([q.w, q.x, q.y, q.z], 'sxyz')
        self.bridge.tip_pose_updated.emit(
            {'pos': [t.x, t.y, t.z], 'euler': [rx, ry, rz]})

    def _check_server_ready(self):
        ready = self._move_client.server_is_ready()
        self.bridge.move_group_ready.emit(ready)

    def current_joint_positions(self):
        with self._lock:
            if len(self._joint_pos) < len(JOINT_NAMES):
                return None
            return [self._joint_pos[n] for n in JOINT_NAMES]

    def current_tip_pose(self):
        if not HAS_TF2:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, TIP_LINK, rclpy.time.Time())
        except Exception:
            return None
        return tf.transform

    # ---- busy guard: only one jog goal in flight at a time -------------
    def _try_start(self):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
        self.bridge.busy_changed.emit(True)
        return True

    def _finish(self, success, message):
        with self._lock:
            self._busy = False
        self.bridge.busy_changed.emit(False)
        self.bridge.jog_done.emit(success, message)

    # ---- program runner: move to an arbitrary/named joint-space target ---
    def move_to_joints(self, target_rad, velocity_scale=0.3):
        """Public entry point for the program panel - plans+executes a move
        to an explicit 6-joint target (radians), e.g. a taught step or the
        SRDF Home_pose/zero_pose. Same busy-guard/goal path as jog."""
        if not self._try_start():
            return
        if len(target_rad) != len(JOINT_NAMES):
            self._finish(False, 'target must have 6 joint values')
            return
        target = [max(lo, min(hi, v)) for v, (lo, hi) in zip(target_rad, JOINT_LIMITS)]
        self._send_joint_goal(target, velocity_scale)

    def cancel_current(self):
        gh = self._current_goal_handle
        if gh is not None:
            gh.cancel_goal_async()

    # ---- public jog API --------------------------------------------------
    def jog_joint(self, index: int, delta_rad: float, velocity_scale=0.2):
        if not self._try_start():
            return
        cur = self.current_joint_positions()
        if cur is None:
            self._finish(False, 'no joint_states received yet')
            return
        lo, hi = JOINT_LIMITS[index]
        target = list(cur)
        target[index] = max(lo, min(hi, target[index] + delta_rad))
        self._send_joint_goal(target, velocity_scale)

    def jog_cartesian(self, axis: str, delta: float, velocity_scale=0.2):
        """Jog the tool tip along/around one world axis. axis in
        {x,y,z} translates by `delta` metres; {rx,ry,rz} rotates by `delta`
        radians about that world axis. Solved with compute_ik (seeded at the
        current joints) then executed as a normal joint-space MoveGroup goal,
        so the move is collision-checked like every other jog."""
        if not self._try_start():
            return
        if not HAS_TF2:
            self._finish(False, 'tf2 not available')
            return
        cur = self.current_joint_positions()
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
            cur_q = [q.w, q.x, q.y, q.z]                      # transforms3d order
            ax = {'rx': [1, 0, 0], 'ry': [0, 1, 0], 'rz': [0, 0, 1]}[axis]
            dq = transforms3d.quaternions.axangle2quat(ax, delta)
            # world-frame rotation: pre-multiply the current orientation
            nw, nx, ny, nz = transforms3d.quaternions.qmult(dq, cur_q)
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

        future = self._ik_client.call_async(req)
        future.add_done_callback(lambda f: self._on_ik_result(f, velocity_scale))

    def _on_ik_result(self, future, velocity_scale):
        try:
            res = future.result()
        except Exception as e:
            self._finish(False, f'IK call failed: {e}')
            return
        if res.error_code.val != 1:  # moveit_msgs/MoveItErrorCodes.SUCCESS
            self._finish(False, f'IK failed (code {res.error_code.val}) - target unreachable')
            return
        name_to_pos = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        try:
            target = [name_to_pos[n] for n in JOINT_NAMES]
        except KeyError:
            self._finish(False, 'IK solution missing arm joints')
            return
        self._send_joint_goal(target, velocity_scale)

    # ---- shared: joint-space plan + execute via MoveGroup action --------
    def _send_joint_goal(self, target, velocity_scale):
        if not self._move_client.server_is_ready():
            self._finish(False, 'move_action server not available')
            return

        constraints = Constraints()
        for n, v in zip(JOINT_NAMES, target):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = v
            jc.tolerance_above = 0.001
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name = GROUP_NAME
        req.goal_constraints.append(constraints)
        req.num_planning_attempts = 3
        req.allowed_planning_time = 2.0
        req.max_velocity_scaling_factor = velocity_scale
        req.max_acceleration_scaling_factor = velocity_scale

        opts = PlanningOptions()
        opts.plan_only = False
        opts.replan = False
        opts.look_around = False

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = opts

        send_future = self._move_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._finish(False, 'goal rejected by move_group')
            return
        self._current_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    # moveit_msgs/MoveItErrorCodes values we can actually hit from this GUI,
    # with a hint pointing at the real cause - MoveGroup's result only carries
    # a numeric code, not the controller's error_string (e.g. plc_client.py's
    # "PLC not connected or follow not enabled"), so this is the closest we
    # can surface without a deeper architecture change.
    _ERROR_HINTS = {
        -4: "CONTROL_FAILED - the controller (plc_client.py) rejected "
            "execution. Check: Connected? MODE: REAL PLC? Enable Follow ticked?",
        -10: "START_STATE_IN_COLLISION",
        -12: "GOAL_IN_COLLISION",
        -31: "NO_IK_SOLUTION - target pose unreachable",
    }

    def _on_result(self, future):
        self._current_goal_handle = None
        result = future.result().result
        code = result.error_code.val
        ok = code == 1  # SUCCESS
        if ok:
            msg = 'ok'
        else:
            hint = self._ERROR_HINTS.get(code)
            msg = f'move_group error code {code}' + (f' ({hint})' if hint else '')
        self._finish(ok, msg)
