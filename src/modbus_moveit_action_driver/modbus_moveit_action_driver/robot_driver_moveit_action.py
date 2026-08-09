#!/usr/bin/python3
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory

from .Modbus_Robot import ModbusRobot, ModbusConfig, NUM_JOINTS

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


def as_num_list(val, cast):
    if isinstance(val, str):
        val = val.replace('[', ' ').replace(']', ' ').replace(',', ' ').split()
    return [cast(x) for x in val]


class ModbusMoveItActionDriver(Node):
    def __init__(self):
        super().__init__('modbus_moveit_action_driver')

        p = self.declare_parameter
        self.ip = p('ip', '192.168.1.10').value
        self.port = int(p('port', 502).value)
        self.unit_id = int(p('unit_id', 1).value)
        self.sim = bool(p('sim', False).value)
        self.publish_rate = float(p('publish_rate', 50.0).value)
        self.control_rate = float(p('control_rate', 100.0).value)
        self.enable_follow = bool(p('enable_follow', False).value)

        self.joint_names = p(
            'joint_names',
            ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        ).value

        # J2/J3/J5 reversal is already applied via the <axis> sign in the URDF,
        # so no joints need reversing again at this layer by default.
        reverse = as_num_list(p('reverse_joints', '').value, int)
        offset_deg = as_num_list(p('offset_deg', '').value, float)

        rev_set = {int(j) - 1 for j in reverse if 1 <= int(j) <= NUM_JOINTS}
        self.vsign = [-1.0 if i in rev_set else 1.0 for i in range(NUM_JOINTS)]
        self.voff = [
            (offset_deg[i] if i < len(offset_deg) else 0.0) * DEG2RAD
            for i in range(NUM_JOINTS)
        ]

        cfg = ModbusConfig(
            ip=self.ip,
            port=self.port,
            unit_id=self.unit_id
        )

        self.rb = ModbusRobot(cfg, sim=self.sim)

        if not self.rb.connect():
            self.get_logger().error(
                f'Modbus connect failed: {self.rb.last_error}, backend={self.rb.backend}'
            )
        else:
            self.get_logger().info(
                f'Modbus connected: {self.ip}:{self.port}, sim={self.sim}, backend={self.rb.backend}'
            )

        self.actual_model_rad = [0.0] * NUM_JOINTS
        self.have_reading = False

        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)

        self.create_timer(1.0 / self.publish_rate, self.read_loop)

        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'joint_trajectory_controller/follow_joint_trajectory',
            self.execute_trajectory
        )

        if self.enable_follow:
            self.enable_streaming()
        else:
            self.get_logger().warn(
                'enable_follow=false: READ ONLY. MoveIt command will be rejected.'
            )

    def _model_to_urdf(self, model_rad):
        return [
            self.vsign[i] * model_rad[i] + self.voff[i]
            for i in range(NUM_JOINTS)
        ]

    def _urdf_to_model(self, urdf_rad):
        return [
            (urdf_rad[i] - self.voff[i]) / self.vsign[i]
            for i in range(NUM_JOINTS)
        ]

    def read_loop(self):
        st = self.rb.read_status()
        if not st:
            return

        model_deg = self.rb.robot_to_model(st['actual_deg'])
        self.actual_model_rad = [d * DEG2RAD for d in model_deg]
        self.have_reading = True

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = self._model_to_urdf(self.actual_model_rad)
        self.js_pub.publish(msg)

    def enable_streaming(self):
        self.rb.servo(True)
        self.rb.follow_enable(True)
        self.get_logger().warn(
            'STREAMING ENABLED: servo ON + PLC Follow mode. Robot can move.'
        )

    def execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        traj = goal_handle.request.trajectory

        if not self.enable_follow:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = 'enable_follow=false'
            goal_handle.abort()
            return result

        if not traj.points:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = 'empty trajectory'
            goal_handle.abort()
            return result

        try:
            idx = [traj.joint_names.index(n) for n in self.joint_names]
        except ValueError as e:
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = str(e)
            goal_handle.abort()
            return result

        self.rb.servo(True)
        self.rb.follow_enable(True)

        points = []
        for pt in traj.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            urdf = [float(pt.positions[i]) for i in idx]
            model = self._urdf_to_model(urdf)
            points.append((t, model))

        points.sort(key=lambda x: x[0])

        self.get_logger().info(
            f'MoveIt trajectory accepted: {len(points)} points, duration={points[-1][0]:.3f}s'
        )

        rate = self.create_rate(self.control_rate)
        t0 = self.get_clock().now().nanoseconds

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.get_logger().warn('MoveIt trajectory canceled')
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                result.error_string = 'canceled'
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
                    target = [
                        q_a[j] + a * (q_b[j] - q_a[j])
                        for j in range(NUM_JOINTS)
                    ]
                    break

            self.rb.stream_point([q * RAD2DEG for q in target])

            feedback = FollowJointTrajectory.Feedback()
            feedback.joint_names = list(self.joint_names)
            feedback.desired.positions = self._model_to_urdf(target)
            feedback.actual.positions = self._model_to_urdf(self.actual_model_rad)
            goal_handle.publish_feedback(feedback)

            rate.sleep()

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        result.error_string = 'trajectory executed'
        return result

    def destroy_node(self):
        try:
            self.rb.follow_enable(False)
            self.rb.disconnect()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = ModbusMoveItActionDriver()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
