#!/usr/bin/env python3
"""Send a demo joint trajectory to the arm and report how well it was followed.

    ros2 run eduarm_bringup demo_trajectory.py      (with sim.launch.py running)

The route: home (straight up) -> ready -> left -> right -> ready -> home, 4 s per
move. In ready/left/right the tool points straight down: for this arm, with
q4 = 0, tool pitch = q2 + q3 - q5 (see CLAUDE.md), so q5 = q2 + q3 - pi.
Angles are DH angles (q = 0 straight up), the same as in MATLAB.
"""
import math

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'joint{i}' for i in range(1, 7)]
STEP = 4.0  # s per move


def tool_down(q1, q2, q3, q6=0.0):
    return [q1, q2, q3, 0.0, q2 + q3 - math.pi, q6]


ROUTE = [
    ('ready', tool_down(0.0, 0.4, 1.6)),
    ('left', tool_down(1.2, 0.6, 1.3)),
    ('right', tool_down(-1.2, 0.2, 1.9, 0.8)),
    ('ready', tool_down(0.0, 0.4, 1.6)),
    ('home', [0.0] * 6),
]


class Demo(Node):
    def __init__(self):
        super().__init__('demo_trajectory')
        self.client = ActionClient(self, FollowJointTrajectory,
                                   '/arm_controller/follow_joint_trajectory')
        self.last = None
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)

    def on_state(self, msg):
        self.last = dict(zip(msg.name, msg.position))

    def run(self):
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error('arm_controller is not running (start sim.launch.py)')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for k, (_, q) in enumerate(ROUTE, start=1):
            t = k * STEP
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=q, velocities=[0.0] * 6,
                time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        self.get_logger().info(
            'Sending %d moves: %s' % (len(ROUTE), ' -> '.join(n for n, _ in ROUTE)))
        handle_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, handle_future)
        handle = handle_future.result()
        if not handle.accepted:
            self.get_logger().error('Goal rejected')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        ok = result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info('Result: %s %s' % (
            'SUCCESS' if ok else f'error {result.error_code}', result.error_string))
        for _ in range(10):                      # fresh joint state
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.last:
            err = max(abs(self.last[j] - v) for j, v in zip(JOINTS, ROUTE[-1][1]))
            self.get_logger().info('Final joint error: %.2e rad (max over joints)' % err)
        return ok


def main():
    rclpy.init()
    node = Demo()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
