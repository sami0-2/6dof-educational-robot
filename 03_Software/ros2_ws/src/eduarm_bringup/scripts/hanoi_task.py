#!/usr/bin/env python3
"""Tower of Hanoi in Gazebo: replay the MATLAB-planned task and check the tower.

    ros2 run eduarm_bringup hanoi_task.py       (with hanoi.launch.py running)

The plan is config/hanoi_task.json, written by matlab_sim/export_ros_task.m from
task_hanoi.m: the joint reference (DH angles = URDF joint angles) at 50 Hz, the
gripper command and which block is in the fingers. So Gazebo runs the same joint
path as the MATLAB simulation and the web simulator; Gazebo's own physics moves
the blocks.

How it runs:
  1. Detach every block (Gazebo's DetachableJoint attaches them all at start-up),
     open the fingers, move from home (straight up) to the plan's start pose.
  2. Cut the plan where the gripper closes or opens (the arm is at rest there,
     in a 'wait' step). Each piece goes to arm_controller as one
     FollowJointTrajectory goal (positions + velocities, splined at 1 kHz).
  3. Between pieces: close the fingers around the block, then attach it to link6
     (the hold); or detach it and open the fingers (the release).
  4. At the end, read where the blocks are (/model/block<i>/pose) and
     compare with the finished tower on spot C. Exit code 0 if every block is
     within 5 mm of its goal.
"""
import json
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from geometry_msgs.msg import Pose
from trajectory_msgs.msg import JointTrajectoryPoint

TOL_MM = 5.0
FINGER_GAP = 0.001   # m, fingers stop this far from the block faces (the joint holds it)


def duration(t):
    ns = int(round(t * 1e9))
    return Duration(sec=ns // 1000000000, nanosec=ns % 1000000000)


class Hanoi(Node):
    def __init__(self):
        super().__init__('hanoi_task')
        share = get_package_share_directory('eduarm_bringup')
        with open(os.path.join(share, 'config', 'hanoi_task.json')) as f:
            self.plan = json.load(f)
        self.joints = self.plan['joints']
        self.blocks = self.plan['blocks']
        self.client = ActionClient(self, FollowJointTrajectory,
                                   '/arm_controller/follow_joint_trajectory')
        self.fingers = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.attach = {}
        for i, b in enumerate(self.blocks, start=1):
            self.attach[i] = (self.create_publisher(Empty, f'/eduarm/block{i}/attach', 10),
                              self.create_publisher(Empty, f'/eduarm/block{i}/detach', 10))
        self.q = None
        self.poses = {}
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        for b in self.blocks:
            self.create_subscription(Pose, f'/model/{b["name"]}/pose',
                                     lambda msg, name=b['name']: self.on_pose(name, msg), 10)

    # ------------------------------------------------------------------ callbacks
    def on_state(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in self.joints):
            self.q = [d[j] for j in self.joints]

    def on_pose(self, name, msg):
        self.poses[name] = (msg.position.x, msg.position.y, msg.position.z)

    # ------------------------------------------------------------------ helpers
    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def set_fingers(self, travel):
        self.fingers.publish(Float64MultiArray(data=[travel, travel]))

    def send(self, times, positions, velocities, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joints
        velocities = list(velocities)
        velocities[-1] = [0.0] * len(self.joints)   # every piece ends at rest (JTC requires it)
        for t, q, qd in zip(times, positions, velocities):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=list(q), velocities=list(qd), time_from_start=duration(t)))
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            raise RuntimeError(f'{label}: goal rejected')
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        r = res.result().result
        if r.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'{label}: error {r.error_code} {r.error_string}')

    # ------------------------------------------------------------------ the task
    def run(self):
        P = self.plan
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('arm_controller is not running (start hanoi.launch.py)')
            return False
        while self.q is None or self.fingers.get_subscription_count() == 0:
            self.wait(0.2)
        moves = ' '.join(f"{m[0]}:{'ABC'[m[1] - 1]}{'ABC'[m[2] - 1]}" for m in P['moves'])
        self.get_logger().info(f'{len(self.blocks)} blocks, {len(P["moves"])} moves: {moves}')

        # 1. release everything, open, go to the start pose
        for _ in range(3):
            for _, det in self.attach.values():
                det.publish(Empty())
            self.wait(0.1)
        self.set_fingers(0.0)
        self.wait(1.0)
        t, q, qd = P['t'], P['q'], P['qd']
        self.send([4.0], [q[0]], [[0.0] * 6], 'to the start pose')

        # 2. pieces between gripper events
        grip, held = P['grip'], P['held']
        events = [k for k in range(1, len(t)) if (grip[k - 1] < 0.5) != (grip[k] < 0.5)]
        bounds = [0] + events + [len(t) - 1]
        open_half = P['tool']['openHalf']
        for n, (a, b) in enumerate(zip(bounds[:-1], bounds[1:])):
            idx = range(a + 1, b + 1)
            self.send([t[k] - t[a] for k in idx], [q[k] for k in idx], [qd[k] for k in idx],
                      f'piece {n + 1}/{len(bounds) - 1}')
            if b == len(t) - 1:
                break
            i = int(round(held[b]))
            blk = self.blocks[i - 1]
            if grip[b] >= 0.5:      # close on block i, then hold it
                self.set_fingers(open_half - (blk['size'][0] / 2 + FINGER_GAP))
                self.wait(0.4)
                self.attach[i][0].publish(Empty())
                self.get_logger().info(f't = {t[b]:5.1f} s  grip  {blk["name"]}')
            else:                   # let go of block i, open
                self.attach[i][1].publish(Empty())
                self.wait(0.2)
                self.set_fingers(0.0)
                self.get_logger().info(f't = {t[b]:5.1f} s  place {blk["name"]}')
            self.wait(0.3)

        # 3. where did the blocks end up?
        self.wait(2.0)
        ok = True
        for blk in self.blocks:
            p = self.poses.get(blk['name'])
            if p is None:
                self.get_logger().error(f'no pose for {blk["name"]} on /model/{blk["name"]}/pose')
                ok = False
                continue
            e = 1000 * math.dist(p, blk['goal'])
            ok &= e < TOL_MM
            self.get_logger().info('%s at (%.4f, %.4f, %.4f) m, %.2f mm from its place in the tower'
                                   % (blk['name'], *p, e))
        self.get_logger().info('Tower of Hanoi: %s' % ('SOLVED' if ok else 'FAILED'))
        return ok


def main():
    rclpy.init()
    node = Hanoi()
    try:
        ok = node.run()
    except RuntimeError as e:
        node.get_logger().error(str(e))
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
