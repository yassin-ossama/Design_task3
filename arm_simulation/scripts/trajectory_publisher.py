#!/usr/bin/env python3
"""Publishes JointTrajectory messages to /arm_controller/joint_trajectory.

Examples:
  ros2 run arm_simulation trajectory_publisher.py
      -> loops through a demo sequence of poses

  ros2 run arm_simulation trajectory_publisher.py --ros-args \
      -p mode:=once -p positions:="[0.5, -0.3, 0.8, 0.0]" -p duration:=2.0
      -> sends one pose and exits
"""
import math

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']
LIMIT = 1.5708

DEMO_POSES = [
    [0.0, 0.0, 0.0, 0.0],
    [1.0, 0.5, -0.5, 0.3],
    [-1.0, -0.5, 0.8, -0.3],
    [0.5, 0.8, 0.5, 0.8],
    [0.0, 0.0, 0.0, 0.0],
]


def clamp(v):
    return max(-LIMIT, min(LIMIT, v))


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.declare_parameter('mode', 'demo')            # demo | once
        self.declare_parameter('positions', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('duration', 2.0)           # seconds per move

        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)

        self.mode = self.get_parameter('mode').value
        self.duration = float(self.get_parameter('duration').value)
        self.index = 0

        if self.mode == 'once':
            self.once_done = False
            self.timer = self.create_timer(1.0, self.send_once)
        else:
            self.timer = self.create_timer(self.duration + 1.0, self.send_next)

    def make_msg(self, positions):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [clamp(float(p)) for p in positions]
        secs = max(self.duration, 0.1)
        point.time_from_start = Duration(
            sec=int(secs), nanosec=int((secs % 1.0) * 1e9))
        msg.points = [point]
        return msg

    def send_once(self):
        # wait for a subscriber (the controller) before sending
        if self.pub.get_subscription_count() == 0:
            self.get_logger().info('Waiting for arm_controller...')
            return
        positions = list(self.get_parameter('positions').value)
        self.pub.publish(self.make_msg(positions))
        self.get_logger().info(f'Sent: {positions}')
        self.timer.cancel()
        raise SystemExit

    def send_next(self):
        pose = DEMO_POSES[self.index % len(DEMO_POSES)]
        self.pub.publish(self.make_msg(pose))
        self.get_logger().info(f'Pose {self.index % len(DEMO_POSES)}: {pose}')
        self.index += 1


def main():
    rclpy.init()
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
