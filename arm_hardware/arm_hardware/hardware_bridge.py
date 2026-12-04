
import rclpy
from rclpy.node import Node

from trajectory_msgs.msg import JointTrajectory

import serial
import math


class HardwareBridge(Node):

    def __init__(self):
        super().__init__('hardware_bridge')

        self.serial_port = serial.Serial(
            '/dev/ttyUSB0',
            115200,
            timeout=1
        )

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4',
            'gripper_joint'
        ]

        self.subscription = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10
        )

        self.get_logger().info(
            'Five-joint hardware bridge started!'
        )

    def trajectory_callback(self, msg):

        if not msg.points:
            return

        try:
            indices = [
                msg.joint_names.index(name)
                for name in self.joint_names
            ]

        except ValueError as error:
            self.get_logger().warning(
                f'Joint not found: {error}'
            )
            return

        positions = msg.points[0].positions

        if len(positions) <= max(indices):
            return

        # Convert radians to degrees
        angles = [
            math.degrees(positions[index])
            for index in indices
        ]

        # Limit the four arm joints to -90 to +90 degrees
        for i in range(4):
            angles[i] = max(-90.0, min(90.0, angles[i]))

        # Limit gripper to 0 to 90 degrees
        angles[4] = max(0.0, min(90.0, angles[4]))

        # Round all angles
        angles = [round(angle) for angle in angles]

        # Send angles to ESP32
        message = ','.join(map(str, angles)) + '\n'

        self.serial_port.write(message.encode('utf-8'))

        self.get_logger().info(
            f'Sent to ESP32: {message.strip()}'
        )


def main(args=None):

    rclpy.init(args=args)

    hardware_bridge = HardwareBridge()

    try:
        rclpy.spin(hardware_bridge)

    except KeyboardInterrupt:
        pass

    finally:
        hardware_bridge.serial_port.close()
        hardware_bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
