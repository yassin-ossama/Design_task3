
#!/usr/bin/env python3
"""Action server `/pick_and_place` (Lab 3)."""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_interfaces.action import PickAndPlace
from arm_control import kinematics as kin


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT = 'gripper_joint'

MOVING_TO_OBJECT = 0
GRIPPING = 1
MOVING_OBJECT = 2
DROPPING = 3


class _Abort(Exception):
    pass


class _Canceled(Exception):
    pass


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')

        # Parameters
        self.declare_parameter('tolerance_mm', 10.0)
        self.declare_parameter('joint_tolerance', 0.01)
        self.declare_parameter('move_time', 3.0)
        self.declare_parameter('move_timeout', 15.0)

        self.declare_parameter('gripper_open', 0.8)
        self.declare_parameter('gripper_closed', 0.0)
        self.declare_parameter('gripper_time', 1.0)
        self.declare_parameter('gripper_tolerance', 0.05)
        self.declare_parameter('gripper_timeout', 5.0)

        self.declare_parameter('feedback_rate', 10.0)
        self.declare_parameter('joint_state_timeout', 5.0)

        self._lock = threading.Lock()
        self._joints = {}
        self._busy = False
        self._last_q = None

        group = ReentrantCallbackGroup()

        self._traj_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            qos_profile_sensor_data,
            callback_group=group
        )

        self._server = ActionServer(
            self,
            PickAndPlace,
            'pick_and_place',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group
        )

        self.get_logger().info(
            'pick_and_place action server ready on /pick_and_place'
        )

    # ------------------------------------------------------------
    # Helpers

    def _p(self, name):
        return self.get_parameter(name).value

    def _on_joint_state(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos

    def _arm_positions(self):
        with self._lock:
            return [self._joints[n] for n in ARM_JOINTS]

    def _gripper_position(self):
        with self._lock:
            return self._joints.get(GRIPPER_JOINT)

    def _wait_for_joint_states(self):
        deadline = time.monotonic() + self._p('joint_state_timeout')

        while True:
            with self._lock:
                have_all = all(
                    n in self._joints
                    for n in ARM_JOINTS + [GRIPPER_JOINT]
                )

            if have_all:
                return

            if time.monotonic() > deadline:
                raise _Abort(
                    'no /joint_states received (is the simulation running?)'
                )

            time.sleep(0.05)

    def _publish_trajectory(self, q, gripper, duration):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS + [GRIPPER_JOINT]

        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q] + [float(gripper)]

        secs = int(duration)
        point.time_from_start = Duration(
            sec=secs,
            nanosec=int((duration - secs) * 1e9)
        )

        msg.points = [point]
        self._traj_pub.publish(msg)
        self._last_q = list(q)

    def _send_feedback(self, goal_handle, status, distance_mm):
        feedback = PickAndPlace.Feedback()
        feedback.status = int(status)
        feedback.distance = int(round(distance_mm))
        goal_handle.publish_feedback(feedback)

    def _check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            raise _Canceled()

    # ------------------------------------------------------------
    # Action callbacks

    def _on_goal(self, goal_request):
        with self._lock:
            if self._busy:
                self.get_logger().warn(
                    'Rejecting goal: another goal is still running'
                )
                return GoalResponse.REJECT

            self._busy = True

        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        self.get_logger().info('Cancel requested')
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        result = PickAndPlace.Result()

        try:
            self._run_sequence(goal_handle)

            goal_handle.succeed()
            result.success = True

            self.get_logger().info(
                'Pick-and-place finished: success'
            )

        except _Canceled:
            self._hold_position()
            goal_handle.canceled()
            result.success = False

            self.get_logger().info(
                'Goal canceled, arm holds its position'
            )

        except _Abort as exc:
            self.get_logger().error(f'Goal aborted: {exc}')
            goal_handle.abort()
            result.success = False

        except Exception as exc:
            self.get_logger().error(
                f'Unexpected error: {exc!r}'
            )
            goal_handle.abort()
            result.success = False

        finally:
            with self._lock:
                self._busy = False

        return result

    def _hold_position(self):
        try:
            gripper = self._gripper_position()

            self._publish_trajectory(
                self._arm_positions(),
                gripper if gripper is not None else 0.0,
                0.2
            )
        except KeyError:
            pass

    # ------------------------------------------------------------
    # Pick and place sequence

    def _run_sequence(self, goal_handle):

        pick = goal_handle.request.pick_pose.position
        drop = goal_handle.request.drop_pose.position

        pick_xyz = (pick.x, pick.y, pick.z)
        drop_xyz = (drop.x, drop.y, drop.z)

        opened = self._p('gripper_open')
        closed = self._p('gripper_closed')

        self._wait_for_joint_states()

        # Calculate IK for both poses
        q_pick = kin.ik(
            *pick_xyz,
            seed=self._arm_positions()
        )

        if q_pick is None:
            raise _Abort(
                f'pick_pose {pick_xyz} is unreachable'
            )

        q_drop = kin.ik(
            *drop_xyz,
            seed=q_pick
        )

        if q_drop is None:
            raise _Abort(
                f'drop_pose {drop_xyz} is unreachable'
            )

        for name, q in (('pick', q_pick), ('drop', q_drop)):
            if kin.is_singular(q):
                self.get_logger().warn(
                    f'{name} pose is close to a singularity'
                )

        # 1. Open gripper first
        self.get_logger().info('[0] opening gripper')

        self._gripper(
            goal_handle,
            MOVING_TO_OBJECT,
            opened
        )

        # 2. Move to pick position, one joint at a time
        self.get_logger().info(
            f'[0] moving to pick pose {pick_xyz}'
        )

        self._move(
            goal_handle,
            MOVING_TO_OBJECT,
            q_pick,
            pick_xyz
        )

        # 3. Close gripper
        self.get_logger().info('[1] gripping')

        self._gripper(
            goal_handle,
            GRIPPING,
            closed
        )

        # 4. Move to drop position, one joint at a time
        self.get_logger().info(
            f'[2] moving to drop pose {drop_xyz}'
        )

        self._move(
            goal_handle,
            MOVING_OBJECT,
            q_drop,
            drop_xyz
        )

        # 5. Open gripper
        self.get_logger().info('[3] dropping')

        self._gripper(
            goal_handle,
            DROPPING,
            opened
        )

    # ------------------------------------------------------------
    # Sequential arm joint movement

    def _move(self, goal_handle, status, q_target, xyz_target):

        tolerance = self._p('joint_tolerance')
        period = 1.0 / self._p('feedback_rate')

        for i, name in enumerate(ARM_JOINTS):

            self._check_cancel(goal_handle)

            # Read current positions
            q = self._arm_positions()

            # Change only the selected joint
            q[i] = q_target[i]

            self.get_logger().info(f'Moving {name}')

            # Keep gripper at its current position
            gripper = self._gripper_position()

            self._publish_trajectory(
                q,
                gripper,
                self._p('move_time')
            )

            deadline = time.monotonic() + self._p('move_timeout')

            # Wait for this joint to reach its target
            while True:

                self._check_cancel(goal_handle)

                current = self._arm_positions()

                tip = kin.fk(current)

                distance = kin.distance(
                    tip,
                    xyz_target
                ) * 1000.0

                self._send_feedback(
                    goal_handle,
                    status,
                    distance
                )

                if abs(current[i] - q_target[i]) <= tolerance:
                    self.get_logger().info(
                        f'{name} reached target'
                    )
                    break

                if time.monotonic() > deadline:
                    raise _Abort(
                        f'Timeout moving {name}'
                    )

                time.sleep(period)

        # Verify final end-effector position
        tip = kin.fk(self._arm_positions())

        distance = kin.distance(
            tip,
            xyz_target
        ) * 1000.0

        if distance > self._p('tolerance_mm'):
            raise _Abort(
                f'Final position error: {distance:.1f} mm'
            )

    # ------------------------------------------------------------
    # Gripper movement

    def _gripper(self, goal_handle, status, target):

        self._check_cancel(goal_handle)

        self._publish_trajectory(
            self._arm_positions(),
            target,
            self._p('gripper_time')
        )

        tolerance = self._p('gripper_tolerance')
        period = 1.0 / self._p('feedback_rate')

        deadline = time.monotonic() + self._p('gripper_timeout')

        while True:

            self._check_cancel(goal_handle)

            self._send_feedback(goal_handle, status, 0)

            pos = self._gripper_position()

            if pos is not None and abs(pos - target) <= tolerance:
                self.get_logger().info(
                    'Gripper reached target'
                )
                return

            if time.monotonic() > deadline:
                raise _Abort(
                    'timeout: the gripper did not reach its target'
                )

            time.sleep(period)


# ------------------------------------------------------------
# Main

def main(args=None):

    rclpy.init(args=args)

    node = PickAndPlaceServer()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
