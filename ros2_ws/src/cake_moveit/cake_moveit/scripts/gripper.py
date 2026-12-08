"""Kinova Gen3 Lite gripper action client for holding the dispenser."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient


class DispenserGripper:
    """Close the standard Kinova gripper and leave its controller holding."""

    # Bind an action client to the Kinova gripper controller.
    def __init__(self, node, action_name):
        self.node = node
        self.client = ActionClient(node, GripperCommand, action_name)

    # Wait synchronously while the node's background executor handles callbacks.
    @staticmethod
    def _wait(future, timeout):
        deadline = time.monotonic() + timeout
        # Poll until the action completes, ROS stops, or the deadline expires.
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError('Gripper action timed out')
        return future.result()

    def close(self, position, max_effort, timeout):
        """Close once; the position controller continues holding afterward."""
        position = float(position)
        max_effort = float(max_effort)
        timeout = float(timeout)
        # Reject unsafe or nonsensical commands before contacting the controller.
        if not all(math.isfinite(v) for v in (position, max_effort, timeout)):
            raise ValueError('Gripper parameters must be finite')
        if not 0.0 <= position <= 1.0:
            raise ValueError('gripper_closed_position must be in [0, 1]')
        if max_effort <= 0.0 or timeout <= 0.0:
            raise ValueError('Gripper effort and timeout must be positive')
        if not self.client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('Kinova gripper action is unavailable')

        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = max_effort
        handle = self._wait(self.client.send_goal_async(goal), timeout)
        if not handle.accepted:
            raise RuntimeError('Kinova gripper rejected the close command')
        outcome = self._wait(handle.get_result_async(), timeout)
        result = outcome.result
        # A successful stall means the fingers are holding the dispenser securely.
        holding = bool(result.reached_goal or result.stalled)
        if outcome.status != GoalStatus.STATUS_SUCCEEDED or not holding:
            raise RuntimeError(
                'Gripper did not reach the close target or securely stall')
        state = 'stalled on the dispenser' if result.stalled else 'at target'
        self.node.get_logger().info(
            f'Gripper is holding ({state}; position={result.position:.3f}, '
            f'effort={result.effort:.3f}).')
        return True
