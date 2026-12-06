"""Draw one design or an interactive series of designs on one cake."""

import argparse
import json
import math
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String

from cake_moveit.scripts.arm import ArmNode
from cake_moveit.scripts.cake_coordinates import CakeGeometry
from cake_moveit.scripts.designs import (
    DESIGNS, DrawingArea, parse_design_choice, strokes,
)
from cake_moveit.scripts.pen import PenClient
from cake_moveit.scripts.icing import SerialIcing
from cake_moveit.scripts.tool_transform import (
    dispenser_transform, end_effector_target,
)


class DrawDesign(ArmNode):
    """Fit one cake, then draw one or more designs in a shared session."""

    def __init__(self):
        super().__init__('draw_design')
        for name, value in vars(CakeGeometry()).items():
            self.declare_parameter(name, -1.0 if value is None else value)
        self.declare_parameter('visualize_pen', False)
        self.declare_parameter('detection_timeout', 10.0)
        self.declare_parameter('icing_backend', 'simulation')
        self.declare_parameter('serial_port', '')
        self.declare_parameter('plunger_speed_mm_s', 0.25)
        self.declare_parameter('tool_model', 'axial')
        self.declare_parameter('dispenser_xyz', [0.080, 0.0, 0.130])
        self.declare_parameter('dispenser_rpy', [0.0, -math.pi/2, 0.0])
        self.declare_parameter('nozzle_xyz', [0.00525, 0.0, 0.0])
        self.declare_parameter('tip_orientation', [1.0, 0.0, 0.0, 0.0])
        self.declare_parameter('dry_run_offset_m', 0.0)
        self.motor = None
        self.pen = PenClient(self) if self.get_parameter('visualize_pen').value else None
        self._detection = None
        self._icing = False
        self.geometry = None
        self.area = None
        self.home_tip = None
        self._at_home = False
        self.ee_to_tip = None
        self.active_goal = None
        self.icing_pub = self.create_publisher(Bool, '/icing/simulated_enabled', 10)
        self.create_timer(0.1, self.publish_icing)
        self.create_subscription(String, '/cake_detection/result', self.on_detection, 10)
        self.cartesian_client = self.create_client(
            GetCartesianPath, '/compute_cartesian_path')
        self.execute_action = ActionClient(
            self, ExecuteTrajectory, '/execute_trajectory')

    def on_detection(self, msg):
        """Retain receipt time; a draw waits for a new detection."""
        try:
            self._detection = (time.monotonic(), json.loads(msg.data))
        except (ValueError, TypeError):
            self._detection = None

    def publish_icing(self):
        """Publish simulation state only; this is not a motor command."""
        if rclpy.ok():
            self.icing_pub.publish(Bool(data=self._icing))

    def set_icing(self, enabled):
        """Command the motor, if selected, and update visualization on success."""
        motor_ok = self.motor is None or self.motor.set_enabled(enabled)
        if not motor_ok:
            self.get_logger().error(f'Icing motor failure: {self.motor.error}')
        self._icing = enabled and motor_ok
        self.publish_icing()
        pen_ok = True
        if self.pen is not None:
            pen_ok = self.pen.down() if self._icing else self.pen.up()
        if enabled and (not motor_ok or not pen_ok):
            if self.motor is not None:
                self.motor.set_enabled(False)
            self._icing = False
            self.publish_icing()
        self.get_logger().info('Icing requested ' + ('ON' if enabled else 'OFF'))
        return motor_ok and pen_ok

    def capture_area(self, source):
        """Capture configured or CV cake geometry once for this session."""
        values = {
            name: self.get_parameter(name).value for name in vars(CakeGeometry())
        }
        # ROS parameters cannot represent None; -1 is the declared sentinel.
        if values['nozzle_offset'] < 0:
            values['nozzle_offset'] = None
        self.geometry = CakeGeometry(**values)
        geometry = self.geometry
        area = DrawingArea.configured(geometry)
        if source == 'cv':
            started = time.monotonic()
            timeout = float(self.get_parameter('detection_timeout').value)
            if not 0 < timeout <= 120:
                raise ValueError('detection_timeout must be in (0, 120] seconds')
            error = 'No new metric detection received'
            while rclpy.ok() and time.monotonic() - started < timeout:
                snapshot = self._detection
                if snapshot is not None and snapshot[0] >= started:
                    try:
                        area = DrawingArea.detected(snapshot[1], geometry.inset)
                        break
                    except (ValueError, TypeError, KeyError) as exc:
                        error = str(exc)
                time.sleep(0.05)
            else:
                raise ValueError(f'CV timeout: {error}')
        if area.top_z <= geometry.tabletop_z:
            raise ValueError('Cake top must be above configured tabletop')
        self.area = area
        self.home_tip = (area.x, area.y, area.top_z + geometry.clearance)
        return area

    def prepare_session(self, source):
        """Capture geometry, prepare the scene, and reach the safe home hover."""
        area = self.capture_area(source)
        geometry = self.geometry
        backend = self.get_parameter('icing_backend').value
        if backend not in ('simulation', 'serial'):
            raise ValueError('icing_backend must be simulation or serial')
        if backend == 'serial':
            self.motor = SerialIcing.connect(self.get_parameter('serial_port').value)
            if not self.motor.set_rate(
                    self.get_parameter('plunger_speed_mm_s').value):
                raise OSError(f'Could not configure stepper rate: {self.motor.error}')
        tool_model = self.get_parameter('tool_model').value
        if tool_model not in ('axial', 'dispenser'):
            raise ValueError('tool_model must be axial or dispenser')
        if tool_model == 'dispenser':
            self.ee_to_tip = dispenser_transform(
                self.get_parameter('dispenser_xyz').value,
                self.get_parameter('dispenser_rpy').value,
                self.get_parameter('nozzle_xyz').value)
        if self.pen is not None and not self.pen.clear():
            return False
        self.moveit2.add_collision_box(
            id='table', size=(1.0, 1.0, 0.05),
            position=(0.0, 0.0, geometry.tabletop_z - 0.025),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0), frame_id='base_link')
        self.moveit2.add_collision_cylinder(
            id='detected_cake', height=geometry.cake_height,
            radius=area.radius + geometry.inset,
            position=(area.x, area.y, area.top_z - geometry.cake_height/2),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0), frame_id='base_link')
        time.sleep(0.5)
        self._at_home = self.move_tip(self.home_tip, cartesian=False)
        return self._at_home

    def move_tip(self, tip, cartesian):
        """Move the nozzle tip, stopping if serial motor communication failed."""
        if self.motor is not None and self.motor.error:
            self.get_logger().error(f'Icing motor failure: {self.motor.error}')
            return False
        target, orientation = self.tip_target(tip)
        success = self.move_to_pose(
            *target, cartesian=cartesian, attempts=1,
            orientation=orientation)
        return success and (self.motor is None or self.motor.error is None)

    def tip_target(self, tip):
        """Convert a desired nozzle position into MoveIt's end-effector pose."""
        offset = float(self.get_parameter('dry_run_offset_m').value)
        if not math.isfinite(offset) or not 0 <= offset <= 0.30:
            raise ValueError('dry_run_offset_m must be between 0 and 0.30 m')
        tip_position = (tip[0], tip[1], tip[2] + offset)
        if self.ee_to_tip is None:
            if self.geometry.nozzle_offset is None:
                raise ValueError('axial tool_model requires nozzle_offset')
            target = (tip_position[0], tip_position[1],
                      tip_position[2] + self.geometry.nozzle_offset)
            orientation = (0.0, 1.0, 0.0, 0.0)
        else:
            target, orientation = end_effector_target(
                tip_position,
                self.get_parameter('tip_orientation').value,
                self.ee_to_tip)
        return target, orientation

    @staticmethod
    def wait_future(future, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError('ROS request timed out')
        return future.result()

    def execute_tip_path(self, path):
        """Plan one continuous stroke, then extrude only during its execution."""
        if not path:
            return True
        if not self.cartesian_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Cartesian planning service is unavailable')
        if not self.execute_action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Trajectory execution action is unavailable')
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base_link'
        request.group_name = 'arm'
        request.link_name = 'end_effector_link'
        positions = self.joint_positions()
        if positions is None:
            raise RuntimeError('Current arm joint state is unavailable')
        request.start_state.joint_state.name = [f'joint_{i}' for i in range(1, 7)]
        request.start_state.joint_state.position = positions
        request.start_state.is_diff = True
        request.max_step = float(self.get_parameter('cartesian_max_step').value)
        request.jump_threshold = 0.0
        request.revolute_jump_threshold = 0.2
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = float(
            self.get_parameter('velocity_scaling').value)
        request.max_acceleration_scaling_factor = float(
            self.get_parameter('acceleration_scaling').value)
        for tip in path:
            target, orientation = self.tip_target(tip)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = target
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = orientation
            request.waypoints.append(pose)
        response = self.wait_future(
            self.cartesian_client.call_async(request), 30.0)
        if response.error_code.val != 1 or response.fraction < 0.999999:
            self.get_logger().error(
                f'Stroke planning failed: {response.fraction:.1%}, '
                f'code {response.error_code.val}')
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        if not self.set_icing(True):
            return False
        succeeded = False
        stopped = False
        try:
            goal_handle = self.wait_future(
                self.execute_action.send_goal_async(goal), 10.0)
            self.active_goal = goal_handle
            if not goal_handle.accepted:
                self.active_goal = None
                self.get_logger().error('Stroke trajectory was rejected')
            else:
                outcome = self.wait_future(goal_handle.get_result_async(), 300.0)
                succeeded = (outcome.status == 4
                             and outcome.result.error_code.val == 1)
                if not succeeded:
                    self.get_logger().error('Stroke trajectory execution failed')
                self.active_goal = None
        finally:
            stopped = self.set_icing(False)
        return (succeeded and stopped
                and (self.motor is None or self.motor.error is None))

    def cancel_active_stroke(self):
        """Cancel an executing Cartesian stroke before cleanup motion."""
        if self.active_goal is None:
            return True
        try:
            result = self.wait_future(
                self.active_goal.cancel_goal_async(), 5.0)
            return bool(result.goals_canceling)
        except Exception as exc:
            self.get_logger().error(f'Could not cancel active stroke: {exc}')
            return False
        finally:
            self.active_goal = None

    def draw(self, design):
        """Draw one selected design and return to the session home hover."""
        if self.area is None or self.geometry is None or self.home_tip is None:
            raise RuntimeError('Call prepare_session() before drawing')
        self._at_home = False
        paths = strokes(design, self.area, self.geometry.nozzle_gap,
                        self.geometry.segments)
        self.get_logger().info(
            f'{DESIGNS.get(design, design)}: {len(paths)} strokes; {self.area}')
        if not self.set_icing(False):
            return False
        hover_z = self.area.top_z + self.geometry.clearance
        for path in paths:
            first, last = path[0], path[-1]
            if not self.move_tip((first[0], first[1], hover_z), True):
                return False
            if not self.move_tip(first, True):
                return False
            if not self.execute_tip_path(path[1:]):
                return False
            if not self.move_tip((last[0], last[1], hover_z), True):
                return False
        self._at_home = self.move_tip(self.home_tip, cartesian=True)
        return self._at_home

    def return_home(self):
        """Leave icing off and return to the session home hover when possible."""
        icing_off = self.set_icing(False)
        if self._at_home or self.home_tip is None or self.geometry is None:
            return icing_off
        self._at_home = self.move_tip(self.home_tip, cartesian=True)
        return icing_off and self._at_home


def interactive_session(node):
    """Prompt until exit; stop the session if any selected design fails."""
    while rclpy.ok():
        try:
            choice = input('Design: [1] circle  [2] star  [3] smiley  [n] exit: ')
            design = parse_design_choice(choice)
        except EOFError:
            node.get_logger().info('Input closed; ending session.')
            return True
        except ValueError as exc:
            node.get_logger().warning(str(exc))
            continue
        if design is None:
            return True
        if not node.draw(design):
            node.get_logger().error('Drawing failed; ending session.')
            return False
    return False


def main():
    """Draw one CLI design or interactively select designs; CV is the default."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', nargs='?',
                        choices=list(DESIGNS) + list(DESIGNS.values()),
                        help='One design to draw, or omit for an interactive session')
    parser.add_argument('--source', choices=['cv', 'configured'], default='cv')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = DrawDesign()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    success = False
    try:
        if node.wait_until_ready() and node.prepare_session(args.source):
            if args.design is None:
                success = interactive_session(node)
            else:
                success = node.draw(parse_design_choice(args.design))
    except (ValueError, TypeError, OSError) as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        pass
    finally:
        # Keep the executor alive while the icing adapter acknowledges OFF.
        if rclpy.ok():
            cancelled = node.cancel_active_stroke()
            node.set_icing(False)
            if cancelled:
                node.return_home()
        if node.motor is not None:
            node.motor.close()
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.try_shutdown()
    if not success:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
