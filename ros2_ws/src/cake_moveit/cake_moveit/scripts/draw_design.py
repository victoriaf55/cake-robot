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
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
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
from cake_moveit.scripts.gripper import DispenserGripper
from cake_moveit.scripts.icing import SerialIcing
from cake_moveit.scripts.pen import PenClient
from cake_moveit.scripts.tool_transform import (
    compose, dispenser_transform, end_effector_target, quaternion_from_rpy,
)


class DrawDesign(ArmNode):
    """Fit one cake, then draw one or more designs in a shared session."""

    # Configure the complete CV, MoveIt, gripper, and icing-control session.
    def __init__(self):
        super().__init__('draw_design')
        # Declare every configurable cake-geometry field as a ROS parameter.
        for name, value in vars(CakeGeometry()).items():
            self.declare_parameter(name, -1.0 if value is None else value)
        self.declare_parameter('visualize_pen', False)
        self.declare_parameter('detection_timeout', 10.0)
        self.declare_parameter('icing_backend', 'simulation')
        self.declare_parameter('serial_port', '')
        self.declare_parameter('bead_diameter_m', 0.0025)
        self.declare_parameter('manage_scene', True)
        self.declare_parameter('plunger_speed_mm_s', 0.25)
        self.declare_parameter('tool_model', 'axial')
        self.declare_parameter('dispenser_xyz', [0.080, 0.0, 0.130])
        self.declare_parameter('dispenser_rpy', [0.0, -math.pi/2, 0.0])
        self.declare_parameter('nozzle_xyz', [0.00525, 0.0, 0.0])
        self.declare_parameter('tip_orientation', [1.0, 0.0, 0.0, 0.0])
        self.declare_parameter('dry_run_offset_m', 0.0)
        self.declare_parameter('grip_dispenser', False)
        self.declare_parameter(
            'gripper_action',
            '/gen3_lite_2f_gripper_controller/gripper_cmd')
        self.declare_parameter('gripper_closed_position', 0.8)
        self.declare_parameter('gripper_max_effort', 30.0)
        self.declare_parameter('gripper_timeout_s', 15.0)
        self.declare_parameter('confirm_gripper_ready', False)
        self.declare_parameter('camera_clear_pose_enabled', False)
        self.declare_parameter('camera_clear_joint_positions', [
            -0.0527, 0.3669, 2.59, -1.5359, -0.6988, -1.5189])
        self.declare_parameter('planning_attempts', 3)
        self.motor = None
        self.pen = PenClient(self) if self.get_parameter('visualize_pen').value else None
        self._detection = None
        self._icing = False
        self.geometry = None
        self.area = None
        self.home_tip = None
        self._at_home = False
        self.ee_to_tip = None
        self.gripper = None
        self.active_goal = None
        self.active_result = None
        self.pending_goal = None
        self.motion_in_progress = False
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

    def load_geometry(self, source='configured'):
        """Validate configured cake dimensions only in configured mode."""
        if source not in ('configured', 'cv'):
            raise ValueError('source must be configured or cv')
        if source == 'cv':
            # Validate the calibrated support plane, not placeholder cake sizes.
            tabletop_z = float(self.get_parameter('tabletop_z').value)
            if not math.isfinite(tabletop_z):
                raise ValueError('tabletop_z must be finite')
            self.geometry = None
            return None
        values = {
            name: self.get_parameter(name).value for name in vars(CakeGeometry())
        }
        if values['nozzle_offset'] < 0:
            values['nozzle_offset'] = None
        self.geometry = CakeGeometry(**values)
        return self.geometry

    def configure_tool(self):
        """Load the fixed transform from MoveIt's end effector to the nozzle."""
        tool_model = self.get_parameter('tool_model').value
        if tool_model not in ('axial', 'dispenser'):
            raise ValueError('tool_model must be axial or dispenser')
        if tool_model == 'dispenser':
            self.ee_to_tip = dispenser_transform(
                self.get_parameter('dispenser_xyz').value,
                self.get_parameter('dispenser_rpy').value,
                self.get_parameter('nozzle_xyz').value)

    def grip_dispenser(self):
        """Close the physical gripper before cake motion or motor operation."""
        if not self.get_parameter('grip_dispenser').value:
            return True
        self.gripper = DispenserGripper(
            self, self.get_parameter('gripper_action').value)
        return self.gripper.close(
            self.get_parameter('gripper_closed_position').value,
            self.get_parameter('gripper_max_effort').value,
            self.get_parameter('gripper_timeout_s').value)

    def wait_for_gripper_ready(self):
        """Require an explicit terminal confirmation before closing the gripper."""
        if (not self.get_parameter('grip_dispenser').value
                or not self.get_parameter('confirm_gripper_ready').value):
            return True
        prompt = (
            'Retract reached. Place the dispenser between the open fingers, '
            'then type ready to close the gripper (or n to stop): ')
        # Continue prompting until the user explicitly authorizes grip closure.
        while rclpy.ok():
            try:
                answer = input(prompt).strip().lower()
            except EOFError as exc:
                raise RuntimeError(
                    'Input closed before gripper confirmation') from exc
            if answer == 'ready':
                return True
            if answer in ('n', 'q', 'quit', 'exit'):
                raise RuntimeError('Stopped before closing the gripper')
            self.get_logger().warning("Type 'ready' to close or 'n' to stop.")
        return False

    def camera_clear_joints(self):
        """Return the configured retract pose in joint_1 through joint_6 order."""
        values = tuple(map(float, self.get_parameter(
            'camera_clear_joint_positions').value))
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            raise ValueError(
                'camera_clear_joint_positions must contain six finite radians')
        return values

    def move_camera_clear(self):
        """Reach the camera-clear retract pose using a free-space joint plan."""
        self.motion_in_progress = True
        success = self.move_to_joints(
            list(self.camera_clear_joints()), attempts=self.planning_attempts())
        self.motion_in_progress = not success
        return success

    def planning_attempts(self):
        """Return the configured number of MoveIt planning attempts."""
        attempts = self.get_parameter('planning_attempts').value
        if not isinstance(attempts, int) or not 1 <= attempts <= 20:
            raise ValueError('planning_attempts must be an integer in [1, 20]')
        return attempts

    def capture_area(self, source):
        """Use detected cake geometry in CV mode, without a configured fallback."""
        if source == 'configured':
            geometry = self.geometry or self.load_geometry(source)
            area = DrawingArea.configured(geometry)
        elif source == 'cv':
            started = time.monotonic()
            timeout = float(self.get_parameter('detection_timeout').value)
            if not 0 < timeout <= 120:
                raise ValueError('detection_timeout must be in (0, 120] seconds')
            error = 'No new metric detection received'
            # Wait for a detection received after this capture request began.
            while rclpy.ok() and time.monotonic() - started < timeout:
                snapshot = self._detection
                if snapshot is not None and snapshot[0] >= started:
                    try:
                        values = {
                            name: self.get_parameter(name).value
                            for name in vars(CakeGeometry())
                        }
                        area = DrawingArea.detected(snapshot[1], values['inset'])
                        # Replace every configured cake dimension BEFORE validation.
                        values['center_x'] = area.x
                        values['center_y'] = area.y
                        values['diameter'] = 2.0 * (area.radius + values['inset'])
                        values['cake_height'] = area.top_z - values['tabletop_z']
                        if values['nozzle_offset'] < 0:
                            values['nozzle_offset'] = None
                        geometry = CakeGeometry(**values)
                        break
                    except (ValueError, TypeError, KeyError) as exc:
                        error = str(exc)
                time.sleep(0.05)
            else:
                raise ValueError(f'CV timeout: {error}')
        else:
            raise ValueError('source must be configured or cv')
        if area.top_z <= geometry.tabletop_z:
            raise ValueError('Cake top must be above the calibrated tabletop')
        self.geometry = geometry
        self.area = area
        self.home_tip = (area.x, area.y, area.top_z + geometry.clearance)
        return area

    def attach_dispenser_collision(self):
        """Attach the CAD fixed-body envelope to the standard hardware arm model."""
        position, orientation = compose(
            (tuple(self.get_parameter('dispenser_xyz').value),
             quaternion_from_rpy(*self.get_parameter('dispenser_rpy').value)),
            ((-0.01375, 0.00025, 0.1126), (0.0, 0.0, 0.0, 1.0)),
        )
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = orientation
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.1055, 0.0555, 0.2252]
        attached = AttachedCollisionObject()
        attached.link_name = 'end_effector_link'
        attached.object.header.frame_id = 'end_effector_link'
        attached.object.id = 'dispenser_fixed_envelope'
        attached.object.operation = attached.object.ADD
        attached.object.primitives = [box]
        attached.object.primitive_poses = [pose]
        attached.touch_links = [
            'end_effector_link', 'gripper_base_link',
            'left_finger_prox_link', 'left_finger_dist_link',
            'right_finger_prox_link', 'right_finger_dist_link',
        ]
        client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError('Cannot attach dispenser: planning scene unavailable')
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            request.scene.robot_state.is_diff = True
            request.scene.robot_state.attached_collision_objects = [attached]
            response = self.wait_future(client.call_async(request), 10.0)
            if not response.success:
                raise RuntimeError('MoveIt did not accept dispenser collision geometry')
        finally:
            self.destroy_client(client)

    def prepare_session(self, source):
        """Capture geometry, prepare the scene, and reach the safe home hover."""
        geometry = self.load_geometry(source)
        self.configure_tool()
        backend = self.get_parameter('icing_backend').value
        if backend not in ('simulation', 'serial', 'dispenser'):
            raise ValueError('icing_backend must be simulation, serial or dispenser')
        if backend == 'dispenser' and self.ee_to_tip is None:
            raise ValueError('dispenser backend requires tool_model:=dispenser')
        if self.get_parameter('manage_scene').value:
            tabletop_z = float(self.get_parameter('tabletop_z').value)
            self.moveit2.add_collision_box(
                id='table', size=(1.0, 1.0, 0.05),
                position=(0.0, 0.0, tabletop_z - 0.025),
                quat_xyzw=(0.0, 0.0, 0.0, 1.0), frame_id='base_link')
            time.sleep(0.5)
        parked_for_camera = False
        if self.get_parameter('camera_clear_pose_enabled').value:
            self.get_logger().info(
                'Moving to joint-space retract before gripper confirmation.')
            if not self.move_camera_clear():
                raise RuntimeError('Could not reach the camera-clear pose')
            parked_for_camera = True
        if not self.wait_for_gripper_ready() or not self.grip_dispenser():
            return False
        # The Gazebo/MoveIt combined model already has dispenser geometry.
        # The course hardware model needs an attached envelope after gripping.
        if self.ee_to_tip is not None and backend != 'dispenser':
            self.attach_dispenser_collision()
        area = self.capture_area(source)
        geometry = self.geometry
        if backend == 'serial':
            self.motor = SerialIcing.connect(self.get_parameter('serial_port').value)
            if not self.motor.set_rate(
                    self.get_parameter('plunger_speed_mm_s').value):
                raise OSError(f'Could not configure stepper rate: {self.motor.error}')
        elif backend == 'dispenser':
            # Optional integration: no reverse package dependency is introduced.
            from cake_dispenser_control.dispenser_client import DispenserClient
            self.motor = DispenserClient(
                self, self.get_parameter('bead_diameter_m').value)
            self.motor.prepare()
        if self.pen is not None and not self.pen.clear():
            return False
        if self.get_parameter('manage_scene').value:
            self.moveit2.add_collision_cylinder(
                id='detected_cake', height=geometry.cake_height,
                radius=area.radius + geometry.inset,
                position=(area.x, area.y, area.top_z - geometry.cake_height/2),
                quat_xyzw=(0.0, 0.0, 0.0, 1.0), frame_id='base_link')
            time.sleep(0.5)
        self._at_home = parked_for_camera or self.move_home(cartesian=False)
        return self._at_home

    def move_tip(self, tip, cartesian, apply_dry_run=True):
        """Move the nozzle tip, stopping if serial motor communication failed."""
        if self.motor is not None and self.motor.error:
            self.get_logger().error(f'Icing motor failure: {self.motor.error}')
            return False
        target, orientation = self.tip_target(tip, apply_dry_run)
        self.motion_in_progress = True
        success = self.move_to_pose(
            *target, cartesian=cartesian, attempts=self.planning_attempts(),
            orientation=orientation)
        self.motion_in_progress = not success
        return success and (self.motor is None or self.motor.error is None)

    def move_home(self, cartesian):
        """Return to the joint retract, or the cake hover when it is disabled."""
        if self.get_parameter('camera_clear_pose_enabled').value:
            return self.move_camera_clear()
        return self.move_tip(self.home_tip, cartesian)

    def tip_target(self, tip, apply_dry_run=True):
        """Convert a desired nozzle position into MoveIt's end-effector pose."""
        offset = (float(self.get_parameter('dry_run_offset_m').value)
                  if apply_dry_run else 0.0)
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

    # Wait for a ROS future while enforcing timeout and motor health.
    def wait_future(self, future, timeout, check_motor=False):
        use_ros_time = (
            check_motor and self.get_parameter('use_sim_time').value
        )

        # Select simulated time only when monitoring simulated motor execution.
        def clock_now():
            if use_ros_time:
                return self.get_clock().now().nanoseconds * 1e-9
            return time.monotonic()

        start = clock_now()

        # Keep checking faults and timeout while the executor services the future.
        while rclpy.ok() and not future.done():
            if check_motor and self.motor is not None and self.motor.error:
                raise OSError(f'Icing motor failure: {self.motor.error}')

            elapsed = clock_now() - start

            if elapsed < 0:
                raise RuntimeError('Clock moved backward during execution')

            if elapsed >= timeout:
                clock_name = 'simulation' if use_ros_time else 'wall'
                raise RuntimeError(
                    f'ROS request timed out after '
                    f'{timeout:.1f} {clock_name} seconds'
                )

            time.sleep(0.01)

        if not future.done():
            raise RuntimeError('ROS shutdown while waiting for a request')

        return future.result()

    def wait_for_stroke_motion(self, positions, stamp, result_future, timeout=10.0):
        """Gate physical extrusion on fresh observed joint movement, not acceptance."""
        deadline = time.monotonic() + timeout
        # Do not start physical extrusion until fresh joint motion is observed.
        while rclpy.ok() and not result_future.done():
            if self.motor is not None and self.motor.error:
                raise OSError(f'Icing motor failure: {self.motor.error}')
            current = self.joint_positions()
            age = self.get_clock().now().nanoseconds * 1e-9 - self._joint_stamp
            if (current is not None and self._joint_stamp > stamp
                    and -0.05 <= age <= 0.5
                    and any(abs(a-b) > 1e-4 for a, b in zip(current, positions))):
                return True
            if time.monotonic() >= deadline:
                raise RuntimeError('No fresh arm movement confirmed; icing remains OFF')
            time.sleep(0.01)
        return False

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
        # Convert every nozzle waypoint into an end-effector waypoint.
        for tip in path:
            target, orientation = self.tip_target(tip)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = target
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = orientation
            request.waypoints.append(pose)
        response = None
        attempts = self.planning_attempts()
        # Retry Cartesian planning without moving or enabling icing on failure.
        for attempt in range(1, attempts + 1):
            candidate = self.wait_future(
                self.cartesian_client.call_async(request), 30.0)
            if (candidate.error_code.val == 1
                    and candidate.fraction >= 0.999999):
                response = candidate
                break
            self.get_logger().warning(
                f'Stroke planning attempt {attempt} of {attempts} failed: '
                f'{candidate.fraction:.1%}, code {candidate.error_code.val}')
        if response is None:
            self.get_logger().error(
                f'Stroke planning failed after {attempts} attempts')
            return False
        trajectory_points = response.solution.joint_trajectory.points
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                 for p in trajectory_points]
        if (len(times) < 2 or any(not math.isfinite(t) or t < 0 for t in times)
                or any(b <= a for a, b in zip(times, times[1:]))):
            raise RuntimeError('Stroke planner returned an empty or untimed trajectory')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        succeeded = False
        stopped = False
        extrusion_started = False
        try:
            # Retain the submission future: a timeout may still produce a goal.
            start_positions = self.joint_positions()
            start_stamp = self._joint_stamp
            self.pending_goal = self.execute_action.send_goal_async(goal)
            goal_handle = self.wait_future(self.pending_goal, 10.0)
            self.active_goal = goal_handle if goal_handle.accepted else None
            self.pending_goal = None
            if not goal_handle.accepted:
                self.get_logger().error('Stroke trajectory was rejected')
                return False
            self.active_result = goal_handle.get_result_async()
            # Simulation flow follows measured speed. Physical serial icing also
            # waits for fresh observed motion, since action acceptance can queue.
            moving = not self.active_result.done()
            if moving and self.get_parameter('icing_backend').value == 'serial':
                if start_positions is None:
                    raise RuntimeError('Current arm state unavailable before execution')
                moving = self.wait_for_stroke_motion(
                    start_positions, start_stamp, self.active_result)
            if moving:
                if not self.set_icing(True):
                    return False
                extrusion_started = True
            outcome = self.wait_future(
                self.active_result, max(30.0, times[-1] + 30.0), check_motor=True)
            succeeded = (outcome.status == 4
                         and outcome.result.error_code.val == 1
                         and extrusion_started)
            if outcome.status in (4, 5, 6):
                self.active_goal = None
                self.active_result = None
            if not succeeded:
                self.get_logger().error('Stroke trajectory execution failed')
        finally:
            stopped = self.set_icing(False)
        return (succeeded and stopped
                and (self.motor is None or self.motor.error is None))

    def cancel_active_stroke(self):
        """Confirm terminal action state before permitting any cleanup movement."""
        try:
            if self.pending_goal is not None:
                handle = self.wait_future(self.pending_goal, 5.0)
                self.active_goal = handle if handle.accepted else None
                self.pending_goal = None
                if self.active_goal is not None:
                    self.active_result = self.active_goal.get_result_async()
            if self.active_goal is None:
                return True
            if self.active_result is None:
                self.active_result = self.active_goal.get_result_async()
            if not self.active_result.done():
                self.wait_future(self.active_goal.cancel_goal_async(), 5.0)
            # A cancel acknowledgment is not proof that controllers stopped.
            outcome = self.wait_future(self.active_result, 5.0)
            if outcome.status not in (4, 5, 6):
                raise RuntimeError(f'Execution is not terminal: {outcome.status}')
            self.active_goal = None
            self.active_result = None
            return True
        except Exception as exc:
            self.get_logger().error(f'Execution stop not confirmed: {exc}')
            return False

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
        if self.get_parameter('icing_backend').value == 'dispenser':
            self.motor.check_travel(paths)
        hover_z = self.area.top_z + self.geometry.clearance
        # Draw each disconnected stroke with icing-off transfers between strokes.
        for path in paths:
            first, last = path[0], path[-1]
            # Transfers occur with icing off and use free-space planning. Only
            # the descent, drawing stroke, and lift require Cartesian motion.
            if not self.move_tip((first[0], first[1], hover_z), False):
                return False
            if not self.move_tip(first, True):
                return False
            if not self.execute_tip_path(path[1:]):
                return False
            if not self.move_tip((last[0], last[1], hover_z), True):
                return False
        self._at_home = self.move_home(cartesian=False)
        return self._at_home

    def return_home(self):
        """Leave icing off and return to the session home hover when possible."""
        icing_off = self.set_icing(False)
        if (not icing_off or self.motion_in_progress
                or (self.motor is not None and self.motor.error)):
            return False
        if self._at_home or self.home_tip is None or self.geometry is None:
            return icing_off
        self._at_home = self.move_home(cartesian=False)
        return icing_off and self._at_home


def interactive_session(node):
    """Prompt until exit; stop the session if any selected design fails."""
    # Return to the prompt after each successful design so drawings can overlay.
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

    # Convert operating-system termination signals into the normal safe cleanup.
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
    except (ValueError, TypeError, OSError, RuntimeError) as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        pass
    finally:
        # Keep the executor alive while the icing adapter acknowledges OFF.
        if rclpy.ok():
            icing_off = node.set_icing(False)
            cancelled = node.cancel_active_stroke()
            if cancelled and icing_off and not node.motion_in_progress:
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
