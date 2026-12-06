"""Interactive cake drawing with the mounted nozzle and simulated dispenser."""

import json
import math
import threading
import time

import rclpy
from cake_moveit.scripts.designs import DrawingArea, parse_design_choice, strokes
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from pymoveit2 import MoveIt2
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def wait_future(future, timeout):
    """Wait while a background executor services callbacks."""
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not future.done():
        raise RuntimeError("Request timed out")
    return future.result()


class DispenserDrawing(Node):
    """Plan or execute designs while coordinating simulated icing flow."""

    def __init__(self):
        super().__init__("dispenser_design_simulation")
        defaults = {
            "execute": False, "dispense": False, "interactive": False,
            "design": "circle", "geometry_source": "configured",
            "center_x": 0.60, "center_y": 0.0, "cake_top_z": 0.0199,
            "drawing_radius_m": 0.1424, "inset_m": 0.010,
            "detection_timeout_s": 10.0, "nozzle_gap_m": 0.002,
            "clearance_m": 0.020, "home_clearance_m": 0.050,
            "bead_diameter_m": 0.0025, "segments": 64,
            "auto_prepare": True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.execute_motion = bool(self.value("execute"))
        self.extrude = bool(self.value("dispense"))
        self.dispensing = False
        self.model = {}
        self.previous_sample = None
        self.held_speed = 0.0
        self.latest_detection = None
        self.detection_received = 0.0
        self.state = None
        self.goal_handle = None
        self.goal_finished = False
        self.virtual_positions = {}

        diameter = float(self.value("bead_diameter_m"))
        if not math.isfinite(diameter) or not 0 < diameter <= 0.010:
            raise ValueError("Bead diameter must be above 0 and at most 10 mm")
        self.bead_area = math.pi * diameter**2 / 4.0

        self.motor_pub = self.create_publisher(Float64, "/dispenser/motor_rpm", 10)
        self.stop_client = self.create_client(Trigger, "/dispenser/stop")
        self.create_timer(0.05, self.heartbeat)
        self.create_subscription(JointState, "/joint_states", self.receive_state, 10)
        self.create_subscription(String, "/cake_detection/result",
                                 self.receive_detection, 10)
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path")
        self.execute_action = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.moveit = MoveIt2(
            node=self,
            joint_names=[f"joint_{i}" for i in range(1, 7)],
            base_link_name="base_link",
            end_effector_name="dispenser_nozzle_tip",
            group_name="arm",
            callback_group=ReentrantCallbackGroup(),
        )
        self.moveit.max_velocity = 0.05
        self.moveit.max_acceleration = 0.05

    def value(self, name):
        return self.get_parameter(name).value

    def receive_state(self, message):
        self.state = message

    def receive_detection(self, message):
        try:
            self.latest_detection = json.loads(message.data)
            self.detection_received = time.monotonic()
        except (TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warn(f"Ignored invalid cake detection JSON: {exc}")

    def read_parameters(self, remote_node, names):
        client = self.create_client(GetParameters, f"/{remote_node}/get_parameters")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{remote_node} parameters unavailable")
        request = GetParameters.Request()
        request.names = names
        result = wait_future(client.call_async(request), 10.0)
        values = []
        for name, value in zip(names, result.values):
            number = (value.double_value if value.type == 3
                      else float(value.integer_value) if value.type == 2 else math.nan)
            if not math.isfinite(number) or number <= 0:
                raise RuntimeError(f"Invalid positive numeric parameter: {name}")
            values.append(number)
        return values

    def initialize(self):
        lead, ratio, maximum, stroke = self.read_parameters(
            "dispenser_motor", ["screw_lead_m_per_rev", "motor_to_screw_ratio",
                                "max_motor_rpm", "stroke_m"])
        effective_area, = self.read_parameters(
            "dispenser_flow", ["effective_area_m2"])
        self.model.update(lead=lead, ratio=ratio, max_rpm=maximum,
                          stroke=stroke, area=effective_area)
        if not self.cartesian_client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError("Cartesian planning service unavailable")
        if self.execute_motion:
            if not self.execute_action.wait_for_server(timeout_sec=10.0):
                raise RuntimeError("Trajectory execution action unavailable")
            if self.extrude and not self.stop_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError("Dispenser stop service unavailable")
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            try:
                self.buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time())
                if self.state is not None and self.moveit.compute_fk() is not None:
                    self.virtual_positions = dict(zip(
                        self.state.name, self.state.position))
                    return
            except TransformException:
                pass
            time.sleep(0.1)
        raise RuntimeError("Nozzle TF, joint state, or MoveIt state unavailable")

    def drawing_area(self):
        source = str(self.value("geometry_source")).lower()
        if source == "configured":
            return DrawingArea(float(self.value("center_x")),
                               float(self.value("center_y")),
                               float(self.value("cake_top_z")),
                               float(self.value("drawing_radius_m")))
        if source != "cv":
            raise ValueError("geometry_source must be configured or cv")
        started = time.monotonic()
        timeout = float(self.value("detection_timeout_s"))
        self.get_logger().info("Waiting for a fresh /cake_detection/result...")
        last_error = "no result received"
        while rclpy.ok() and time.monotonic() - started < timeout:
            if self.latest_detection is not None and self.detection_received >= started:
                try:
                    area = DrawingArea.detected(
                        self.latest_detection, float(self.value("inset_m")))
                    self.get_logger().info(
                        f"CV drawing area: center=({area.x:.3f}, {area.y:.3f}), "
                        f"top={area.top_z:.3f}, radius={area.radius:.3f} m")
                    return area
                except ValueError as exc:
                    last_error = str(exc)
            time.sleep(0.05)
        raise RuntimeError(f"No fresh valid cake detection arrived: {last_error}")

    @staticmethod
    def downward_pose(point):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = point
        pose.orientation.x = 1.0
        pose.orientation.w = 0.0
        return pose

    def prepare(self, home):
        if not bool(self.value("auto_prepare")):
            transform = self.buffer.lookup_transform(
                "base_link", "dispenser_nozzle_tip", Time())
            q = transform.transform.rotation
            norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
            if norm <= 0 or 1 - 2*(q.x*q.x + q.y*q.y)/norm > -0.98:
                raise RuntimeError("Nozzle is not pointed downward; enable auto_prepare")
            return
        self.get_logger().info("Planning shared nozzle home pose")
        trajectory = self.moveit.plan(
            pose=self.downward_pose(home), cartesian=False,
            max_step=0.001, cartesian_fraction_threshold=1.0)
        if trajectory is None:
            raise RuntimeError("Could not plan the downward nozzle home pose")
        joint_trajectory = trajectory.joint_trajectory
        if joint_trajectory.points:
            self.virtual_positions.update(zip(
                joint_trajectory.joint_names,
                joint_trajectory.points[-1].positions))
        if self.execute_motion:
            self.moveit.execute(trajectory)
            if not self.moveit.wait_until_executed():
                raise RuntimeError("Nozzle preparation failed")
            time.sleep(0.2)

    def heartbeat(self):
        command = 0.0
        if self.dispensing and self.model:
            try:
                transform = self.buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time())
                stamp = (transform.header.stamp.sec
                         + transform.header.stamp.nanosec * 1e-9)
                now = self.get_clock().now().nanoseconds * 1e-9
                p = transform.transform.translation
                position = (p.x, p.y, p.z)
                if 0.0 <= now - stamp <= 0.5:
                    if self.previous_sample is None:
                        self.held_speed = 0.0
                    elif stamp != self.previous_sample[0]:
                        dt = stamp - self.previous_sample[0]
                        speed = math.dist(position, self.previous_sample[1]) / dt \
                            if 0 < dt <= 0.5 else 0.0
                        self.held_speed = speed if 0.0001 <= speed <= 0.05 else 0.0
                    self.previous_sample = (stamp, position)
                    requested = (self.bead_area * self.held_speed * 60.0
                                 * self.model["ratio"]
                                 / (self.model["area"] * self.model["lead"]))
                    command = min(requested, self.model["max_rpm"])
                else:
                    self.previous_sample = None
                    self.held_speed = 0.0
            except TransformException:
                self.previous_sample = None
                self.held_speed = 0.0
        else:
            self.previous_sample = None
            self.held_speed = 0.0
        self.motor_pub.publish(Float64(data=float(command)))

    def stop_icing(self):
        self.dispensing = False
        self.heartbeat()
        if self.extrude and self.stop_client.service_is_ready():
            result = wait_future(
                self.stop_client.call_async(Trigger.Request()), 3.0)
            if not result.success:
                raise RuntimeError("Dispenser stop was not acknowledged")

    def run_segment(self, targets, drawing):
        self.stop_icing()
        if not targets:
            return
        request = GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.group_name = "arm"
        request.link_name = "dispenser_nozzle_tip"
        current = (dict(zip(self.state.name, self.state.position))
                   if self.execute_motion else self.virtual_positions)
        request.start_state.joint_state.name = list(current)
        request.start_state.joint_state.position = list(current.values())
        request.start_state.is_diff = True
        request.max_step = 0.001
        request.jump_threshold = 0.0
        request.revolute_jump_threshold = 0.2
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = 0.05
        request.max_acceleration_scaling_factor = 0.05
        request.cartesian_speed_limited_link = "dispenser_nozzle_tip"
        request.max_cartesian_speed = 0.005
        request.waypoints = [self.downward_pose(point) for point in targets]
        response = wait_future(
            self.cartesian_client.call_async(request), 30.0)
        if response.error_code.val != 1 or response.fraction < 0.999999:
            raise RuntimeError(
                f"Segment planning failed: {response.fraction:.1%}, "
                f"code {response.error_code.val}")
        trajectory = response.solution.joint_trajectory
        if not trajectory.points:
            raise RuntimeError("Planner returned no trajectory points")
        self.virtual_positions.update(zip(
            trajectory.joint_names, trajectory.points[-1].positions))
        if len(trajectory.points) < 2:
            return
        duration = trajectory.points[-1].time_from_start
        seconds = duration.sec + duration.nanosec * 1e-9
        self.get_logger().info(
            f"{'DRAW' if drawing else 'TRAVEL'}: "
            f"{len(trajectory.points)} points, {seconds:.2f} seconds")
        if not self.execute_motion:
            return
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        self.goal_finished = False
        self.goal_handle = wait_future(
            self.execute_action.send_goal_async(goal), 10.0)
        if not self.goal_handle.accepted:
            raise RuntimeError("Trajectory rejected")
        try:
            self.dispensing = drawing and self.extrude
            outcome = wait_future(self.goal_handle.get_result_async(), seconds + 30.0)
            self.goal_finished = True
            if outcome.status != 4 or outcome.result.error_code.val != 1:
                raise RuntimeError("Trajectory execution failed")
        finally:
            self.stop_icing()

    def check_icing_capacity(self, paths):
        if not (self.execute_motion and self.extrude):
            return
        index = self.state.name.index("dispenser_plate_joint")
        remaining = self.model["stroke"] - self.state.position[index]
        length = sum(math.dist(a, b) for path in paths
                     for a, b in zip(path, path[1:]))
        required = self.bead_area * length / self.model["area"]
        if remaining < required + 0.001:
            raise RuntimeError("Insufficient plate travel; retract first")

    def draw(self, design, area, home):
        gap = float(self.value("nozzle_gap_m"))
        clearance = float(self.value("clearance_m"))
        if not math.isfinite(clearance) or not 0 <= gap < clearance:
            raise ValueError("Clearance must exceed the nonnegative nozzle gap")
        paths = strokes(design, area, gap=gap,
                        segments=int(self.value("segments")))
        self.check_icing_capacity(paths)
        hover_z = area.top_z + clearance
        for number, path in enumerate(paths, 1):
            self.get_logger().info(f"Stroke {number}/{len(paths)}")
            first, last = path[0], path[-1]
            self.run_segment([(first[0], first[1], hover_z)], False)
            self.run_segment([first], False)
            self.run_segment(path[1:], True)
            self.run_segment([(last[0], last[1], hover_z)], False)
        self.run_segment([home], False)
        self.get_logger().info(
            f"{design} completed" if self.execute_motion
            else f"{design} planned; no movement commanded")

    def run(self):
        self.initialize()
        area = self.drawing_area()
        home = (area.x - area.radius, area.y,
                area.top_z + float(self.value("home_clearance_m")))
        self.prepare(home)
        if bool(self.value("interactive")):
            while rclpy.ok():
                try:
                    choice = parse_design_choice(input(
                        "Design [1 circle, 2 star, 3 smiley, n exit]: "))
                except ValueError as exc:
                    print(exc)
                    continue
                except EOFError:
                    break
                if choice is None:
                    break
                self.draw(choice, area, home)
        else:
            choice = parse_design_choice(str(self.value("design")))
            if choice is not None:
                self.draw(choice, area, home)

    def safe_shutdown(self):
        try:
            self.stop_icing()
        except Exception:
            pass
        if (self.goal_handle is not None and not self.goal_finished
                and rclpy.ok()):
            try:
                wait_future(self.goal_handle.cancel_goal_async(), 5.0)
            except Exception:
                pass


def main():
    rclpy.init()
    node = None
    executor = None
    thread = None
    try:
        node = DispenserDrawing()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.safe_shutdown()
        if executor is not None:
            executor.shutdown()
        if thread is not None:
            thread.join()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
