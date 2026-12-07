"""Simulation circle with dispensing proportional to measured nozzle speed."""

import copy
import math
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def wait(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError("Request timed out")
    return future.result()


def main():
    rclpy.init()
    node = Node("dispenser_speed_circle_test")
    node.declare_parameter("execute", False)
    node.declare_parameter("dispense", False)
    node.declare_parameter("bead_diameter_m", 0.003)
    diameter = float(node.get_parameter("bead_diameter_m").value)
    if not math.isfinite(diameter) or not 0 < diameter <= 0.010:
        raise ValueError("Bead diameter must be above 0 and at most 10 mm")
    bead_area = math.pi * diameter**2 / 4.0
    model = {}
    previous_sample = [None]
    held_speed = [0.0]
    peak_rpm = [0.0]

    dispensing = [False]
    motor_pub = node.create_publisher(Float64, "/dispenser/motor_rpm", 10)
    stop_client = node.create_client(Trigger, "/dispenser/stop")

    def heartbeat():
        command = 0.0

        if dispensing[0] and model:
            try:
                tf = buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time()
                )
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                now = node.get_clock().now().nanoseconds * 1e-9
                p = tf.transform.translation
                position = (p.x, p.y, p.z)

                if 0.0 <= now - stamp <= 0.5:
                    previous = previous_sample[0]

                    if previous is None:
                        held_speed[0] = 0.0
                    elif stamp != previous[0]:
                        dt = stamp - previous[0]
                        distance = math.sqrt(sum(
                            (a - b)**2
                            for a, b in zip(position, previous[1])
                        ))
                        speed = distance / dt if 0 < dt <= 0.5 else 0.0
                        # Reject pose jumps and suppress stationary jitter.
                        held_speed[0] = (
                            speed if 0.0001 <= speed <= 0.05 else 0.0
                        )

                    previous_sample[0] = (stamp, position)

                    flow = bead_area * held_speed[0]
                    requested = (
                        flow * 60.0 * model["ratio"]
                        / (model["area"] * model["lead"])
                    )
                    command = min(requested, model["max_rpm"])

                    if requested > model["max_rpm"]:
                        node.get_logger().warn(
                            "RPM limit reached: target bead size cannot be maintained",
                            throttle_duration_sec=2.0,
                        )
                else:
                    previous_sample[0] = None
                    held_speed[0] = 0.0

            except TransformException:
                previous_sample[0] = None
                held_speed[0] = 0.0
        else:
            previous_sample[0] = None
            held_speed[0] = 0.0

        peak_rpm[0] = max(peak_rpm[0], command)
        motor_pub.publish(Float64(data=float(command)))

    motor_timer = node.create_timer(0.05, heartbeat)

    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state = [None]

    def receive_state(msg):
        state[0] = msg

    subscription = node.create_subscription(
        JointState, "/joint_states", receive_state, 10
    )
    client = node.create_client(GetCartesianPath, "/compute_cartesian_path")
    action = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
    goal_handle = None
    finished = False

    try:
        def read_parameters(remote_node, names):
            parameter_client = node.create_client(
                GetParameters, f"/{remote_node}/get_parameters"
            )
            if not parameter_client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f"{remote_node} parameters unavailable")
            query = GetParameters.Request()
            query.names = names
            result = wait(node, parameter_client.call_async(query), 10.0)
            values = []
            for name, value in zip(names, result.values):
                if value.type == 3:
                    number = value.double_value
                elif value.type == 2:
                    number = float(value.integer_value)
                else:
                    raise RuntimeError(f"Invalid numeric parameter: {name}")
                if not math.isfinite(number) or number <= 0:
                    raise RuntimeError(f"Parameter must be positive: {name}")
                values.append(number)
            return values

        lead, ratio, maximum, stroke = read_parameters(
            "dispenser_motor",
            ["screw_lead_m_per_rev", "motor_to_screw_ratio",
             "max_motor_rpm", "stroke_m"],
        )
        area, = read_parameters("dispenser_flow", ["effective_area_m2"])
        model.update(
            lead=lead, ratio=ratio, max_rpm=maximum, stroke=stroke, area=area
        )
        node.get_logger().info(
            f"Target bead diameter: {diameter * 1000:.1f} mm; "
            "RPM follows measured nozzle speed"
        )

        if not client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError("Cartesian planning service unavailable")

        deadline = time.monotonic() + 15.0
        transform = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                candidate = buffer.lookup_transform(
                    "base_link", "dispenser_nozzle_tip", Time()
                )
                if state[0] is not None:
                    transform = candidate
                    break
            except TransformException:
                pass

        if transform is None:
            raise RuntimeError("Nozzle transform or joint state unavailable")

        request = GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.group_name = "arm"
        request.link_name = "dispenser_nozzle_tip"
        request.start_state.joint_state.name = list(state[0].name)
        request.start_state.joint_state.position = list(state[0].position)
        request.start_state.is_diff = True
        request.max_step = 0.001
        request.jump_threshold = 0.0
        request.revolute_jump_threshold = 0.2
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = 0.05
        request.max_acceleration_scaling_factor = 0.05
        request.cartesian_speed_limited_link = "dispenser_nozzle_tip"
        request.max_cartesian_speed = 0.005

        start = transform.transform.translation
        radius = 0.010

        # Start exactly at the current nozzle position.
        # Circle center is 10 mm farther along base +X.
        for i in range(1, 65):
            angle = 2.0 * math.pi * i / 64
            pose = Pose()
            pose.position.x = start.x + radius * (1.0 - math.cos(angle))
            pose.position.y = start.y + radius * math.sin(angle)
            pose.position.z = start.z
            pose.orientation = copy.deepcopy(transform.transform.rotation)
            request.waypoints.append(pose)

        response = wait(node, client.call_async(request), 30.0)
        node.get_logger().info(
            f"Path fraction: {response.fraction:.1%}; "
            f"error code: {response.error_code.val}"
        )

        if response.error_code.val != 1 or response.fraction < 0.999999:
            raise RuntimeError("Full collision-checked circle was not planned")

        points = response.solution.joint_trajectory.points
        if len(points) < 2:
            raise RuntimeError("Trajectory contains too few points")

        times = [
            p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            for p in points
        ]
        if any(b <= a for a, b in zip(times, times[1:])):
            raise RuntimeError("Trajectory timing is not strictly increasing")

        node.get_logger().info(
            f"Circle planned: {len(points)} points, "
            f"{times[-1]:.2f} seconds"
        )

        if not node.get_parameter("execute").value:
            node.get_logger().info("Planning only; no movement or dispensing")
            return

        if not action.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory execution action unavailable")

        if node.get_parameter("dispense").value:
            if not stop_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError("Dispenser stop service unavailable")

            current = state[0]
            index = current.name.index("dispenser_plate_joint")
            remaining = model["stroke"] - current.position[index]

            # Expected plate travel for one complete circular bead.
            required = bead_area * (2.0 * math.pi * radius) / model["area"]
            if remaining < required + 0.001:
                raise RuntimeError("Not enough plate travel; retract before this test")

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        goal_handle = wait(node, action.send_goal_async(goal), 10.0)
        if not goal_handle.accepted:
            raise RuntimeError("Execution goal rejected")

        dispensing[0] = bool(node.get_parameter("dispense").value)
        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.1)

        if not result_future.done():
            raise RuntimeError("Execution interrupted")

        outcome = result_future.result()
        finished = True
        if outcome.status != 4 or outcome.result.error_code.val != 1:
            raise RuntimeError("Circle execution failed")

        node.get_logger().info(
            f"Circle completed; peak commanded RPM: {peak_rpm[0]:.2f}"
        )

    finally:
        dispensing[0] = False
        heartbeat()
        if rclpy.ok() and stop_client.service_is_ready():
            try:
                wait(node, stop_client.call_async(Trigger.Request()), 3.0)
            except Exception:
                pass

        if goal_handle is not None and not finished and rclpy.ok():
            try:
                wait(node, goal_handle.cancel_goal_async(), 5.0)
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
