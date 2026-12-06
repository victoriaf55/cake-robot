"""Optional simulation demo reusing team waypoints; not the team drawing entry point."""

import copy
import math
import time

import rclpy
from geometry_msgs.msg import Pose
from cake_moveit.scripts.designs import DrawingArea, strokes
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
    node = Node("dispenser_design_simulation")
    node.declare_parameter("execute", False)
    node.declare_parameter("design", "circle")
    node.declare_parameter("center_x", 0.60)
    node.declare_parameter("center_y", 0.0)
    node.declare_parameter("cake_top_z", 0.0199)
    node.declare_parameter("drawing_radius_m", 0.1424)
    node.declare_parameter("nozzle_gap_m", 0.002)
    node.declare_parameter("clearance_m", 0.020)
    node.declare_parameter("dispense", False)
    node.declare_parameter("bead_diameter_m", 0.0025)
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


        get = lambda name: node.get_parameter(name).value
        area = DrawingArea(
            float(get("center_x")),
            float(get("center_y")),
            float(get("cake_top_z")),
            float(get("drawing_radius_m")),
        )
        gap = float(get("nozzle_gap_m"))
        clearance = float(get("clearance_m"))
        if not math.isfinite(clearance) or not 0 <= gap < clearance:
            raise ValueError("Clearance must exceed the nonnegative nozzle gap")

        paths = strokes(get("design"), area, gap=gap, segments=64)
        hover_z = area.top_z + clearance
        execute = bool(get("execute"))
        extrude = bool(get("dispense"))

        q = transform.transform.rotation
        qnorm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if qnorm <= 0 or 1 - 2*(q.x*q.x + q.y*q.y)/qnorm > -0.98:
            raise RuntimeError(
                "First run prepare_demo to point the nozzle downward"
            )

        if execute and extrude:
            if not stop_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError("Dispenser stop service unavailable")
            current = state[0]
            index = current.name.index("dispenser_plate_joint")
            remaining = model["stroke"] - current.position[index]
            length = sum(
                math.dist(a, b)
                for path in paths
                for a, b in zip(path, path[1:])
            )
            required = bead_area * length / model["area"]
            if remaining < required + 0.001:
                raise RuntimeError("Insufficient plate travel; retract first")

        if execute and not action.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory execution action unavailable")

        # Propagate planned states during a planning-only run.
        virtual_positions = dict(zip(state[0].name, state[0].position))

        def run_segment(targets, drawing):
            nonlocal goal_handle, finished

            dispensing[0] = False
            heartbeat()

            request = GetCartesianPath.Request()
            request.header.frame_id = "base_link"
            request.group_name = "arm"
            request.link_name = "dispenser_nozzle_tip"
            current = (
                dict(zip(state[0].name, state[0].position))
                if execute else virtual_positions
            )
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

            for point in targets:
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = point
                pose.orientation = copy.deepcopy(transform.transform.rotation)
                request.waypoints.append(pose)

            response = wait(node, client.call_async(request), 30.0)
            if response.error_code.val != 1 or response.fraction < 0.999999:
                raise RuntimeError(
                    f"Segment planning failed: {response.fraction:.1%}, "
                    f"code {response.error_code.val}"
                )

            trajectory = response.solution.joint_trajectory
            points = trajectory.points
            if not points:
                raise RuntimeError("Planner returned no trajectory points")

            virtual_positions.update(zip(
                trajectory.joint_names, points[-1].positions
            ))

            if len(points) < 2:
                return

            times = [
                p.time_from_start.sec + p.time_from_start.nanosec*1e-9
                for p in points
            ]
            if any(b <= a for a, b in zip(times, times[1:])):
                raise RuntimeError("Invalid trajectory timing")

            node.get_logger().info(
                f"{'DRAW' if drawing else 'TRAVEL'}: "
                f"{len(points)} points, {times[-1]:.2f} seconds"
            )
            if not execute:
                return

            finished = False
            goal_handle = None
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = response.solution
            goal_handle = wait(node, action.send_goal_async(goal), 10.0)
            if not goal_handle.accepted:
                raise RuntimeError("Trajectory rejected")

            try:
                dispensing[0] = drawing and extrude
                result_future = goal_handle.get_result_async()
                while rclpy.ok() and not result_future.done():
                    rclpy.spin_once(node, timeout_sec=0.1)

                if not result_future.done():
                    raise RuntimeError("Execution interrupted")

                outcome = result_future.result()
                finished = True
                if outcome.status != 4 or outcome.result.error_code.val != 1:
                    raise RuntimeError("Trajectory execution failed")
            finally:
                dispensing[0] = False
                heartbeat()
                if extrude and stop_client.service_is_ready():
                    reply = wait(
                        node, stop_client.call_async(Trigger.Request()), 3.0
                    )
                    if not reply.success:
                        raise RuntimeError("Dispenser stop was not acknowledged")

        for number, path in enumerate(paths, 1):
            node.get_logger().info(f"Stroke {number}/{len(paths)}")
            first, last = path[0], path[-1]

            run_segment([(first[0], first[1], hover_z)], False)
            run_segment([first], False)
            run_segment(path[1:], True)
            run_segment([(last[0], last[1], hover_z)], False)

        node.get_logger().info(
            "Design completed" if execute
            else "All design segments planned; no movement commanded"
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
