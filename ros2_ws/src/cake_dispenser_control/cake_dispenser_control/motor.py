"""Ideal motor and screw motion model; no force or stall prediction."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger


class DispenserMotor(Node):
    # Initialize the ideal screw model and its ROS command/feedback interfaces.
    def __init__(self):
        super().__init__("dispenser_motor")

        defaults = {
            "screw_lead_m_per_rev": 0.008,
            "motor_to_screw_ratio": 1.0,
            "stroke_m": 0.057,
            "initial_position_m": 0.0,
            "max_motor_rpm": 37.5,
            "update_rate_hz": 50.0,
            "joint_name": "dispenser_plate_joint",
            "command_timeout_s": 0.5,
            "publish_controller_commands": False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        # Read one required finite numeric parameter.
        def number(name):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            return value

        self.lead = number("screw_lead_m_per_rev")
        self.ratio = number("motor_to_screw_ratio")
        self.stroke = number("stroke_m")
        self.position = number("initial_position_m")
        self.max_rpm = number("max_motor_rpm")
        self.timeout = number("command_timeout_s")
        rate = number("update_rate_hz")
        self.joint = self.get_parameter("joint_name").value

        if min(self.lead, self.ratio, self.stroke,
               self.max_rpm, self.timeout, rate) <= 0:
            raise ValueError("Lead, ratio, stroke, speed, timeout and rate must be positive")
        if not 0 <= self.position <= self.stroke:
            raise ValueError("Initial position must be within the stroke")

        self.command_publisher = None
        if self.get_parameter("publish_controller_commands").value:
            self.command_publisher = self.create_publisher(
                Float64MultiArray, "/dispenser_plate_controller/commands", 10
            )

        self.rpm = 0.0
        self.last_command = None
        self.previous_time = self.get_clock().now()

        self.publisher = self.create_publisher(
            JointState, "/dispenser/joint_states", 10
        )
        self.create_subscription(
            Float64, "/dispenser/motor_rpm", self.command, 10
        )
        self.create_service(Trigger, "/dispenser/stop", self.stop)
        self.create_timer(1.0 / rate, self.update)

        self.get_logger().info(
            "Motor ready. Publish RPM continuously; stale commands stop motion."
        )

    # Clamp a new RPM command to the configured motor limit.
    def command(self, message):
        requested = float(message.data)
        if not math.isfinite(requested):
            self.rpm = 0.0
            self.last_command = None
            self.get_logger().error("Nonfinite RPM rejected; motor stopped")
            return
        self.rpm = max(-self.max_rpm, min(self.max_rpm, requested))
        self.last_command = self.get_clock().now()

    # Stop motion immediately while retaining the current plate position.
    def stop(self, request, response):
        self.rpm = 0.0
        self.last_command = None
        response.success = True
        response.message = "Motor stopped; plate position retained"
        return response

    # Integrate RPM into screw displacement and publish the updated joint state.
    def update(self):
        now = self.get_clock().now()
        dt = (now - self.previous_time).nanoseconds * 1e-9
        self.previous_time = now

        # Stop on clock resets or long update gaps instead of jumping position.
        if dt < 0.0 or dt > self.timeout:
            self.rpm = 0.0
            self.last_command = None
            dt = 0.0

        if self.last_command is not None:
            age = (now - self.last_command).nanoseconds * 1e-9
            if age < 0.0 or age > self.timeout:
                self.rpm = 0.0
                self.last_command = None

        velocity = self.rpm * self.lead / (60.0 * self.ratio)
        target = self.position + velocity * dt
        self.position = max(0.0, min(self.stroke, target))

        if ((velocity > 0.0 and target >= self.stroke)
                or (velocity < 0.0 and target <= 0.0)):
            self.rpm = 0.0
            velocity = 0.0

        message = JointState()
        message.header.stamp = now.to_msg()
        message.name = [self.joint]
        message.position = [self.position]
        message.velocity = [velocity]
        self.publisher.publish(message)
        if self.command_publisher is not None:
            self.command_publisher.publish(
                Float64MultiArray(data=[float(self.position)])
            )


# Run the ideal motor node until ROS shutdown or a keyboard interrupt.
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DispenserMotor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
