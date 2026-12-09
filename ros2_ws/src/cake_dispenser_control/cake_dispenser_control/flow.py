"""Publish estimated m3/s and cumulative m3 from observed plate displacement."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from .deposition_model import FlowEstimator
from .dispense_gate import ForwardCommandGate


class DispenserFlow(Node):
    # Configure the displacement-to-volume model and subscribe to its inputs.
    def __init__(self):
        super().__init__('dispenser_flow')
        for name, value in {
            'effective_area_m2': 0.0001,
            'stroke_m': 0.057,
            'max_plate_speed_m_s': 0.005,
            'state_timeout_s': 0.5,
            'command_timeout_s': 0.5,
            'joint_name': 'dispenser_plate_joint',
        }.items():
            self.declare_parameter(name, value)
        get = lambda n: self.get_parameter(n).value
        self.model = FlowEstimator(get('effective_area_m2'), get('stroke_m'),
                                   get('max_plate_speed_m_s'), get('state_timeout_s'))
        self.joint = get('joint_name')
        self.gate = ForwardCommandGate(get('command_timeout_s'))
        self.last_received = None
        self.rate_pub = self.create_publisher(Float64, '/dispenser/flow_rate', 10)
        self.volume_pub = self.create_publisher(Float64, '/dispenser/volume', 10)
        self.create_subscription(Float64, '/dispenser/motor_rpm', self.motor_command, 10)
        self.create_subscription(JointState, '/dispenser/joint_states', self.state, 10)
        self.create_timer(0.1, self.watchdog)
        self.get_logger().warn(
            'Flow uses an UNCALIBRATED effective-area gain; no bag or pressure physics.')

    # Record whether a recent positive RPM command permits flow estimation.
    def motor_command(self, msg):
        stamp = self.get_clock().now().nanoseconds*1e-9
        self.gate.update(float(msg.data), stamp)

    # Publish instantaneous flow and cumulative deposited volume together.
    def publish(self, rate):
        self.rate_pub.publish(Float64(data=float(rate)))
        self.volume_pub.publish(Float64(data=float(self.model.total)))

    # Convert fresh plate displacement feedback into a gated flow estimate.
    def state(self, msg):
        if self.joint not in msg.name:
            return
        index = msg.name.index(self.joint)
        if index >= len(msg.position):
            return
        self.last_received = self.get_clock().now()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        start = self.model.previous[1] if self.model.previous else stamp
        now = self.get_clock().now().nanoseconds*1e-9
        enabled = self.gate.allows(start, stamp, now)
        _, rate = self.model.update(msg.position[index], stamp, enabled=enabled)
        self.publish(rate)

    # Publish zero and reset stale history when feedback stops arriving.
    def watchdog(self):
        if self.last_received is None:
            self.publish(0.0)
            return
        age = (self.get_clock().now()-self.last_received).nanoseconds*1e-9
        if age < 0 or age > self.model.timeout:
            self.model.previous = None
            self.publish(0.0)


# Run the flow estimator until ROS shutdown or a keyboard interrupt.
def main(args=None):
    rclpy.init(args=args)
    node = DispenserFlow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
