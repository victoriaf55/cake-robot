"""3D frosting using volume and nozzle pose at matching simulation timestamps."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .stamped_volume import StampedVolumeHistory
from .dispense_gate import ForwardCommandGate
from .deposition_model import bead_triangles, blob_diameters, norm, profile, sub


class Frosting(Node):
    # Configure synchronized nozzle, plate, volume, and marker state.
    def __init__(self):
        super().__init__('frosting')
        defaults = {
            'reference_frame': 'world', 'nozzle_frame': 'dispenser_nozzle_tip',
            'profile': 'round', 'profile_samples': 24, 'star_points': 6,
            'star_inner_ratio': 0.6, 'min_segment_m': 0.00005,
            'max_segment_m': 0.03, 'input_timeout_s': 0.5,
            'max_markers': 1000, 'sample_rate_hz': 20.0,
            'plate_state_topic': '/joint_states',
            'plate_joint': 'dispenser_plate_joint',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda n: self.get_parameter(n).value
        self.frame, self.tip = get('reference_frame'), get('nozzle_frame')
        self.polygon = profile(get('profile'), get('profile_samples'),
                               get('star_points'), get('star_inner_ratio'))
        self.minimum, self.maximum = get('min_segment_m'), get('max_segment_m')
        self.timeout, self.limit = get('input_timeout_s'), get('max_markers')
        rate = get('sample_rate_hz')
        if not (0 < self.minimum < self.maximum and self.timeout > 0
                and self.limit > 0 and rate > 0):
            raise ValueError('Invalid frosting sampling or history settings')
        self.plate_joint = get('plate_joint')
        self.history = StampedVolumeHistory(
            self.remote_number('dispenser_flow', 'effective_area_m2'),
            self.remote_number('dispenser_motor', 'stroke_m'),
            self.remote_number('dispenser_flow', 'max_plate_speed_m_s'),
            self.timeout,
        )
        self.gate = ForwardCommandGate(
            self.remote_number('dispenser_motor', 'command_timeout_s'))
        self.last_tf_stamp = None
        self.history_generation = self.history.generation
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/dispenser/frosting', qos)
        self.create_subscription(Float64, '/dispenser/motor_rpm', self.motor_command, 10)
        self.create_subscription(JointState, get('plate_state_topic'), self.plate_state, 100)
        self.create_service(Trigger, '/dispenser/clear_frosting', self.clear)
        self.markers = []
        self.total = None
        self.consumed = None
        self.last_received = None
        self.previous = None
        self.previous_time = None
        self.blob = None
        self.blob_volume = 0.0
        self.warned_limit = False
        self.create_timer(1.0 / rate, self.sample)
        # A complete snapshot supports late RViz subscribers and history removal.
        self.create_timer(1.0, self.publish)
        self.get_logger().info(
            'Command-gated, timestamp-synchronized frosting ready')

    # Read one positive numeric parameter from a cooperating ROS node.
    def remote_number(self, remote_node, parameter):
        client = self.create_client(GetParameters, f'/{remote_node}/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=15.0):
                raise RuntimeError(f'Waiting for {remote_node}: parameter service unavailable')
            request = GetParameters.Request()
            request.names = [parameter]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done() or future.result() is None:
                raise RuntimeError(f'Cannot read {remote_node}/{parameter}')
            value = future.result().values[0]
            if value.type == 3:
                number = value.double_value
            elif value.type == 2:
                number = float(value.integer_value)
            else:
                raise ValueError(f'{parameter} must be numeric')
            if not math.isfinite(number) or number <= 0:
                raise ValueError(f'{parameter} must be finite and positive')
            return number
        finally:
            self.destroy_client(client)

    # Cache the newest RPM command for extrusion gating.
    def motor_command(self, msg):
        stamp = self.get_clock().now().nanoseconds*1e-9
        self.gate.update(float(msg.data), stamp)

    # Cache measured plate displacement with its simulation timestamp.
    def plate_state(self, msg):
        if self.plate_joint not in msg.name:
            return
        index = msg.name.index(self.plate_joint)
        if index >= len(msg.position):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        start = self.history.previous[0] if self.history.previous else stamp
        now = self.get_clock().now().nanoseconds*1e-9
        enabled = self.gate.allows(start, stamp, now)
        if self.history.append(stamp, msg.position[index], enabled=enabled):
            self.last_received = self.get_clock().now()

    # Build one visualization marker for the current bead sample.
    def marker(self, kind):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'frosting'
        m.id = len(self.markers)
        m.type = kind
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.86, 0.66, 1.0
        self.markers.append(m)
        return m

    # Publish pending markers and periodic complete-history snapshots.
    def publish(self):
        # DELETEALL is restricted operationally to this dedicated topic.
        delete = Marker()
        delete.action = Marker.DELETEALL
        self.publisher.publish(MarkerArray(markers=[delete] + self.markers))

    # Clear rendered frosting without changing simulated dispenser state.
    def clear(self, request, response):
        self.markers.clear()
        self.consumed = None
        self.previous = None
        self.blob = None
        self.blob_volume = 0.0
        self.warned_limit = False
        self.publish()
        response.success = True
        response.message = 'Visual frosting cleared; plate and flow total unchanged'
        return response

    # Calculate the volume interval for one rendered frosting sample.
    def drop_interval(self):
        # Never draw material later across a missing-TF or stale-input interval.
        self.consumed = None
        self.previous = None
        self.blob = None

    # Sample synchronized motion and volume to append frosting geometry.
    def sample(self):
        now = self.get_clock().now()
        if self.previous_time is not None:
            dt = (now-self.previous_time).nanoseconds*1e-9
            if dt < 0 or dt > self.timeout:
                self.drop_interval()
        self.previous_time = now
        if self.last_received is None:
            return
        age = (now-self.last_received).nanoseconds*1e-9
        if age < 0 or age > self.timeout:
            self.drop_interval()
            return
        try:
            transform = self.buffer.lookup_transform(self.frame, self.tip, Time())
        except TransformException:
            self.drop_interval()
            self.get_logger().warn('Waiting for nozzle TF', throttle_duration_sec=5.0)
            return
        tf_stamp = Time.from_msg(transform.header.stamp)
        stamp = tf_stamp.nanoseconds*1e-9
        if self.history_generation != self.history.generation:
            self.drop_interval()
            self.last_tf_stamp = None
            self.history_generation = self.history.generation
        if self.last_tf_stamp is not None:
            if stamp == self.last_tf_stamp:
                return
            if stamp < self.last_tf_stamp:
                self.drop_interval()
                self.last_tf_stamp = None
        # This renderer follows a dynamic arm TF chain; static-only TF has no
        # comparable joint timestamp and is not used for deposition.
        if tf_stamp.nanoseconds == 0:
            return
        if tf_stamp.nanoseconds != 0:
            age = (now-tf_stamp).nanoseconds*1e-9
            if age < -0.05 or age > self.timeout:
                self.drop_interval()
                return
        # Use volume interpolated at exactly the common nozzle TF timestamp.
        # Wait for plate data to bracket it instead of using arrival-time values.
        synchronized_total = self.history.at(stamp)
        if synchronized_total is None:
            return
        self.total = synchronized_total
        self.last_tf_stamp = stamp
        t, q = transform.transform.translation, transform.transform.rotation
        position = (t.x, t.y, t.z)
        quaternion = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in position + quaternion):
            self.drop_interval()
            return
        if self.previous is None or self.consumed is None:
            self.previous, self.consumed = position, self.total
            return
        volume = max(0.0, self.total-self.consumed)
        self.consumed = self.total
        distance = norm(sub(position, self.previous))
        if distance > self.maximum:
            self.previous = position
            self.blob = None
            self.get_logger().warn('Nozzle jump: deposition interval skipped',
                                   throttle_duration_sec=5.0)
            return
        if volume <= 0:
            # Track travel without drawing a bridge when dispensing resumes.
            self.previous = position
            self.blob = None
            return
        if len(self.markers) >= self.limit and (self.blob is None or distance >= self.minimum):
            if not self.warned_limit:
                self.get_logger().warn('Frosting history full; clear it to resume visualization')
                self.warned_limit = True
            self.previous = position
            return
        if distance < self.minimum:
            # Avoid Q/v singularity. Render a volume-matched, nozzle-oriented dot.
            if self.blob is None:
                self.blob = self.marker(Marker.SPHERE)
                self.blob.pose.position.x = position[0]
                self.blob.pose.position.y = position[1]
                self.blob.pose.position.z = position[2]
                self.blob.pose.orientation = q
                self.blob_volume = 0.0
            self.blob_volume += volume
            sizes = blob_diameters(self.blob_volume)
            self.blob.scale.x, self.blob.scale.y, self.blob.scale.z = sizes
        else:
            m = self.marker(Marker.TRIANGLE_LIST)
            vertices = bead_triangles(self.previous, position, quaternion,
                                      volume, self.polygon)
            m.points = [Point(x=float(x), y=float(y), z=float(z))
                        for x, y, z in vertices]
            self.blob = None
        self.previous = position
        changed = self.blob if self.blob is not None else self.markers[-1]
        self.publisher.publish(MarkerArray(markers=[changed]))


# Run the frosting renderer until ROS shutdown or a keyboard interrupt.
def main(args=None):
    rclpy.init(args=args)
    node = Frosting()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
