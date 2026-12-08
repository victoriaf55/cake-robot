"""Reusable simulation backend for the team's drawing program.

Owns no motor model: publishes RPM to motor.py, which drives the Gazebo plate.
Flow and frosting remain in their existing nodes. Call from a drawing worker
while its ROS executor runs in another thread. Use one RPM publisher at a time.
"""
import math
import threading
import time


class DispenserClient:
    """The same set_enabled/close interface used by the serial backend."""

    # Connect a drawing node to simulated motor, plate-feedback, and TF interfaces.
    def __init__(self, node, diameter=0.0025):
        from rcl_interfaces.srv import GetParameters
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64
        from std_srvs.srv import Trigger
        from tf2_ros import Buffer, TransformException, TransformListener

        diameter = float(diameter)
        if not math.isfinite(diameter) or not 0 < diameter <= 0.010:
            raise ValueError('bead_diameter_m must be in (0, 0.010]')
        self.node, self.bead_area = node, math.pi * diameter**2 / 4
        self.GetParameters, self.Time = GetParameters, Time
        self.Float64, self.Trigger = Float64, Trigger
        self.TransformException = TransformException
        self.lock = threading.RLock()
        self.error = None
        self.enabled = False
        self.closed = False
        self.settings = None
        self.state = None
        self.previous = None
        self.speed = 0.0
        self.timer = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.publisher = node.create_publisher(Float64, '/dispenser/motor_rpm', 10)
        self.stop_client = node.create_client(Trigger, '/dispenser/stop')
        # Keep the newest plate sample; don't queue the 1000 Hz controller stream.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = node.create_subscription(
            JointState, '/joint_states', self.receive_state, qos)

    # Wait for a service response while the caller's executor handles callbacks.
    @staticmethod
    def wait(future, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError('Dispenser service request timed out')
        result = future.result()
        if result is None:
            raise RuntimeError('Dispenser service returned no response')
        return result

    # Read and validate numeric settings from another ROS node.
    def parameters(self, remote, names):
        client = self.node.create_client(self.GetParameters, f'/{remote}/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{remote} unavailable; start the simulation first')
            request = self.GetParameters.Request()
            request.names = names
            response = self.wait(client.call_async(request))
            if len(response.values) != len(names):
                raise ValueError(f'Incomplete settings from {remote}')
            values = []
            for value in response.values:
                number = (value.double_value if value.type == 3 else
                          float(value.integer_value) if value.type == 2 else math.nan)
                if not math.isfinite(number) or number <= 0:
                    raise ValueError(f'Invalid numeric setting from {remote}')
                values.append(number)
            return values
        finally:
            self.node.destroy_client(client)

    # Return the active ROS clock in floating-point seconds.
    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # Cache the simulated dispenser plate position from combined joint feedback.
    def receive_state(self, msg):
        if 'dispenser_plate_joint' not in msg.name:
            return
        index = msg.name.index('dispenser_plate_joint')
        if index < len(msg.position):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            with self.lock:
                self.state = (stamp, float(msg.position[index]))

    # Return recent plate feedback after checking travel and timestamp limits.
    def plate_position(self):
        if self.state is None or self.settings is None:
            raise ValueError('Plate feedback/settings unavailable')
        stamp, position = self.state
        age = self.now() - stamp
        stroke = self.settings['stroke']
        if not math.isfinite(position) or not -1e-5 <= position <= stroke + 1e-5:
            raise ValueError(f'Plate position outside travel limits: {position}')
        # /clock and /joint_states can arrive in either order near a sim tick.
        if not math.isfinite(age) or not -0.05 <= age <= 0.5:
            raise ValueError(f'Plate feedback age is {age:.6f} s')
        return min(stroke, max(0.0, position))

    # Convert measured nozzle speed into the RPM needed for the requested bead.
    def sample_rpm(self):
        transform = self.buffer.lookup_transform(
            'base_link', 'dispenser_nozzle_tip', self.Time())
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
        p = transform.transform.translation
        position = (p.x, p.y, p.z)
        age = self.now() - stamp
        if (not all(math.isfinite(v) for v in (*position, age))
                or not -0.05 <= age <= 0.5):
            raise ValueError(f'Nozzle feedback stale/invalid: age={age:.6f} s')
        if self.previous is None:
            self.speed = 0.0
        elif stamp != self.previous[0]:
            dt = stamp - self.previous[0]
            speed = math.dist(position, self.previous[1]) / dt if 0 < dt <= 0.5 else 0.0
            # Same jitter/jump rejection as the existing standalone simulation.
            self.speed = speed if 0.0001 <= speed <= 0.05 else 0.0
        self.previous = (stamp, position)
        settings = self.settings
        requested = (self.bead_area * self.speed * 60 * settings['ratio']
                     / (settings['area'] * settings['lead']))
        if requested > settings['max_rpm']:
            self.node.get_logger().warning(
                'RPM limit reached; target bead size cannot be maintained',
                throttle_duration_sec=2.0)
        return min(requested, settings['max_rpm'])

    # Load remote settings and verify that all feedback interfaces are ready.
    def prepare(self):
        if self.timer is not None:
            raise RuntimeError('Dispenser client already prepared')
        lead, ratio, maximum, stroke, timeout = self.parameters('dispenser_motor', [
            'screw_lead_m_per_rev', 'motor_to_screw_ratio', 'max_motor_rpm',
            'stroke_m', 'command_timeout_s'])
        area, = self.parameters('dispenser_flow', ['effective_area_m2'])
        if timeout < 0.1:
            raise ValueError('Motor timeout is too short for a 20 Hz heartbeat')
        self.settings = dict(lead=lead, ratio=ratio, max_rpm=maximum,
                             stroke=stroke, area=area)
        if not self.stop_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('Dispenser stop service unavailable')
        deadline = time.monotonic() + 10.0
        # Wait until plate and nozzle feedback are simultaneously valid.
        while True:
            try:
                with self.lock:
                    self.plate_position()
                    self.sample_rpm()
                break
            except (ValueError, self.TransformException) as exc:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Dispenser feedback unavailable: {exc}') from exc
                time.sleep(0.05)
        if not self.set_enabled(False):
            raise RuntimeError(self.error)
        self.timer = self.node.create_timer(0.05, self.tick)

    # Reject a design that would exceed the remaining simulated plunger stroke.
    def check_travel(self, paths):
        length = sum(math.dist(a, b) for path in paths for a, b in zip(path, path[1:]))
        required = length * self.bead_area / self.settings['area']
        with self.lock:
            remaining = self.settings['stroke'] - self.plate_position()
            if remaining < required + 0.001:
                raise ValueError('Insufficient plate travel; retract or restart simulation')

    # Publish a 20 Hz RPM heartbeat while simulated extrusion is enabled.
    def tick(self):
        with self.lock:
            if self.closed:
                return
            rpm = 0.0
            if self.enabled and self.error is None:
                try:
                    if self.plate_position() >= self.settings['stroke'] - 1e-5:
                        raise ValueError('Dispenser reached its travel limit')
                    rpm = self.sample_rpm()
                except (ValueError, self.TransformException) as exc:
                    self.error, self.enabled = str(exc), False
                    self.node.get_logger().error(f'Simulated dispensing stopped: {exc}')
            self.publisher.publish(self.Float64(data=float(rpm)))

    # Start or stop simulated flow, returning False on any feedback fault.
    def set_enabled(self, enabled):
        with self.lock:
            if enabled:
                if self.closed or self.error or self.timer is None:
                    return False
                try:
                    self.plate_position()
                    self.previous, self.speed = None, 0.0
                    self.sample_rpm()
                except (ValueError, self.TransformException) as exc:
                    self.error = str(exc)
                    return False
                self.enabled = True
                return True
            self.enabled = False
            self.previous, self.speed = None, 0.0
            self.publisher.publish(self.Float64(data=0.0))
        try:
            if not self.stop_client.service_is_ready():
                raise RuntimeError('Dispenser stop service unavailable')
            result = self.wait(self.stop_client.call_async(self.Trigger.Request()), 3.0)
            if not result.success:
                raise RuntimeError('Dispenser stop was not acknowledged')
        except Exception as exc:
            self.error = str(exc)
            return False
        return True

    # Stop flow and release every ROS interface owned by this adapter.
    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
        if self.timer is not None:
            self.node.destroy_timer(self.timer)
        self.set_enabled(False)
        self.node.destroy_subscription(self.subscription)
        self.node.destroy_publisher(self.publisher)
        self.node.destroy_client(self.stop_client)
