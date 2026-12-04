"""Draw a CLI-selected cake design with simulated or serial icing control."""

import argparse
import json
import signal
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String

from cake_moveit.scripts.arm import ArmNode
from cake_moveit.scripts.cake_coordinates import CakeGeometry
from cake_moveit.scripts.designs import DESIGNS, DrawingArea, execute_strokes, strokes
from cake_moveit.scripts.pen import PenClient
from cake_moveit.scripts.icing import SerialIcing


class DrawDesign(ArmNode):
    """Fit a design once, then execute separate horizontal icing strokes."""

    def __init__(self):
        super().__init__('draw_design')
        for name, value in vars(CakeGeometry()).items():
            self.declare_parameter(name, -1.0 if value is None else value)
        self.declare_parameter('visualize_pen', False)
        self.declare_parameter('detection_timeout', 10.0)
        self.declare_parameter('icing_backend', 'simulation')
        self.declare_parameter('serial_port', '')
        self.motor = None
        self.pen = PenClient(self) if self.get_parameter('visualize_pen').value else None
        self._detection = None
        self._icing = False
        self.icing_pub = self.create_publisher(Bool, '/icing/simulated_enabled', 10)
        self.create_timer(0.1, self.publish_icing)
        self.create_subscription(String, '/cake_detection/result', self.on_detection, 10)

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

    def draw(self, design, source):
        """Validate geometry before commanding any motion."""
        geometry = CakeGeometry(**{name: self.get_parameter(name).value
                                   for name in vars(CakeGeometry())})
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
        paths = strokes(design, area, geometry.nozzle_gap, geometry.segments)
        self.get_logger().info(f'{DESIGNS.get(design, design)}: {len(paths)} strokes; {area}')
        backend = self.get_parameter('icing_backend').value
        if backend not in ('simulation', 'serial'):
            raise ValueError('icing_backend must be simulation or serial')
        if backend == 'serial':
            self.motor = SerialIcing.connect(self.get_parameter('serial_port').value)
        if self.pen is not None and not self.pen.clear():
            return False
        self.moveit2.add_collision_box(
            id='table', size=(1.0, 1.0, 0.05),
            position=(0.0, 0.0, geometry.tabletop_z - 0.025),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0), frame_id='base_link')

        def move(tip, cartesian):
            if self.motor is not None and self.motor.error:
                self.get_logger().error(f'Icing motor failure: {self.motor.error}')
                return False
            success = self.move_to_pose(tip[0], tip[1], tip[2] + geometry.nozzle_offset,
                                     cartesian=cartesian, attempts=1)
            return success and (self.motor is None or self.motor.error is None)

        return execute_strokes(paths, area.top_z + geometry.clearance, move, self.set_icing)


def main():
    """Select 1/circle, 2/star, or 3/smiley; CV is the default geometry source."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', choices=list(DESIGNS) + list(DESIGNS.values()))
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
        if node.wait_until_ready():
            success = node.draw(args.design, args.source)
    except (ValueError, TypeError, OSError) as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        pass
    finally:
        # Keep the executor alive while the pen service acknowledges OFF.
        if rclpy.ok():
            node.set_icing(False)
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
