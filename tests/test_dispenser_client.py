"""Simulation client tests with fresh/latest feedback and mocked ROS transport."""
from concurrent.futures import Future
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
import importlib.util
import math
import sys
import unittest
from unittest.mock import MagicMock, patch


def module(name, **values):
    out = ModuleType(name)
    out.__dict__.update(values)
    return out


def finished(value):
    future = Future()
    future.set_result(value)
    return future


stubs = {
    'rcl_interfaces.srv': module('rcl_interfaces.srv', GetParameters=NS(Request=lambda: NS())),
    'rclpy.qos': module('rclpy.qos', QoSProfile=lambda **kw: NS(**kw),
                       ReliabilityPolicy=NS(BEST_EFFORT='best_effort')),
    'rclpy.time': module('rclpy.time', Time=lambda: NS()),
    'sensor_msgs.msg': module('sensor_msgs.msg', JointState=MagicMock()),
    'std_msgs.msg': module('std_msgs.msg', Float64=lambda **kw: NS(**kw)),
    'std_srvs.srv': module('std_srvs.srv', Trigger=NS(Request=lambda: NS())),
    'tf2_ros': module('tf2_ros', Buffer=MagicMock(), TransformListener=MagicMock(),
                     TransformException=type('TransformException', (Exception,), {})),
}
ROOT = Path(__file__).resolve().parents[1]
path = ROOT/'ros2_ws/src/cake_dispenser_control/cake_dispenser_control/dispenser_client.py'
spec = importlib.util.spec_from_file_location('client_under_test', path)
client_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(client_module)


class DispenserClientTests(unittest.TestCase):
    def setUp(self):
        context = patch.dict(sys.modules, stubs)
        context.start()
        self.addCleanup(context.stop)

    def make(self):
        node = MagicMock()
        node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
        obj = client_module.DispenserClient(node, .0025)
        obj.buffer = MagicMock()
        obj.settings = dict(lead=.008, ratio=1., max_rpm=37.5, stroke=.057, area=.0001)
        obj.state = (1., .01)
        obj.timer = object()
        obj.stop_client.call_async.return_value = finished(NS(success=True))
        obj.stop_client.service_is_ready.return_value = True
        self.tf(obj, 1., 0.)
        return obj

    def tf(self, obj, stamp, x):
        sec = int(stamp)
        obj.node.get_clock.return_value.now.return_value.nanoseconds = round(stamp*1e9)
        obj.state = (stamp, .01)
        obj.buffer.lookup_transform.return_value = NS(
            header=NS(stamp=NS(sec=sec, nanosec=round((stamp-sec)*1e9))),
            transform=NS(translation=NS(x=x, y=0., z=0.)))

    def test_feedback_subscription_keeps_only_latest_sample(self):
        obj = self.make()
        qos = obj.node.create_subscription.call_args.args[-1]
        self.assertEqual(qos.depth, 1)
        self.assertEqual(qos.reliability, 'best_effort')

    def test_stationary_off_drawing_and_transfer(self):
        obj = self.make()
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)
        self.assertTrue(obj.set_enabled(True))
        self.tf(obj, 1.1, .0005)
        obj.tick()
        expected = math.pi*(.0025/2)**2*.005*60/(.0001*.008)
        self.assertAlmostEqual(obj.publisher.publish.call_args.args[0].data, expected)
        self.tf(obj, 1.2, .0005)
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)
        self.assertTrue(obj.set_enabled(False))
        self.tf(obj, 1.3, .1)
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)

    def test_sim_clock_arrival_skew_allowed_but_stale_feedback_faults(self):
        obj = self.make()
        obj.state = (1.001, .01)  # State arrives one simulation tick before /clock.
        self.assertAlmostEqual(obj.plate_position(), .01)
        obj.state = (0., .01)
        obj.enabled = True
        obj.tick()
        self.assertFalse(obj.enabled)
        self.assertIn('age', obj.error)
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)
        self.assertFalse(obj.set_enabled(True))

    def test_negative_clock_skew_beyond_tolerance_rejected(self):
        obj = self.make()
        obj.state = (1.1, .01)
        with self.assertRaisesRegex(ValueError, 'age'):
            obj.plate_position()

    def test_failed_stop_ack_reports_failure_and_zero_command(self):
        obj = self.make()
        obj.enabled = True
        obj.stop_client.call_async.return_value = finished(NS(success=False))
        self.assertFalse(obj.set_enabled(False))
        self.assertFalse(obj.enabled)
        self.assertIsNotNone(obj.error)
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)

    def test_capacity_excludes_transfer_distance(self):
        obj = self.make()
        obj.state = (1., .054)
        obj.check_travel([[(0, 0, 0), (.01, 0, 0)], [(1, 0, 0), (1.01, 0, 0)]])
        with self.assertRaisesRegex(ValueError, 'Insufficient'):
            obj.check_travel([[(0, 0, 0), (1, 0, 0)]])

    def test_jump_emits_zero_and_rpm_clamps(self):
        obj = self.make()
        self.assertTrue(obj.set_enabled(True))
        self.tf(obj, 1.1, .1)
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, 0.)
        obj.settings['max_rpm'] = .1
        self.tf(obj, 1.2, .101)
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_args.args[0].data, .1)

    def test_close_is_idempotent_and_blocks_later_commands(self):
        obj = self.make()
        obj.close()
        obj.close()
        count = obj.publisher.publish.call_count
        obj.tick()
        self.assertEqual(obj.publisher.publish.call_count, count)
        self.assertFalse(obj.set_enabled(True))
        obj.node.destroy_timer.assert_called_once()

    def test_prepare_reads_actual_simulator_settings(self):
        obj = self.make()
        obj.timer = None
        obj.parameters = MagicMock(side_effect=[[.008, 1., 37.5, .057, .5], [.0001]])
        obj.prepare()
        self.assertEqual(obj.settings['stroke'], .057)
        self.assertEqual(obj.settings['area'], .0001)
        obj.node.create_timer.assert_called_once()
