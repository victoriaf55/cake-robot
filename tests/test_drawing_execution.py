"""Regression tests for the actual team runner using ROS transport substitutes."""
import importlib.util
from concurrent.futures import Future
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
import sys
import unittest
from unittest.mock import MagicMock, patch


def module(name, **values):
    result = ModuleType(name)
    result.__dict__.update(values)
    return result


def finished(value):
    result = Future()
    result.set_result(value)
    return result


def pose():
    return NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0., y=0., z=0., w=1.))


def cartesian_request():
    return NS(header=NS(), start_state=NS(joint_state=NS()), waypoints=[])


def attached_object():
    return NS(object=NS(header=NS(), ADD=0))


def scene_request():
    return NS(scene=NS(robot_state=NS()))


stubs = {
    'rclpy': module('rclpy', ok=lambda: True),
    'geometry_msgs.msg': module('geometry_msgs.msg', Pose=pose),
    'moveit_msgs.action': module('moveit_msgs.action', ExecuteTrajectory=NS(Goal=lambda: NS())),
    'moveit_msgs.msg': module('moveit_msgs.msg', AttachedCollisionObject=attached_object),
    'moveit_msgs.srv': module('moveit_msgs.srv',
                            GetCartesianPath=NS(Request=cartesian_request),
                            ApplyPlanningScene=NS(Request=scene_request)),
    'shape_msgs.msg': module('shape_msgs.msg', SolidPrimitive=type('SolidPrimitive', (), {'BOX': 1})),
    'rclpy.action': module('rclpy.action', ActionClient=MagicMock()),
    'rclpy.executors': module('rclpy.executors', MultiThreadedExecutor=MagicMock()),
    'rclpy.signals': module('rclpy.signals', SignalHandlerOptions=MagicMock()),
    'rclpy.utilities': module('rclpy.utilities', remove_ros_args=MagicMock()),
    'std_msgs.msg': module('std_msgs.msg', Bool=MagicMock(), String=MagicMock()),
    'cake_moveit.scripts.arm': module('cake_moveit.scripts.arm', ArmNode=object),
    'cake_moveit.scripts.gripper': module('cake_moveit.scripts.gripper', DispenserGripper=MagicMock()),
    'cake_moveit.scripts.pen': module('cake_moveit.scripts.pen', PenClient=MagicMock()),
}
ROOT = Path(__file__).resolve().parents[1]
path = ROOT/'ros2_ws/src/cake_moveit/cake_moveit/scripts/draw_design.py'
spec = importlib.util.spec_from_file_location('drawing_under_test', path)
drawing = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, stubs):
    spec.loader.exec_module(drawing)


class DrawingExecutionTests(unittest.TestCase):
    def make_node(self):
        node = drawing.DrawDesign.__new__(drawing.DrawDesign)
        node.pending_goal = node.active_goal = node.active_result = None
        node.motion_in_progress = False
        node._joint_stamp = 1.0
        node.motor = None
        node.events = []
        node.set_icing = lambda enabled: node.events.append(('icing', enabled)) or True
        node.get_logger = MagicMock()
        node.get_parameter = lambda name: NS(value={
            'cartesian_max_step': .002, 'velocity_scaling': .03,
            'acceleration_scaling': .03, 'icing_backend': 'dispenser'}[name])
        node.planning_attempts = lambda: 1
        node.joint_positions = lambda: [0.] * 6
        node.tip_target = lambda point: (point, (1., 0., 0., 0.))
        node.cartesian_client = MagicMock()
        points = [NS(time_from_start=NS(sec=0, nanosec=0)),
                  NS(time_from_start=NS(sec=1, nanosec=0))]
        response = NS(error_code=NS(val=1), fraction=1.,
                      solution=NS(joint_trajectory=NS(points=points)))
        node.cartesian_client.call_async.return_value = finished(response)
        node.execute_action = MagicMock()
        return node

    def test_rejected_goal_never_enables_icing(self):
        node = self.make_node()
        node.execute_action.send_goal_async.return_value = finished(NS(accepted=False))
        self.assertFalse(node.execute_tip_path([(.6, 0., .022)]))
        self.assertNotIn(('icing', True), node.events)
        self.assertIsNone(node.active_goal)

    def test_accepted_goal_starts_then_stops_icing(self):
        node = self.make_node()
        result = Future()
        handle = NS(accepted=True, get_result_async=lambda: result)
        def send(goal):
            node.events.append(('goal', 'accepted'))
            return finished(handle)
        def icing(enabled):
            node.events.append(('icing', enabled))
            if enabled:
                result.set_result(NS(status=4, result=NS(error_code=NS(val=1))))
            return True
        node.execute_action.send_goal_async.side_effect = send
        node.set_icing = icing
        self.assertTrue(node.execute_tip_path([(.6, 0., .022)]))
        self.assertEqual(node.events, [('goal', 'accepted'), ('icing', True), ('icing', False)])
        self.assertIsNone(node.active_result)

    def test_already_aborted_goal_never_enables_icing(self):
        node = self.make_node()
        result = finished(NS(status=6, result=NS(error_code=NS(val=-4))))
        handle = NS(accepted=True, get_result_async=lambda: result)
        node.execute_action.send_goal_async.return_value = finished(handle)
        self.assertFalse(node.execute_tip_path([(.6, 0., .022)]))
        self.assertNotIn(('icing', True), node.events)

    def test_cancel_ack_without_terminal_result_does_not_allow_return(self):
        node = self.make_node()
        node.active_goal = NS(cancel_goal_async=lambda: finished(NS(goals_canceling=[1])))
        node.active_result = Future()
        def wait(future, timeout):
            if not future.done():
                raise RuntimeError('result still executing')
            return future.result()
        node.wait_future = wait
        self.assertFalse(node.cancel_active_stroke())
        self.assertIsNotNone(node.active_goal)

    def test_cancel_waits_for_terminal_result(self):
        node = self.make_node()
        result = Future()
        def cancel():
            result.set_result(NS(status=5))
            return finished(NS(goals_canceling=[1]))
        node.active_goal = NS(cancel_goal_async=cancel)
        node.active_result = result
        self.assertTrue(node.cancel_active_stroke())
        self.assertIsNone(node.active_goal)
        self.assertIsNone(node.active_result)

    def test_unknown_pending_submission_prevents_return(self):
        node = self.make_node()
        node.pending_goal = Future()
        def wait(future, timeout):
            raise RuntimeError('submission unresolved')
        node.wait_future = wait
        self.assertFalse(node.cancel_active_stroke())
        self.assertIsNotNone(node.pending_goal)

    def test_late_accepted_submission_is_cancelled_and_awaited(self):
        node = self.make_node()
        result = Future()
        def cancel():
            result.set_result(NS(status=5))
            return finished(NS(goals_canceling=[1]))
        handle = NS(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel)
        node.pending_goal = finished(handle)
        self.assertTrue(node.cancel_active_stroke())
        self.assertIsNone(node.pending_goal)
        self.assertIsNone(node.active_goal)

    def test_failed_off_prevents_return_movement(self):
        node = self.make_node()
        node.set_icing = lambda enabled: False
        node._at_home, node.home_tip, node.geometry = False, (0., 0., 0.), object()
        node.move_home = MagicMock(return_value=True)
        self.assertFalse(node.return_home())
        node.move_home.assert_not_called()

    def test_uncertain_approach_prevents_return_movement(self):
        node = self.make_node()
        node.motion_in_progress = True
        node._at_home, node.home_tip, node.geometry = False, (0., 0., 0.), object()
        node.move_home = MagicMock(return_value=True)
        self.assertFalse(node.return_home())
        node.move_home.assert_not_called()

    def test_motor_fault_interrupts_execution_wait(self):
        node = self.make_node()
        node.motor = NS(error='serial watchdog failure')
        with self.assertRaisesRegex(OSError, 'watchdog'):
            node.wait_future(Future(), 1., check_motor=True)

    def test_untimed_stroke_rejected_before_submitting_goal(self):
        node = self.make_node()
        response = node.cartesian_client.call_async.return_value.result()
        response.solution.joint_trajectory.points[-1].time_from_start.sec = 0
        with self.assertRaisesRegex(RuntimeError, 'untimed'):
            node.execute_tip_path([(.6, 0., .022)])
        node.execute_action.send_goal_async.assert_not_called()
        self.assertNotIn(('icing', True), node.events)

    def test_attached_envelope_uses_mount_transform_and_touch_links(self):
        node = self.make_node()
        parameters = {'dispenser_xyz': [.08, 0., .13],
                      'dispenser_rpy': [0., -3.141592653589793/2, 0.]}
        node.get_parameter = lambda name: NS(value=parameters[name])
        client = MagicMock()
        client.call_async.return_value = finished(NS(success=True))
        node.create_client = MagicMock(return_value=client)
        node.destroy_client = MagicMock()
        node.attach_dispenser_collision()
        request = client.call_async.call_args.args[0]
        attached = request.scene.robot_state.attached_collision_objects[0]
        self.assertEqual(attached.link_name, 'end_effector_link')
        self.assertEqual(attached.object.primitives[0].dimensions, [.1055, .0555, .2252])
        p = attached.object.primitive_poses[0].position
        self.assertAlmostEqual(p.x, -.0326)
        self.assertAlmostEqual(p.z, .11625)
        self.assertIn('gripper_base_link', attached.touch_links)
        node.destroy_client.assert_called_once_with(client)

    def test_serial_waits_for_observed_motion_before_on(self):
        node = self.make_node()
        get = node.get_parameter
        node.get_parameter = lambda name: NS(value='serial') if name == 'icing_backend' else get(name)
        result = Future()
        handle = NS(accepted=True, get_result_async=lambda: result)
        node.execute_action.send_goal_async.return_value = finished(handle)
        def confirm(*args):
            self.assertNotIn(('icing', True), node.events)
            node.events.append(('motion', 'observed'))
            return True
        node.wait_for_stroke_motion = confirm
        def icing(enabled):
            node.events.append(('icing', enabled))
            if enabled:
                result.set_result(NS(status=4, result=NS(error_code=NS(val=1))))
            return True
        node.set_icing = icing
        self.assertTrue(node.execute_tip_path([(.6, 0., .022)]))
        self.assertLess(node.events.index(('motion', 'observed')),
                        node.events.index(('icing', True)))

    def test_unconfirmed_motion_keeps_physical_icing_off(self):
        node = self.make_node()
        get = node.get_parameter
        node.get_parameter = lambda name: NS(value='serial') if name == 'icing_backend' else get(name)
        result = Future()
        node.execute_action.send_goal_async.return_value = finished(
            NS(accepted=True, get_result_async=lambda: result))
        def confirm(*args):
            raise RuntimeError('No fresh arm movement confirmed')
        node.wait_for_stroke_motion = confirm
        with self.assertRaisesRegex(RuntimeError, 'movement'):
            node.execute_tip_path([(.6, 0., .022)])
        self.assertNotIn(('icing', True), node.events)
        self.assertIsNotNone(node.active_goal)
