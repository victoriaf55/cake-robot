"""Spawn a static visual cake/table mirror into the running Gazebo world."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from .scene_geometry import MODEL_NAME, SCENE_DEFAULTS, scene_sdf


class GazeboScene(Node):
    def __init__(self):
        super().__init__('gazebo_cake_scene')
        for name, value in SCENE_DEFAULTS.items():
            self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in SCENE_DEFAULTS}
        self.service = f"/world/{p['gazebo_world']}/create"
        self.directory = tempfile.TemporaryDirectory(prefix='cake_scene_')
        self.path = Path(self.directory.name) / 'scene.sdf'
        self.path.write_text(scene_sdf(p))
        self.attempts = 0
        self.done = False
        self.success = False
        if shutil.which('gz') is None:
            raise RuntimeError('Gazebo gz executable is unavailable')
        # Retry independently of /clock, including while Gazebo is paused.
        self.timer = self.create_timer(
            2.0, self.try_spawn,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def try_spawn(self):
        if self.done:
            return
        self.attempts += 1
        try:
            # A timed-out create may already have succeeded. Reconcile by name;
            # never request automatic renaming that would produce duplicates.
            listing = subprocess.run(
                ['gz', 'model', '--list'], capture_output=True, text=True,
                timeout=4, check=False,
            )
            if re.search(r'(?m)^\s*-?\s*'+re.escape(MODEL_NAME)+r'\s*$', listing.stdout):
                self.get_logger().info(
                    'Gazebo cake/table model already exists; restart the world '
                    'to apply changed scene settings')
                self.finish(True)
                return
            request = (
                f'sdf: {json.dumps(self.path.read_text())} '
                f'name: "{MODEL_NAME}" allow_renaming: false'
            )
            result = subprocess.run(
                ['gz', 'service', '-s', self.service,
                 '--reqtype', 'gz.msgs.EntityFactory',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '2000',
                 '--req', request],
                capture_output=True, text=True, timeout=4, check=False,
            )
            if result.returncode == 0 and re.search(r'\bdata:\s*true\b', result.stdout):
                self.get_logger().info(
                    'Gazebo accepted the scene request; checking model creation',
                    throttle_duration_sec=5.0)
            detail = (result.stderr or result.stdout).strip()[-250:]
        except subprocess.TimeoutExpired:
            detail = 'Gazebo CLI request timed out; checking again on next attempt'
        except OSError as exc:
            detail = str(exc)
        if self.attempts >= 12:
            self.get_logger().error(
                f'Could not confirm Gazebo cake/table creation at {self.service}. '
                f'Check the running world and Gazebo logs. {detail}')
            self.finish(False)
        elif self.attempts == 1 or self.attempts % 4 == 0:
            self.get_logger().info(f'Waiting for Gazebo scene service. {detail}')

    def finish(self, success):
        self.done, self.success = True, success
        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GazeboScene()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.done and not node.success:
            raise RuntimeError('Gazebo scene creation was not confirmed')
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.directory.cleanup()
            node.destroy_node()
        rclpy.try_shutdown()
