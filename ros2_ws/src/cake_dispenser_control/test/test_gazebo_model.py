"""Tests for Kinova Gazebo ros2_control model normalization."""

import unittest
import xml.etree.ElementTree as ET

from cake_dispenser_control.gazebo_model import prepare_model


def model(main_plugin):
    """Return a minimal arm, separate gripper, and dispenser description."""
    return f"""<robot name="test">
      <ros2_control name="GazeboSimSystem">
        <hardware><plugin>{main_plugin}</plugin></hardware>
        <joint name="right_finger_bottom_joint">
          <state_interface name="position"/>
        </joint>
      </ros2_control>
      <ros2_control name="GripperHardwareInterface">
        <hardware><plugin>gz_ros2_control/GzSimSystem</plugin></hardware>
      </ros2_control>
      <link name="dispenser_shell_link"/>
      <link name="dispenser_plate_link"/>
      <joint name="finger_mimic" type="revolute">
        <mimic joint="right_finger_bottom_joint"/>
      </joint>
    </robot>"""


class GazeboModelTest(unittest.TestCase):
    """Accept plugin aliases but retain exactly one combined control system."""

    def test_accepts_gazebo_sim_system_spelling(self):
        prepared = prepare_model(model("gz_ros2_control/GazeboSimSystem"))
        controls = ET.fromstring(prepared).findall("ros2_control")
        self.assertEqual(len(controls), 1)

    def test_accepts_gz_sim_system_spelling(self):
        prepared = prepare_model(model("gz_ros2_control/GzSimSystem"))
        controls = ET.fromstring(prepared).findall("ros2_control")
        self.assertEqual(len(controls), 1)
        joints = {joint.get("name") for joint in controls[0].findall("joint")}
        self.assertIn("dispenser_plate_joint", joints)
        self.assertIn("finger_mimic", joints)

    def test_gripper_starts_open_for_demo_close(self):
        prepared = ET.fromstring(prepare_model(
            model("gz_ros2_control/GzSimSystem")))
        initial = prepared.find(
            "./ros2_control/joint[@name='right_finger_bottom_joint']/"
            "state_interface[@name='position']/param[@name='initial_value']")
        self.assertIsNotNone(initial)
        self.assertEqual(initial.text, "0.0")


if __name__ == "__main__":
    unittest.main()
