"""Prepare the generated simulation URDF without changing Kinova source files."""

import copy
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def prepare_model(xml):
    robot = ET.fromstring(xml)

    # The course Jazzy images have used both names for the same Gazebo system
    # plugin. Select the arm's system by its role instead of one spelling.
    gazebo_plugins = {
        "gz_ros2_control/GazeboSimSystem",
        "gz_ros2_control/GzSimSystem",
    }
    systems = [
        c for c in robot.findall("ros2_control")
        if (c.get("name") != "GripperHardwareInterface"
            and c.findtext("hardware/plugin") in gazebo_plugins)
    ]
    if len(systems) != 1:
        found = [
            (c.get("name"), c.findtext("hardware/plugin"))
            for c in robot.findall("ros2_control")
        ]
        raise ValueError(
            f"Expected exactly one main GazeboSimSystem; found {found}")

    main = systems[0]

    for control in list(robot.findall("ros2_control")):
        if (control.get("name") == "GripperHardwareInterface"
                and control.findtext("hardware/plugin") in gazebo_plugins):
            # Preserve actuated joints before removing the extra system.
            # Mimic joints receive state interfaces in the next loop.
            for joint in control.findall("joint"):
                name = joint.get("name")
                description = robot.find(f"./joint[@name='{name}']")
                if description is not None and description.find("mimic") is not None:
                    continue
                target = main.find(f"./joint[@name='{name}']")
                if target is None:
                    main.append(copy.deepcopy(joint))
                else:
                    for interface in joint:
                        if interface.tag not in ("command_interface", "state_interface"):
                            continue
                        present = target.find(
                            f"./{interface.tag}[@name='{interface.get('name')}']")
                        if present is None:
                            target.append(copy.deepcopy(interface))
            robot.remove(control)

    # Export state interfaces for the gripper's existing URDF mimic joints.
    existing = {j.get("name") for j in main.findall("joint")}
    for joint in robot.findall("joint"):
        if joint.find("mimic") is not None and joint.get("name") not in existing:
            entry = ET.SubElement(main, "joint", name=joint.get("name"))
            ET.SubElement(entry, "state_interface", name="position")
            ET.SubElement(entry, "state_interface", name="velocity")

    # Start open; the drawing demo closes to the saved visual gripping position.
    finger = main.find("./joint[@name='right_finger_bottom_joint']")
    if finger is not None:
        interface = finger.find("./state_interface[@name='position']")
        if interface is not None:
            initial = interface.find("./param[@name='initial_value']")
            if initial is None:
                initial = ET.SubElement(interface, "param", name="initial_value")
            initial.text = "0.0"

    if main.find("./joint[@name='dispenser_plate_joint']") is None:
        plate = ET.SubElement(main, "joint", name="dispenser_plate_joint")
        command = ET.SubElement(plate, "command_interface", name="position")
        ET.SubElement(command, "param", name="min").text = "0.0"
        ET.SubElement(command, "param", name="max").text = "0.057"
        position = ET.SubElement(plate, "state_interface", name="position")
        ET.SubElement(position, "param", name="initial_value").text = "0.0"
        ET.SubElement(plate, "state_interface", name="velocity")


    # Placeholder inertias for Gazebo; replace with measured CAD mass properties.
    placeholders = [
        ("dispenser_shell_link", "0.5", "-0.01375 0 0.1126",
         "0.003", "0.003", "0.001"),
        ("dispenser_plate_link", "0.05", "0.00525 0 0.099",
         "0.00002", "0.00002", "0.00002"),
    ]
    for name, mass, center, ixx, iyy, izz in placeholders:
        link = robot.find(f"./link[@name='{name}']")
        if link is None:
            raise ValueError(f"Missing dispenser link: {name}")
        if link.find("inertial") is None:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "origin", xyz=center, rpy="0 0 0")
            ET.SubElement(inertial, "mass", value=mass)
            ET.SubElement(
                inertial, "inertia",
                ixx=ixx, iyy=iyy, izz=izz,
                ixy="0", ixz="0", iyz="0",
            )

    ET.indent(robot)
    return ET.tostring(robot, encoding="unicode")


if __name__ == "__main__":
    source, destination = map(Path, sys.argv[1:3])
    destination.write_text(prepare_model(source.read_text()))
    print(f"Prepared simulation model: {destination}")
