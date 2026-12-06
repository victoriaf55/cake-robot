"""Conservative dispenser collision shapes for MoveIt, not Gazebo dynamics."""

import xml.etree.ElementTree as ET


def add_planning_geometry(urdf_xml, srdf_xml):
    robot = ET.fromstring(urdf_xml)
    semantic = ET.fromstring(srdf_xml)

    shell = robot.find("./link[@name='dispenser_shell_link']")
    plate = robot.find("./link[@name='dispenser_plate_link']")
    if shell is None or plate is None:
        raise ValueError("Dispenser links are missing")

    # Conservative box enclosing the reported fixed-assembly CAD bounds.
    if shell.find("collision") is None:
        collision = ET.SubElement(shell, "collision", name="fixed_envelope")
        ET.SubElement(
            collision, "origin",
            xyz="-0.01375 0.00025 0.1126", rpy="0 0 0",
        )
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "box", size="0.1055 0.0555 0.2252")

    if plate.find("collision") is None:
        collision = ET.SubElement(plate, "collision", name="plate_disc")
        ET.SubElement(
            collision, "origin",
            xyz="0.00525 0 0.099", rpy="0 0 0",
        )
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "cylinder", radius="0.0251", length="0.006")

    # Intended overlap: plate inside housing and gripper holding housing.
    allowed = [
        ("dispenser_shell_link", "dispenser_plate_link"),
    ]
    for name in (
        "gripper_base_link",
        "left_finger_prox_link", "left_finger_dist_link",
        "right_finger_prox_link", "right_finger_dist_link",
    ):
        allowed.append(("dispenser_shell_link", name))

    existing = {
        frozenset((entry.get("link1"), entry.get("link2")))
        for entry in semantic.findall("disable_collisions")
    }
    for first, second in allowed:
        if frozenset((first, second)) not in existing:
            ET.SubElement(
                semantic, "disable_collisions",
                link1=first, link2=second, reason="Intentional contact",
            )

    return (
        ET.tostring(robot, encoding="unicode"),
        ET.tostring(semantic, encoding="unicode"),
    )
