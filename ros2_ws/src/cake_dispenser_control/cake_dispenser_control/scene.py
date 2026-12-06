"""Display a primitive cake/table and register them with MoveIt."""

import math

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray


class CakeScene(Node):
    def __init__(self):
        super().__init__("cake_scene")

        defaults = {
            "reference_frame": "base_link",
            "center_x": 0.31,
            "center_y": 0.0,
            "cake_diameter_m": 0.040,
            "cake_height_m": 0.020,
            "tabletop_z": 0.378,
            "table_size_m": [0.20, 0.20, 0.04],
            "gazebo_base_height_m": 0.30,
        }
        defaults.update({"table_center_x": 0.0, "table_center_y": 0.0})
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        get = lambda name: self.get_parameter(name).value
        self.frame = get("reference_frame")
        x, y = float(get("center_x")), float(get("center_y"))
        diameter = float(get("cake_diameter_m"))
        height = float(get("cake_height_m"))
        top = float(get("tabletop_z"))
        table = list(get("table_size_m"))

        values = [x, y, diameter, height, top] + table
        if (len(table) != 3 or not all(math.isfinite(v) for v in values)
                or min(diameter, height, *table) <= 0):
            raise ValueError("Scene dimensions must be finite and positive")

        self.objects = []
        self.markers = []

        self.add_object(
            "cake_demo_table", SolidPrimitive.BOX, table,
            (float(get("table_center_x")), float(get("table_center_y")), top - table[2] / 2),
            Marker.CUBE, table, (0.40, 0.25, 0.12),
        )
        self.add_object(
            "cake_demo_cake", SolidPrimitive.CYLINDER,
            [height, diameter / 2],
            (x, y, top + height / 2),
            Marker.CYLINDER, [diameter, diameter, height],
            (0.35, 0.16, 0.07),
        )

        qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.publisher = self.create_publisher(
            MarkerArray, "/cake_scene/markers", qos
        )
        self.client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.pending = None
        self.applied = False
        self.create_timer(1.0, self.update)

        self.get_logger().info(
            f"Cake top: {top + height:.3f} m in {self.frame}"
        )

    def add_object(self, name, shape_type, dimensions, position,
                   marker_type, scale, color):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        pose.orientation.w = 1.0

        primitive = SolidPrimitive()
        primitive.type = shape_type
        primitive.dimensions = [float(v) for v in dimensions]

        obj = CollisionObject()
        obj.header.frame_id = self.frame
        obj.id = name
        obj.operation = CollisionObject.ADD
        obj.primitives = [primitive]
        obj.primitive_poses = [pose]
        self.objects.append(obj)

        marker = Marker()
        marker.header.frame_id = self.frame
        marker.ns = "cake_scene"
        marker.id = len(self.markers)
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose = pose
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        self.markers.append(marker)

    def update(self):
        self.publisher.publish(MarkerArray(markers=self.markers))

        if self.pending is not None:
            if not self.pending.done():
                return
            try:
                self.applied = bool(self.pending.result().success)
            except Exception as exc:
                self.get_logger().error(str(exc))
            self.pending = None
            if self.applied:
                self.get_logger().info("Cake and table added to MoveIt")

        if not self.applied and self.client.service_is_ready():
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            request.scene.robot_state.is_diff = True
            request.scene.world.collision_objects = self.objects
            self.pending = self.client.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = CakeScene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
