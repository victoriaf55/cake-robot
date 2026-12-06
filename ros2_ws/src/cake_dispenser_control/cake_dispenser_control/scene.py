"""Display a primitive cake/table and register them with MoveIt."""

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray
from .scene_geometry import SCENE_DEFAULTS, scene_objects


class CakeScene(Node):
    def __init__(self):
        super().__init__("cake_scene")

        for name, value in SCENE_DEFAULTS.items():
            self.declare_parameter(name, value)
        parameters = {
            name: self.get_parameter(name).value for name in SCENE_DEFAULTS
        }
        self.frame = parameters['reference_frame']
        self.objects = []
        self.markers = []
        for obj in scene_objects(parameters):
            is_box = obj.kind == 'box'
            self.add_object(
                obj.name,
                SolidPrimitive.BOX if is_box else SolidPrimitive.CYLINDER,
                list(obj.dimensions), obj.position,
                Marker.CUBE if is_box else Marker.CYLINDER,
                obj.marker_scale, obj.color,
            )
        top = parameters['tabletop_z'] + parameters['cake_height_m']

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
            f"Cake top: {top:.4f} m in {self.frame}"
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
