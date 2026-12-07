"""Publish deterministic overhead RGB-D images for the existing CV node."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from cake_dispenser_control.synthetic_camera_model import render_overhead_rgbd
from cake_dispenser_control.scene_geometry import camera_visuals


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__("synthetic_cake_camera")
        defaults = {
            "reference_frame": "base_link", "center_x": 0.60,
            "center_y": 0.0, "cake_diameter_m": 0.3048,
            "cake_height_m": 0.0199, "tabletop_z": 0.0,
            "camera_x": 0.60, "camera_y": 0.0,
            "camera_z": 0.80, "width": 640, "height": 480,
            "fx": 600.0, "fy": 600.0, "rate_hz": 10.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value
        self.width, self.height = int(get("width")), int(get("height"))
        self.fx, self.fy = float(get("fx")), float(get("fy"))
        self.cx, self.cy = (self.width - 1) / 2, (self.height - 1) / 2
        self.frame = "camera_color_optical_frame"
        top = float(get("tabletop_z")) + float(get("cake_height_m"))
        # The fixed overhead optical rotation maps optical X to base Y,
        # optical Y to base X and optical Z to base -Z.
        cake_depth = float(get("camera_z")) - top
        if cake_depth <= 0:
            raise ValueError("Camera must be above the cake top")
        cake_u = self.cx + self.fx * (float(get("center_y")) - float(get("camera_y"))) / cake_depth
        cake_v = self.cy + self.fy * (float(get("center_x")) - float(get("camera_x"))) / cake_depth
        self.rgb, self.depth = render_overhead_rgbd(
            self.width, self.height, self.fx, self.fy,
            float(get("cake_diameter_m")) / 2, float(get("camera_z")),
            top, float(get("tabletop_z")), self.cx, self.cy,
            cake_center_px=(cake_u, cake_v))
        self.color_pub = self.create_publisher(
            Image, "/camera/color/image_raw", 10)
        self.depth_pub = self.create_publisher(
            Image, "/camera/aligned_depth_to_color/image_raw", 10)
        self.info_pub = self.create_publisher(
            CameraInfo, "/camera/aligned_depth_to_color/camera_info", 10)
        broadcaster = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = str(get("reference_frame"))
        transform.child_frame_id = self.frame
        transform.transform.translation.x = float(get("camera_x"))
        transform.transform.translation.y = float(get("camera_y"))
        transform.transform.translation.z = float(get("camera_z"))
        # Optical +Z points down; optical +X maps to base +Y.
        transform.transform.rotation.x = math.sqrt(0.5)
        transform.transform.rotation.y = math.sqrt(0.5)
        transform.transform.rotation.z = 0.0
        transform.transform.rotation.w = 0.0
        transform.transform.rotation.z = 0.0
        transform.transform.rotation.w = 0.0
        broadcaster.sendTransform(transform)
        self.broadcaster = broadcaster
        rate = float(get("rate_hz"))
        if rate <= 0:
            raise ValueError("rate_hz must be positive")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/camera/visuals', qos)
        self.camera_markers = []
        parameters = {key: get(key) for key in ('camera_x', 'camera_y', 'camera_z')}
        for index, obj in enumerate(camera_visuals(parameters)):
            marker = Marker()
            marker.header.frame_id = str(get('reference_frame'))
            marker.ns = 'synthetic_camera'
            marker.id = index
            marker.type = Marker.CUBE if obj.kind == 'box' else Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = obj.position
            marker.scale.x, marker.scale.y, marker.scale.z = obj.marker_scale
            marker.color.r, marker.color.g, marker.color.b = obj.color
            marker.color.a = 1.0
            self.camera_markers.append(marker)
        arrow = Marker()
        arrow.header.frame_id = str(get('reference_frame'))
        arrow.ns, arrow.id = 'synthetic_camera', 2
        arrow.type, arrow.action = Marker.ARROW, Marker.ADD
        arrow.pose.orientation.w = 1.0
        x, y, z = (float(get(key)) for key in ('camera_x', 'camera_y', 'camera_z'))
        arrow.points = [Point(x=x, y=y, z=z-0.025), Point(x=x, y=y, z=z-0.15)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.006, 0.016, 0.025
        arrow.color.b, arrow.color.a = 1.0, 0.8
        self.camera_markers.append(arrow)
        self.create_timer(1.0 / rate, self.publish_frame)

    def publish_frame(self):
        stamp = self.get_clock().now().to_msg()
        color = Image()
        color.header.stamp, color.header.frame_id = stamp, self.frame
        color.height, color.width = self.height, self.width
        color.encoding, color.is_bigendian = "rgb8", False
        color.step, color.data = self.width * 3, self.rgb.tobytes()
        depth = Image()
        depth.header.stamp, depth.header.frame_id = stamp, self.frame
        depth.height, depth.width = self.height, self.width
        depth.encoding, depth.is_bigendian = "16UC1", False
        depth.step, depth.data = self.width * 2, self.depth.tobytes()
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, self.frame
        info.height, info.width = self.height, self.width
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy,
                  0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.color_pub.publish(color)
        self.depth_pub.publish(depth)
        self.info_pub.publish(info)
        for marker in self.camera_markers:
            marker.header.stamp = stamp
        self.marker_pub.publish(MarkerArray(markers=self.camera_markers))


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
