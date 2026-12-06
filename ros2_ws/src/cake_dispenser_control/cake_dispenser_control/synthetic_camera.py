"""Publish deterministic overhead RGB-D images for the existing CV node."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from cake_dispenser_control.synthetic_camera_model import render_overhead_rgbd


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__("synthetic_cake_camera")
        defaults = {
            "reference_frame": "base_link", "center_x": 0.60,
            "center_y": 0.0, "cake_diameter_m": 0.3048,
            "cake_height_m": 0.0199, "tabletop_z": 0.0,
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
        self.rgb, self.depth = render_overhead_rgbd(
            self.width, self.height, self.fx, self.fy,
            float(get("cake_diameter_m")) / 2, float(get("camera_z")),
            top, float(get("tabletop_z")), self.cx, self.cy)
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
        transform.transform.translation.x = float(get("center_x"))
        transform.transform.translation.y = float(get("center_y"))
        transform.transform.translation.z = float(get("camera_z"))
        # Optical +Z points down; optical +X maps to base +Y.
        transform.transform.rotation.x = math.sqrt(0.5)
        transform.transform.rotation.y = math.sqrt(0.5)
        broadcaster.sendTransform(transform)
        self.broadcaster = broadcaster
        rate = float(get("rate_hz"))
        if rate <= 0:
            raise ValueError("rate_hz must be positive")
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
