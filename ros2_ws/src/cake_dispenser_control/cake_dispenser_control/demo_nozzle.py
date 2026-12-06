"""Optional SYNTHETIC nozzle circle, not arm motion or MoveIt validation."""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class DemoNozzle(Node):
    def __init__(self):
        super().__init__('demo_nozzle')
        self.broadcaster = TransformBroadcaster(self)
        self.start = self.get_clock().now()
        self.create_timer(0.02, self.update)
        self.get_logger().warn('Synthetic TF demo only. The arm does not follow this path.')

    def update(self):
        now = self.get_clock().now()
        elapsed = (now-self.start).nanoseconds*1e-9
        angle = elapsed * 0.4
        msg = TransformStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = 'demo_nozzle_tip'
        msg.transform.translation.x = 0.35 + 0.05*math.cos(angle)
        msg.transform.translation.y = 0.05*math.sin(angle)
        msg.transform.translation.z = 0.15
        # Downward nozzle with changing roll to expose star-profile orientation.
        msg.transform.rotation.x = math.cos(angle/2)
        msg.transform.rotation.y = math.sin(angle/2)
        self.broadcaster.sendTransform(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DemoNozzle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
