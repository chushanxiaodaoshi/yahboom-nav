import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class CameraDown(Node):
    """Keep the camera tilt servo in a downward-facing position."""

    def __init__(self):
        super().__init__('camera_down')
        self.declare_parameter('tilt_angle', -60)
        self.declare_parameter('publish_period', 1.0)

        angle = self.get_parameter('tilt_angle').value
        self._angle = max(-90, min(20, int(angle)))
        period = max(0.1, float(self.get_parameter('publish_period').value))

        self._publisher = self.create_publisher(Int32, '/servo_s2', 10)
        self._timer = self.create_timer(period, self._publish_angle)
        self._publish_angle()
        self.get_logger().info(
            f'Keeping camera tilt at {self._angle} degrees on /servo_s2')

    def _publish_angle(self):
        message = Int32()
        message.data = self._angle
        self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = CameraDown()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
