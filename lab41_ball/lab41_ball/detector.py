import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge

from .vision import find_ball


class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector')
        self.declare_parameter('color', 'pink')
        self.declare_parameter('image_topic', 'camera/image_raw')
        self.declare_parameter('min_radius_px', 4)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('rotate_180', True)
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(Point, 'ball', 10)
        self.debug = self.create_publisher(Image, 'ball_debug', 1)
        self.subscription = self.create_subscription(Image, self.get_parameter('image_topic').value,
                                                     self.listener_callback, qos_profile_sensor_data)
        self.get_logger().info('Lookin for a %s ball' % self.get_parameter('color').value)

    def listener_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.get_parameter('rotate_180').value:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        ball, small, _ = find_ball(frame, self.get_parameter('color').value,
                                   int(self.get_parameter('min_radius_px').value))
        out = Point()
        if ball is not None:
            out.x, out.y, out.z = float(ball[0]), float(ball[1]), 1.0
        self.publisher_.publish(out)
        if self.get_parameter('publish_debug').value and self.debug.get_subscription_count():
            if ball is not None:
                cx = int((ball[0] + 1) * small.shape[1] / 2)
                cy = int(ball[2] * small.shape[0])
                cv2.circle(small, (cx, cy), int(ball[1]), (0, 255, 0), 2)
            self.debug.publish(self.bridge.cv2_to_imgmsg(small, 'bgr8'))


def main(args=None):
    rclpy.init(args=args)
    ball_detector = BallDetector()
    try:
        rclpy.spin(ball_detector)
    except KeyboardInterrupt:
        pass
    ball_detector.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
