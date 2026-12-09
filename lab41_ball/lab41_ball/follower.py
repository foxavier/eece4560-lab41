import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Float32

from .pid import PID

OBJECTS = {'ball': 0.040, 'ghost': 0.054}


class BallFollower(Node):
    def __init__(self):
        super().__init__('ball_follower')
        params = {'object': 'ball', 'object_diameter_m': 0.0,
                  'image_width_px': 320.0, 'hfov_deg': 53.5,
                  'desired_distance_m': 0.10, 'distance_deadband_m': 0.01, 'heading_deadband': 0.05,
                  'heading_kp': 3.0, 'heading_ki': 0.0, 'heading_kd': 0.3, 'max_omega': 3.0,
                  'distance_kp': 2.0, 'distance_ki': 0.0, 'distance_kd': 0.2, 'max_v': 0.35,
                  'lost_timeout_s': 0.5}
        for name, value in params.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        diameter = float(p('object_diameter_m')) or OBJECTS[p('object')]
        focal_px = (p('image_width_px') / 2.0) / math.tan(math.radians(p('hfov_deg') / 2.0))
        self.size_to_distance = focal_px * diameter / 2.0
        self.desired_distance = float(p('desired_distance_m'))
        self.distance_deadband = float(p('distance_deadband_m'))
        self.heading_deadband = float(p('heading_deadband'))
        self.lost_timeout = float(p('lost_timeout_s'))
        self.heading_pid = PID(p('heading_kp'), p('heading_ki'), p('heading_kd'), p('max_omega'))
        self.distance_pid = PID(p('distance_kp'), p('distance_ki'), p('distance_kd'), p('max_v'))
        self.last_time = None
        self.last_seen = None
        self.cmd_pub = self.create_publisher(Twist, 'autonomous_cmd_vel', 1)
        self.distance_pub = self.create_publisher(Float32, 'ball_distance', 10)
        self.create_subscription(Point, 'ball', self.ball_callback, 10)
        self.create_timer(0.1, self.lost_check)
        self.get_logger().info('Objcet %.3f m, focal %.0f px, desired distnace %.2f m'
                               % (diameter, focal_px, self.desired_distance))

    def stop(self):
        self.heading_pid.reset()
        self.distance_pid.reset()
        self.cmd_pub.publish(Twist())

    def ball_callback(self, msg):
        t = time.monotonic()
        dt = 0.0 if self.last_time is None else t - self.last_time
        self.last_time = t
        if msg.z < 0.5 or msg.y <= 0:
            self.stop()
            return
        self.last_seen = t
        distance = self.size_to_distance / msg.y
        self.distance_pub.publish(Float32(data=float(distance)))
        cmd = Twist()
        if abs(msg.x) < self.heading_deadband:
            self.heading_pid.reset()
        elif dt:
            cmd.angular.z = self.heading_pid.update(0.0, msg.x, dt)
        if abs(distance - self.desired_distance) < self.distance_deadband:
            self.distance_pid.reset()
        elif dt:
            cmd.linear.x = -self.distance_pid.update(self.desired_distance, distance, dt)
        self.cmd_pub.publish(cmd)

    def lost_check(self):
        if self.last_seen is None or time.monotonic() - self.last_seen > self.lost_timeout:
            self.stop()


def main(args=None):
    rclpy.init(args=args)
    node = BallFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
