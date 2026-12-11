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
                  'heading_kp': 1.2, 'heading_ki': 0.0, 'heading_kd': 0.1, 'max_omega': 0.8,
                  'distance_kp': 0.8, 'distance_ki': 0.0, 'distance_kd': 0.05, 'max_v': 0.10,
                  'lost_timeout_s': 0.5, 'filter_alpha': 0.35, 'max_accel': 0.25, 'max_alpha': 1.5,
                  'rate_hz': 20.0}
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
        self.alpha = float(p('filter_alpha'))
        self.max_accel = float(p('max_accel'))
        self.max_alpha = float(p('max_alpha'))
        self.period = 1.0 / float(p('rate_hz'))
        self.heading_pid = PID(p('heading_kp'), p('heading_ki'), p('heading_kd'), p('max_omega'))
        self.distance_pid = PID(p('distance_kp'), p('distance_ki'), p('distance_kd'), p('max_v'))
        self.last_time = None
        self.last_seen = None
        self.ball_x = None
        self.ball_size = None
        self.target = Twist()
        self.v = 0.0
        self.w = 0.0
        self.publisher_ = self.create_publisher(Twist, 'autonomous_cmd_vel', 10)
        self.distance_publisher = self.create_publisher(Float32, 'ball_distance', 10)
        self.subscription = self.create_subscription(Point, 'ball', self.listener_callback, 10)
        self.lost_timer = self.create_timer(0.1, self.lost_callback)
        self.timer = self.create_timer(self.period, self.timer_callback)
        self.get_logger().info('Objcet %.3f m, focal %.0f px, desired distnace %.2f m'
                               % (diameter, focal_px, self.desired_distance))

    def stop(self):
        self.heading_pid.reset()
        self.distance_pid.reset()
        self.ball_x = None
        self.ball_size = None
        self.target = Twist()

    def listener_callback(self, msg):
        t = time.monotonic()
        dt = 0.0 if self.last_time is None else t - self.last_time
        self.last_time = t
        if msg.z < 0.5 or msg.y <= 0:
            self.stop()
            return
        self.last_seen = t
        a = self.alpha
        self.ball_x = msg.x if self.ball_x is None else a * msg.x + (1 - a) * self.ball_x
        self.ball_size = msg.y if self.ball_size is None else a * msg.y + (1 - a) * self.ball_size
        distance = self.size_to_distance / self.ball_size
        dist_msg = Float32()
        dist_msg.data = float(distance)
        self.distance_publisher.publish(dist_msg)
        cmd = Twist()
        if abs(self.ball_x) < self.heading_deadband:
            self.heading_pid.reset()
        elif dt:
            cmd.angular.z = self.heading_pid.update(0.0, self.ball_x, dt)
        if abs(distance - self.desired_distance) < self.distance_deadband:
            self.distance_pid.reset()
        elif dt:
            cmd.linear.x = -self.distance_pid.update(self.desired_distance, distance, dt)
        self.target = cmd

    def lost_callback(self):
        if self.last_seen is None or time.monotonic() - self.last_seen > self.lost_timeout:
            self.stop()

    def timer_callback(self):
        dv = self.target.linear.x - self.v
        dw = self.target.angular.z - self.w
        step_v = self.max_accel * self.period
        step_w = self.max_alpha * self.period
        self.v += max(-step_v, min(step_v, dv))
        self.w += max(-step_w, min(step_w, dw))
        msg = Twist()
        msg.linear.x = self.v
        msg.angular.z = self.w
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    ball_follower = BallFollower()
    try:
        rclpy.spin(ball_follower)
    except KeyboardInterrupt:
        pass
    ball_follower.publisher_.publish(Twist())
    ball_follower.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
