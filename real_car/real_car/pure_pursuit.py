"""Pure pursuit on the global raceline: a low-speed check of the whole stack.

Drives only while the state machine enables the controller (/controller/cmd), so the
deadman (RB) and the emergency stop of the stack keep working.
Every parameter can be changed while it runs:  ros2 param set /pure_pursuit v_max 1.5
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ControllerCmd, WpntArray
from nav_msgs.msg import Odometry

DEFAULTS = {'wheelbase': 0.33, 'max_steer': 0.4189, 'speed_scale': 0.3, 'v_max': 1.0,
            'l1_m': 0.3, 'l1_q': 0.6}


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.wpnts = self.odom = None
        self.enabled, self.cmd_time = False, 0.0
        self.create_subscription(WpntArray, '/global_waypoints', self.wpnts_cb, 1)
        self.create_subscription(Odometry, '/car_state/odom', self.odom_cb, 1)
        self.create_subscription(ControllerCmd, '/controller/cmd', self.cmd_cb, 1)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.create_timer(1 / 40, self.loop)

    def p(self, name):
        return self.get_parameter(name).value

    def wpnts_cb(self, msg):
        self.wpnts = np.array([[w.x_m, w.y_m, w.vx_mps] for w in msg.wpnts])

    def odom_cb(self, msg):
        self.odom = msg

    def cmd_cb(self, msg):
        self.enabled, self.cmd_time = msg.enabled, time.time()

    def loop(self):
        # state machine silent for 0.5 s (crashed or stopped) counts as "disabled"
        if not self.enabled or time.time() - self.cmd_time > 0.5 or self.wpnts is None or self.odom is None:
            return
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        v = max(self.odom.twist.twist.linear.x, 0.0)

        # nearest raceline point, then the first point after it that is at least L1 away
        rel = self.wpnts[:, :2] - [pose.position.x, pose.position.y]
        i = int(np.argmin(np.hypot(rel[:, 0], rel[:, 1])))
        ahead = np.roll(rel, -i, axis=0)
        l1 = self.p('l1_m') * v + self.p('l1_q')
        dx, dy = ahead[int(np.argmax(np.hypot(ahead[:, 0], ahead[:, 1]) >= l1))]

        # pure pursuit: delta = atan(2 L sin(alpha) / ld) = atan(2 L y_car / ld^2)
        y_car = -math.sin(yaw) * dx + math.cos(yaw) * dy
        steer = math.atan(2 * self.p('wheelbase') * y_car / max(dx * dx + dy * dy, 1e-6))

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(np.clip(steer, -self.p('max_steer'), self.p('max_steer')))
        msg.drive.speed = float(min(self.wpnts[i, 2] * self.p('speed_scale'), self.p('v_max')))
        self.drive_pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(PurePursuit())
