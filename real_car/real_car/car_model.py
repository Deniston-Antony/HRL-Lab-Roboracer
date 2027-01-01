"""Makes the simulator behave like the real car. SIM ONLY, started with car:=true.

The values of the real car are in config/car_model.yaml (fit_car finds them in a recording). The simulator does what
/drive says at once and forever. The car does not:
    /teleop, /drive -> mux -> dead time -> speed ramp, steering speed, calibration errors -> simulator
  mux        /teleop wins over /drive. A command older than 0.2 s is dropped (mux.yaml): then the car rolls out
  delay      [s]     from the command to the wheels, all delays of the car together (localization, VESC, servo)
  accel      [m/s^2] speed ramp upwards, 0 = no ramp
  brake      [m/s^2] speed ramp downwards, 0 = no ramp
  steer_rate [rad/s] speed of the servo, 0 = the one of the simulator (3.2)
  steer_offset [rad], steer_gain [-], speed_gain [-]   calibration errors
  scan_rate  [Hz]    the car's LiDAR (Hokuyo) sends 40 scans per second, the simulator 100: /sim/scan -> /scan
After a reset (/initialpose) the car stands still, also here: old commands are forgotten.
It also publishes what the car's VESC publishes, so the car tools can be tested here:
    /odom (wheel speed; yaw rate from the steering command) and /sensors/imu/raw (gyro), both 50 Hz
All parameters can be changed while it runs; the autotuner does that (config/worlds.yaml).
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

DEFAULTS = {'delay': 0.0, 'accel': 0.0, 'brake': 0.0, 'steer_rate': 0.0, 'max_steer': 0.4189,
            'steer_offset': 0.0, 'steer_gain': 1.0, 'speed_gain': 1.0, 'scan_rate': 40.0}       # nothing changes
DT = 0.01               # the simulator steps at 100 Hz
TIMEOUT = 0.2           # [s] mux.yaml
COAST = 1.0             # [m/s^2] rolling out without a command (guess)
WHEELBASE = 0.33        # [m] vesc.yaml


class CarModel(Node):
    def __init__(self):
        super().__init__('car_model')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.stand_still()
        self.truth = None
        self.next_scan = 0.0
        for topic in self.last:
            self.create_subscription(AckermannDriveStamped, topic, lambda m, t=topic: self.cmd_cb(t, m), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.stand_still, 10)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.truth_cb, 10)
        self.sim_pub = self.create_publisher(AckermannDriveStamped, '/sim/drive', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/sensors/imu/raw', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/sim/scan', self.scan_cb, 10, raw=True)    # raw: only passed on
        self.create_timer(DT, self.loop)
        self.create_timer(0.02, self.telemetry)

    def stand_still(self, _=None):
        self.last = {'/drive': (-1e9, 0.0, 0.0), '/teleop': (-1e9, 0.0, 0.0)}   # (time, speed, steer)
        self.queue = deque()                                # commands on their way: (time, speed or None, steer)
        self.target, self.speed, self.steer = (None, 0.0), 0.0, 0.0

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd_cb(self, topic, msg):
        if not (math.isfinite(msg.drive.speed) and math.isfinite(msg.drive.steering_angle)):
            self.get_logger().error(f'NaN on {topic}! Nobody knows what the real motor driver does with it.',
                                    throttle_duration_sec=1.0)
            return                      # here: like no command, the car rolls out
        self.last[topic] = (self.now(), msg.drive.speed, msg.drive.steering_angle)

    def truth_cb(self, msg):
        self.truth = msg

    def scan_cb(self, data):
        now = self.now()
        if now >= self.next_scan:
            self.next_scan = max(self.next_scan + 1.0 / self.get_parameter('scan_rate').value, now)
            self.scan_pub.publish(data)

    def loop(self):
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        now = self.now()
        fresh = [c for c in (self.last['/teleop'], self.last['/drive']) if now - c[0] < TIMEOUT]
        self.queue.append((now, fresh[0][1], fresh[0][2]) if fresh else (now, None, self.target[1]))
        while self.queue and self.queue[0][0] <= now - p['delay']:
            self.target = self.queue.popleft()[1:]
        speed, steer = self.target
        if speed is None:                                   # no command: the motor is released
            speed, up, down = 0.0, math.inf, COAST
        else:
            speed, up, down = speed * p['speed_gain'], p['accel'] or math.inf, p['brake'] or math.inf
        self.speed += np.clip(speed - self.speed, -down * DT, up * DT)
        steer = np.clip(steer * p['steer_gain'] + p['steer_offset'], -p['max_steer'], p['max_steer'])
        turn = (p['steer_rate'] or math.inf) * DT
        self.steer += np.clip(steer - self.steer, -turn, turn)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed, msg.drive.steering_angle = float(self.speed), float(self.steer)
        self.sim_pub.publish(msg)

    def telemetry(self):
        if self.truth is None:
            return
        v, yaw_rate = self.truth.twist.twist.linear.x, self.truth.twist.twist.angular.z
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = v * math.tan(self.target[1]) / WHEELBASE
        self.odom_pub.publish(odom)
        imu = Imu()
        imu.header.stamp = odom.header.stamp
        imu.angular_velocity.z = yaw_rate + float(np.random.normal(0.0, 0.02))
        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    try:
        rclpy.spin(CarModel())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
