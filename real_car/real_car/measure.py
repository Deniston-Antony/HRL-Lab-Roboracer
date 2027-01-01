"""Measure the car: steering, delay and braking. Hold RB: it drives, release RB: it brakes to 0.

    ros2 run real_car measure --ros-args -p mode:=circle -p steer:=0.3 -p speed:=0.8     3 x 3 m of free floor
    ros2 run real_car measure --ros-args -p mode:=delay  -p speed:=1.0                   8 x 2 m
    ros2 run real_car measure --ros-args -p mode:=brake  -p speed:=2.0                   6 x 1 m, straight
circle  real steering angle: delta = atan(L * yaw_rate / v), and the wheelbase with which tan(command) / wheelbase is
        the curve that the car really drives (kinematic_mpc.wheelbase). Use the mean of left and right
delay   weaves left and right in steps. The gyro shows when the wheels follow: dead time and speed of the servo
brake   drives straight up to `speed`, then commands 0: how fast does the wheel speed fall, how long is the way?
Speed from the VESC (/odom), yaw rate from the gyro (/sensors/imu/raw): the yaw rate in /odom is only computed from
the servo command. Commands go out on /teleop, which wins over /drive in the mux: do not touch LB while measuring.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Joy

STEP = 0.8                      # [s] mode delay: time between two steering steps
SIM_DELAY = 0.06                # [s] dead time this tool finds in the simulator with car_model.delay = 0


class Measure(Node):
    def __init__(self):
        super().__init__('measure')
        self.mode = self.declare_parameter('mode', 'circle').value
        self.L = self.declare_parameter('wheelbase', 0.33).value
        self.steer = self.declare_parameter('steer', 0.3).value
        self.speed = self.declare_parameter('speed', 0.8).value
        self.v = self.wz = 0.0
        self.rb_time = 0.0          # last time RB was seen pressed
        self.start = None           # RB pressed since then
        self.odom, self.gyro, self.cmd = [], [], []             # (t, v), (t, yaw rate), (t, speed, steer)
        self.results = []
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, '/sensors/imu/raw', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Joy, '/joy', self.joy_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(AckermannDriveStamped, '/teleop', 1)
        self.create_timer(0.02, self.loop)
        self.create_timer(1.0, self.report)
        self.say(f'{self.mode}: hold RB to drive with {self.speed} m/s, release it to brake')

    def say(self, text):
        self.get_logger().info(text)

    def odom_cb(self, msg):
        self.v = msg.twist.twist.linear.x
        self.odom.append((time.time(), self.v))

    def imu_cb(self, msg):
        self.wz = msg.angular_velocity.z
        self.gyro.append((time.time(), self.wz))

    def joy_cb(self, msg):
        if len(msg.buttons) > 5 and msg.buttons[5]:
            self.rb_time = time.time()

    # ---------------- driving ----------------
    def loop(self):
        now = time.time()
        held = now - self.rb_time < 0.2
        if held and self.start is None:
            self.start, self.done = now, False
            self.odom, self.gyro, self.cmd = [], [], []
        if not held and self.start is not None:
            self.finish()
            self.start = None
        if now - self.rb_time > 1.2:
            return                          # idle: publish nothing, LB teleop works as usual
        speed, steer = (self.speed, self.command_steer(now - self.start)) if held else (0.0, 0.0)
        if self.mode == 'brake' and held:
            speed, steer = self.brake_program(now), 0.0
        self.cmd.append((now, speed, steer))
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed, msg.drive.steering_angle = float(speed), float(steer)
        self.pub.publish(msg)

    def command_steer(self, t):
        if self.mode != 'delay':
            return self.steer
        if t < 1.0:                         # get up to speed first
            return 0.0
        amplitude = min(abs(self.steer), 0.2)
        return amplitude * (1 if int((t - 1.0 + STEP / 2) / STEP) % 2 == 0 else -1)     # half a step first: the car weaves around a line

    def brake_program(self, now):
        """Full speed until it is reached for 0.4 s, then 0."""
        fast = [t for t, v in self.odom if v > 0.95 * self.speed]
        if self.done or (fast and now - fast[0] > 0.4):
            if not self.done:
                self.done, self.t_brake = True, now
            return 0.0
        return self.speed

    # ---------------- results ----------------
    def report(self):
        if self.start is None:
            return
        if self.mode == 'circle':
            t, v = np.array(self.odom).T if self.odom else (np.zeros(0), np.zeros(0))
            tg, wz = np.array(self.gyro).T if self.gyro else (np.zeros(0), np.zeros(0))
            if len(t) < 10 or len(tg) < 10:
                self.get_logger().warning('No /odom or /sensors/imu/raw')
                return
            v = np.interp(tg, t, v)
            ok = v > 0.8 * self.speed       # steady part of the circle only
            if ok.sum() > 20:
                delta = float(np.median(np.arctan(self.L * wz[ok] / v[ok])))
                radius = self.L / math.tan(delta) if abs(delta) > 1e-3 else math.inf
                like = f', like a car with wheelbase {math.tan(self.steer) * radius:.2f} m' if abs(self.steer) > 0.05 else ''
                self.say(f'cmd {self.steer:+.3f} rad -> real {delta:+.3f} rad (median of {ok.sum()}), circle radius {radius:+.2f} m{like} '
                         f'| now {self.v:.2f} m/s, yaw rate {self.wz:+.2f} rad/s')
        elif self.mode == 'brake' and self.done and self.v < 0.05:
            self.say('Standing. Release RB')

    def finish(self):
        """RB was released: evaluate the run."""
        if self.mode == 'delay':
            self.evaluate_delay()
        elif self.mode == 'brake':
            if self.done:
                self.evaluate_brake()
            else:
                self.say(f'It never reached {self.speed} m/s (at most {max((v for _, v in self.odom), default=0.0):.2f}): nothing measured')

    def evaluate_delay(self):
        """Which dead time and servo speed explain the gyro best? Model: wheel angle = command, late and with limited speed."""
        cmd, gyro, odom = np.array(self.cmd), np.array(self.gyro), np.array(self.odom)
        t0 = self.start + 1.0
        if len(cmd) == 0 or cmd[-1, 0] - t0 < 3 * STEP or len(gyro) < 50 or len(odom) < 50:
            self.say('Too short: hold RB for at least 4 s')
            return
        t = np.arange(self.start, cmd[-1, 0], 0.005)
        now = np.interp(gyro[:, 0], odom[:, 0], odom[:, 1])
        use = (gyro[:, 0] > t0) & (gyro[:, 0] < cmd[-1, 0] - 0.05)
        if np.mean(now[use]) < 0.3 * self.speed:
            self.say(f'The car did not drive ({np.mean(now[use]):.2f} m/s): nothing measured')
            return
        best = None
        for rate in (1.5, 2.0, 2.5, 3.2, 4.0, 5.0, 7.0, 10.0):
            angle, moved = 0.0, np.zeros(len(t))
            wish = cmd[np.clip(np.searchsorted(cmd[:, 0], t, side='right') - 1, 0, None), 2]
            for k in range(len(t)):
                angle += np.clip(wish[k] - angle, -rate * 0.005, rate * 0.005)
                moved[k] = angle
            for delay in np.arange(0.0, 0.25, 0.002):
                model = now[use] * np.tan(np.interp(gyro[use, 0] - delay, t, moved)) / self.L
                gain, offset = np.polyfit(model, gyro[use, 1], 1)       # calibration errors don't matter here
                error = float(np.std(gyro[use, 1] - gain * model - offset))
                if best is None or error < best[0]:
                    best = (error, delay, rate, gain)
        error, delay, rate, gain = best
        self.results.append(delay)
        self.say(f'dead time {1000 * delay:.0f} ms, servo {rate:.1f} rad/s, steering gain {gain:.2f} (fit error {error:.3f} rad/s). '
                 f'All runs: {1000 * np.mean(self.results):.0f} +- {1000 * np.std(self.results):.0f} ms. '
                 f'The simulator is as late as this car with car_model.delay = {max(np.mean(self.results) - SIM_DELAY, 0):.3f} s')

    def evaluate_brake(self):
        odom = np.array(self.odom)
        t, v = odom[:, 0] - self.t_brake, odom[:, 1]
        v0 = float(np.median(v[(t > -0.3) & (t < 0)]))
        part = (t > 0) & (v < 0.85 * v0) & (v > 0.2 * v0)
        if part.sum() < 3:
            self.say(f'The speed fell from {v0:.2f} m/s to 0 within {np.sum(part) + 1} messages: too fast to measure, drive faster')
            return
        slope, shift = np.polyfit(t[part], v[part], 1)
        late = (v0 - shift) / slope                             # where the braking line meets the old speed
        after = t > 0
        way = float(np.trapz(np.clip(v[after], 0, None), t[after]))
        self.results.append(-slope)
        self.say(f'from {v0:.2f} m/s: braking {-slope:.1f} m/s^2, starts {1000 * late:.0f} ms after the command, stops after {way:.2f} m. '
                 f'All runs: {np.mean(self.results):.1f} +- {np.std(self.results):.1f} m/s^2')


def main():
    rclpy.init()
    try:
        rclpy.spin(Measure())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
