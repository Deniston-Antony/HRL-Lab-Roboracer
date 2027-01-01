"""Watches the stack while the car drives: one line in RViz (/controller/overlay) and in the terminal.

  check                                               reaction
  is every topic still alive (and not old)?           error in the line
  localization: does the scan fit the map there?      no for 0.12 s: ask the controller for the fallback (FTG)
  localization: did the pose jump more than 0.3 m?    the same, at once
  race: tracker or planner silent for 0.5 s?          the same: FTG sees obstacles in the scan, the MPC would be blind
  controller node silent while the car should drive   brake: speed 0 on /drive until it is back
  the car should drive but stands still for 2 s       fallback until the car is 1 m past that place and points along
                                                      the track (3 to 9 s): FTG backs up and drives around what blocks it
  slow solver, fallback drives                        warning in the line

    ros2 run real_car health_monitor --ros-args -p map_name:=lab_ws26
    ... -p react:=false       only watch
The fit is the share of LiDAR beams that end within 0.2 m of a wall of the map. A good pose gives more than 90 %,
an opponent or boxes in view cost some percent.
"""
import os
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray
from f110_msgs.msg import ObstacleArray, OTWpntArray, OverlayText, State, WpntArray
from nav_msgs.msg import Odometry
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformException, TransformListener

from obstacle_perception.detector_node import load_wall_map
from real_car.sim import stamp, yaw_of

# topic: (type, lowest rate [Hz]). A topic counts only after its first message: not everybody runs everything.
TOPICS = {'/scan': (LaserScan, 25), '/car_state/odom': (Odometry, 25), '/state': (State, 20),
          '/controller/status': (DiagnosticArray, 40), '/perception/obstacles': (ObstacleArray, 10),
          '/planner/avoidance/otwpnts': (OTWpntArray, 10)}
NEEDED = ['/scan', '/car_state/odom', '/state']
RACE = ['/perception/obstacles', '/planner/avoidance/otwpnts']


class HealthMonitor(Node):
    def __init__(self):
        super().__init__('health_monitor')
        p = self.declare_parameter
        map_name = p('map_name', os.environ.get('LAB_CURRENT_MAP', '')).value
        self.react = p('react', True).value
        self.race = p('race', False).value                  # detector, tracker and planner must run
        self.min_fit = p('min_fit', 0.6).value              # below this the pose is wrong
        self.max_solve_ms = p('max_solve_ms', 10.0).value   # warning only, the MPC gives up at 15 ms
        self.stuck_time = p('stuck_time', 2.0).value        # [s] standing still while it should drive
        self.map = load_wall_map(map_name)
        if self.map is None:
            self.get_logger().error(f'No map "{map_name}": the localization is not checked')
        else:                       # distance to the nearest wall edge, also for points behind the wall
            self.map.dist = self.map.dist + distance_transform_edt(self.map.dist == 0) * self.map.res
        self.times = {t: deque(maxlen=60) for t in TOPICS}  # when the last messages arrived
        self.last = {}
        self.poses = deque(maxlen=20)                       # (stamp, x, y, yaw)
        self.scans = deque(maxlen=40)
        self.new_pose = time.time()                         # when the last pose with a new stamp arrived
        self.fit, self.bad_since, self.jump_time, self.solve_ms, self.steer = None, None, 0.0, 0.0, 0.0
        self.lidar = None                                   # (x, y, yaw) of the LiDAR on the car
        self.place, self.free_since = None, 0.0             # (since when, x, y) the car is here; FTG gets it free
        self.blind = False                                  # a race, but the tracker or the planner is silent
        self.line, self.stuck_s = None, 0.0                 # s, x, y of the raceline; where on it the car stood
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        for topic, (kind, _) in TOPICS.items():
            self.create_subscription(kind, topic, lambda m, t=topic: self.cb(t, m), 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.drive_cb, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self.line_cb, 1)
        self.fallback_pub = self.create_publisher(Bool, '/controller/request_fallback', 1)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.text_pub = self.create_publisher(OverlayText, '/controller/overlay', 1)
        self.fit_pub = self.create_publisher(Float32, '/health/scan_fit', 1)     # for the recording
        self.create_timer(0.02, self.watch_controller)
        self.create_timer(0.05, self.watch_localization)
        self.create_timer(0.1, self.watch_progress)
        self.create_timer(0.1, self.watch_obstacles)
        self.create_timer(0.5, self.report)

    # ---------------- callbacks ----------------
    def cb(self, topic, msg):
        self.times[topic].append(time.time())
        self.last[topic] = msg
        if topic == '/scan':
            self.scans.append(msg)
        if topic == '/car_state/odom' and (not self.poses or stamp(msg) != self.poses[-1][0]):
            p, v = msg.pose.pose, msg.twist.twist.linear.x
            pose = (stamp(msg), p.position.x, p.position.y, yaw_of(p.orientation))
            if not np.all(np.isfinite(pose)):   # the controller sees that itself
                return
            if self.poses and v > 0.3:          # standing: the car was placed by hand or with /initialpose
                old = self.poses[-1]
                jump = np.hypot(pose[1] - old[1], pose[2] - old[2]) - v * abs(pose[0] - old[0])
                if jump > 0.3 and pose[0] - old[0] < 0.5:
                    self.get_logger().error(f'The pose jumped by {jump:.2f} m')
                    self.jump_time = time.time()
                    self.request_fallback()     # for 1 s. Then the scan fit decides
            self.poses.append(pose)
            self.new_pose = time.time()
        if topic == '/controller/status':
            values = {v.key: v.value for v in msg.status[0].values}
            self.solve_ms = max(0.98 * self.solve_ms, float(np.nan_to_num(float(values.get('solve_ms', 'nan')))))

    def line_cb(self, msg):
        self.line = np.array([(w.s_m, w.x_m, w.y_m) for w in msg.wpnts])

    def drive_cb(self, msg):
        self.steer = msg.drive.steering_angle

    def silent(self, topic):
        """Seconds since the last message (0 = never seen)."""
        return time.time() - self.times[topic][-1] if self.times[topic] else 0.0

    def driving(self):
        """Does the state machine let the controller drive?"""
        return '/state' in self.last and self.last['/state'].beh_state != 'stop'

    # ---------------- controller node ----------------
    def watch_controller(self):
        # the controller sends a status in every tick, but only while the state machine lets it drive
        self.controller_dead = self.driving() and self.silent('/controller/status') > 0.1
        if self.controller_dead and self.react:
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.drive.speed, msg.drive.steering_angle = 0.0, self.steer
            self.drive_pub.publish(msg)

    # ---------------- perception ----------------
    def watch_obstacles(self):
        """Without detector or tracker the MPC sees nothing. It remembers the last obstacles for 1 s (obs_hold). Without the
        planner it only stops in front of every box."""
        self.blind = self.race and any(not self.times[t] or time.time() - self.times[t][-1] > 0.5 for t in RACE)
        if self.blind:
            self.request_fallback()

    # ---------------- stuck ----------------
    def watch_progress(self):
        now = time.time()
        if not self.driving() or not self.poses or now - self.new_pose > 0.3:       # an old pose stands still too, not the car
            self.place = None
            return
        _, x, y, _ = self.poses[-1]
        if self.place is None or np.hypot(x - self.place[1], y - self.place[2]) > 0.25:
            self.place = (now, x, y)
        if now - self.place[0] > self.stuck_time:
            self.get_logger().error('The car stands still: the fallback gets it free')
            self.free_since, self.place, self.stuck_s = now, (now + 3.0, x, y), self.on_track()[0]
        # The MPC can't take over beside the box or while the car points at a wall. The controller adds 1 s
        if self.free_since and (now > self.free_since + 8.0 or now > self.free_since + 2.0 and self.is_past()):
            self.free_since = 0.0
        if self.free_since:
            self.request_fallback()

    def on_track(self):
        """Where the car is along the raceline [m], and its angle to it."""
        if self.line is None or len(self.line) < 3:
            return 0.0, 0.0
        _, x, y, yaw = self.poses[-1]
        i = int(np.argmin(np.hypot(*(self.line[:, 1:] - (x, y)).T)))
        dx, dy = self.line[(i + 1) % len(self.line), 1:] - self.line[i - 1, 1:]
        return self.line[i, 0], (yaw - np.arctan2(dy, dx) + np.pi) % (2 * np.pi) - np.pi

    def is_past(self):
        """Has the car left the place where it stood 1 m behind, and does it point along the track?"""
        if self.line is None or len(self.line) < 3:
            return True
        (s, angle), length = self.on_track(), self.line[-1, 0]
        return (s - self.stuck_s + length / 2) % length - length / 2 > 1.0 and abs(angle) < 0.35

    # ---------------- localization ----------------
    def scan_fit(self):
        """Share of the beams that end near a wall when the car is where the localization says. None = unknown."""
        if self.map is None or not self.scans or not self.poses or self.silent('/scan') > 0.3:
            return None
        t, x, y, yaw = self.poses[-1]
        scan = min(self.scans, key=lambda m: abs(stamp(m) - t))
        if abs(stamp(scan) - t) > 0.1:      # no scan from the time of the last pose: that is an old pose, not a wrong one
            return None
        if self.lidar is None:
            for base in ('base_link', 'car_state/base_link'):       # car, simulator
                try:
                    tf = self.tf.lookup_transform(base, scan.header.frame_id, Time()).transform
                    self.lidar = (tf.translation.x, tf.translation.y, yaw_of(tf.rotation))
                    self.tf_listener.unregister()       # it never moves, and listening to /tf costs a lot of CPU time
                    break
                except TransformException:
                    pass
            if self.lidar is None:
                return None
        r = np.array(scan.ranges[::8])
        a = scan.angle_min + 8 * scan.angle_increment * np.arange(len(r)) + self.lidar[2]
        good = np.isfinite(r) & (r > 0.1) & (r < 10.0)
        if good.sum() < 30:
            return None
        bx, by = self.lidar[0] + r[good] * np.cos(a[good]), self.lidar[1] + r[good] * np.sin(a[good])
        c, s = np.cos(yaw), np.sin(yaw)
        return float(np.mean(self.map.distance(x + c * bx - s * by, y + s * bx + c * by) < 0.2))

    def watch_localization(self):
        self.fit = self.scan_fit()
        if self.fit is None:
            self.bad_since = None
            return
        self.fit_pub.publish(Float32(data=self.fit))
        if self.fit >= self.min_fit:
            self.bad_since = None
        else:
            self.bad_since = self.bad_since or time.time()
        if self.lost():
            self.request_fallback()

    def request_fallback(self):
        if self.react:
            self.fallback_pub.publish(Bool(data=True))      # the controller drives with FTG for 1 s after the last one

    def lost(self):
        return self.bad_since is not None and time.time() - self.bad_since > 0.12

    # ---------------- report ----------------
    def report(self):
        errors, warnings = [], []
        for topic, (_, min_hz) in TOPICS.items():
            hz = sum(time.time() - t < 1.0 for t in self.times[topic])
            if not self.times[topic]:
                if topic in NEEDED + RACE * self.race:
                    errors.append(f'{topic} never seen')
            elif hz < min_hz and not (topic == '/controller/status' and not self.controller_dead):
                errors.append(f'{topic} {hz} Hz')
        if self.controller_dead:
            errors.append('controller dead, braking')
        if self.poses and time.time() - self.new_pose > 0.3:
            errors.append(f'pose {time.time() - self.new_pose:.1f} s old')
        if self.lost():
            errors.append(f'LOCALIZATION LOST (scan fit {100 * self.fit:.0f} %)')
        if self.blind:
            errors.append('PERCEPTION OR PLANNER DEAD')
        if time.time() - self.jump_time < 3.0:
            warnings.append('the pose jumped')
        if self.free_since:
            warnings.append('stood still, FTG gets it free')
        status = self.last.get('/controller/status')
        if status and self.silent('/controller/status') < 0.5 and status.status[0].message == 'fallback':
            why = {v.key: v.value for v in status.status[0].values}.get('reason', '')
            warnings.append(f'fallback {status.status[0].name} drives: {why}')
        if self.solve_ms > self.max_solve_ms:
            warnings.append(f'slow solver: {self.solve_ms:.1f} ms')
        state = self.last['/state'].beh_state if '/state' in self.last else '-'
        text = ' | '.join(errors + warnings) or 'OK'
        line = f"{state}, scan fit {'-' if self.fit is None else f'{100 * self.fit:.0f} %'}: {text}"
        log = self.get_logger()                 # one call per severity: rclpy does not allow to mix them in one line
        if errors:
            log.error(line, throttle_duration_sec=1.0)
        elif warnings:
            log.warning(line, throttle_duration_sec=2.0)
        else:
            log.info(line, throttle_duration_sec=10.0)
        msg = OverlayText(text=line, width=900, height=60, text_size=14.0, line_width=2)
        msg.horizontal_alignment, msg.vertical_alignment = OverlayText.LEFT, OverlayText.BOTTOM
        msg.fg_color.a = 1.0
        msg.fg_color.r = 1.0 if errors or warnings else 0.2
        msg.fg_color.g = 0.2 if errors else 0.8
        self.text_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(HealthMonitor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
