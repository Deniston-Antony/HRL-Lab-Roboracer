"""Checklist before a run: sensors, battery, localization, raceline, speed, recording. It never moves the car.

    ros2 run real_car car_check             with the team launch running, 5 s
    ros2 run real_car car_check --teleop    only sensors and teleop: hold LB and move both sticks while it runs
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Joy, LaserScan
from std_msgs.msg import Float32

from real_car.speed import get, running
from real_car.sim import yaw_of

SECONDS = 5.0
LOW_CELL = 3.7                  # [V] per LiPo cell, standing still


def scan_info(m):
    r = np.array(m.ranges, float)
    r[~np.isfinite(r) | (r <= 0)] = np.inf
    k = int(np.argmin(r))
    if not np.isfinite(r[k]):
        return False, f'{len(r)} beams, all invalid!'
    return True, (f'{len(r)} beams, closest {r[k]:.2f} m at {math.degrees(m.angle_min + k * m.angle_increment):+.0f} deg'
                  + (' (the car itself? Then raise ftg.min_range)' if r[k] < 0.15 else ''))


def joy_info(m):
    if len(m.buttons) < 8:
        return False, f'only {len(m.buttons)} buttons: is the switch of the gamepad on D?'
    return not m.buttons[7], f'LB {m.buttons[4]}, RB {m.buttons[5]}, emergency stop {m.buttons[7]}'


def battery_info(m):
    volt = m.state.voltage_input
    cells = math.ceil(volt / 4.25)
    return volt / max(cells, 1) > LOW_CELL, f'{volt:.1f} V = {volt / max(cells, 1):.2f} V per cell ({cells} cells)'


# topic: (type, lowest rate [Hz], message -> (ok, text))
SENSORS = {
    '/scan': (LaserScan, 35, scan_info),
    '/odom': (Odometry, 20, lambda m: (True, f'wheel speed {m.twist.twist.linear.x:+.2f} m/s')),
    '/sensors/imu/raw': (Imu, 20, lambda m: (True, f'yaw rate {m.angular_velocity.z:+.2f} rad/s')),
    '/joy': (Joy, 5, joy_info),
}
CAR_ONLY = ['/odom', '/sensors/imu/raw', '/joy', '/sensors/core']       # the simulator does not have them
TELEOP = {'/teleop': (AckermannDriveStamped, 1, lambda m: (True, f'speed {m.drive.speed:+.2f} m/s, steering {m.drive.steering_angle:+.2f} rad'))}
DRIVING = {
    '/car_state/odom': (Odometry, 35, lambda m: (True, f'x {m.pose.pose.position.x:+.2f}, y {m.pose.pose.position.y:+.2f}')),
    '/health/scan_fit': (Float32, 10, lambda m: (m.data > 0.8, f'{100 * m.data:.0f} % of the beams end on a wall of the map'
                                                 + ('' if m.data > 0.8 else ': set the pose in RViz (2D Pose Estimate)'))),
    '/car_state/frenet/odom': (Odometry, 35, lambda m: (abs(m.pose.pose.position.y) < 0.6,
                                                         f's {m.pose.pose.position.x:.1f} m, {m.pose.pose.position.y:+.2f} m beside the raceline')),
    '/global_waypoints': (WpntArray, 0.3, lambda m: (len(m.wpnts) > 10, f'{m.wpnts[-1].s_m:.1f} m, up to {max(w.vx_mps for w in m.wpnts):.1f} m/s')),
}
BY_HAND = ['track clear, everybody behind the barrier', 'one person has the joystick and does nothing else',
           'RB released -> the car stops, tried once at low speed today']


def main():
    teleop = '--teleop' in sys.argv
    topics = {**SENSORS, **(TELEOP if teleop else DRIVING)}
    try:
        from vesc_msgs.msg import VescStateStamped
        topics['/sensors/core'] = (VescStateStamped, 5, battery_info)
    except ImportError:
        print('(no vesc_msgs here: the battery is not checked)')
    rclpy.init()
    node = Node('car_check')
    count, last = {t: 0 for t in topics}, {}

    def make_cb(topic):
        def cb(msg):
            count[topic] += 1
            last[topic] = msg
        return cb
    for topic, (kind, _, _) in topics.items():
        node.create_subscription(kind, topic, make_cb(topic), qos_profile_sensor_data)
    print(f'Listening for {SECONDS:.0f} s ...' + (' hold LB and move both sticks' if teleop else ''))
    end = time.time() + SECONDS
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    bad = 0
    in_sim = 'bridge' in node.get_node_names()

    def line(ok, name, text):
        nonlocal bad
        bad += not ok
        print(f"{'ok ' if ok else 'BAD'}  {name:26s}{text}")
    for topic, (_, min_hz, info) in topics.items():
        hz = count[topic] / SECONDS
        if topic not in last:
            if not (in_sim and topic in CAR_ONLY):
                line(False, topic, 'no message')
            continue
        ok, text = info(last[topic])
        line(ok and hz >= min_hz, topic, f'{hz:5.1f} Hz' + (f' (should be {min_hz} or more)' if hz < min_hz else '') + f'  {text}')
    if '/car_state/odom' in last and '/global_waypoints' in last:
        p, w = last['/car_state/odom'].pose.pose, last['/global_waypoints'].wpnts
        i = min(range(len(w)), key=lambda k: math.hypot(w[k].x_m - p.position.x, w[k].y_m - p.position.y))
        a, b = w[i], w[(i + 3) % (len(w) - 1)]
        turn = math.degrees(math.remainder(yaw_of(p.orientation) - math.atan2(b.y_m - a.y_m, b.x_m - a.x_m), math.tau))
        line(abs(turn) < 45, 'direction', f'{turn:+.0f} deg to the raceline' + ('' if abs(turn) < 45 else ': turn the car or fix the pose'))
    if not teleop:
        controllers = running(node)
        for name, (now, _) in controllers.items():
            line(True, name, f'speed {100 * now:.0f} % (change it: ros2 run real_car speed 50)')
            main_controller = get(node, name, 'controller')
            if main_controller == 'kinematic_mpc':          # without acados only the fallback runs
                ok = node.count_publishers('/mpc/predicted_path') > 0
                line(ok, 'MPC', 'ready' if ok else 'did not start, FTG would drive: see the error in the terminal of the launch')
            elif main_controller:
                line(True, main_controller, 'drives alone, without the MPC')
        if not controllers:
            line(False, 'controller', 'no controller is running')
        line('rosbag2_recorder' in node.get_node_names(), 'recording', 'ros2 run real_car record <name>')
        for text in BY_HAND:
            print(f'[ ]  {text}')
    print(f"\n{'All good.' if not bad else f'{bad} problems: do not drive yet.'}")
    sys.exit(bool(bad))


if __name__ == '__main__':
    main()
