"""Standard recording: always the same topics, so every run can be evaluated the same way (report.py).

    ros2 run real_car record             until Ctrl+C -> ~/ws/data/bags/<date>_<time>
    ros2 run real_car record speed_60    -> ~/ws/data/bags/<date>_<time>_speed_60
At the end it says what is missing in the bag. Then: ros2 run real_car report <bag>
"""
import os
import signal
import subprocess
import sys
import time

import yaml
from rclpy.utilities import remove_ros_args

NEEDED = ['/scan', '/car_state/odom', '/car_state/frenet/odom', '/global_waypoints', '/drive', '/state', '/controller/cmd']
CAR = ['/odom', '/sensors/imu/raw', '/sensors/core', '/ackermann_cmd', '/teleop', '/joy', '/loc/pose', '/ekf/odom']
TEAM = ['/controller/status', '/mpc/predicted_path', '/local_waypoints', '/perception/detection/raw_obstacles',
        '/perception/obstacles', '/perception/opponent_trajectory', '/planner/avoidance/otwpnts', '/health/scan_fit']
OTHER = ['/car_state/pose', '/car_state/frenet/pose', '/controller/request_fallback', '/tf', '/tf_static', '/rosout',
         '/initialpose', '/sim/ground_truth/odom', '/opp_racecar/odom', '/opp_drive']
PATTERNS = ['/vrpn_mocap/.*', '/perception/.*markers.*', '/planner/.*markers.*']     # motion capture, RViz markers


def main():
    name = '_'.join([time.strftime('%Y%m%d_%H%M%S')] + remove_ros_args(sys.argv)[1:2])      # a launch file adds --ros-args
    out = os.path.expanduser(f'~/ws/data/bags/{name}')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    regex = '^(' + '|'.join(NEEDED + CAR + TEAM + OTHER + PATTERNS) + ')$'
    # Ctrl+C reaches the recorder too: it closes the bag, we only wait for it
    recorder = subprocess.Popen(['ros2', 'bag', 'record', '-o', out, '--regex', regex])
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda s, _: recorder.send_signal(signal.SIGINT) if s == signal.SIGTERM else None)
    recorder.wait()
    try:
        with open(f'{out}/metadata.yaml') as f:
            info = yaml.safe_load(f)['rosbag2_bagfile_information']
    except OSError:
        sys.exit('No recording.')
    seconds = info['duration']['nanoseconds'] * 1e-9
    count = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
    size = sum(os.path.getsize(f'{out}/{f}') for f in os.listdir(out)) / 1e6
    print(f'\n{out}: {seconds:.0f} s, {size:.0f} MB')
    for topic, n in sorted(count.items()):
        print(f'  {topic:40s}{n / max(seconds, 1e-3):8.1f} Hz')
    for text, topics in (('MISSING', NEEDED), ('not recorded (car only)', CAR), ('not recorded (team nodes)', TEAM)):
        missing = [t for t in topics if not count.get(t)]
        if missing:
            print(f"{text}: {' '.join(missing)}")


if __name__ == '__main__':
    main()
