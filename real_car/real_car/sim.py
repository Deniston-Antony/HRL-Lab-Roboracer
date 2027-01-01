"""One simulator on its own ROS_DOMAIN_ID: start, stop, reset, set parameters, listen.

Used by autotune.py, failure_test.py and race_test.py. Several Sims can run at the same time,
they don't see each other. SIM ONLY: reset() teleports the car with /initialpose.
"""
import math
import os
import signal
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rcl_interfaces.srv import GetParameters, SetParameters
from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray
from f110_msgs.msg import WpntArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

STOP = threading.Event()        # Ctrl+C


class Stopped(Exception):
    pass


def stop_on_signals():
    """Ctrl+C, kill and a closed terminal end the program cleanly: every Sim stops its launch."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: STOP.set())


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def find(name):
    """A file here, or in the config folder of this package."""
    path = os.path.expanduser(name)
    return path if os.path.exists(path) else os.path.join(get_package_share_directory('real_car'), 'config', name)


def settings(package, file, node):
    """Parameters of one node from a config file of the stack: {'kinematic_mpc.v_max': 2.0, ...}"""
    def flat(tree, name=''):
        for k, v in tree.items():
            yield from flat(v, f'{name}{k}.') if isinstance(v, dict) else [(name + k, v)]
    with open(f'{get_package_share_directory(package)}/config/{file}') as f:
        return dict(flat(yaml.safe_load(f).get(node, {}).get('ros__parameters', {})))


def draw_worlds(ranges, n, seed):
    """n worlds = {node: {parameter: value}}. ranges: a file like worlds.yaml or its content. Every range is covered
    evenly (Latin hypercube)."""
    if isinstance(ranges, str):
        with open(find(ranges)) as f:
            ranges = yaml.safe_load(f)
    rng, worlds = np.random.default_rng(seed), [{} for _ in range(n)]
    for name, (low, high) in (ranges or {}).items():
        node, param = name.split('.', 1)            # /controller.ftg.max_speed
        for world, u in zip(worlds, (rng.permutation(n) + rng.random(n)) / n):
            world.setdefault(node, {})[param] = float(low + u * (high - low))
    return worlds


class Sim:
    """Only one thread may use it at a time."""

    def __init__(self, domain, launch=''):
        """launch = arguments of 'ros2 launch' ('' = use a sim that is already running on this domain)."""
        self.domain, self.proc = domain, None
        self.launch = launch.replace(':=~/', ':=' + os.path.expanduser('~/'))      # start() gives it another HOME
        self.wpnts = self.frenet = None     # raceline (s, x, y, d_left, d_right), newest (t, s, d)
        self.clear()
        self.clients = {}
        if launch:                          # keep our own simulators on this machine
            os.environ['CYCLONEDDS_URI'] = os.path.join(os.environ['LAB_ROOT'], 'src/core/system/cyclone/cyclone_lo.xml')
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(f'sim_user_{domain}', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        sub = self.node.create_subscription
        sub(WpntArray, '/global_waypoints', self.wpnts_cb, 1)
        sub(Odometry, '/car_state/frenet/odom', self.frenet_cb, 10)
        sub(Odometry, '/sim/ground_truth/odom', self.truth_cb, 10)
        sub(AckermannDriveStamped, '/drive', self.drive_cb, 10)
        sub(DiagnosticArray, '/controller/status', self.status_cb, 10)
        self.reset_pub = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)

    def clear(self):
        """Forget what was recorded."""
        self.truth = []                     # (t, x, y, v) of the simulator
        self.steer = []                     # (t, commanded steering)
        self.fallback = ''                  # why the fallback was driving, '' = it was not

    # ---------------- callbacks ----------------
    def wpnts_cb(self, msg):
        self.wpnts = np.array([[w.s_m, w.x_m, w.y_m, w.d_left, w.d_right] for w in msg.wpnts])

    def frenet_cb(self, msg):
        self.frenet = (stamp(msg), msg.pose.pose.position.x, msg.pose.pose.position.y)

    def truth_cb(self, msg):
        p = msg.pose.pose.position
        self.truth.append((stamp(msg), p.x, p.y, msg.twist.twist.linear.x))

    def drive_cb(self, msg):
        self.steer.append((stamp(msg), msg.drive.steering_angle))

    def status_cb(self, msg):
        status = msg.status[0]
        if status.message == 'fallback':
            self.fallback = {v.key: v.value for v in status.values}.get('reason') or 'yes'

    # ---------------- ROS ----------------
    def spin(self, seconds=0.0):
        """Handle the next message, or all messages of the next `seconds`."""
        end = time.time() + seconds
        while True:
            if STOP.is_set():
                raise Stopped
            self.executor.spin_once(timeout_sec=0.05)
            if time.time() >= end:
                return

    def client(self, node, kind):
        if (node, kind) not in self.clients:
            srv = {'get': (GetParameters, 'get_parameters'), 'set': (SetParameters, 'set_parameters')}[kind]
            self.clients[node, kind] = self.node.create_client(srv[0], f'{node}/{srv[1]}')
        return self.clients[node, kind]

    def call(self, client, request):
        if not client.wait_for_service(20.0):
            raise RuntimeError(f'{client.srv_name} is not there. Is the node running?')
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=60.0)
        if not future.done():
            raise RuntimeError(f'{client.srv_name} does not answer')
        return future.result()

    def get_params(self, node, names):
        names = list(names)
        values = [parameter_value_to_python(v)
                  for v in self.call(self.client(node, 'get'), GetParameters.Request(names=names)).values]
        if len(values) < len(names) or None in values:
            raise RuntimeError(f'{node} does not have all of these parameters: {names}')
        return dict(zip(names, values))

    def set_params(self, node, params):
        result = self.call(self.client(node, 'set'), SetParameters.Request(
            parameters=[Parameter(k, value=v).to_parameter_msg() for k, v in params.items()]))
        if not all(r.successful for r in result.results):
            raise RuntimeError(f'Could not set the parameters of {node}: {params}')

    # ---------------- start and stop ----------------
    def start(self):
        """Launch the simulator of this domain."""
        self.spin(1.0)
        if self.node.count_publishers('/sim/ground_truth/odom'):
            raise RuntimeError(f'A simulator is already running on ROS_DOMAIN_ID {self.domain}. '
                               'Is another autotuner or test running?')
        self.log = f'/tmp/sim{self.domain}.log'
        # Own HOME: the MPC compiles its solver in ~/.cache/kinematic_mpc, two at once would overwrite each other
        home = f'/tmp/sim{self.domain}'
        os.makedirs(home, exist_ok=True)
        env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'HOME': home,
               'PYTHONUSERBASE': os.path.expanduser('~/.local')}
        self.proc = subprocess.Popen(['ros2', 'launch', *self.launch.split()], env=env, stdout=open(self.log, 'w'),
                                     stderr=subprocess.STDOUT, start_new_session=True)

    def wait_ready(self, node=None):
        """Wait for the simulator (and for the services of `node`)."""
        t0 = t_say = time.time()
        # /sim/ground_truth/odom exists only in the simulator: on the real car nothing here ever starts
        while not (self.wpnts is not None and self.frenet and self.truth
                   and (node is None or self.client(node, 'set').service_is_ready())
                   and self.reset_pub.get_subscription_count() >= 2):     # simulator and state estimation
            if self.proc and (self.proc.poll() is not None or time.time() - t0 > 60.0):
                raise RuntimeError(f'The simulator did not start, see {self.log}')
            if time.time() - t_say > 10.0:
                t_say = time.time()
                print(f"Waiting for the sim{f' and {node}' if node else ''} on ROS_DOMAIN_ID {self.domain} ...", flush=True)
            self.spin()

    def wait_driving(self):
        """The controller needs some seconds after its services are up. Without this the first run is 'stuck'."""
        t0 = time.time()
        while self.truth[-1][3] < 0.5:
            if time.time() - t0 > 30.0:
                raise RuntimeError(f'The car does not drive, see {self.log if self.proc else "the launch"}')
            self.spin()

    def stop(self):
        if self.proc:
            for sig, patience in ((signal.SIGINT, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(self.proc.pid, sig)
                    self.proc.wait(patience)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    pass
        self.executor.shutdown()
        rclpy.shutdown(context=self.context)

    # ---------------- the car ----------------
    def reset(self, s=0.0):
        """Teleport the car onto the raceline at s [m] (negative = before the start line). It then stands still."""
        line = self.wpnts
        i = int(np.searchsorted(line[:, 0], s % line[-1, 0])) % (len(line) - 1)
        x, y = line[i, 1:3]
        yaw = math.atan2(line[i + 1, 2] - y, line[i + 1, 1] - x)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.t_reset = time.time()
        for _ in range(5):
            self.reset_pub.publish(msg)
            self.spin(0.2)          # the state estimation sends no s for 0.25 s after a jump,
            self.frenet = None      # so the next one is from the new place
            # the simulator resets and steps in two threads: once in a while a car lands on (0, 0) instead
            if math.hypot(self.truth[-1][1] - x, self.truth[-1][2] - y) < 0.7:
                break
        while self.frenet is None:
            self.spin()
            if time.time() - self.t_reset > 5.0:
                raise RuntimeError(f'No car state after the reset on ROS_DOMAIN_ID {self.domain}')

    def steer_rate(self):
        """How much the steering command moves on average [rad/s]: high = nervous."""
        if len(self.steer) < 2:
            return 0.0
        t, steer = np.array(self.steer).T
        return float(np.abs(np.diff(steer)).sum() / (t[-1] - t[0]))

    def real_time_factor(self):
        """Driven distance / integral of v dt. Below 1 the simulator is too slow and the lap times are too long."""
        if len(self.truth) < 2:
            return 1.0
        t, x, y, v = np.array(self.truth).T
        path = np.trapz(np.abs(v), t)
        return float(np.hypot(np.diff(x), np.diff(y)).sum() / path) if path > 1.0 else 1.0


def start_sims(n, launch, first_domain=43, node=None):
    """n simulators in parallel on the domains 43, 44, ... (cars: 5 and 6, rc.sh: 42). They are ready and drive.
    If one fails, the others are stopped before the error is raised."""
    print(f'Starting {n} simulators ...', flush=True)
    sims = []
    try:
        for domain in range(first_domain, first_domain + n):
            sims.append(Sim(domain, launch))
            sims[-1].start()
        for sim in sims:
            sim.wait_ready(node)
            sim.wait_driving()
    except BaseException:
        stop_sims(sims)
        raise
    return sims


def stop_sims(sims):
    """All at the same time: each one takes some seconds."""
    if sims:
        with ThreadPoolExecutor(len(sims)) as pool:
            list(pool.map(lambda sim: sim.stop(), sims))
