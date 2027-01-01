"""Races without ROS, about 60 per minute: the first check after a change in the planner, the tracker or the MPC.

    ros2 run real_car quick_race                        60 races of 2 laps on lab_ws26: slower opponent, two boxes
    ros2 run real_car quick_race --only 13 --watch      race 13 again: what the car saw and planned before its end
    ros2 run real_car quick_race --set margin_lat=0.1 kinematic_mpc.trail_gap=1.8       try other parameter values
    ros2 run real_car quick_race --car --speed 1.0      settings and width of the real car (config/car.yaml)
    ros2 run real_car quick_race --map avz2 --speed 0.5 --boxes 3 --seed 2              another map, half speed, ...
    ros2 run real_car quick_race --boxes 0 --no-opponent                                the MPC alone
    ros2 run real_car quick_race --ftg                  the fallback alone: it takes over from the MPC at the start, at full speed
    ros2 run real_car quick_race --fail                 the MPC fails every 2 to 8 s, FTG drives for 3 s, then the MPC again

The MPC, the tracker and the planner are the real ones, with the settings of the stack. The car has the dynamics of the
simulator and reacts like the real one (car_model). Every race draws another car from config/worlds.yaml. Only the
perception is simple: noisy boxes instead of LiDAR scans (--ftg: the scans of the simulator). race_test (simulator, all
nodes) has the last word.
"stuck": the car stands for 6 s. In the stack the health monitor then lets FTG back up, here nobody does that.
It works with the inside of KinematicMPC (path, held, _call_impl). When something is renamed there, change it here too.
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')      # before numpy: one thread per race
import argparse
import multiprocessing
import time
from types import SimpleNamespace

import numpy as np

import controller.implemented.kinematic_mpc as mpc_module
from avoidance_planner.planner import AvoidancePlanner
from avoidance_planner.race_monitor import boxes_overlap
from f110_gym.envs.laser_models import ScanSimulator2D, ray_cast
from obstacle_perception.detector_node import load_wall_map
from obstacle_perception.tracker import TRACKER_DEFAULTS, MultiObjectTracker
from real_car.car_model import DEFAULTS
from real_car.ftg_view import make_ftg
from real_car.physics import DT, START, gym_car, limits, step
from real_car.race_test import box_gap, draw_scene
from real_car.scenario import load_raceline, map_dir
from real_car.sim import draw_worlds, settings

NODES = 0.02                    # [s] messages and timers of the simulator with all nodes (fit_car: 0.023)
NOSE, TAIL = 0.435, -0.145      # [m] our car, seen from the rear axle
HALF = 0.29                     # [m] half a car length
LIDAR = 0.27                    # [m] in front of the rear axle
STUCK = 6.0                     # [s]
MPC = {}                        # the solver, built once before the races start (see main)
SCANNER = ScanSimulator2D(1080, 4.7)        # the LiDAR of the simulator


class NoNode:
    """Everything of a ROS node that the MPC uses"""
    def nothing(self, *args, **kwargs):
        pass
    create_subscription = create_publisher = info = warning = error = nothing

    def get_logger(self):
        return self


def make_mpc(line, values):
    mpc_module.parameter = lambda node, name, default=None: lambda: values.get(name, default)
    if MPC:
        mpc_module.build_mpc = lambda *args, **kwargs: MPC['solver']
    mpc = mpc_module.KinematicMPC(NoNode())
    mpc.global_waypoints_cb(SimpleNamespace(wpnts=[SimpleNamespace(**dict(zip(line, row))) for row in zip(*line.values())]))
    mpc._publish_plan = lambda: None
    return mpc


def rectangle(x, y, yaw, back, front, width):
    u, v = np.array([back, back, front, front]), np.array([1, -1, -1, 1]) * width / 2
    return np.column_stack([x + np.cos(yaw) * u - np.sin(yaw) * v, y + np.sin(yaw) * u + np.cos(yaw) * v])


def outline(r, n):
    """n points on every edge"""
    f = np.linspace(0, 1, n, endpoint=False)[None, :, None]
    return (r[:, None] * (1 - f) + np.roll(r, -1, axis=0)[:, None] * f).reshape(-1, 2)


def hidden(start, points, r):
    """Which points can't be seen from start because the rectangle r is in the way?"""
    ex, ey = r[3] - r[0], r[0] - r[1]
    size = np.array([np.linalg.norm(ex), np.linalg.norm(ey)])
    axes, middle = np.array([ex, ey]) / size[:, None], r.mean(axis=0)
    a, b = axes @ (start - middle), (points - middle) @ axes.T
    way = np.where(np.abs(b - a) < 1e-9, 1e-9, b - a)
    t1, t2 = (-size / 2 - a) / way, (size / 2 - a) / way                # where the ray crosses its four sides
    return np.maximum(np.minimum(t1, t2).max(1), 0) < np.minimum(np.maximum(t1, t2).min(1), 0.98)


class Race:
    def __init__(self, scene, world, seed, args):
        self.scene, self.rng = scene, np.random.default_rng(seed)
        self.width, self.noise = args.planner['car_width'], args.noise
        noise = {'pos_noise_std': 0.012, 'yaw_noise_std': 0.008, 'vel_noise_std': 0.05, **world.get('/carstate_node', {})}
        self.pose_noise = self.noise * np.array([noise[k + '_noise_std'] for k in ('pos', 'pos', 'yaw', 'vel')])
        self.car = {**DEFAULTS, **args.car_model, **world.get('/car_model', {})}
        self.limits, self.gym = limits(self.car), gym_car()
        self.line, self.track = load_raceline(args.map)
        self.walls = load_wall_map(args.map)
        self.mpc = make_mpc(self.line, args.mpc)
        self.mpc._now = lambda: self.t
        self.planner = AvoidancePlanner(self.track, self.line['vx_mps'], self.line['kappa_radpm'], **args.planner)
        self.planner.set_speed(self.mpc.speed_scale(), self.mpc.v_max())
        self.tracker = MultiObjectTracker(self.track.length, **args.tracker)
        self.boxes = [rectangle(*self.on_map(s, d), -size / 2, size / 2, size) for s, d, size in scene['boxes']]
        # The opponent 3 m in front of us, both not close to a box
        def free(s):
            return all(abs(self.track.wrap_ds(b[0] - s)) > 1.6 for b in scene['boxes'])
        self.s_opp = next(s for s in np.arange(8.0, 40.0, 0.25) if free(s) and free(s - 3.0)) % self.track.length
        self.t, self.log = 0.0, []
        self.body, self.wheels = START.copy(), np.zeros(4)
        self.body[[0, 1, 4]] = self.on_map(self.s_opp - 3.0, 0.0)
        self.commands = [(0.0, 0.0)] * round((self.car['delay'] + NODES) / DT)

    x, y, v, yaw = (property(lambda self, k=k: self.body[k]) for k in (0, 1, 3, 4))

    def on_map(self, s, d):
        (x,), (y,) = self.track.to_cartesian(s, d)
        return x, y, self.track.heading(s)[0]

    def opponent(self):
        return rectangle(*self.on_map(self.s_opp, self.scene['opp_d']), -HALF, HALF, self.width) if self.scene['opp_speed'] else None

    # ------------------------------------------------------------------ what our car knows
    def localize(self):
        x, y, yaw, v = self.pose = np.array([self.x, self.y, self.yaw, self.v]) + self.rng.normal(0, self.pose_noise)
        (s,), (d,) = self.track.to_frenet(x, y)
        angle = (yaw - self.track.heading(s)[0] + np.pi) % (2 * np.pi) - np.pi
        self.ego = s, d, v * np.sin(angle) / max(v * np.cos(angle), 0.5), max(v * np.cos(angle), 0.0)   # s, d, slope, speed
        self.lidar = np.array([x + LIDAR * np.cos(yaw), y + LIDAR * np.sin(yaw)])
        self.mpc.s, self.mpc.d, self.mpc.yaw, self.mpc.v = s, d, yaw, v

    def in_view(self, points, angle):
        way = np.atleast_2d(points) - self.lidar
        return np.abs((np.arctan2(way[:, 1], way[:, 0]) - self.pose[2] + np.pi) % (2 * np.pi) - np.pi) < angle

    def beside_walls(self, points):
        """Which points have no wall between the LiDAR and them?"""
        f = np.linspace(0, 1, 100)[:, None]
        return (self.walls.distance(*(self.lidar[k] + f * (points[:, k] - self.lidar[k]) for k in (0, 1))) > 0.0).all(axis=0)

    def detect(self):
        """What the detector makes of a scan: the box around the points in sight, with noise"""
        track, opp, found = self.track, self.opponent(), []
        things = self.boxes + ([opp] if opp is not None else [])
        for thing in things:
            points = outline(thing, 6)
            dist = np.hypot(*(points - self.lidar).T)
            if dist.min() > 7.5:
                continue
            seen = self.in_view(points, np.radians(135)) & self.beside_walls(points)
            for other in things:
                seen &= ~hidden(self.lidar, points, other)
            if seen.sum() < 3:
                continue
            s, d = track.to_frenet(*points[seen].T)
            ds = track.wrap_ds(s - s[0])
            a, b, right, left = ds.min(), ds.max(), d.min(), d.max()
            if thing is opp:                                            # it knows the size of a car
                middle = track.wrap_ds(self.s_opp - s[0])
                a, b, right, left = middle - HALF, middle + HALF, *(self.scene['opp_d'] + np.array([-0.5, 0.5]) * self.width)
            else:                                                       # it can't see the far sides of a box: maybe a car
                if track.wrap_ds(s[0] - self.ego[0]) > 0.3:
                    b = max(b, a + 2 * HALF)
                if self.ego[1] > 0.5 * (left + right):
                    right = min(right, left - self.width)
                else:
                    left = max(left, right + self.width)
            edges = np.array([a, b, right - 0.01, left + 0.01]) + self.rng.normal(0, 0.012 * self.noise, 4)
            (a, b), (right, left) = np.sort(edges[:2]), np.sort(edges[2:])
            found.append(dict(s_center=(s[0] + 0.5 * (a + b)) % track.length, d_center=0.5 * (left + right), size=0.3,
                              s_start=(s[0] + a) % track.length, s_end=(s[0] + b) % track.length, d_right=right, d_left=left))
        return found

    def in_sight(self, s, d):
        point = self.on_map(s, d)[:2]
        return self.in_view(point, 2.25)[0] and self.walls.line_of_sight(*self.lidar, *point)

    def perceive(self):
        length = self.track.length
        self.obstacles = [
            dict(id=o.id, s_start=(o.x[0] + o.box[0]) % length, s_end=(o.x[0] + o.box[1]) % length, d_right=o.x[2] + o.box[2],
                 d_left=o.x[2] + o.box[3], vs=0.0 if o.is_static else float(o.x[1]), is_static=o.is_static)
            for o in self.tracker.step(self.t, self.detect(), self.ego[0], self.in_sight)]
        self.mpc.obstacles_cb(SimpleNamespace(obstacles=[SimpleNamespace(**o) for o in self.obstacles]))

    def plan(self):
        t0 = time.perf_counter()
        self.path = path = self.planner.plan(self.obstacles, *self.ego)
        self.plan_time.append(time.perf_counter() - t0)
        self.mpc.path = path and dict(s=path['s'], d=path['d'], vx=path['vx'], behind=path['behind'], t=self.t)

    def control(self):
        return self.mpc._call_impl()

    # ------------------------------------------------------------------ the world
    def drive(self, speed, steer):
        """One step of our car and of the opponent. Returns how far both came along the track."""
        self.commands.append((speed, steer))
        s = self.track.to_frenet(self.x, self.y)[0][0]
        self.body = step(self.body, self.wheels, *self.commands.pop(0), self.limits, self.gym)
        self.t += DT
        kappa, v_opp = (self.planner.along(x, self.s_opp) for x in (self.planner.kappa_ref, self.planner.v_free))
        v_opp = min(v_opp * self.scene['opp_speed'], 2.0 * self.t)
        opp_step = v_opp * DT / (1 - kappa * self.scene['opp_d'])
        self.s_opp = (self.s_opp + opp_step) % self.track.length
        return self.track.wrap_ds(self.track.to_frenet(self.x, self.y)[0][0] - s), opp_step

    def contact(self):
        us, opp = rectangle(self.x, self.y, self.yaw, TAIL, NOSE, self.width), self.opponent()
        if opp is not None:                                             # like the simulator: a car's middle is at base_link
            centred = rectangle(self.x, self.y, self.yaw, -HALF, HALF, self.width)
            if boxes_overlap(centred, opp):
                self.closest = 0.0
                return 'car'
            self.closest = min(self.closest, box_gap(centred[None], opp[None])[0])
        if any(boxes_overlap(us, box) for box in self.boxes):
            return 'box'
        return 'wall' if (self.walls.distance(*outline(us, 10).T) <= 0.0).any() else ''

    def run(self, laps, watch):
        end, driven, moved, passed, lead, worst = '', 0.0, 0.0, 0, -3.0, 0.0
        self.closest, self.plan_time, clock = np.inf, [], {}

        def due(name, rate):
            if self.t < clock.get(name, 0.0) - 1e-9:
                return False
            clock[name] = clock.get(name, 0.0) + 1 / rate
            return True

        while driven < laps * self.track.length and not end:
            if due('scan', 40):
                self.localize()
                self.perceive()
            if due('plan', 25):
                self.plan()
            if due('control', 60):
                speed, _, steer = self.control()
            if watch and due('watch', 5):
                self.log.append((self.t, self.describe()))
            our_step, opp_step = self.drive(speed, steer)
            driven, lead = driven + our_step, lead + our_step - opp_step
            worst = max(worst, abs(self.track.to_frenet(self.x, self.y)[1][0])) if not self.path else worst
            if self.scene['opp_speed'] and lead > passed * self.track.length + 1.0:
                passed += 1
            if self.v > 0.05:
                moved = self.t
            if due('referee', 20):
                end = self.contact() or ('stuck' if self.t - moved > STUCK else 'slow' if self.t > 60.0 * laps else '')
        return dict(end=end or 'ok', t=self.t, handovers=getattr(self, 'handovers', 0), s=self.track.to_frenet(self.x, self.y)[0][0], laps=driven / self.track.length, passed=passed,
                    closest=self.closest, worst=worst, plan_ms=1e3 * np.mean(self.plan_time), log=[row for t, row in self.log if t > self.t - watch])

    def describe(self):
        (s, d, _, v), path = self.ego, self.path
        way = f'no path ({self.planner.reason})' if path is None else 'path d ' + ' '.join(f'{x:+.2f}' for x in path['d'][:30:3])
        seen = ', '.join(f"{'box' if o['is_static'] else 'car'} s {o['s_start']:.2f}-{o['s_end']:.2f} d {o['d_right']:+.2f}..{o['d_left']:+.2f}"
                         for o in self.obstacles)
        return f'{self.t:6.2f} s: s {s:5.2f} d {d:+.2f} v {v:.2f} | {way} | MPC {self.mpc.obs_status} | {seen}'


class FtgRace(Race):
    """The fallback alone. It sees the LiDAR scans and its speed, nothing else."""

    def __init__(self, scene, world, seed, args):
        super().__init__(scene, world, seed, args)
        self.clock, self.path = SimpleNamespace(now=0.0), None
        self.ftg = make_ftg(args.mpc, self.clock)
        s = self.s_opp - 3.0                                    # the MPC was driving here
        self.body[3] = self.wheels[0] = v = self.planner.along(self.planner.v_free, s)
        self.body[2] = self.ftg.prev_steer = np.arctan(0.307 * self.planner.along(self.planner.kappa_ref, s))
        self.wheels[1:] = self.body[2]
        self.commands = [(v, self.body[2] / self.car['steer_gain'])] * len(self.commands)

    def perceive(self):
        x, y, yaw = self.x + LIDAR * np.cos(self.yaw), self.y + LIDAR * np.sin(self.yaw), self.yaw
        pose, opp = np.array([x, y, yaw]), self.opponent()
        scan, angles = SCANNER.scan(pose, self.rng, 0.01 * self.noise), np.linspace(-2.35, 2.35, 1080)
        for thing in self.boxes + ([opp] if opp is not None else []):
            scan = ray_cast(pose, scan, angles, thing)
        self.clock.now = self.ftg.speed_time = self.t
        self.ftg.speed_now = self.pose[3]
        self.ftg.scan_cb(SimpleNamespace(ranges=scan, angle_min=angles[0], angle_increment=angles[1] - angles[0], range_min=0.0))

    def plan(self):
        pass

    def control(self):
        self.clock.now, t0 = self.t, time.perf_counter()
        self.command = self.ftg._call_impl()
        self.plan_time.append(time.perf_counter() - t0)
        return self.command

    def describe(self):
        (s, d, _, v), view = self.ego, self.ftg.view
        gap = 'no gap' if view['target'] is None else 'gap {:+.0f} to {:+.0f} deg, aims at {:+.0f} deg'.format(
            *np.degrees([view['ang'][view['gap'][0]], view['ang'][view['gap'][1] - 1], view['target'][0]]))
        return f'{self.t:6.2f} s: s {s:5.2f} d {d:+.2f} v {v:.2f} | {gap} | speed {self.command[0]:.2f} steering {self.command[2]:+.2f}'


class FailRace(Race):
    """The MPC fails again and again, at any place, also beside a box or the opponent. Like in the controller node FTG
    drives for 3 s then. And like in the health monitor it gets the car free when it stands still for 2 s."""

    def __init__(self, scene, world, seed, args):
        super().__init__(scene, world, seed, args)
        self.clock = SimpleNamespace(now=0.0)
        self.ftg = make_ftg(args.mpc, self.clock)
        self.next_fail, self.ftg_until, self.driver, self.command = self.rng.uniform(2.0, 8.0), 0.0, 'MPC', (0.0, 0.0, 0.0)
        self.place, self.stood, self.handovers = (0.0, self.x, self.y), None, 0

    def perceive(self):
        super().perceive()
        FtgRace.perceive(self)

    def control(self):
        s, d, slope, _ = self.ego
        if self.t > self.next_fail:
            self.ftg_until, self.next_fail = self.t + 3.0, self.t + 3.0 + self.rng.uniform(2.0, 8.0)
        if np.hypot(self.x - self.place[1], self.y - self.place[2]) > 0.25:
            self.place = (self.t, self.x, self.y)
        if self.t - self.place[0] > 2.0:                                    # health_monitor.watch_progress
            self.stood, self.place = (self.t, s), (self.t + 3.0, self.x, self.y)
        if self.stood:
            self.ftg_until = max(self.ftg_until, self.t + 1.0)
            if self.t > self.stood[0] + 8.0 or self.t > self.stood[0] + 2.0 and self.track.wrap_ds(s - self.stood[1]) > 1.0 and abs(slope) < 0.36:
                self.stood = None
        driver = 'FTG' if self.t < self.ftg_until else 'MPC'
        if driver != self.driver:
            controller = self.ftg if driver == 'FTG' else self.mpc
            controller.activate()
            controller.prev_steer = controller.last_delta = self.command[2]
            if controller.can_take_over():
                self.driver = driver
                controller.prev_steer = controller.last_delta = self.command[2]
                self.handovers += driver == 'FTG'
            else:                                                           # like the controller node: FTG drives on
                self.ftg_until, driver = self.t + 0.1, 'FTG'
        self.command = FtgRace.control(self) if driver == 'FTG' else super().control()
        return self.command

    def describe(self):
        return self.driver + ' ' + (FtgRace if self.driver == 'FTG' else Race).describe(self)


def race(job):
    k, scene, world, args = job
    return (FtgRace if args.ftg else FailRace if args.fail else Race)(scene, world, 1000 + k, args).run(args.laps, args.watch)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--n', type=int, default=60, help='races')
    p.add_argument('--laps', type=float, default=2)
    p.add_argument('--map', default='lab_ws26')
    p.add_argument('--boxes', type=int, default=2)
    p.add_argument('--place', nargs='+', metavar='S:D', help='the boxes stand here on the raceline [m] in every race')
    p.add_argument('--no-opponent', action='store_true')
    p.add_argument('--ftg', action='store_true', help='the fallback drives, not the MPC')
    p.add_argument('--fail', action='store_true', help='the MPC drives but fails again and again, FTG takes over')
    p.add_argument('--car', action='store_true', help='config/car.yaml instead of config/sim.yaml, cars 0.30 m wide')
    p.add_argument('--speed', type=float, help='speed_scale of the MPC, else the one of the yaml. The opponent gets slower too')
    p.add_argument('--one-car', action='store_true', help='all races with the car of config/car_model.yaml')
    p.add_argument('--noise', type=float, default=1.0, help='2 = twice the noise of pose and detections')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--only', type=int, nargs='+', help='only these races of the seed')
    p.add_argument('--watch', type=float, nargs='?', const=5.0, default=0.0, metavar='S', help='print the last S seconds (5) of every race')
    p.add_argument('--set', nargs='+', default=[], metavar='NAME=VALUE', help='of the planner, or kinematic_mpc.NAME, ftg.NAME, tracker.NAME, car_model.NAME')
    p.add_argument('--jobs', type=int, default=max(os.cpu_count() - 1, 1), help='races at the same time')
    args = p.parse_args()

    changes = {name: float(value) for name, value in (x.split('=') for x in args.set)}
    ours = 'car.yaml' if args.car else 'sim.yaml'
    args.planner = {**settings('avoidance_planner', 'planner.yaml', 'avoidance_planner'), **settings('real_car', ours, '/avoidance_planner')}
    args.planner.pop('rate')
    args.mpc = {**settings('core', 'vettel/controller.yaml', 'controller'), **settings('real_car', ours, '/controller'),
                'kinematic_mpc.max_solve_ms': 1000.0}
    args.tracker = {k: v for k, v in settings('obstacle_perception', 'tracker.yaml', 'opponent_tracker').items() if k in TRACKER_DEFAULTS}
    args.car_model = settings('real_car', 'car_model.yaml', '/car_model')
    if args.speed:
        args.mpc['kinematic_mpc.speed_scale'] = args.speed
    for name, value in changes.items():
        group, _, short = name.rpartition('.')
        {'': args.planner, 'kinematic_mpc': args.mpc, 'ftg': args.mpc, 'tracker': args.tracker, 'car_model': args.car_model}[group][
            name if group in ('kinematic_mpc', 'ftg') else short] = value

    line, track = load_raceline(args.map)
    rng = np.random.default_rng(args.seed)
    n = max([args.n, *(args.only or [])])
    scenes = [draw_scene(line, track, rng, args.boxes) for _ in range(n)]
    worlds = [{} if args.one_car else draw_worlds('worlds.yaml', 1, 1000 * args.seed + k)[0] for k in range(n)]
    for world in worlds:            # --set car_model.NAME=VALUE holds for all races
        for name in [x.split('.')[1] for x in changes if x.startswith('car_model.')]:
            world.get('/car_model', {}).pop(name, None)
    for scene in scenes if args.no_opponent else []:
        scene['opp_speed'] = 0.0
    for scene in scenes if args.place else []:
        scene['boxes'] = [(*map(float, place.split(':')), 0.3) for place in args.place]
    jobs = [(k, scenes[k - 1], worlds[k - 1], args) for k in args.only or range(1, args.n + 1)]
    MPC['solver'] = make_mpc(line, args.mpc).solver
    SCANNER.set_map(f'{map_dir(args.map)}/{args.map}.yaml', '')
    step(START, np.zeros(4), 0.0, 0.0, limits(DEFAULTS), gym_car())     # compile it before the processes start
    t0, results = time.time(), []
    with multiprocessing.get_context('fork').Pool(min(args.jobs, len(jobs))) as pool:
        for (k, scene, world, _), r in zip(jobs, pool.imap(race, jobs)):
            results.append(r)
            if args.watch:
                print(*r['log'], sep='\n')
            if args.watch or r['end'] != 'ok':
                print(f"race {k}: {r['end']} at s = {r['s']:.1f} m after {r['laps']:.1f} laps. Boxes {' '.join(f'{s}:{d}' for s, d, _ in scene['boxes'])}, "
                      f"opponent {scene['opp_speed']} at d {scene['opp_d']:+.2f}. Car: "
                      + ', '.join(f'{name} {v:.2f}' for name, v in world.get('/car_model', args.car_model).items()), flush=True)

    ends = [r['end'] for r in results]
    laps = [r['t'] / r['laps'] for r in results if r['end'] == 'ok']
    print(f"\n{ends.count('ok')} of {len(ends)} races ok" + ''.join(f', {ends.count(e)} {e}' for e in sorted(set(ends) - {'ok'}))
          + (f'. Mean lap {np.mean(laps):.2f} s' if laps else '') + f", at most {max(r['worst'] for r in results):.2f} m beside the raceline.")
    if args.fail:
        print(f"{sum(r['handovers'] for r in results)} times FTG took over.")
    if not args.no_opponent:
        gaps = [r['closest'] for r in results]
        print(f"{sum(r['passed'] for r in results)} overtakes in {sum(r['laps'] for r in results):.0f} laps, closest to the opponent "
              f'{min(gaps):.2f} m (race {jobs[int(np.argmin(gaps))][0]}), in 9 of 10 races {np.percentile(gaps, 10):.2f} m or more.')
    print(f"One {'tick of FTG' if args.ftg else 'plan'} {np.mean([r['plan_ms'] for r in results]):.1f} ms. Took {time.time() - t0:.0f} s")


if __name__ == '__main__':
    main()
