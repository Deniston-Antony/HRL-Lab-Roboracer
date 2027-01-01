"""Head-to-head races against a slower opponent, with boxes on the track. SIM ONLY.

    ros2 run real_car race_test                        5 races of 10 laps, 2 boxes, on lab_ws26 (about 8 min)
    ros2 run real_car race_test --runs 3 --laps 3 --boxes 0 --record        only the opponent, with recordings
    ros2 run real_car race_test --runs 3 --laps 3 --no-opponent             only the boxes
    ros2 run real_car race_test --set /controller kinematic_mpc.trail_gap 1.5     try another parameter value

Every race has other box positions and another opponent speed. The same seed gives the same races.
The whole stack drives: Shan's perception and planner, Riyaz's MPC, FTG as fallback, car model with delay.
Boxes are only in the map of the simulator. The opponent (Shan's opponent_driver) ignores our car and the boxes,
so it drives on the free side of them.
Pass: all laps, no contact with the opponent, a box or a wall. Result: table, and ~/ws/data/tests/race_<date>.csv
"""
import argparse
import csv
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from queue import Queue

import numpy as np
from nav_msgs.msg import Odometry

from avoidance_planner.race_monitor import boxes_overlap, corners
from obstacle_perception.wall_map import WallMap
from real_car.report import split_laps
from real_car.scenario import draw_boxes, load_raceline, map_dir
from real_car.sim import Sim, Stopped, stamp, stop_on_signals, yaw_of

BOX = 0.3                       # [m] size of a box
OPP_D = 0.25                    # [m] the opponent drives this far beside the raceline
START_GAP = 3.0                 # [m] we start this far behind the opponent


def draw_scene(line, track, rng, n_boxes):
    """Boxes on one side of the raceline (they block it), the opponent on the other side."""
    # not within 1 m of a hairpin (the car could not steer around them) and not at the start line
    near = [np.roll(np.abs(line['kappa_radpm'][:track.n]), k) for k in range(-10, 11)]     # points are 0.1 m apart
    ok = (np.max(near, axis=0) < 0.7) & (track.s > 2.0) & (track.s < track.length - 2.0)
    side = rng.choice([-1, 1])
    while True:
        s = np.sort(rng.choice(track.s[ok], n_boxes, replace=False))
        if n_boxes < 2 or np.diff(np.append(s, s[0] + track.length)).min() > 4.0:
            break
    boxes = [(round(float(x), 2), round(float(-side * rng.uniform(0.15, 0.30)), 2), BOX) for x in s]
    return {'boxes': boxes, 'opp_d': float(side * OPP_D), 'opp_speed': round(float(rng.uniform(0.4, 0.65)), 2)}


class RaceSim(Sim):
    def __init__(self, domain, launch):
        super().__init__(domain, launch)
        self.helpers = []                                       # opponent, recorder
        self.ego, self.opp = [], []                             # (t, x, y, yaw, v), true values
        self.ticks = {'main': 0, 'fallback': 0}
        self.node.create_subscription(Odometry, '/sim/ground_truth/odom', lambda m: self.add(self.ego, m), 50)
        self.node.create_subscription(Odometry, '/opp_racecar/odom', lambda m: self.add(self.opp, m), 50)

    @staticmethod
    def add(rows, m):
        p = m.pose.pose
        rows.append((stamp(m), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))

    def status_cb(self, msg):
        super().status_cb(msg)
        self.ticks[msg.status[0].message] += 1

    def run_beside(self, *command):
        self.helpers.append(subprocess.Popen(['ros2', 'run', *command], env={**os.environ, 'ROS_DOMAIN_ID': str(self.domain)},
                                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True))

    def race(self, scene, track, laps, changes=(), record=''):
        """Drive until the laps are done or the car stands still."""
        self.start()
        self.wait_ready('/controller')
        self.wait_driving()
        # several simulators on one computer: a slow solve is not the fault of the MPC
        self.set_params('/controller', {'kinematic_mpc.max_solve_ms': 60.0})
        for node, name, value in changes:
            self.set_params(node, {name: type(self.get_params(node, [name])[name])(value)})
        if scene['opp_speed']:
            self.run_beside('obstacle_perception', 'opponent_driver', '--ros-args', '-p', 'mode:=slow',
                            '-p', f"speed_scale:={scene['opp_speed']}", '-p', f"lead_d:={scene['opp_d']}")
            t0 = time.time()
            while not self.opp or self.opp[-1][4] < 0.3:        # it is put on the track for 1 s, then it drives off
                self.spin()
                if time.time() - t0 > 20.0:
                    raise RuntimeError(f'The opponent does not drive on domain {self.domain}')
        if record:
            self.run_beside('real_car', 'record', record)
            self.spin(2.5)
        if scene['opp_speed']:
            def start():
                return track.to_frenet(*self.opp[-1][1:3])[0][0] - START_GAP
            while any(-1.0 < track.wrap_ds(b[0] - start()) < 2.2 for b in scene['boxes']):
                self.spin()                                     # not inside a box or right in front of it
            self.reset(start())
        else:                                                   # the other car stays where the simulator puts it: outside the track
            self.reset(-1.0)
        self.clear()
        self.ego, self.opp, self.ticks = [], [], {'main': 0, 'fallback': 0}
        # the finish: to the start line, then all laps (+ 0.5 m)
        s = self.frenet[1]
        to_go = track.length - s + laps * track.length + 0.5
        t0 = t_move = time.time()
        # after 2 s the health monitor lets FTG get a standing car free, so wait longer than that
        while to_go > 0.0 and time.time() - t_move < 8.0 and time.time() - t0 < 30.0 * (laps + 1):
            self.spin()
            if self.ego and abs(self.ego[-1][4]) > 0.05:
                t_move = time.time()
            to_go -= track.wrap_ds(self.frenet[1] - s)
            s = self.frenet[1]

    def stop(self):
        for p in self.helpers:
            try:
                os.killpg(p.pid, signal.SIGINT)
                p.wait(10)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        super().stop()


def box_gap(a, b):
    """Distance between the boxes a and b (each n x 4 corners x 2) when they don't overlap."""
    def corner_to_edge(p, q):
        edge = np.roll(q, -1, axis=1) - q
        ap = p[:, :, None] - q[:, None]
        t = np.clip((ap * edge[:, None]).sum(-1) / (edge ** 2).sum(-1)[:, None], 0, 1)
        return np.linalg.norm(ap - t[..., None] * edge[:, None], axis=-1).min((1, 2))
    return np.minimum(corner_to_edge(a, b), corner_to_edge(b, a))


def referee(ego, opp, track, race_map, clean_map):
    """Everything that counts, from the true positions."""
    ego, opp = np.array(ego), np.array(opp)
    t = ego[:, 0]
    other = np.column_stack([np.interp(t, opp[:, 0], x) for x in (opp[:, 1], opp[:, 2], np.unwrap(opp[:, 3]))])
    a, b = (np.array([corners(*p) for p in x]) for x in (ego[:, 1:4], other))
    gap = box_gap(a, b)
    for k in np.where(np.hypot(*(ego[:, 1:3] - other[:, :2]).T) < 0.65)[0]:
        if boxes_overlap(a[k], b[k]):
            gap[k] = 0.0
    f = np.linspace(0, 1, 12)[None, None, :, None]                      # points all around our car
    outline = (a[:, :, None] * (1 - f) + np.roll(a, -1, axis=1)[:, :, None] * f).reshape(len(a), -1, 2)
    to_any = race_map.distance(outline[..., 0], outline[..., 1]).min(1)     # [m] free space around our car
    to_wall = clean_map.distance(outline[..., 0], outline[..., 1]).min(1)
    # the simulator freezes a car that touches a wall or a box: the speed drops to 0 in one step
    frozen = np.append(np.diff(ego[:, 4]) < -0.3, False)
    hit = (to_any <= 0) | frozen & (to_any < gap)
    wall = hit & (to_wall <= to_any + 0.06)
    gap[frozen & (gap <= to_any)] = 0.0

    def times(x):
        return int(np.sum(np.diff(np.concatenate([[0], x.astype(int)])) > 0))
    s, s_opp = track.to_frenet(ego[:, 1], ego[:, 2])[0], track.to_frenet(other[:, 0], other[:, 1])[0]
    lead = np.unwrap(s, period=track.length) - np.unwrap(s_opp, period=track.length)     # grows by one lap per overtake
    level, passed, since = np.floor(lead / track.length), 0, None
    now = level[0]
    for k in range(len(t)):
        if level[k] > now:
            since = since or t[k]
            if t[k] - since > 1.0:                                      # and stays in front
                passed, now = passed + int(level[k] - now), level[k]
        else:
            since = None
    laps = [end - start for start, end in split_laps(t, s, track.length)]
    return {'laps': len(laps), 'mean_lap': float(np.mean(laps)) if laps else np.nan, 'overtakes': passed,
            'min_gap': float(gap.min()), 'car': times(gap <= 0), 'box': times(hit & ~wall), 'wall': times(wall),
            'stopped_at': float(s[-1]) if np.all(np.abs(ego[t > t[-1] - 5.0, 4]) < 0.05) else None}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--map', default='lab_ws26')
    p.add_argument('--raceline', default='min_curve')
    p.add_argument('--runs', type=int, default=5)
    p.add_argument('--laps', type=int, default=10)
    p.add_argument('--boxes', type=int, default=2)
    p.add_argument('--no-opponent', action='store_true')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--only', type=int, nargs='+', help='only these races of the seed, e.g. one that failed')
    p.add_argument('--sims', type=int, default=2, help='races at the same time')
    p.add_argument('--domain', type=int, default=43, help='first ROS_DOMAIN_ID')
    p.add_argument('--set', nargs=3, action='append', default=[], metavar=('NODE', 'PARAMETER', 'VALUE'))
    p.add_argument('--record', action='store_true', help='one bag per race, for: ros2 run real_car report')
    args = p.parse_args()
    stop_on_signals()
    line, track = load_raceline(args.map, args.raceline)
    clean = WallMap(f'{map_dir(args.map)}/{args.map}.yaml')
    rng = np.random.default_rng(args.seed)
    scenes = [draw_scene(line, track, rng, args.boxes) for _ in range(max([args.runs, *(args.only or [])]))]
    if args.no_opponent:
        scenes = [{**s, 'opp_speed': 0.0} for s in scenes]
    domains = Queue()
    for k in range(args.sims):
        domains.put(args.domain + k)

    def run(k):
        scene, domain = scenes[k], domains.get()
        sim, name = None, f'race_{args.seed}_{k + 1}_{domain}'
        try:
            sim_map = draw_boxes(args.map, track, scene['boxes'], os.path.expanduser(f'~/ws/data/scenarios/{name}'))
            sim = RaceSim(domain, f'real_car sim_headless_launch.xml map_name:={args.map} raceline:={args.raceline} '
                                  f'car:=true race:=true monitor:=true sim_map:={sim_map}')
            sim.race(scene, track, args.laps, args.set, name if args.record else '')
            r = referee(sim.ego, sim.opp, track, WallMap(sim_map), clean)
            if not scene['opp_speed']:
                r.update(overtakes=0, min_gap=np.nan)
            r = {'race': k + 1, 'opp_speed': scene['opp_speed'], 'opp_d': scene['opp_d'],
                 'boxes': ' '.join(f'{s}:{d}' for s, d, _ in scene['boxes']), **r,
                 'fallback': sim.ticks['fallback'] / max(sum(sim.ticks.values()), 1), 'rtf': sim.real_time_factor()}
            r['ok'] = r['laps'] >= args.laps and not (r['car'] or r['box'] or r['wall'])
            print(f"race {k + 1}: {'ok' if r['ok'] else 'FAILED'}, {r['laps']} laps, {r['overtakes']} overtakes", flush=True)
            return r
        finally:
            if sim:
                sim.stop()
            domains.put(domain)

    todo = [k - 1 for k in args.only or range(1, args.runs + 1)]
    print(f'{len(todo)} races of {args.laps} laps on {args.map}, {args.sims} at the same time ...', flush=True)
    try:
        with ThreadPoolExecutor(args.sims) as pool:
            rows = list(pool.map(run, todo))
    except Stopped:
        sys.exit('Stopped.')
    out = os.path.expanduser('~/ws/data/tests/race_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        writer = csv.DictWriter(f, rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(f"\n{'race':>4s}{'opponent':>10s}  {'boxes (s:d)':24s}{'laps':>5s}{'mean lap':>10s}{'overtakes':>11s}{'closest':>9s}"
          f"{'contacts car/box/wall':>23s}{'fallback':>10s}{'rtf':>6s}")
    for r in rows:
        print(f"{r['race']:4d}{r['opp_speed']:10.2f}  {r['boxes']:24s}{r['laps']:5d}{r['mean_lap']:8.2f} s{r['overtakes']:11d}{r['min_gap']:7.2f} m"
              f"{r['car']:15d}/{r['box']}/{r['wall']}{100 * r['fallback']:10.1f} %{r['rtf']:6.2f}"
              + ('' if r['ok'] else '  FAILED' + (f", stands at s = {r['stopped_at']:.1f} m" if r['stopped_at'] is not None else '')))
    ok = all(r['ok'] for r in rows)
    print(f"\n{'PASS' if ok else 'FAIL'}: {sum(r['ok'] for r in rows)} of {len(rows)} races, {sum(r['overtakes'] for r in rows)} overtakes   saved to {out}")
    if min(r['rtf'] for r in rows) < 0.98:
        print('The computer is too slow for so many simulators (rtf below 0.98): use fewer --sims')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
