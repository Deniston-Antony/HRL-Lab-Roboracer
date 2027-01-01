"""What does the car do when the MPC, the localization or the perception fails while it drives? SIM ONLY.

Every run: drive up to speed, break one thing, watch the car for 8 s.
    ros2 run real_car failure_test                       all faults, at 3 places on the track (1.5 min)
    ros2 run real_car failure_test exception state_dead 6     only these, at 6 places
    ros2 run real_car failure_test --race                with perception, planner and two boxes (5 min). It breaks 1.5 m
                                                         before a box, or 7 m. Then the car is watched for 14 s = past both

  exception     the main controller raises an exception in every tick
  nan           the main controller returns NaN
  deactivate    the main controller gives up (self.deactivate())
  timeout       every solve of the MPC is too slow (kinematic_mpc.max_solve_ms = 0)
  nan_state     NaN on /car_state/odom and /car_state/frenet/odom, between the good messages, for 1 s
  state_dead    the state estimation hangs for 3 s: no /car_state/* at all
  state_frozen  for 3 s the pose stops but the messages go on (what happens on the car when Cartographer dies)
  state_jump    for 3 s the pose is 0.7 m off: only the health monitor can see that
  node_dead     the controller node hangs: only the health monitor can brake
  blind         only with --race: the tracker hangs for 3 s, the MPC would not see the boxes
  no_plan       only with --race: the planner hangs for 3 s, the MPC would have no way past the boxes

hand-over = time from the fault to the first tick of the fallback.
Pass: no wall and no box. The car drives on (node_dead: it stops), after the 3 s faults the MPC drives again, and all
nodes are still alive.
"""
import copy
import csv
import math
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from queue import Queue

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray
from f110_msgs.msg import ControllerCmd
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String

from real_car.scenario import draw_boxes, load_raceline
from real_car.sim import Sim, Stopped, stamp, stop_on_signals, stop_sims

FAULTS = ['exception', 'nan', 'deactivate', 'timeout', 'nan_state', 'state_dead', 'state_frozen', 'state_jump', 'node_dead']
HANGS = {'state_dead': 'carstate_node', 'state_frozen': 'carstate_node', 'state_jump': 'carstate_node',
         'blind': 'obstacle_perception/tracker', 'no_plan': 'avoidance_planner/planner',
         'node_dead': 'faulty_controller'}                                  # this node hangs ...
SHORT = ['state_dead', 'state_frozen', 'state_jump', 'blind', 'no_plan']    # ... for 3 s only
LAUNCH = 'real_car sim_headless_launch.xml map_name:=lab_ws26 car:=true faults:=true'
BOXES, PLACES = [(5.0, -0.2, 0.3), (13.0, 0.25, 0.3)], [3.5, 11.5, 18.0]                # --race: s, d, size; faults at s


class FaultSim(Sim):
    def __init__(self, domain, launch=LAUNCH, watch=8.0, patience=1.5):
        super().__init__(domain, launch)
        self.watch, self.patience = watch, patience     # [s] after the fault, standing still
        self.status, self.cmd, self.odom, self.fr_odom, self.last_truth = [], [], None, None, None
        sub, pub = self.node.create_subscription, self.node.create_publisher
        sub(DiagnosticArray, '/controller/status', lambda m: self.status.append((stamp(m), m.status[0].message)), 50)
        sub(AckermannDriveStamped, '/drive', lambda m: self.cmd.append((stamp(m), m.drive.speed)), 50)
        sub(Odometry, '/sim/ground_truth/odom', lambda m: setattr(self, 'last_truth', m), 10)
        sub(Odometry, '/car_state/odom', lambda m: setattr(self, 'odom', m), 10)
        sub(Odometry, '/car_state/frenet/odom', lambda m: setattr(self, 'fr_odom', m), 10)
        self.fault_pub = pub(String, '/fault', 1)
        self.enable_pub = pub(ControllerCmd, '/controller/cmd', 1)
        self.odom_pub = pub(Odometry, '/car_state/odom', 10)
        self.fr_odom_pub = pub(Odometry, '/car_state/frenet/odom', 10)

    def restart(self):
        """Fresh simulator. Needed when the controller does not go back to the MPC by itself."""
        if self.proc:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(20)
            self.wpnts = self.frenet = None
            self.clear()
            self.spin(2.0)
        self.start()
        self.wait_ready('/controller')
        self.wait_driving()
        self.nodes = self.pids('/lib/')

    def pids(self, name):
        out = subprocess.run(['ps', '--ppid', str(self.proc.pid), '-o', 'pid=,args='], capture_output=True, text=True).stdout
        return [int(line.split()[0]) for line in out.splitlines() if name in line]

    def signal(self, name, sig):
        for pid in self.pids(name):
            os.kill(pid, sig)

    def main_drives(self, patience):
        t0 = time.time()
        while time.time() - t0 < patience:
            self.spin()
            if self.status and self.status[-1][1] == 'main' and time.time() - self.status[-1][0] < 0.1:
                return True
        return False

    def arrives(self, place):
        """Wait until the car is there and the MPC drives (it also hands over by itself when some solves are too slow)."""
        t0 = time.time()
        while time.time() - t0 < 20.0:                      # more than one lap
            self.spin()
            if (self.frenet and self.status and self.status[-1][1] == 'main'
                    and 0 <= (self.frenet[1] - place) % self.wpnts[-1, 0] < 0.5):
                return True
        return False

    # ---------------- faults ----------------
    def inject(self, fault):
        if fault in ('exception', 'nan', 'deactivate'):
            self.fault_pub.publish(String(data=fault))
        elif fault == 'timeout':
            self.set_params('/controller', {'kinematic_mpc.max_solve_ms': 0.0})
        elif fault in HANGS:
            self.signal(HANGS[fault], signal.SIGSTOP)

    def keep_injecting(self, fault, t):
        """Called all the time after the fault, t = seconds since then."""
        if fault in SHORT and t > 3.0:
            self.signal(HANGS[fault], signal.SIGCONT)
        elif fault == 'state_frozen':                   # the same pose with the same old stamp, again and again
            self.odom_pub.publish(self.frozen[0])
            self.fr_odom_pub.publish(self.frozen[1])
        elif fault == 'state_jump':
            self.publish_shifted(0.5, 0.5)
        if fault == 'nan_state' and t < 1.0:
            bad, bad_fr = copy.deepcopy(self.frozen)
            for m in (bad, bad_fr):
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.pose.pose.position.x = m.pose.pose.position.y = m.twist.twist.linear.x = math.nan
                m.pose.pose.orientation.z = m.pose.pose.orientation.w = math.nan
            self.odom_pub.publish(bad)
            self.fr_odom_pub.publish(bad_fr)

    def publish_shifted(self, dx, dy):
        """The true state, but (dx, dy) [m] away."""
        odom, fr, line = copy.deepcopy(self.last_truth), Odometry(), self.wpnts
        p = odom.pose.pose.position
        p.x, p.y = p.x + dx, p.y + dy
        i = int(np.argmin(np.hypot(line[:-1, 1] - p.x, line[:-1, 2] - p.y)))
        tx, ty = line[i + 1, 1:3] - line[i, 1:3]
        fr.header = odom.header
        fr.pose.pose.position.x = float(line[i, 0])
        fr.pose.pose.position.y = float((tx * (p.y - line[i, 2]) - ty * (p.x - line[i, 1])) / math.hypot(tx, ty))
        self.odom_pub.publish(odom)
        self.fr_odom_pub.publish(fr)

    def repair(self, fault):
        self.fault_pub.publish(String(data='none'))
        if fault == 'timeout':
            self.set_params('/controller', {'kinematic_mpc.max_solve_ms': 15.0})
        if fault in HANGS:
            self.signal(HANGS[fault], signal.SIGCONT)

    # ---------------- one run ----------------
    def drive(self, fault, place):
        for _ in range(5):      # like RB released and pressed again: a new chance for the MPC. More than once, because
            self.enable_pub.publish(ControllerCmd(enabled=False))   # the state machine sends "enabled" on the same topic
            self.spin(0.06)
        self.reset(place - 4.0)
        if not (self.main_drives(2.0) and self.arrives(place)):
            self.restart()
            self.reset(place - 4.0)
            if not self.arrives(place):
                raise RuntimeError(f'The MPC does not reach s = {place} m on domain {self.domain}, see {self.log}')
        self.frozen = (copy.deepcopy(self.odom), copy.deepcopy(self.fr_odom))
        self.status, self.cmd, self.truth = [], [], []
        t_fault = time.time()
        self.inject(fault)
        t_pub = t_still = 0.0
        while time.time() - t_fault < self.watch:
            t = time.time() - t_fault
            if t - t_pub >= 0.02:
                t_pub = t
                self.keep_injecting(fault, t)
            self.spin()
            if self.truth and abs(self.truth[-1][3]) > 0.05:    # FTG may back up in front of a box
                t_still = t
            if t - t_still > self.patience and t > 4.0:         # stands still
                break
        self.repair(fault)
        after = [who for stamp_, who in self.status if stamp_ > t_fault]
        hand = [stamp_ for stamp_, who in self.status if stamp_ > t_fault and who == 'fallback']
        changes = [(stamp_ - t_fault, who) for (_, old), (stamp_, who) in zip([(0, 'main')] + self.status, self.status) if who != old]
        x = np.array(self.truth)
        still = t - t_still > self.patience
        # the simulator freezes a car that hits a wall: v drops to 0 in one step, whatever the command is
        crash = bool(np.any(-np.diff(x[:, 3]) > 0.5)) or (self.cmd and self.cmd[-1][1] > 0.1
                                                          and time.time() - self.cmd[-1][0] < 0.5)
        died = len(set(self.nodes) - set(self.pids('/lib/')))
        if died:
            self.restart()
        return {'fault': fault, 's': place,
                'hand_over_ms': (hand[0] - t_fault) * 1e3 if hand else math.nan,
                'ticks': after.index('fallback') if hand else math.nan,
                'main_again': 'main' in after[after.index('fallback'):] if hand else True, 'who': ' '.join(f'{t_:.2f}:{who}' for t_, who in changes),
                'v_max': x[:, 3].max(), 'metres': float(np.hypot(np.diff(x[:, 1]), np.diff(x[:, 2])).sum()),
                'nodes_died': died, 'result': 'drives' if not still else 'WALL' if crash else 'stopped'}


def main():
    stop_on_signals()
    args = sys.argv[1:]
    race = '--race' in args
    known = FAULTS + ['blind', 'no_plan'] * race
    faults = [a for a in args if not a.isdigit() and a != '--race'] or known
    if set(faults) - set(known):
        sys.exit(__doc__)
    n_places = max([int(a) for a in args if a.isdigit()], default=3)
    places, launch, watch, patience, most = [3.0 + 18.0 * k / n_places for k in range(n_places)], LAUNCH, 8.0, 1.5, 6
    if race:
        sim_map = draw_boxes('lab_ws26', load_raceline('lab_ws26')[1], BOXES, os.path.expanduser('~/ws/data/scenarios/failure_test'))
        # In front of a box the car may stand for 2 s, then the health monitor lets FTG back up.
        # More than 2 simulators with the whole stack overload the laptop
        places, launch, watch, patience, most = PLACES, f'{LAUNCH} race:=true sim_map:={sim_map}', 14.0, 4.0, 2
    jobs = [(f, s) for f in faults for s in places]
    n = min(most, len(jobs))
    sims, free = [FaultSim(43 + k, launch, watch, patience) for k in range(n)], Queue()

    def run(job):
        sim = free.get()
        try:
            r = sim.drive(*job)
            print(f"{r['fault']:13s} s = {r['s']:4.1f} m: {r['result']:8s} hand-over {r['hand_over_ms']:7.1f} ms   {r['who']}"
                  + (f"   {r['nodes_died']} NODES DIED" if r['nodes_died'] else ''), flush=True)
            return r
        finally:
            free.put(sim)

    rows = []
    try:
        print(f'Starting {n} simulators ...', flush=True)
        with ThreadPoolExecutor(n) as pool:
            list(pool.map(FaultSim.restart, sims))
            for sim in sims:
                free.put(sim)
            rows = list(pool.map(run, jobs))
    except Stopped:
        print('Stopped.')
    finally:
        stop_sims(sims)
    if not rows:
        return
    out = os.path.expanduser('~/ws/data/tests/failure_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        writer = csv.DictWriter(f, rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(f"\n{'fault':14s}{'hand-over [ms]':>22s}{'v max [m/s]':>13s}{'back to MPC':>13s}   result")
    print(f"{'':14s}{'median':>14s}{'max':>8s}")
    for f in faults:
        r = [x for x in rows if x['fault'] == f]
        ms = [x['hand_over_ms'] for x in r]
        results = [x['result'] for x in r]
        print(f"{f:14s}{np.median(ms):14.1f}{max(ms):8.1f}{max(x['v_max'] for x in r):13.2f}"
              f"{sum(x['main_again'] for x in r):10d}/{len(r)}   " + ', '.join(f'{results.count(k)}x {k}' for k in sorted(set(results))))
    ok = all(x['result'] == ('stopped' if x['fault'] == 'node_dead' else 'drives') and not x['nodes_died']
             and (x['main_again'] or x['fault'] not in SHORT + ['nan_state']) for x in rows)
    print(f"\n{'PASS' if ok else 'FAIL'}   saved to {out}")
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
