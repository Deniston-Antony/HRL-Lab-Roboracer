"""How does the real car follow its commands? Finds the values of config/car_model.yaml in a recording.

    ros2 run real_car fit_car ~/ws/data/bags/<bag>              speed of the wheels (/odom), yaw rate of the gyro
    ... --car /vrpn_mocap/Vettel/pose                           speed from the motion capture: better, the wheels slip
The recorded commands drive the simulated car once more (gym + car_model). The values whose speed and yaw rate come
closest to the recording win. Any driving with curves and speed changes works, one minute is enough.
-> <bag>/car_model.yaml (copy it to config/car_model.yaml) and <bag>/fit_car.png: recording against simulator
The delay ends when the gyro sees the reaction. So it contains the delay of the sensors, like a controller feels it.
"""
import argparse
import multiprocessing
import os
import sys

import numpy as np
from scipy.optimize import differential_evolution
from scipy.signal import savgol_filter

from real_car.car_model import DEFAULTS
from real_car.physics import DT, gym_car, limits, replay
from real_car.plots import BLUE, GREY, ORANGE, plt
from real_car.report import Bag
from real_car.sim import stamp, yaw_of

RANGES = {'delay': (0.0, 0.3), 'steer_rate': (0.8, 8.0), 'steer_gain': (0.6, 1.3), 'steer_offset': (-0.08, 0.08),
          'max_steer': (0.3, 0.6), 'speed_gain': (0.85, 1.15), 'accel': (0.4, 15.0), 'brake': (0.8, 20.0)}
UNITS = {'delay': 's', 'steer_rate': 'rad/s', 'steer_offset': 'rad', 'max_steer': 'rad', 'accel': 'm/s^2', 'brake': 'm/s^2'}
LONGEST = 200.0         # [s] more of the recording is not used
SLOW = 0.6              # [m/s] below this only the speed command counts, not the car's reaction
SERVO = -0.87           # [1/rad] steering_angle_to_servo_gain in vesc.yaml of both cars
GYM_WHEELBASE = 0.307   # [m] of the simulated car: steer_gain is measured against it


def mocap_speed(bag, topic, t_gyro, gyro):
    """Speed of the motion capture along the car, on the clock of the gyro: both see the same yaw rate."""
    rows = np.array([(t, stamp(m), m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)) for t, m in bag.messages(topic)])
    if len(rows) < 100:
        sys.exit(f'No {topic} in the bag')
    clock = rows[:, 1] - np.median(rows[:, 1] - rows[:, 0])         # its stamps are regular, its receive times are not
    t = np.arange(clock[0], clock[-1], 0.004)
    x, y, yaw = (np.interp(t, clock, c) for c in (rows[:, 2], rows[:, 3], np.unwrap(rows[:, 4])))
    vx, vy, rate = (savgol_filter(c, 31, 2, 1, 0.004) for c in (x, y, yaw))
    shift = max(np.arange(-0.1, 0.1, 0.002), key=lambda s: np.corrcoef(np.interp(t_gyro - s, t, rate), gyro)[0, 1])
    return t + shift, vx * np.cos(yaw) + vy * np.sin(yaw)


def load(args):
    """Time, commands [speed, steering], speed, yaw rate in steps of DT, and which steps count."""
    bag = Bag(os.path.expanduser(args.bag))
    source = next((s for s in ('/ackermann_cmd', '/drive') if s in bag.raw), None)      # ackermann_cmd = behind the mux
    if source is None or '/sensors/imu/raw' not in bag.raw:
        sys.exit('The recording needs /ackermann_cmd or /drive, and /sensors/imu/raw')
    cmd = bag.table(source, lambda m: (m.drive.speed, m.drive.steering_angle))
    t_gyro, gyro = bag.table('/sensors/imu/raw', lambda m: (m.angular_velocity.z,)).T
    t_speed, speed = mocap_speed(bag, args.car, t_gyro, gyro) if args.car else bag.table('/odom', lambda m: (m.twist.twist.linear.x,)).T
    start = max(cmd[0, 0], t_gyro[0], t_speed[0]) + 0.3
    t = np.arange(start, min(cmd[-1, 0], t_gyro[-1], t_speed[-1]), DT)
    k = np.searchsorted(cmd[:, 0], t, side='right') - 1
    v, w = np.interp(t, t_speed, speed), np.interp(t, t_gyro, gyro)
    count = (v > SLOW) & (t - cmd[k, 0] < 0.2)
    if count.sum() < 10.0 / DT:
        sys.exit(f'Only {count.sum() * DT:.0f} s of driving in this recording, at least 10 s are needed')
    first = int(np.argmax(count))
    part = slice(first, first + int(LONGEST / DT))
    return t[part] - start, cmd[k, 1:][part], v[part], w[part], count[part]


class Fit:
    def __init__(self, args):
        self.t, self.cmd, self.v, self.w, self.count = load(args)
        self.gym = gym_car()

    def drive(self, car):
        return replay(self.cmd, car['delay'], limits(car), self.gym, self.v[0], self.w[0])

    def errors(self, car):
        """Typical error of the speed [m/s] and of the yaw rate [rad/s]"""
        d = (self.drive(car) - np.column_stack([self.v, self.w]))[self.count]
        return np.sqrt(np.mean(d ** 2, axis=0))

    def cost(self, values):
        speed, yaw_rate = self.errors(dict(zip(RANGES, values)))
        cost = (speed / np.std(self.v[self.count])) ** 2 + (yaw_rate / np.std(self.w[self.count])) ** 2
        return cost if np.isfinite(cost) else 1e6

    def search(self):
        self.cost([np.mean(r) for r in RANGES.values()])            # compile before the processes start
        with multiprocessing.get_context('fork').Pool(max(os.cpu_count() - 1, 1)) as pool:
            best = differential_evolution(self.cost, list(RANGES.values()), popsize=16, maxiter=120, tol=1e-5, seed=1,
                                          workers=pool.map, updating='deferred', polish=False)
        return dict(zip(RANGES, map(float, best.x)))

    def visible(self, car, name):
        """Does the recording show this value at all? Then a change makes the fit worse."""
        step = 0.15 * (RANGES[name][1] - RANGES[name][0])
        costs = [self.cost([np.clip(car[n] + sign * step * (n == name), *RANGES[n]) for n in RANGES]) for sign in (-1, 0, 1)]
        return min(costs[0], costs[2]) > 1.01 * costs[1]


def draw(fit, car, out):
    n = int(12.0 / DT)
    start = int(2.0 / DT) + int(np.argmax(np.convolve(fit.count[int(2.0 / DT):], np.ones(n), 'valid')))     # 12 s in which it always drives
    k = slice(start, start + n)
    t, sim = fit.t[k], fit.drive(car)[k]
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    for a, real, model, cmd, name in ((ax[0], fit.v, sim[:, 0], fit.cmd[:, 0], 'speed [m/s]'), (ax[1], fit.w, sim[:, 1], fit.cmd[:, 1], 'yaw rate [rad/s]')):
        a.plot(t, real[k], color=ORANGE, label='real car')
        a.plot(t, model, color=BLUE, label='simulator with these values')
        if a is ax[0]:
            a.plot(t, cmd[k], color=GREY, lw=0.9, label='command')
        a.set_ylabel(name)
    ax[0].set_title('The recorded commands, driven by the real car and by the simulated one')
    ax[0].legend(loc='upper center', bbox_to_anchor=(0.5, -0.02), ncol=3)
    ax[1].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag')
    p.add_argument('--car', help='pose topic of our car in the motion capture')
    args = p.parse_args()
    fit = Fit(args)
    print(f'{fit.count.sum() * DT:.0f} s of driving, up to {fit.v.max():.1f} m/s. Searching, about 20 s per minute of driving ...', flush=True)
    car = fit.search()
    for name, value in car.items():
        print(f"  {name:14s}{value:7.3f} {UNITS.get(name, ''):8s}" + ('' if fit.visible(car, name) else
              'NOT VISIBLE in this recording, keep the old value'))
    for text, values in (('simulator without car_model', DEFAULTS), ('with these values', car)):
        speed, yaw_rate = fit.errors(values)
        print(f'{text:28s} typical error {speed:.2f} m/s, {yaw_rate:.2f} rad/s')
    print(f"To drive straight: add {-SERVO * car['steer_offset'] / car['steer_gain']:+.3f} to steering_angle_to_servo_offset "
          'in core/config/<car>/vesc.yaml, then steer_offset is 0')
    print(f"It turns like a car with a wheelbase of {GYM_WHEELBASE / car['steer_gain']:.2f} m: ftg.wheelbase in config/car.yaml, "
          'kinematic_mpc.wheelbase in core/config/<car>/controller.yaml')
    out = os.path.expanduser(args.bag).rstrip('/')
    with open(f'{out}/car_model.yaml', 'w') as f:
        f.write(f'# fit_car {os.path.basename(out)}\n/car_model:\n  ros__parameters:\n' + ''.join(f'    {n}: {v:.3f}\n' for n, v in car.items()))
    draw(fit, car, f'{out}/fit_car.png')
    print(f'-> {out}/car_model.yaml, fit_car.png')


if __name__ == '__main__':
    main()
