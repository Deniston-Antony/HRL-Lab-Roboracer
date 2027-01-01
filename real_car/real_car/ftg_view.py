"""What does the fallback (follow the gap) make of recorded scans? The first check with a recording from the real car.

    ros2 run real_car ftg_view ~/ws/data/bags/<bag>             FTG with the settings of the real car
    ... --sim                                                   with those of the simulator
    ... --set gap_threshold=1.5 min_range=0.15                  try other values on the same scans
    ... --at 12.3 12.4 12.5                                     look at these seconds of the recording
-> <bag>/ftg/scans.png    12 scans: what it sees, the gap it takes, where it steers
   <bag>/ftg/drive.png    its steering and speed over the whole recording, next to what the car really did
Look for: beams that hit the car itself, gaps that are none (glass and black things send no echo), steering that jumps.
The car was driven by somebody else, so FTG only says what it would do at that moment.
"""
import argparse
import os
import sys
from types import SimpleNamespace

import numpy as np

import controller.implemented.ftg_controller as ftg_module
from real_car.plots import AQUA, BLUE, GREY, INK, ORANGE, plt
from real_car.report import Bag
from real_car.sim import settings

NOSE, TAIL = 0.435, -0.145      # [m] our car, seen from the rear axle
LIDAR = 0.27                    # [m] in front of the rear axle
JUMP = 0.15                     # [rad] steering that changes more than this from scan to scan


def make_ftg(values, clock):
    ftg_module.parameter = lambda node, name, default=None: lambda: values.get(name, default)
    ftg_module.time = SimpleNamespace(monotonic=lambda: clock.now)
    return ftg_module.FTGController(SimpleNamespace(create_subscription=lambda *a: None))


def drive(bag, ftg, clock, cmd):
    """FTG on every scan: rows (time, speed, steering, real speed) and what it saw. cmd: (time, steering) of the recording"""
    topic = next((t for t in ('/car_state/odom', '/odom') if t in bag.raw), None)
    if '/scan' not in bag.raw or topic is None:
        sys.exit('The recording needs /scan and /car_state/odom or /odom')
    speed = bag.table(topic, lambda m: (m.twist.twist.linear.x,))
    rows, views, ranges, angles = [], [], [], None
    for clock.now, scan in bag.messages('/scan'):
        v = float(np.interp(clock.now, *speed.T))
        ftg.speed_now, ftg.speed_time = v, clock.now
        ftg.scan_cb(scan)
        if cmd is not None:                 # it plans from where the car will be, and that follows the steering that was driven
            ftg.sent.clear()
            ftg.sent.append((clock.now, float(np.interp(clock.now - ftg.delay() / 2, *cmd.T))))
        command, _, steer = ftg._call_impl()
        rows.append((clock.now, command, steer, v))
        views.append(ftg.view)
        ranges.append(np.array(scan.ranges, np.float32))
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    return np.array(rows), views, np.array(ranges), angles


def groups(numbers):
    """[3, 4, 5, 9] -> [(3, 5), (9, 9)]"""
    parts = np.split(numbers, np.where(np.diff(numbers) > 1)[0] + 1)
    return [(p[0], p[-1]) for p in parts if len(p)]


def numbers(rows, views, ranges, angles, driven):
    moving = rows[:, 3] > 0.3
    if moving.sum() < 20:
        sys.exit('The car hardly moves in this recording')
    echo = np.isfinite(ranges) & (ranges > 0)
    jumps = np.abs(np.diff(rows[:, 2])) > JUMP
    print(f'{len(rows)} scans, {moving.mean() * 100:.0f} % of them while the car drives')
    print(f'beams without an echo         {100 * (1 - echo.mean()):.1f} % (FTG takes them as free)')
    near = np.where(echo.any(axis=0) & (np.nanmedian(np.where(echo, ranges, np.nan)[moving], axis=0) < 0.35))[0]
    print('beams that hit the car itself ' + (', '.join(f'{np.degrees(angles[a]):+.0f} to {np.degrees(angles[b]):+.0f} deg'
          for a, b in groups(near)) + ': raise ftg.min_range if they are in front (-90 to 90)' if len(near) else 'none'))
    print(f'scans without a gap           {100 * np.mean([v["gap"] is None for v in views]):.1f} %')
    print(f'steering jumps > {JUMP} rad     {jumps.sum()}' + (f', the first at {rows[1:][jumps][0, 0] - rows[0, 0]:.1f} s' if jumps.any() else ''))
    if driven is not None:
        print(f'steering, FTG against driven  {np.mean(np.abs(rows[moving, 2] - driven[moving])):.2f} rad apart on average')


def picture(ax, view, row, start, wheelbase):
    """One scan from above, the car drives upwards"""
    def show(r, angle):
        return -r * np.sin(angle), LIDAR + r * np.cos(angle)
    ang, far = view['ang'], view['raw'] < view['raw'].max() - 0.01
    if view['gap'] is not None:
        a, b = view['gap']
        x, y = show(view['ranges'][a:b], ang[a:b])
        ax.fill(np.append(x, 0.0), np.append(y, LIDAR), color=AQUA, alpha=0.25, lw=0, label='gap that it takes')
    ax.plot(*show(view['raw'][far], ang[far]), '.', color=INK, ms=2.5, label='scan')
    if view['target'] is not None:
        ax.plot(*show(view['target'][1], view['target'][0]), 'o', color=ORANGE, ms=7, mec='white', label='aim')
    way = np.linspace(0, 1.6, 30)
    turn = np.tan(row[2]) / wheelbase * way
    step = way[1]
    ax.plot(-np.cumsum(np.sin(turn)) * step, np.cumsum(np.cos(turn)) * step, color=BLUE, label='where it steers')
    ax.add_patch(plt.Rectangle((-0.1, TAIL), 0.2, NOSE - TAIL, fc='white', ec=INK, lw=1.2, zorder=3))
    ax.set(xlim=(-2.5, 2.5), ylim=(-0.6, 4.4), aspect='equal', xticks=[], yticks=[])
    ax.grid(False)
    ax.set_title(f'{row[0] - start:.1f} s: {row[2]:+.2f} rad, {row[1]:.1f} m/s', fontsize=10)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag')
    p.add_argument('--sim', action='store_true')
    p.add_argument('--set', nargs='+', default=[], metavar='NAME=VALUE')
    p.add_argument('--at', type=float, nargs='+', metavar='T', help='seconds after the start of the recording')
    args = p.parse_args()
    values = {**settings('core', f"{os.environ.get('LAB_CAR_VERSION', 'vettel')}/controller.yaml", 'controller'),
              **settings('real_car', 'sim.yaml' if args.sim else 'car.yaml', '/controller'),
              **{f"ftg.{x.split('=')[0]}": float(x.split('=')[1]) for x in args.set}, 'ftg.debug': False}
    bag, clock = Bag(os.path.expanduser(args.bag)), SimpleNamespace(now=0.0)
    ftg = make_ftg(values, clock)
    command = next((c for c in ('/ackermann_cmd', '/drive') if c in bag.raw), None)
    cmd = bag.table(command, lambda m: (m.drive.steering_angle,)) if command else None
    rows, views, ranges, angles = drive(bag, ftg, clock, cmd)
    t, start = rows[:, 0], rows[0, 0]
    driven = None if cmd is None else np.interp(t, *cmd.T)
    numbers(rows, views, ranges, angles, driven)

    out = os.path.expanduser(args.bag).rstrip('/') + '/ftg'
    os.makedirs(out, exist_ok=True)
    moving = np.where(rows[:, 3] > 0.3)[0]
    chosen = np.searchsorted(t - start, args.at).clip(0, len(t) - 1) if args.at else moving[np.linspace(0, len(moving) - 1, 12).astype(int)]
    cols = min(4, len(chosen))
    fig, axes = plt.subplots(-(-len(chosen) // cols), cols, figsize=(3.0 * cols, 3.2 * -(-len(chosen) // cols) + 0.5), squeeze=False)
    for ax in axes.flat[len(chosen):]:
        ax.axis('off')
    for ax, k in zip(axes.flat, chosen):
        picture(ax, views[k], rows[k], start, ftg.wheelbase())
    fig.legend(*axes.flat[0].get_legend_handles_labels(), loc='lower center', ncol=4)
    fig.tight_layout(rect=(0, 0.5 / fig.get_figheight(), 1, 1))
    fig.savefig(f'{out}/scans.png')

    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    if driven is not None:
        ax[0].plot(t - start, driven, color=GREY, lw=1.2, label='driven')
    ax[0].plot(t - start, rows[:, 2], color=BLUE, label='FTG')
    ax[1].plot(t - start, rows[:, 3], color=GREY, lw=1.2, label='driven')
    ax[1].plot(t - start, rows[:, 1], color=BLUE, label='FTG')
    ax[0].set(ylabel='steering [rad]', title='What FTG would do at every moment of the recording')
    ax[1].set(ylabel='speed [m/s]', xlabel='time [s]')
    fig.legend(*ax[0].get_legend_handles_labels(), loc='lower center', ncol=2)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(f'{out}/drive.png')
    print(f'-> {out}/scans.png, drive.png')


if __name__ == '__main__':
    main()
