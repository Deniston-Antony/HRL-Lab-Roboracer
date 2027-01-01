"""One command turns a recording into a short report. Works for the simulator and for the car.

    ros2 run real_car report ~/ws/data/bags/<bag> [more bags]
    ... --car /vrpn_mocap/Vettel/pose --opponent /vrpn_mocap/Rosberg/pose      truth from the motion capture

-> <bag>/report/report.pdf (and every page as .png), numbers in summary.json
  page 1  laps, track coloured by speed        page 3  controller: solve time, missed ticks, fallback
  page 2  distance and speed along the lap     page 4  opponent tracker against the truth (if there is an opponent)
All times are the receive times in the bag: the motion capture has another clock.
"""
import argparse
import json
import os
import sys

import numpy as np
import rosbag2_py
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.collections import LineCollection
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from obstacle_perception.metrics import beams_on_box, score_frame
from obstacle_perception.track import Track
from real_car.plots import AQUA, BAD, BLUE, GREY, INK, LIGHT, ORANGE, SPEED, limit, plt, tiles
from real_car.sim import yaw_of

TICK = 1000 / 60        # [ms] the controller runs at 60 Hz
MAX_SOLVE = 15.0        # [ms] kinematic_mpc.max_solve_ms: slower = the MPC hands over
LIDAR_X = 0.27          # [m] LiDAR in front of base_link (simulator 0.27, car 0.28)


# ---------------- reading ----------------
class Bag:
    def __init__(self, path):
        reader = None
        for storage in ('sqlite3', 'mcap'):
            try:
                reader = rosbag2_py.SequentialReader()
                reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
                break
            except Exception:       # noqa: BLE001 (wrong format)
                reader = None
        if reader is None:
            sys.exit(f'Cannot open the bag {path}')
        self.types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        self.raw = {}               # topic: [(receive time, bytes)]. Only what is needed gets decoded
        while reader.has_next():
            topic, data, t = reader.read_next()
            self.raw.setdefault(topic, []).append((t * 1e-9, data))

    def messages(self, topic):
        for t, data in self.raw.get(topic, []):
            yield t, deserialize_message(data, get_message(self.types[topic]))

    def table(self, topic, row):
        """Array with one line (t, *row(message)) per message."""
        return np.array([(t, *row(m)) for t, m in self.messages(topic)])


def odom_row(m):
    p, v = m.pose.pose, m.twist.twist.linear
    return p.position.x, p.position.y, yaw_of(p.orientation), v.x, v.y


def pose_row(m):
    return m.pose.position.x, m.pose.position.y


def smooth(x, n=5):
    """Mean over n messages (5 = 0.1 s): without it max |d| and the speed show the noise of the localization."""
    return np.convolve(np.pad(x, n // 2, mode='edge'), np.ones(n) / n, 'valid') if len(x) > n else x


# ---------------- laps ----------------
def split_laps(t, s, length):
    """[(start, end), ...] of the complete laps. The car must also have passed the half-way point."""
    laps, start, halfway = [], None, False
    for k in range(1, len(t)):
        if s[k - 1] - s[k] > length / 2:
            line = t[k - 1] + (t[k] - t[k - 1]) * (length - s[k - 1]) / max(length - s[k - 1] + s[k], 1e-6)
            if halfway:
                laps.append((start, line))
            start, halfway = line, False
        elif start is not None and 0.4 * length < s[k] < 0.6 * length:
            halfway = True
    return laps


def lap_metrics(d, start, end):
    part = {k: x[(x[:, 0] >= start) & (x[:, 0] < end)] for k, x in d.items() if k in ('frenet', 'odom', 'drive')}
    v, cmd = part['odom'][:, 4], np.interp(part['odom'][:, 0], d['drive'][:, 0], d['drive'][:, 1])
    out = {'start': start, 'end': end, 'time': end - start,
           'mean_d': float(np.mean(np.abs(part['frenet'][:, 2]))), 'max_d': float(np.max(np.abs(part['frenet'][:, 2]))),
           'v_mean': float(np.mean(v)), 'v_max': float(np.max(v)), 'v_error': float(np.sqrt(np.mean((v - cmd) ** 2))),
           'steer_rate': float(np.abs(np.diff(part['drive'][:, 2])).sum() / (end - start)),
           'stopped': bool(np.mean(v < 0.1) * (end - start) > 1.0), 'fallback': 0.0}
    if 'status' in d:
        who = d['status'][(d['status'][:, 0] >= start) & (d['status'][:, 0] < end), 1]
        out['fallback'] = float(np.mean(who)) if len(who) else 0.0
    return out


# ---------------- controller ----------------
def controller_health(bag, d):
    rows, names, reasons = [], [], []
    for t, m in bag.messages('/controller/status'):
        value = {v.key: v.value for v in m.status[0].values}
        rows.append((t, m.status[0].message == 'fallback', float(value['loop_ms']), float(value['solve_ms'])))
        names.append(m.status[0].name)
        reasons.append(value.get('reason', ''))
    if not rows:
        return None
    a = d['status'] = np.array(rows, float)
    gap = np.diff(a[:, 0]) * 1e3
    gap = gap[gap < 500]                    # longer = the car was not allowed to drive
    events, k = [], 0                       # one event = the fallback drives without a break
    while k < len(a):
        if a[k, 1]:
            j = k
            while j + 1 < len(a) and a[j + 1, 1]:
                j += 1
            s = float(np.interp(a[k, 0], d['frenet'][:, 0], d['frenet'][:, 1]))
            events.append({'t': a[k, 0] - d['t0'], 's': s, 'seconds': a[j, 0] - a[k, 0],
                           'reason': ', '.join(dict.fromkeys(reasons[k:j + 1]))})
            k = j
        k += 1
    solve = a[np.isfinite(a[:, 3]) & (a[:, 1] == 0), 3]
    return {'controllers': {n: names.count(n) / len(names) for n in dict.fromkeys(names)}, 'solve': solve, 'gap': gap,
            'missed': int(np.sum(gap > 1.5 * TICK)), 'ticks': len(gap), 'events': events,
            'solve_median': float(np.median(solve)) if len(solve) else np.nan,
            'solve_99': float(np.percentile(solve, 99)) if len(solve) else np.nan,
            'solve_max': float(solve.max()) if len(solve) else np.nan, 'too_slow': int(np.sum(solve > MAX_SOLVE))}


# ---------------- truth ----------------
def align(a, b):
    """Rotation R and shift c so that a @ R.T + c fits b (least squares)."""
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    R = vt.T @ np.diag([1.0, np.linalg.det(vt.T @ u.T)]) @ u.T
    return R, cb - R @ ca


def at(table, t, columns):
    """Values at the times t, interpolated."""
    return np.column_stack([np.interp(t, table[:, 0], table[:, c]) for c in columns])


def ground_truth(bag, d, args):
    """d['true_car'], d['true_opp'] = (t, x, y, vx, vy) in the map frame. Returns a line about the localization."""
    if args.car:                                            # motion capture: other frame, other clock
        car, pose = bag.table(args.car, pose_row), d['odom']
        if len(car) < 100:
            sys.exit(f'No {args.car} in the bag')
        t = pose[(pose[:, 0] > car[0, 0] + 0.5) & (pose[:, 0] < car[-1, 0] - 0.5)]
        best = None
        for lag in np.arange(-0.1, 0.4, 0.005):             # the localization is late: find out how much
            a = at(car, t[:, 0] - lag, (1, 2))
            R, c = align(a, t[:, 1:3])
            error = float(np.sqrt(np.mean(np.sum((a @ R.T + c - t[:, 1:3]) ** 2, axis=1))))
            if best is None or error < best[0]:
                best = (error, lag, R, c)
        error, lag, R, c = best
        for name, topic in (('true_car', args.car), ('true_opp', args.opponent)):
            raw = bag.table(topic, pose_row) if topic else np.empty((0, 3))
            if len(raw) > 10:
                xy = raw[:, 1:3] @ R.T + c
                k = 5                                       # speed from the positions 5 samples before and after
                v = np.zeros_like(xy)
                v[k:-k] = (xy[2 * k:] - xy[:-2 * k]) / (raw[2 * k:, 0] - raw[:-2 * k, 0])[:, None]
                d[name] = np.column_stack([raw[:, 0], xy, v])
        return f'Localization against motion capture: {100 * error:.1f} cm RMS, {1000 * lag:.0f} ms late'
    for name, topic in (('true_car', '/sim/ground_truth/odom'), ('true_opp', '/opp_racecar/odom')):
        a = bag.table(topic, odom_row)
        if len(a):
            c, s = np.cos(a[:, 3]), np.sin(a[:, 3])
            d[name] = np.column_stack([a[:, :3], c * a[:, 4] - s * a[:, 5], s * a[:, 4] + c * a[:, 5]])
            d[name + '_yaw'] = np.column_stack([a[:, 0], np.unwrap(a[:, 3])])
    if 'true_car' not in d:
        return ''
    e = np.hypot(*(at(d['true_car'], d['odom'][:, 0], (1, 2)) - d['odom'][:, 1:3]).T)
    return f'Localization against the simulator: {100 * np.sqrt(np.mean(e ** 2)):.1f} cm RMS'


def tracker_metrics(bag, d, track):
    """Shan's scoring (obstacle_perception/metrics.py) on the recording, plus the prediction error."""
    if 'true_opp' not in d or '/perception/obstacles' not in bag.raw or '/scan' not in bag.raw:
        return None
    yaw = np.column_stack([d['odom'][:, 0], np.unwrap(d['odom'][:, 3])])
    scan_t, rows = np.array([t for t, _ in bag.raw['/scan']]), []
    scan_type = get_message(bag.types['/scan'])
    for t, m in bag.messages('/perception/obstacles'):
        if not d['true_opp'][0, 0] < t < d['true_opp'][-1, 0]:
            continue
        t -= 0.01                                           # the tracker needs some ms after the scan
        scan = deserialize_message(bag.raw['/scan'][max(int(np.searchsorted(scan_t, t)) - 1, 0)][1], scan_type)
        (cx, cy), (ox, oy, vx, vy) = at(d['true_car'], [t], (1, 2))[0], at(d['true_opp'], [t], (1, 2, 3, 4))[0]
        car_yaw = np.interp(t, *(d['true_car_yaw'] if 'true_car_yaw' in d else yaw).T)
        opp_yaw = np.interp(t, *d['true_opp_yaw'].T) if 'true_opp_yaw' in d else track.heading(track.to_frenet(ox, oy)[0])[0]
        hits = beams_on_box(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_max,
                            (cx + LIDAR_X * np.cos(car_yaw), cy + LIDAR_X * np.sin(car_yaw), car_yaw), (ox, oy, opp_yaw), 0.58, 0.20, 0.05)
        centres = [(o.s_center, o.d_center, o.vs, o.vd, o.is_static, o.id) for o in m.obstacles]
        r = score_frame(track, centres, (cx, cy, car_yaw), (ox, oy, opp_yaw), hits, t, opp_vel=(vx, vy))
        # boxes are real obstacles, but they must not be called moving
        r['false_moving'] = any(not static and np.hypot(*(np.ravel(track.to_cartesian(s, dd)) - (ox, oy))) > 0.6
                                for s, dd, _, _, static, _ in centres)
        rows.append(r)
    seen = [r for r in rows if r['visible']]
    found = [r for r in seen if r['detected']]
    if len(found) < 10:
        return None
    pred, wrong, n_pred = {0.5: [], 1.0: []}, 0, 0
    for t, m in bag.messages('/perception/opponent_trajectory'):
        if len(m.oppwpnts) < 2 or t + 1.0 > d['true_opp'][-1, 0]:
            continue
        n_pred += 1
        w = m.oppwpnts[0]
        if np.hypot(*(at(d['true_opp'], [t], (1, 2))[0] - np.ravel(track.to_cartesian(w.s_m, w.d_m)))) > 0.6:
            wrong += 1                                      # it follows something else, e.g. a box
            continue
        for ahead, errors in pred.items():
            k = int(round(ahead / 0.05)) - 1                # waypoint k is (k + 1) * 0.05 s ahead
            if len(m.oppwpnts) > k:
                x, y = at(d['true_opp'], [t - 0.01 + ahead], (1, 2))[0]
                s, dd = track.to_frenet(x, y)
                w = m.oppwpnts[k]
                errors.append((track.wrap_ds(w.s_m - s[0]), w.d_m - dd[0]))

    def rms(x):
        return float(np.sqrt(np.nanmean(np.square(x)))) if len(x) else np.nan
    ids = [r['track_id'] for r in found]
    return {'frames': rows, 'visible': len(seen), 'detected': len(found) / len(seen),
            'false': float(np.mean([r['false_moving'] for r in rows])), 'wrong_pred': wrong / max(n_pred, 1),
            'rms_s': rms([r['err_s'] for r in found]), 'rms_d': rms([r['err_d'] for r in found]),
            'rms_vs': rms([r['err_vs'] for r in found]), 'id_switches': int(sum(a != b for a, b in zip(ids, ids[1:]))),
            'pred': {str(a): [rms([e[0] for e in v]), rms([e[1] for e in v]), len(v)] for a, v in pred.items()}}


# ---------------- pages ----------------
def text_table(ax, header, rows, widths, dy=0.05):
    """A plain table: header in grey (may have two lines), one line per row."""
    ax.axis('off')
    x = np.concatenate([[0], np.cumsum(widths)[:-1]]) / sum(widths)
    for line, (cells, color) in enumerate([(header, GREY)] + [(r, INK) for r in rows]):
        for xi, cell in zip(x, cells):
            ax.text(xi, 1 - 1.5 * dy - line * dy, cell, color=color, fontsize=9, transform=ax.transAxes, va='bottom')


def page_overview(name, d, laps, health, track, note):
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.text(0.05, 0.95, name, fontsize=15, fontweight='bold')
    good = [m for m in laps if not m['stopped']]
    times = [m['time'] for m in good]
    values = [('Laps', f'{len(good)}'), ('Mean lap', f'{np.mean(times):.2f} s'), ('Best lap', f'{np.min(times):.2f} s'),
              ('Spread (std)', f'{np.std(times):.3f} s'), ('Max |d|', f"{max(m['max_d'] for m in good):.2f} m")] if good else [('Laps', '0')]
    if health:
        values.append(('Fallback', f"{len(health['events'])} times"))
    tiles(fig, values)
    if health:
        used = ', '.join(f'{n} {100 * share:.0f} %' for n, share in health['controllers'].items())
        note = f'Driven by: {used}.   {note}'
    fig.text(0.05, 0.815, note, color=GREY, fontsize=9)
    ax = fig.add_axes([0.07, 0.36, 0.43, 0.40], anchor='NW')
    n = np.column_stack([-track.seg_dy, track.seg_dx]) / track.seg_len[:, None]
    for bound in (track.d_left, -track.d_right):
        edge = np.column_stack([track.x, track.y]) + bound[:, None] * n
        ax.plot(*np.vstack([edge, edge[:1]]).T, color=LIGHT, lw=1.5)
    ax.plot(track.x, track.y, color=GREY, lw=0.8, ls=(0, (6, 4)))
    best = min(good, key=lambda m: m['time']) if good else None
    o = d['odom'] if best is None else d['odom'][(d['odom'][:, 0] >= best['start']) & (d['odom'][:, 0] <= best['end'])]
    pts = np.column_stack([smooth(o[:, 1]), smooth(o[:, 2])]).reshape(-1, 1, 2)
    v_max = o[:, 4].max()
    lines = LineCollection(np.concatenate([pts[:-1], pts[1:]], axis=1), array=o[:-1, 4], cmap=SPEED, lw=3.5, capstyle='round',
                           norm=plt.Normalize(min(o[:, 4].min(), 0.5 * v_max), v_max))
    ax.add_collection(lines)
    if health:
        for e in health['events']:
            ax.plot(*track.to_cartesian(e['s'], 0.0), 'o', ms=9, color=BAD, mec='white', mew=2)
    ax.set_aspect('equal')
    ax.grid(False)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    title = 'Best lap, coloured by speed (dashed: raceline)' if best else 'All driving, coloured by speed'
    ax.set_title(title + (', red: fallback takes over' if health and health['events'] else ''))
    bar = fig.colorbar(lines, cax=ax.inset_axes([1.02, 0, 0.025, 1]))
    bar.set_label('speed [m/s]')
    bar.outline.set_visible(False)
    if len(good) > 1:
        ax = fig.add_axes([0.07, 0.07, 0.43, 0.20])
        x = [k + 1 for k, m in enumerate(laps) if not m['stopped']]
        ax.plot(x, times, 'o-', color=BLUE, ms=5)
        limit(ax, np.mean(times), '')
        ax.annotate(f'mean\n{np.mean(times):.2f} s', (1, np.mean(times)), xycoords=('axes fraction', 'data'), xytext=(6, 0),
                    textcoords='offset points', va='center', color=GREY, fontsize=9)
        pad = max(0.1 * np.ptp(times), 0.25 - 0.5 * np.ptp(times))      # at least 0.5 s high
        ax.set_ylim(min(times) - pad, max(times) + pad)
        ax.xaxis.set_major_locator(plt.MaxNLocator(integer=True))
        ax.set_title('Lap times [s]')
        ax.set_xlabel('lap')
    rows = [(f'{k + 1}', f"{m['time']:.2f}", f"{m['mean_d']:.3f}", f"{m['max_d']:.3f}", f"{m['v_mean']:.2f}", f"{m['v_max']:.2f}",
             f"{m['v_error']:.2f}", f"{m['steer_rate']:.2f}", 'stopped' if m['stopped'] else f"{100 * m['fallback']:.0f}")
            for k, m in enumerate(laps[:24])]
    if len(laps) > 24:
        rows.append((f'... and {len(laps) - 24} more laps',))
    text_table(fig.add_axes([0.57, 0.05, 0.40, 0.73]),
               ('lap', 'time\n[s]', 'mean |d|\n[m]', 'max |d|\n[m]', 'mean v\n[m/s]', 'max v\n[m/s]', 'v error\n[m/s]', 'steering\n[rad/s]', 'fallback\n[%]'),
               rows, (4, 7, 9, 9, 8, 8, 8, 9, 9), dy=0.034)
    return fig


def page_laps(d, laps, track, speed_line):
    fig, (a, b) = plt.subplots(2, 1, figsize=(11.7, 8.3), sharex=True)
    good = [m for m in laps if not m['stopped']]
    best = min(good, key=lambda m: m['time'])
    for m in good:
        f = d['frenet'][(d['frenet'][:, 0] > m['start']) & (d['frenet'][:, 0] < m['end'])]
        first = m is good[0] and m is not best
        a.plot(f[:, 1], f[:, 2], color=BLUE if m is best else '#c4c4c4', lw=1.8 if m is best else 0.9, zorder=3 if m is best else 2,
               label='best lap' if m is best else 'other laps' if first else None)
    a.set_ylabel('distance from the raceline d [m]')
    a.set_title('Left (+) and right (-) of the raceline')
    a.legend(loc='upper right', ncol=2)
    f = d['frenet'][(d['frenet'][:, 0] > best['start']) & (d['frenet'][:, 0] < best['end'])]
    b.plot(track.s, speed_line, color=GREY, lw=1.2, ls=(0, (6, 4)), label='raceline')
    b.plot(f[:, 1], np.interp(f[:, 0], d['drive'][:, 0], d['drive'][:, 1]), color=ORANGE, label='command')
    b.plot(f[:, 1], np.interp(f[:, 0], d['odom'][:, 0], d['odom'][:, 4]), color=BLUE, label='measured')
    b.set_ylim(0, None)
    b.set_ylabel('speed [m/s]')
    b.set_xlabel('s along the raceline [m]')
    b.set_title('Speed in the best lap')
    b.legend(loc='lower right', ncol=3)
    fig.tight_layout()
    return fig


def page_controller(health):
    fig = plt.figure(figsize=(11.7, 8.3))
    tiles(fig, [('Solve time, median', f"{health['solve_median']:.1f} ms"), ('99 % below', f"{health['solve_99']:.1f} ms"),
                ('Slowest', f"{health['solve_max']:.1f} ms"), ('Too slow', f"{health['too_slow']}"),
                ('Late or missed ticks', f"{health['missed']} of {health['ticks']}"), ('Fallback', f"{len(health['events'])} times")], y=0.90)
    a, b = fig.add_axes([0.07, 0.42, 0.40, 0.39]), fig.add_axes([0.55, 0.42, 0.40, 0.39])
    if len(health['solve']):
        a.hist(np.clip(health['solve'], 0.1, 99), bins=np.geomspace(0.1, 100, 46), color=BLUE, rwidth=0.85)
        a.set_xscale('log')
        a.set_yscale('log')
        a.set_ylim(0.5, None)
        a.set_xticks([0.1, 1, 10, 100], ['0.1', '1', '10', '100'])
        limit(a, MAX_SOLVE, f'gives up: {MAX_SOLVE:.0f} ms', 'x')
    else:
        a.text(0.5, 0.5, 'no solver in this run', transform=a.transAxes, ha='center', color=GREY)
    a.set_title('Solve time of the MPC')
    a.set_xlabel('solve time [ms], log scale')
    a.set_ylabel('ticks, log scale')
    b.hist(np.clip(health['gap'], 0, 49.9), bins=np.arange(0, 51, 1), color=BLUE, rwidth=0.85)
    b.set_yscale('log')
    b.set_ylim(0.5, None)
    limit(b, 1.5 * TICK, f'late: {1.5 * TICK:.0f} ms', 'x')
    b.set_title('Time between two controller ticks')
    b.set_xlabel('[ms] (last bar: 50 or more)')
    rows = [(f"{e['t']:.1f}", f"{e['s']:.1f}", f"{e['seconds']:.2f}", e['reason']) for e in health['events'][:10]]
    text_table(fig.add_axes([0.07, 0.03, 0.88, 0.30]),
               ('time [s]', 's [m]', 'for [s]', 'the fallback drives because') if rows else ('The fallback never had to drive.',),
               rows, (1, 1, 1, 6), dy=0.08)
    return fig


def page_tracker(tr):
    fig = plt.figure(figsize=(11.7, 8.3))
    tiles(fig, [('Opponent found', f"{100 * tr['detected']:.1f} %"), ('Error along s', f"{100 * tr['rms_s']:.1f} cm"),
                ('Error across d', f"{100 * tr['rms_d']:.1f} cm"), ('Speed error', f"{tr['rms_vs']:.2f} m/s"),
                ('ID switches', f"{tr['id_switches']}"), ('Something else called moving', f"{100 * tr['false']:.1f} %")], y=0.90)
    seen = [r for r in tr['frames'] if r['visible']]
    t = np.array([r['t'] for r in seen]) - tr['frames'][0]['t']
    axes = [fig.add_axes([0.07, y, 0.56, 0.22]) for y in (0.60, 0.33, 0.06)]
    for ax, key, title, color in zip(axes, ('err_s', 'err_d', 'err_vs'),
                                     ('Position error along s [m]', 'Position error across d [m]', 'Speed error [m/s]'), (BLUE, BLUE, BLUE)):
        ax.plot(t, [r[key] for r in seen], '.', ms=2.5, color=color)
        ax.axhline(0, color=LIGHT, lw=1)
        ax.set_title(title)
    axes[-1].set_xlabel('time [s] (only frames in which the LiDAR could see the opponent)')
    ax = fig.add_axes([0.72, 0.60, 0.24, 0.22])
    names = [a for a, v in tr['pred'].items() if v[2]]
    if names:
        x = np.arange(len(names))
        for k, (label, color) in enumerate((('along s', BLUE), ('across d', AQUA))):
            values = [tr['pred'][a][k] for a in names]
            ax.bar(x + (k - 0.5) * 0.36, values, 0.32, color=color, label=label)
            for xi, v in zip(x, values):
                ax.text(xi + (k - 0.5) * 0.36, v, f' {v:.2f}', ha='center', va='bottom', fontsize=9)
        ax.set_xticks(x, [f'{a} s ahead' for a in names])
        ax.grid(axis='x', visible=False)
        ax.legend(fontsize=8, loc='upper left')
        ax.margins(y=0.35)
        ax.set_title('Prediction error, RMS [m]')
        if tr['wrong_pred'] > 0.01:
            fig.text(0.72, 0.53, f"Not counted: {100 * tr['wrong_pred']:.0f} % of the predictions\nare for something else (a box?).", color=GREY, fontsize=9, va='top')
    else:
        ax.axis('off')
        ax.text(0, 0.8, 'No prediction in this bag (it exists\nonly for a moving opponent).', color=GREY)
    return fig


def report(path, args):
    path = os.path.abspath(os.path.expanduser(path))
    bag = Bag(path)
    need = ['/car_state/odom', '/car_state/frenet/odom', '/drive', '/global_waypoints']
    if [t for t in need if t not in bag.raw]:
        print(f"{path}: not in the bag: {' '.join(t for t in need if t not in bag.raw)}")
        return None
    line = next(m for _, m in bag.messages('/global_waypoints')).wpnts
    track = Track([w.x_m for w in line], [w.y_m for w in line], [w.d_left for w in line], [w.d_right for w in line])
    d = {'odom': bag.table('/car_state/odom', odom_row),
         'frenet': bag.table('/car_state/frenet/odom', lambda m: (m.pose.pose.position.x, m.pose.pose.position.y)),
         'drive': bag.table('/drive', lambda m: (m.drive.speed, m.drive.steering_angle))}
    d['t0'] = d['odom'][0, 0]
    d['odom'][:, 4], d['frenet'][:, 2] = smooth(d['odom'][:, 4]), smooth(d['frenet'][:, 2])
    health = controller_health(bag, d)
    note = ground_truth(bag, d, args)
    laps = [lap_metrics(d, *lap) for lap in split_laps(d['frenet'][:, 0], d['frenet'][:, 1], line[-1].s_m)]
    tracker = tracker_metrics(bag, d, track)

    name = os.path.basename(path)
    pages = {'overview': page_overview(name, d, laps, health, track, note)}
    if any(not m['stopped'] for m in laps):
        pages['laps'] = page_laps(d, laps, track, np.array([w.vx_mps for w in line])[:track.n])
    if health:
        pages['controller'] = page_controller(health)
    if tracker:
        pages['tracker'] = page_tracker(tracker)
    out = os.path.join(path, 'report')
    os.makedirs(out, exist_ok=True)
    with PdfPages(f'{out}/report.pdf') as pdf:
        for key, fig in pages.items():
            pdf.savefig(fig)
            fig.savefig(f'{out}/{key}.png')
            plt.close(fig)
    good = [m['time'] for m in laps if not m['stopped']]
    summary = {'bag': name, 'laps': len(good), 'mean': float(np.mean(good)) if good else None, 'best': min(good, default=None),
               'spread': float(np.std(good)) if good else None, 'note': note, 'lap_table': laps,
               'controller': {k: v for k, v in health.items() if k not in ('solve', 'gap')} if health else None,
               'tracker': {k: v for k, v in tracker.items() if k != 'frames'} if tracker else None}
    with open(f'{out}/summary.json', 'w') as f:
        json.dump(summary, f, indent=1)

    print(f"\n{name}\n  {note}" if note else f'\n{name}')
    if good:
        print(f"  {len(good)} laps: mean {np.mean(good):.2f} s, best {min(good):.2f} s, spread {np.std(good):.3f} s, "
              f"max |d| {max(m['max_d'] for m in laps if not m['stopped']):.2f} m")
    if health:
        print(f"  controller: solve time median {health['solve_median']:.1f} ms, 99 % {health['solve_99']:.1f} ms, max {health['solve_max']:.1f} ms; "
              f"{health['missed']} of {health['ticks']} ticks late; fallback {len(health['events'])} times")
        for e in health['events'][:10]:
            print(f"    {e['t']:7.1f} s at s = {e['s']:4.1f} m for {e['seconds']:.2f} s: {e['reason']}")
    if tracker:
        print(f"  tracker: found in {100 * tracker['detected']:.1f} % of {tracker['visible']} frames, RMS s {100 * tracker['rms_s']:.1f} cm, "
              f"d {100 * tracker['rms_d']:.1f} cm, speed {tracker['rms_vs']:.2f} m/s, {tracker['id_switches']} ID switches")
        print(f"    something else called moving in {100 * tracker['false']:.1f} % of the frames, "
              f"{100 * tracker['wrong_pred']:.0f} % of the predictions are not for the opponent")
        for a, (s, dd, n) in tracker['pred'].items():
            print(f'    prediction {a} s ahead: RMS s {s:.2f} m, d {dd:.2f} m ({n} predictions)')
    print(f'  -> {out}/report.pdf')
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bags', nargs='+')
    p.add_argument('--car', help='motion capture topic of our car, e.g. /vrpn_mocap/Vettel/pose')
    p.add_argument('--opponent', help='motion capture topic of the other car')
    args = p.parse_args()
    results = [r for r in (report(b, args) for b in args.bags) if r]
    if len(results) > 1:
        print(f"\n{'bag':34s}{'laps':>5s}{'mean':>8s}{'best':>8s}{'spread':>8s}")
        for r in results:
            print(f"{r['bag'][:33]:34s}{r['laps']:5d}" + (f"{r['mean']:8.2f}{r['best']:8.2f}{r['spread']:8.3f}" if r['laps'] else '       -'))


if __name__ == '__main__':
    main()
