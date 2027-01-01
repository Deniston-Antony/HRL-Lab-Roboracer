"""Raceline with the braking that the car really has. The stack's planner brakes with 12 m/s^2 (ggv.csv).

    ros2 run real_car raceline avz2 --brake 4                 same path as min_curve, new speeds -> plans/min_curve_b4.csv
    ros2 run real_car raceline lab_ws26 --new --brake 4       new path from the map (planner image needed), about 1 min
    then: ros2 launch real_car team_launch.xml map_name:=avz2 raceline:=min_curve_b4
Files of the planner and existing racelines stay as they are. Measure the braking with: ros2 run real_car measure ... mode:=brake
"""
import argparse
import contextlib
import csv
import os
import shutil
import sys
import tempfile

import numpy as np

from global_planner.trajectory_planning_helpers.calc_ax_profile import calc_ax_profile
from global_planner.trajectory_planning_helpers.calc_t_profile import calc_t_profile
from global_planner.trajectory_planning_helpers.calc_vel_profile import calc_vel_profile
from real_car.scenario import load_raceline, map_dir

DRAG, MASS = 0.0136, 3.232      # racecar_f110.ini
V_END = 40.0                    # [m/s] end of the tables, faster than any car here


def limits(args, config):
    """Tables for the planner: ggv = [v, braking, cornering], machines = [v, acceleration of the motor]."""
    machines = np.loadtxt(f'{config}/veh_dyn_info/ax_max_machines.csv', comments='#', delimiter=',')
    if args.accel:
        machines[:, 1] = np.minimum(machines[:, 1], args.accel)
    return np.array([[0.0, args.brake, args.lat], [V_END, args.brake, args.lat]]), machines


def new_path(args, config):
    """Run the planner of the stack without its GUI, in a temporary folder. Returns the raceline file."""
    from global_planner.gco import trajectory_optimizer
    from global_planner.wrapper.global_traj_opt import GlobalTrajectoryOptimizer
    tmp = tempfile.mkdtemp()
    shutil.copytree(config, f'{tmp}/config')
    ggv, machines = limits(args, config)
    np.savetxt(f'{tmp}/config/veh_dyn_info/ggv.csv', ggv, delimiter=',', header='v_mps,ax_max_mps2,ay_max_mps2')
    np.savetxt(f'{tmp}/config/veh_dyn_info/ax_max_machines.csv', machines, delimiter=',', header='v_mps,ax_max_machines_mps2')
    table = f'{os.path.dirname(trajectory_optimizer.__file__)}/outputs/lap_time_matrix.csv'   # the planner always rewrites this file
    if os.path.exists(table):
        shutil.copy(table, tmp)
    print(f'Planning a new path for {args.map} ...', flush=True)
    with open(f'{tmp}/log.txt', 'w') as log, contextlib.redirect_stdout(log):
        planner = GlobalTrajectoryOptimizer(map_dir(args.map))
        planner.output_path = type(planner.output_path)(tmp)
        planner.parameters.update(config_path=f'{tmp}/config', reverse_mapping=args.reverse, safety_width=args.width)
        planner.skeletonize()
        planner.define_centerline()
        planner.extract_track_bounds()
        planner.trajectory_optimization()
    if os.path.exists(f'{tmp}/lap_time_matrix.csv'):
        shutil.copy(f'{tmp}/lap_time_matrix.csv', table)
    if not os.path.exists(f'{tmp}/min_curve.csv'):
        sys.exit(f'The planner found no raceline, see {tmp}/log.txt')
    return f'{tmp}/min_curve.csv'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('map')
    p.add_argument('--brake', type=float, required=True, help='[m/s^2] measured on the car')
    p.add_argument('--accel', type=float, help='[m/s^2] (default: the motor table of the planner)')
    p.add_argument('--lat', type=float, default=5.0, help='[m/s^2] in corners (default 5 = a_lat_max of the MPC)')
    p.add_argument('--v-max', type=float, default=15.0, help='[m/s]')
    p.add_argument('--path', default='min_curve', help='keep the path of this raceline')
    p.add_argument('--new', action='store_true', help='new path from the map')
    p.add_argument('--reverse', action='store_true', help='with --new: drive the other way round')
    p.add_argument('--width', type=float, default=0.6, help='with --new: [m] free width for the car, more = further from the walls')
    p.add_argument('--name', help='of the new raceline')
    args = p.parse_args()
    root = os.environ['LAB_ROOT']
    config = f'{root}/src/core/config/global_planner'

    if args.new:
        with open(new_path(args, config)) as f:
            rows = list(csv.DictReader(f))
        line, old = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}, None
    else:
        line = load_raceline(args.map, args.path)[0]
        old = line['vx_mps'].copy()
    ggv, machines = limits(args, config)
    step = np.diff(line['s_m'])
    options = dict(kappa=line['kappa_radpm'][:-1], el_lengths=step, closed=True, drag_coeff=DRAG, m_veh=MASS)
    v = calc_vel_profile(ax_max_machines=machines, ggv=ggv, v_max=args.v_max, **options)
    ax = calc_ax_profile(vx_profile=np.append(v, v[0]), el_lengths=step, eq_length_output=False)
    lap = calc_t_profile(vx_profile=v, ax_profile=ax, el_lengths=step)[-1]
    line['vx_mps'], line['ax_mps2'] = np.append(v, v[0]), np.append(ax, ax[0])

    name = args.name or f'{args.path}_b{args.brake:g}'
    print(f'\n{args.map}/{name}: {line["s_m"][-1]:.2f} m, {v.min():.2f} to {v.max():.2f} m/s, braking up to {-ax.min():.1f} m/s^2, '
          f'tightest radius {1 / np.abs(line["kappa_radpm"]).max():.2f} m, at least {min(line["d_left"].min(), line["d_right"].min()):.2f} m '
          f'to the walls, ideal lap {lap:.2f} s')
    if old is not None:
        print(f'before: {old.min():.2f} to {old.max():.2f} m/s, ideal lap {np.sum(step / (0.5 * (old[1:] + old[:-1]))):.2f} s')
    # the installed copy is what the launch files read, the one in src is what git and "lab deploy" see
    for folder in {os.path.realpath(f'{d}/plans') for d in (map_dir(args.map), f'{root}/src/core/maps/{args.map}')}:
        with open(f'{folder}/{name}.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(line)
            writer.writerows(zip(*line.values()))
        print(f'-> {folder}/{name}.csv')


if __name__ == '__main__':
    main()
