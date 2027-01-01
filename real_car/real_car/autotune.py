"""Autotuner, SIM ONLY: suggest parameters -> drive -> score -> suggest better ones.

It only knows a node name and a yaml with parameter ranges, so it tunes any controller the same way.
One trial:
  1. set the parameters of the tuned node (its set_parameters service)
  2. drive `runs` times `laps` timed laps with a flying start. With `world: worlds.yaml` every run has another
     car (delay, steering, braking) and another localization noise (`world_too:` = more ranges, of any node).
     All trials get the same worlds: a fair comparison.
     The first failed run ends the trial
  3. score J = mean lap time + lambda_spread * std + w_max_d * max |d| + w_steer * steering rate, mean over the runs;
     off track, stuck (wall), timeout or fallback = failed run = crash_time + crash_penalty * (1 - progress)
Trial 0 = the values the node has now, then the `start:` files, then the sampler suggests:
'tpe' = Bayesian optimisation (Optuna), 'random' = random search.
At the end the best trials drive again in NEW worlds, next to the values tuned by hand (`by_hand:`). If all of them
fail somewhere, the next best ones follow. That table decides.

    ros2 run real_car autotune                                  pure pursuit. It starts its own sims, without RViz
    ros2 run real_car autotune autotune_mpc.yaml                kinematic MPC  (autotune_ftg.yaml: follow the gap)
    ... autotune_mpc.yaml --map lab --raceline lab_b4           on another map and raceline (without the `boxes:` of the yaml)
    ... --resume ~/ws/data/autotune/mpc_X.db                    go on with a study that was stopped
    ... autotune_mpc.yaml --compare mpc_X_best.yaml --map avz2  no tuning: drive these files next to the node's values
    ... autotune.yaml --compare pp_hand.yaml pp_X_best.yaml --runs 30 --seed 9      the winner again, in 30 other worlds
"""
import argparse
import csv
import json
import math
import os
import queue
import re
import sys
import threading
import time
import warnings
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import optuna
import yaml

from real_car.scenario import draw_boxes, load_raceline
from real_car.sim import STOP, Sim, Stopped, draw_worlds, find, start_sims, stop_on_signals, stop_sims


# ---------------- driving ----------------
def run_laps(sim, cfg, n, give_up=math.inf):
    """Drive n timed laps. Returns laps, max_d, steer_rate, rtf, progress (0..1) and fail ('' = all fine)."""
    length = sim.wpnts[-1, 0]
    laps, max_d, fail, halfway = [], 0.0, '', False
    t_lap = None if cfg.get('run_up') else sim.t_reset      # without a run-up lap 1 includes the standing start
    sim.clear()
    t_old, s_old, _ = sim.frenet
    t_move, s_move = t_old, s_old                           # watchdog: last time the car moved 0.5 m
    while len(laps) < n and not fail and not (laps and laps[-1] > give_up):
        sim.spin()
        t, s, d = sim.frenet
        if t == t_old:
            if time.time() - t > 5.0:
                raise RuntimeError(f'No car state on ROS_DOMAIN_ID {sim.domain}, did the simulator stop?')
            continue
        if s_old - s > length / 2 and (t_lap is None or halfway):       # crossed the start line,
            t_line = t_old + (t - t_old) * (length - s_old) / max(length - s_old + s, 1e-6)  # between 2 samples
            if t_lap is None:                                           # end of the run-up: the clock starts
                sim.clear()
            else:
                laps.append(t_line - t_lap)
            t_lap, halfway = t_line, False
        if 0.5 < (s - s_move) % length < length / 2:        # < length / 2: noise backwards is no progress
            t_move, s_move = t, s
        i = min(int(np.searchsorted(sim.wpnts[:, 0], s)), len(sim.wpnts) - 1)
        if d > sim.wpnts[i, 3] or -d > sim.wpnts[i, 4]:
            fail = 'off track'
        elif t - t_move > cfg['stuck_time']:
            fail = 'stuck'
        elif t_lap and t - t_lap > cfg['lap_timeout']:
            fail = 'lap timeout'
        elif t_lap and sim.fallback:
            fail = f'fallback: {sim.fallback}'
        if t_lap:
            halfway |= 0.4 * length < s < 0.6 * length
            max_d = max(max_d, abs(d))
        t_old, s_old = t, s
    part = s_old / length if t_lap and (halfway or s_old < length / 2) else 0.0
    return {'laps': laps, 'max_d': max_d, 'steer_rate': sim.steer_rate(), 'rtf': sim.real_time_factor(),
            'progress': (len(laps) + part) / n if fail else 1.0, 'fail': fail}


class Track:
    """The simulators. drive() waits for a free one, so several threads can use it."""

    def __init__(self, cfg):
        self.cfg, self.free = cfg, queue.Queue()
        n = cfg.get('sims', 0)
        if n:
            self.sims = start_sims(n, cfg['launch'], cfg.get('first_domain', 43), cfg['node'])
        else:                               # the sim that is already running: it has no car_model
            self.sims = [Sim(int(os.environ.get('ROS_DOMAIN_ID', 0)))]
            cfg.pop('world', None)
        try:
            if not n:
                self.sims[0].wait_ready(cfg['node'])
            self.now = self.sims[0].get_params(cfg['node'], cfg['space'])      # the current values
            self.check_controller()
        except BaseException:
            self.stop()
            raise
        for sim in self.sims:
            self.free.put(sim)

    def check_controller(self):
        """The stack's node holds the parameters of all its controllers. Do we tune the one that drives?"""
        node, space = self.cfg['node'], self.cfg['space']
        try:
            name = self.sims[0].get_params(node, ['controller'])['controller']
        except RuntimeError:                # a node with only one controller
            return
        if not any(p.startswith(name + '.') for p in space):
            raise RuntimeError(f'{node} drives with {name}: {", ".join(space)} would change nothing. Set controller:=... in `launch:`')

    def drive(self, params, laps, worlds, give_up=math.inf):
        """One run per world, until one fails. Returns their results."""
        sim, runs = self.free.get(), []
        try:
            sim.set_params(self.cfg['node'], {**params, **self.cfg.get('only_here', {})})
            for world in worlds:
                for node, values in world.items():
                    sim.set_params(node, values)
                sim.reset(-self.cfg.get('run_up', 0.0))
                runs.append(run_laps(sim, self.cfg, laps, give_up))
                if runs[-1]['fail']:
                    break
            return runs
        finally:
            self.free.put(sim)

    def drive_all(self, sets, runs, laps, seed):
        """Every parameter set drives in the same worlds. One job per run, so the sims are always busy."""
        worlds = draw_worlds(self.cfg.get('world'), runs, seed)
        jobs = [(k, w) for w in worlds for k in range(len(sets))]
        with ThreadPoolExecutor(len(self.sims)) as pool:
            done = list(pool.map(lambda job: self.drive(sets[job[0]], laps, [job[1]])[0], jobs))
        return [[r for job, r in zip(jobs, done) if job[0] == k] for k in range(len(sets))]

    def stop(self):
        stop_sims(self.sims)


# ---------------- score ----------------
def score(cfg, runs):
    def one(r):
        if r['fail']:
            return cfg['crash_time'] + cfg['crash_penalty'] * (1 - r['progress'])
        return (np.mean(r['laps']) + cfg['lambda_spread'] * np.std(r['laps'])
                + cfg.get('w_max_d', 0.0) * r['max_d'] + cfg.get('w_steer', 0.0) * r['steer_rate'])
    return float(np.mean([one(r) for r in runs]))


def short(params):
    return ' '.join(f"{k.split('.')[-1]} {v:g}" for k, v in params.items())


def summary(cfg, runs):
    laps = [r['laps'] for r in runs if not r['fail']]
    return {'J': score(cfg, runs), 'lap': float(np.mean(sum(laps, []))) if laps else math.nan,
            'spread': float(np.sqrt(np.mean([np.var(x) for x in laps]))) if laps else math.nan,
            'max_d': max(r['max_d'] for r in runs), 'steer_rate': float(np.mean([r['steer_rate'] for r in runs])),
            'laps': sum(len(x) for x in laps), 'failed': sum(bool(r['fail']) for r in runs), 'n_runs': len(runs)}


def table(cfg, names, results):
    width = max(12, *(len(n) + 2 for n in names))
    print(f"\n{'':{width}s}{'J':>8s}{'lap [s]':>9s}{'spread':>8s}{'max|d|':>8s}{'steer rate':>12s}{'laps':>6s}   failed runs")
    for name, runs in zip(names, results):
        m = summary(cfg, runs)
        print(f"{name:{width}s}{m['J']:8.3f}{m['lap']:9.3f}{m['spread']:8.3f}{m['max_d']:8.3f}{m['steer_rate']:12.2f}"
              f"{m['laps']:6d}   {m['failed']} of {m['n_runs']}  {', '.join(sorted({r['fail'] for r in runs if r['fail']}))}")
    print(flush=True)


# ---------------- tuning ----------------
def suggest(trial, space, now):
    """[low, high] or [low, high, log] -> the sampler picks a value, a single value -> fixed."""
    params = {}
    for name, spec in space.items():
        if not isinstance(spec, list):
            params[name] = type(now[name])(spec)
        elif isinstance(now[name], int):
            params[name] = trial.suggest_int(name, spec[0], spec[1])
        else:
            params[name] = float(f"{trial.suggest_float(name, spec[0], spec[1], log='log' in spec):.3g}")
    return params


def tune(cfg, track, study):
    space, lock, seed = cfg['space'], threading.Lock(), cfg.get('seed', 1)
    worlds = draw_worlds(cfg.get('world'), cfg.get('runs', 1), seed)
    for k, world in enumerate(worlds):
        if world:
            print(f"world {k + 1}: " + ', '.join(f'{p} {v:.3f}' for values in world.values() for p, v in values.items()))

    def done():
        return [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]

    def objective(trial):
        params = suggest(trial, space, track.now)
        best = min((t.value for t in done()), default=math.inf)
        runs = track.drive(params, cfg['laps'], worlds, best * cfg.get('give_up', math.inf))
        J = score(cfg, runs)
        trial.set_user_attr('params', params)       # everything goes into the .db file
        trial.set_user_attr('runs', runs)
        fails = ', '.join(sorted({r['fail'] for r in runs if r['fail']}))
        with lock:
            print(f"trial {trial.number:3d}: J {J:7.3f}  laps {' '.join(f'{t:.2f}' for r in runs for t in r['laps']) or '-'}  "
                  f"max|d| {max(r['max_d'] for r in runs):.2f}  {short(params)}" + (f'  FAILED: {fails}' if fails else ''), flush=True)
            if min(r['rtf'] for r in runs) < 0.98:
                print(f"  WARNING: the simulator ran at {min(r['rtf'] for r in runs):.2f} x real time, "
                      'lap times are too long. Use fewer sims.', flush=True)
        return J

    todo = cfg['trials'] - len(done())

    def work(_):
        # Not study.optimize(n_jobs=...): with SQLite two of its threads sometimes got the same waiting trial
        nonlocal todo
        while True:
            with lock:
                if todo <= 0:
                    return
                todo -= 1
                trial = study.ask()
            try:
                study.tell(trial, objective(trial))
            except BaseException:
                todo = 0            # the other threads finish their trial and stop too
                study.tell(trial, state=optuna.trial.TrialState.FAIL)
                raise

    try:
        with ThreadPoolExecutor(len(track.sims)) as pool:
            list(pool.map(work, track.sims))
    except Stopped:
        print('\nStopped.')
    good = sorted((t for t in done() if not any(r['fail'] for r in t.user_attrs['runs'])), key=lambda t: t.value)
    if not good:
        return None
    best = good[0]
    # The best of many noisy trials is partly luck: the best ones drive again, in worlds they have not seen,
    # next to the references: the node's values and the start files
    names = ['node now', *cfg.get('start', [])]
    refs = {t.number: names[ref(t)] for t in done() if ref(t) < len(names)}
    n, tuned = cfg.get('check_best', 0), [t for t in good if t.number not in refs]
    check, results = [], []
    try:
        for k in range(3):              # the best n. All of them failed in some world? Then the next n
            new = [t for t in done() if t.number in refs and ref(t) >= cfg.get('by_hand', 0) and k == 0] + tuned[k * n:(k + 1) * n]
            if not new or STOP.is_set():
                break
            print(f"\nDriving {'the best' if k == 0 else 'the next best'} trials again, {cfg['check_runs']} x {cfg['check_laps']} laps "
                  f"each{' in new worlds' if cfg.get('world') else ''} ...", flush=True)
            results += track.drive_all([t.user_attrs['params'] for t in new], cfg['check_runs'], cfg['check_laps'], seed + 1)
            check += new
            rows = [refs.get(t.number, f'trial {t.number}') for t in check]
            table(cfg, rows, results)
            study.set_user_attr('check', [{'name': c, 'trial': t.number, 'drives': r, **summary(cfg, r)} for c, t, r in zip(rows, check, results)])
            best = check[int(np.argmin([score(cfg, r) for r in results]))]
            if any(t.number not in refs and not any(r['fail'] for r in runs) for t, runs in zip(check, results)):
                break
    except Stopped:
        print('Stopped. The best trials were not checked completely.')
    print(f'Best: trial {best.number}' + (' (the values the node had at the start)' if ref(best) == 0 else ''))
    return best.user_attrs['params']


# ---------------- files ----------------
def open_study(path, sampler='tpe'):
    samplers = {'tpe': optuna.samplers.TPESampler, 'random': optuna.samplers.RandomSampler}
    # a busy computer may need a while to write the file: wait 60 s instead of giving up after 5 s
    storage = optuna.storages.RDBStorage(f'sqlite:///{path}', engine_kwargs={'connect_args': {'timeout': 60}})
    return optuna.create_study(study_name='autotune', storage=storage, load_if_exists=True, sampler=samplers[sampler]())


def again(study):
    """After --resume: the trials that Ctrl+C interrupted drive first. Among them may be the values tuned by hand."""
    ended = (optuna.trial.TrialState.COMPLETE, optuna.trial.TrialState.WAITING)
    known = [t.params or t.system_attrs.get('fixed_params') for t in study.trials if t.state in ended]
    for t in study.trials:
        if t.state not in ended and t.params and t.params not in known:
            study.enqueue_trial(t.params, {'ref': ref(t)})
            known.append(t.params)


def ref(trial):
    """0 = the values the node had at the start, 1, 2, ... = the start files, more = found by the sampler."""
    return trial.user_attrs.get('ref', trial.number)


def load_params(path):
    """{'kinematic_mpc.w_d': 10.0, ...} from a ROS parameter file."""
    def flat(tree, prefix=''):
        for k, v in tree.items():
            if isinstance(v, dict):
                yield from flat(v, f'{prefix}{k}.')
            else:
                yield prefix + k, v
    with open(find(path)) as f:
        return dict(flat(next(iter(yaml.safe_load(f).values()))['ros__parameters']))


def save(cfg, params, path):
    """Write a ROS parameter file: ros2 param load <node> <file>"""
    tree = {}
    for name, value in params.items():
        *groups, key = name.split('.')
        branch = tree
        for group in groups:
            branch = branch.setdefault(group, {})
        branch[key] = value
    text = yaml.safe_dump({cfg['node']: {'ros__parameters': tree}}, sort_keys=False)
    with open(path, 'w') as f:
        f.write(text)
    print(text + f'\nSaved to {path}')


def export_csv(study, path):
    """The study as a table, one line per trial."""
    trials = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    if not trials:
        return
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        names = list(trials[0].user_attrs['params'])
        writer.writerow(['trial', *names, 'lap_times', 'max_d', 'steer_rate', 'rtf', 'fail', 'J'])
        for t in trials:
            runs = t.user_attrs['runs']
            writer.writerow([t.number, *t.user_attrs['params'].values(), ' | '.join(' '.join(f'{x:.3f}' for x in r['laps']) for r in runs),
                             f"{max(r['max_d'] for r in runs):.4f}", f"{np.mean([r['steer_rate'] for r in runs]):.4f}",
                             f"{min(r['rtf'] for r in runs):.4f}", ', '.join(r['fail'] for r in runs if r['fail']), f'{t.value:.4f}'])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('config', nargs='?', default='autotune.yaml')
    p.add_argument('--resume', metavar='DB', help='go on with this study, with its settings')
    p.add_argument('--compare', nargs='+', metavar='YAML', help='drive these parameter files, no tuning')
    p.add_argument('--map', help='another map than in the yaml')
    p.add_argument('--raceline', help='another raceline than min_curve')
    p.add_argument('--trials', type=int)
    p.add_argument('--sims', type=int)
    p.add_argument('--runs', type=int, metavar='N', help='of the final check and of --compare')
    p.add_argument('--seed', type=int, help='other worlds')
    args = p.parse_args()
    optuna.logging.set_verbosity(optuna.logging.ERROR)                  # no traceback after Ctrl+C
    if args.resume:
        if not os.path.exists(os.path.expanduser(args.resume)):
            sys.exit(f'No such study: {args.resume}')
        cfg = open_study(os.path.expanduser(args.resume)).user_attrs['config']
    else:
        with open(find(args.config)) as f:
            cfg = yaml.safe_load(f)
        if isinstance(cfg.get('world'), str):
            with open(find(cfg['world'])) as f:
                cfg['world'] = {**yaml.safe_load(f), **cfg.pop('world_too', {})}        # the study keeps the numbers
    cfg.update({k: v for k, v in (('trials', args.trials), ('sims', args.sims), ('check_runs', args.runs), ('seed', args.seed)) if v is not None})
    for arg, value in (('map_name', args.map), ('raceline', args.raceline)):
        if value:
            cfg['launch'] = re.sub(rf' {arg}:=\S+', '', cfg['launch']) + f' {arg}:={value}'
    boxes, name = cfg.pop('boxes', None), re.search(r'map_name:=(\S+)', cfg['launch'])
    if boxes and not args.map:              # [s, d] on the raceline. Only the simulator knows about them
        cfg['launch'] += ' sim_map:=' + draw_boxes(name[1], load_raceline(name[1])[1], [(s, d, 0.3) for s, d in boxes],
                                                   os.path.expanduser(f'~/ws/data/scenarios/{name[1]}_autotune'))
    out = os.path.expanduser(args.resume)[:-3] if args.resume else os.path.expanduser(cfg['results']) + time.strftime('_%Y%m%d_%H%M%S')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    stop_on_signals()

    track = None
    try:
        track = Track(cfg)
        if args.compare:
            fixed = {k: type(track.now[k])(v) for k, v in cfg['space'].items() if not isinstance(v, list)}
            sets = [track.now] + [{**track.now, **fixed, **{k: v for k, v in load_params(f).items() if k in cfg['space']}}
                                  for f in args.compare]
            names = ['node now'] + [os.path.basename(f) for f in args.compare]
            if cfg.get('by_hand', 0):           # the node's values are only a careful first setting (pure pursuit)
                sets, names = sets[1:], names[1:]
            results = track.drive_all(sets, cfg['check_runs'], cfg['check_laps'], cfg.get('seed', 1) + 1)
            table(cfg, names, results)
            with open(out + '_compare.json', 'w') as f:
                json.dump({'launch': cfg['launch'], 'sets': [
                    {'name': n, 'params': s, 'drives': r, **summary(cfg, r)} for n, s, r in zip(names, sets, results)]}, f, indent=1)
            print(f'Saved to {out}_compare.json')
            return
        warnings.filterwarnings('ignore', message='Fixed parameter')        # trial 0 may lie outside the ranges
        study = open_study(out + '.db', cfg.get('sampler', 'tpe'))
        if args.resume:
            again(study)
        else:
            study.set_user_attr('config', cfg)
            for k, values in enumerate([track.now] + [load_params(f) for f in cfg.get('start', [])]):
                study.enqueue_trial({n: values.get(n, track.now[n]) for n, v in cfg['space'].items() if isinstance(v, list)}, {'ref': k})
        best = tune(cfg, track, study)
        export_csv(study, out + '.csv')
        print(f'All trials: {out}.csv\nGo on later with: --resume {out}.db')
        if best is None:
            sys.exit('No trial finished without a failure.')
        save(cfg, best, out + '_best.yaml')
        if not cfg.get('sims', 0) and not STOP.is_set():
            track.sims[0].set_params(cfg['node'], best)
            print('The running sim now drives with these values.')
    except Stopped:
        print('Stopped.')
    finally:
        if track:
            track.stop()


if __name__ == '__main__':
    main()
