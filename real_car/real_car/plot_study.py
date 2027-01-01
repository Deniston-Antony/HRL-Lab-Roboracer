"""Figures of an autotuner study: convergence, importance and influence of the parameters, hand-tuned against autotuned.

    ros2 run real_car plot_study ~/ws/data/autotune/pp_<date>.db [other_map_compare.json ...]
    -> <study>_figures/convergence.png, importance.png, parameters.png, hand_vs_auto.png and study.pdf
hand_vs_auto shows the final check of the study. More maps:
    ros2 run real_car autotune --compare pp_hand.yaml <study>_best.yaml --map lab_ws26     -> ..._compare.json
"""
import json
import os
import re
import sys

import numpy as np
import optuna
from matplotlib.backends.backend_pdf import PdfPages

from real_car.plots import BAD, BLUE, GREY, INK, ORANGE, plt


def label(name):
    return name.split('.')[-1]


def map_of(launch):
    return re.search(r'map_name:=(\S+)', launch).group(1)


def failed(trial):
    return any(r['fail'] for r in trial.user_attrs['runs'])


def scores(trials):
    """J, which trials are ok, and the end of the J axis: a trial twice as slow as the best one must not squeeze the others."""
    J, ok = np.array([t.value for t in trials]), np.array([not failed(t) for t in trials])
    return J, ok, min(J[ok].max(), 1.6 * J[ok].min())


def dots(ax, x, J, ok, end):
    """The trials. Failed ones and those beyond the end of the axis are marks at the top edge."""
    step = 0.06 * (end - J[ok].min())
    shown, above = ok & (J <= end), ok & (J > end)
    ax.plot(x[shown], J[shown], 'o', color=BLUE, ms=6, alpha=0.55, mec='none', label='trial')
    if above.any():
        ax.plot(x[above], np.full(above.sum(), end + step), '^', color=BLUE, ms=6, alpha=0.55, mec='none', label=f'slower than {end:.0f} s')
    ax.plot(x[~ok], np.full((~ok).sum(), end + 2.2 * step), 'x', color=BAD, ms=6, mew=1.5, label='trial with a failed run')
    ax.set_ylim(J[ok].min() - 1.5 * step, end + 3.4 * step)
    ax.set_yticks([v for v in ax.get_yticks() if J[ok].min() - 1.5 * step <= v <= end])      # no numbers beside the marks at the top


def convergence(trials, by_hand):
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    J, ok, end = scores(trials)
    x = np.array([t.number for t in trials])
    dots(ax, x, J, ok, end)
    ax.step(x, np.minimum.accumulate(np.where(ok, J, np.inf)), where='post', color=INK, lw=2, label='best so far')
    hand = next((t for t in trials if t.user_attrs.get('ref', t.number) == by_hand and not failed(t)), None)
    if hand is not None:
        ax.axhline(hand.value, color=GREY, lw=1.2, ls=(0, (6, 4)))
        ax.text(1.01, hand.value, f'tuned\nby hand\n{hand.value:.2f}', transform=ax.get_yaxis_transform(), va='center', color=GREY, fontsize=9)
    ax.set_xlabel('trial')
    ax.set_ylabel('score J [s], lower is better')
    ax.set_title(f'{len(trials)} trials, {(~ok).sum()} of them with a failed run')
    fig.legend(loc='lower center', ncol=4, fontsize=9)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    return fig


def importance(trials):
    """fANOVA: which parameter decides the score of the trials that work, and which one whether a run fails?"""
    # the values at the start may lie outside of the ranges, fANOVA cannot use them
    trials = [t for t in trials if all(d.low <= t.params[n] <= d.high for n, d in t.distributions.items())]
    good = [t for t in trials if not failed(t)]
    questions = [('What decides the score J?', f'{len(good)} trials without a failed run', good, lambda t: t.value)]
    if 5 <= len(good) <= len(trials) - 5:
        questions.append(('What decides if a run fails?', f'all {len(trials)} trials', trials, lambda t: float(failed(t))))
    names = list(trials[0].distributions)
    fig, axes = plt.subplots(1, len(questions), figsize=(1.5 + 4.2 * len(questions), 0.5 * len(names) + 1.5), sharey=True, squeeze=False)
    order = None
    for ax, (title, which, some, target) in zip(axes.flat, questions):
        study = optuna.create_study()
        study.add_trials(some)
        share = optuna.importance.get_param_importances(study, evaluator=optuna.importance.FanovaImportanceEvaluator(seed=1), target=target)
        order = order or sorted(names, key=lambda n: share.get(n, 0.0))
        bars = [100 * share.get(n, 0.0) for n in order]
        ax.barh(range(len(order)), bars, height=0.55, color=BLUE)
        for k, value in enumerate(bars):
            ax.text(value, k, f' {value:.0f} %', va='center')
        ax.set_xlim(0, 115)
        ax.set_xticks(range(0, 101, 25))
        ax.grid(axis='y', visible=False)
        ax.set_title(title)
        ax.set_xlabel(f'share of the variance [%], {which}')
    axes[0, 0].set_yticks(range(len(order)), [label(n) for n in order])
    fig.tight_layout()
    return fig


def parameters(trials, best):
    """J over every parameter: where does it work, where does it fail?"""
    names = list(trials[0].distributions)
    cols = min(3, len(names))
    rows = -(-len(names) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(3.6 * cols, 3.0 * rows + 0.6), sharey=True, squeeze=False)
    J, ok, end = scores(trials)
    for ax, n in zip(axes.flat, names):
        dots(ax, np.array([t.params[n] for t in trials]), J, ok, end)
        ax.plot(best.params[n], best.value, 'o', ms=10, mfc='none', mec=INK, mew=2, label=f'chosen: trial {best.number}')
        if trials[0].distributions[n].log if hasattr(trials[0].distributions[n], 'log') else False:
            ax.set_xscale('log')
        ax.set_title(label(n))
    for ax in axes.flat[len(names):]:
        ax.axis('off')
    for ax in axes[:, 0]:
        ax.set_ylabel('J [s]')
    fig.legend(*axes.flat[0].get_legend_handles_labels(), loc='lower center', ncol=4, fontsize=9)
    fig.tight_layout(rect=(0, 0.17 / rows, 1, 1))
    return fig


def hand_vs_auto(panels):
    """Lap time and failed runs of the compared parameter sets. One panel per map, one dot per run (= one world)."""
    width = [len(sets) + 0.6 for _, sets in panels]
    fig, axes = plt.subplots(1, len(panels), figsize=(1.15 * sum(width) + 1.5, 4.6), squeeze=False, gridspec_kw={'width_ratios': width})
    slowest = {}        # per map, so that its panels have the same axis
    for title, sets in panels:
        slowest.setdefault(title.split()[0].strip(','), []).extend(np.mean(r['laps']) for s in sets for r in s['drives'] if not r['fail'])
    for ax, (title, sets) in zip(axes.flat, panels):
        top = max(slowest[title.split()[0].strip(',')])
        for k, s in enumerate(sets):
            auto = any(word in s['name'] for word in ('trial', 'best', 'tuned'))
            laps = [np.mean(r['laps']) for r in s['drives'] if not r['fail']]
            color = BLUE if auto else ORANGE
            ax.bar(k, s['lap'], 0.55, color=color, alpha=0.25 if s['failed'] else 0.55)
            ax.plot(np.linspace(-0.15, 0.15, len(laps)) + k, laps, 'o', color=color, ms=5, mec='white', mew=0.8)
            fails = f"{s['failed']} of {s['n_runs']}\nfailed"
            ax.annotate(f"{s['lap']:.2f} s\n", (k, max(laps)), xytext=(0, 3), textcoords='offset points', ha='center', fontweight='bold', fontsize=9)
            ax.annotate(fails, (k, 0), xytext=(0, 6), textcoords='offset points', ha='center', fontsize=8, color=BAD if s['failed'] else INK)
        ax.set_xticks(range(len(sets)), [re.sub(r'\.yaml$', '', s['name']).replace('_', ' ').replace(' ', '\n') for s in sets], fontsize=9)
        ax.set_ylim(0, 1.2 * top)
        ax.grid(axis='x', visible=False)
        ax.set_title(title)
    axes[0, 0].set_ylabel('mean lap time [s]')
    handles = [plt.Rectangle((0, 0), 1, 1, color=c, alpha=0.55) for c in (ORANGE, BLUE)]
    fig.legend(handles, ['set by hand', 'found by the autotuner'], loc='lower right', ncol=2, fontsize=9)
    light = ' Light bar: some of them failed.' if any(s['failed'] for _, sets in panels for s in sets) else ''
    fig.text(0.01, 0.02, f'One dot = one run with another simulated car (delay, steering, noise),\nthe same cars for all.{light}', color=GREY, fontsize=8)
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    return fig


def compared_sets(sets, by_hand):
    """The values the node had at the start only count if they were tuned (for pure pursuit they are a careful first setting)."""
    return [dict(s, name='by hand') if s['name'] == 'node now' else s for s in sets if by_hand == 0 or s['name'] != 'node now']


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = os.path.abspath(os.path.expanduser(sys.argv[1]))
    optuna.logging.set_verbosity(optuna.logging.ERROR)
    study = optuna.load_study(study_name='autotune', storage=f'sqlite:///{path}')
    trials = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    good = [t for t in trials if not failed(t)]
    config, check = study.user_attrs['config'], study.user_attrs.get('check')
    number = min(check, key=lambda c: c['J'])['trial'] if check else min(good, key=lambda t: t.value).number
    best = next(t for t in trials if t.number == number)
    for c in check or []:
        if c['trial'] == number:
            c['name'] += ' (chosen)'
    by_hand = config.get('by_hand', 0)
    figs = {'convergence': convergence(trials, by_hand), 'importance': importance(trials),
            'parameters': parameters(trials, best)}
    here = map_of(config['launch'])
    panels = [(f'{here}, final check of the study', compared_sets(check, by_hand))] if check else []
    for name in sys.argv[2:]:
        with open(os.path.expanduser(name)) as f:
            data = json.load(f)
        for s in data['sets']:
            if s['name'] == os.path.basename(path)[:-3] + '_best.yaml':
                s['name'] = f'trial {number}'
        where = map_of(data['launch'])
        panels.append((f"{where}, {data['sets'][0]['n_runs']} new cars" if where == here else f'{where}, not tuned here', compared_sets(data['sets'], by_hand)))
    if panels:
        figs['hand_vs_auto'] = hand_vs_auto(panels)
    out = path[:-3] + '_figures'
    os.makedirs(out, exist_ok=True)
    with PdfPages(f'{out}/study.pdf') as pdf:
        for name, fig in figs.items():
            fig.savefig(f'{out}/{name}.png')
            pdf.savefig(fig)
    print(f'-> {out}/study.pdf')


if __name__ == '__main__':
    main()
