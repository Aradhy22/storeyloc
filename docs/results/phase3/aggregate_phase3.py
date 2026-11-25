#!/usr/bin/env python3
"""Aggregate the Phase 3 runs into docs/results/phase3/aggregate.md + plots.

Sources (all under data/results/phase3/, one results.json per run):
  final        round 1: code at the end of the first development pass (s07 / s07_drift were held-out and failed)
  fix          fix round 1 (s07 / s07_drift pass)
  heldout_s08  frozen code, held-out s08 (partly failed)
  fix2b        fix round 2 + ambiguity guard: all 8 dev runs
  heldout_s09  frozen code, final held-out s09 (single attempt)
Per-run results.json files are copied to docs/results/phase3/runs/<round>/<run>/results.json.

usage: aggregate_phase3.py   (run with <workspace>/.venv-eval/bin/python, from anywhere)
"""
import csv, json, os, shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

WS = str(__import__('pathlib').Path(__file__).resolve().parents[3])
RES = f'{WS}/data/results/phase3'
REC = f'{WS}/data/sim/three_floor_identical'
DOC = f'{WS}/docs/results/phase3'

DEV = ['s01', 's02', 's03', 's04', 's07', 's07_drift', 's08', 's08_drift']
ROUND_RUNS = {
    'final': ['s01', 's02', 's03', 's04', 's07', 's07_drift',
              's04_ungated', 's07_ungated', 's07_drift_ungated', 's04_threshold', 's07_threshold', 's07_drift_threshold'],
    'fix': ['s01', 's02', 's03', 's04', 's07', 's07_drift', 's07_drift_ungated', 's07_drift_threshold'],
    'heldout_s08': ['s08', 's08_drift', 's08_ungated', 's08_threshold', 's08_drift_ungated', 's08_drift_threshold'],
    'fix2b': DEV + ['s08_drift_ungated', 's08_drift_threshold'],
    'heldout_s09': ['s09', 's09_drift', 's09_ungated', 's09_threshold', 's09_drift_ungated', 's09_drift_threshold'],
}
HIST_ROUNDS = [('final', 'round 1 (final)'), ('fix', 'fix 1'), ('heldout_s08', 'held-out s08 (frozen)'), ('fix2b', 'fix 2b')]
HELD = {'final': {'s07', 's07_drift'}, 'heldout_s08': {'s08', 's08_drift'}, 'heldout_s09': {'s09', 's09_drift'}}


def rpath(rnd, run, name='results.json'):
    return f'{RES}/{rnd}/{run}/{name}'


def load(rnd, run):
    p = rpath(rnd, run)
    return json.load(open(p)) if os.path.exists(p) else None


def pc(v):
    return 'n/a' if v is None else f'{100 * v:.2f}'


def cm(s):
    return 'n/a' if not s else f"{100 * s['rmse']:.1f}/{100 * s['max']:.1f}"


def rides_txt(r, key, fmt):
    out = []
    for x in r['rides']:
        v = x.get(key)
        out.append(f"{x['kind'][0]}{x['floor_from']}>{x['floor_to']}:" + ('never' if v is None else fmt % v))
    return ' '.join(out) if out else '-'


def lat_txt(r):
    ft = r.get('floor_time')
    if not ft:
        return '-'
    return ' '.join(f"{l['kind'][0]}{l['floor_from']}>{l['floor_to']}:" + ('none' if l['latency_s'] is None else '%+.1f' % l['latency_s'])
                    for l in ft['switch_latency']) or '-'


def row(rnd, run, label=None, cols='full'):
    """cols: 'full' (all columns) | 'compact' (no no-pose / latency columns)"""
    r = load(rnd, run)
    name = label or run
    if run in HELD.get(rnd, ()):
        name += ' (held-out)'
    n = 10 if cols == 'full' else 8
    if r is None:
        return f'| {name} | (no results.json) |' + ' |' * (n - 1)
    ft = r.get('floor_time') or {}
    pf = ' '.join(f"f{k}: {cm(v)}" for k, v in r['per_true_floor'].items())
    g = cm(r['global_frame']['overall']) if 'global_frame' in r else 'n/a'
    s = (f"| {name} | {pf} | {cm(r['overall'])} | {g} | {100 * r['pose_time_fraction']:.1f} | "
         f"{pc(ft.get('strict'))} / {pc(ft.get('tolerant'))} / {pc(ft.get('outside_transitions'))} | "
         f"{ft.get('n_spurious_switches', 'n/a')} | {rides_txt(r, 'recovery_s', '%.2f')} | ")
    if cols == 'full':
        s += f"{rides_txt(r, 'no_pose_s', '%.1f')} | {lat_txt(r)} | "
    return s + f"{r['n_lost_episodes']} |"


def head(cols='full'):
    h = ('| run | ATE rmse/max [cm] per true floor | overall rmse/max [cm] | global-frame rmse/max [cm] | % time with pose | '
         'floor correct % strict / tolerant / outside | spurious switches | recovery after ride end [s] (e=elevator, s=stairs) | ')
    n = 8
    if cols == 'full':
        h += 'no-pose time per ride [s] | switch latency vs labelled end [s] | '
        n = 10
    return h + 'lost episodes |\n|' + '---|' * (n + 1)


def table(rows, cols='full'):
    return head(cols) + '\n' + '\n'.join(row(*x, cols=cols) if len(x) == 2 else row(x[0], x[1], x[2], cols=cols) for x in rows)


def targets(rnd, run):
    r = load(rnd, run)
    if r is None:
        return f'- {run}: no result'
    ft = r.get('floor_time') or {}
    rec_all_ok = all(x['recovery_s'] is not None and x['recovery_s'] < 2.0 for x in r['rides'])
    ate_r = all(v and v['rmse'] < 0.10 for v in r['per_true_floor'].values())
    mx = max(v['max'] for v in r['per_true_floor'].values())
    mk = lambda b: 'MET' if b else 'NOT MET'
    fs, fto, fo = ft.get('strict'), ft.get('tolerant'), ft.get('outside_transitions')
    rmax = max([x['recovery_s'] for x in r['rides'] if x['recovery_s'] is not None] or [float('nan')])
    return (f"- {run}: floor >99% of time: strict {mk(fs is not None and fs > .99)} ({pc(fs)}), tolerant {mk(fto is not None and fto > .99)} ({pc(fto)}), "
            f"outside rides {mk(fo is not None and fo > .99)} ({pc(fo)}); recovery <2 s after every ride: {mk(rec_all_ok)} (worst {rmax:.2f} s); "
            f"ATE rmse <10 cm on every floor: {mk(ate_r)} (max error {100 * mx:.1f} cm); lost 0: {mk(r['n_lost_episodes'] == 0)} ({r['n_lost_episodes']})")


def hist_cell(run, rnd):
    r = load(rnd, run)
    if r is None:
        return '-'
    ft = r.get('floor_time') or {}
    return f"{cm(r['overall'])}; lost {r['n_lost_episodes']}; strict {pc(ft.get('strict'))}%"


def history_table(runs):
    h = '| run | ' + ' | '.join(n for _, n in HIST_ROUNDS) + ' |\n|' + '---|' * (len(HIST_ROUNDS) + 1)
    return h + '\n' + '\n'.join(f'| {run} | ' + ' | '.join(hist_cell(run, rnd) for rnd, _ in HIST_ROUNDS) + ' |' for run in runs)


def baseline_detail(rnd, bases):
    L = []
    for b in bases:
        for s in ('', '_ungated', '_threshold'):
            r = load(rnd, f'{b}{s}')
            if r and r.get('floor_time'):
                ft = r['floor_time']
                L.append(f"- {b}{s}: switches {ft['n_switches']}, spurious {ft['n_spurious_switches']} "
                         f"{[(round(x['t'], 1), x['f_from'], x['f_to']) for x in ft['spurious_switches']]}; "
                         f"number of spurious estimator 'transitioning' episodes {len(ft['spurious_transitioning_episodes'])}; "
                         f"wrong-floor time (strict) {ft['wrong_time_strict_s']:.1f} s, outside rides {ft['wrong_time_outside_s']:.1f} s")
    return '\n'.join(L)


# ------------------------------------------------------------------ plots
def ride_shading(ax, r):
    for x in r['rides']:
        ax.axvspan(x['start'], x['end'], color='orange', alpha=.2)
    for a_, b_ in r['no_pose_gaps']:
        ax.axvspan(a_, b_, color='gray', alpha=.15)


def plot_error(rnd, run, fname=None):
    p = rpath(rnd, run, 'errors.csv')
    if not os.path.exists(p):
        return None
    e = np.loadtxt(p, delimiter=',', skiprows=1)
    base = run.split('_ungated')[0].split('_threshold')[0]
    fc = np.genfromtxt(f'{REC}/{base}/floors.csv', delimiter=',', names=True, dtype=None, encoding=None)
    r = load(rnd, run)
    fig, ax = plt.subplots(figsize=(13, 5))
    ax.semilogy(e[:, 0], np.maximum(e[:, 1], 1e-4), '.', ms=2, color='C0', label='position error vs ground truth (per-floor frame)')
    ax.axhline(0.10, color='g', ls=':', label='10 cm'); ax.axhline(0.5, color='r', ls=':', label='lost (0.5 m)')
    ride_shading(ax, r)
    ax.set_ylim(3e-3, 5); ax.set_ylabel('error [m] (log)'); ax.set_xlabel('sim time [s]'); ax.grid(True, alpha=.3)
    ax2 = ax.twinx()
    ax2.plot(fc['t'], fc['true_floor'], '-', color='k', lw=2, alpha=.4, label='true floor (origin floor during a ride)')
    ax2.plot(e[:, 0], e[:, 2], '.', ms=3, color='C3', label='floor of published pose')
    ax2.set_yticks([0, 1, 2]); ax2.set_ylim(-0.3, 4.5); ax2.set_ylabel('floor id')
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc='upper left', fontsize=8, ncol=2)
    ax.set_title(f'{run} [{rnd}]: error vs time (orange = labelled rides, gray = no pose published)')
    fig.tight_layout()
    fname = fname or f'error_vs_time_{run}.png'
    fig.savefig(f'{DOC}/{fname}', dpi=110); plt.close(fig)
    return fname


def plot_floor_modes(rnd, run, fname):
    fc = np.genfromtxt(f'{REC}/{run}/floors.csv', delimiter=',', names=True, dtype=None, encoding=None)
    bias = np.loadtxt(f'{REC}/{run}/baro_bias_injected.csv', delimiter=',', skiprows=1)
    modes = [('', 'zones-gated (default)'), ('_ungated', 'B1 ungated Bayes'), ('_threshold', 'B0 threshold')]
    fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    for i, (suf, name) in enumerate(modes):
        p = rpath(rnd, f'{run}{suf}', 'belief.csv')
        a = ax[i]
        a.plot(fc['t'], fc['true_floor'], 'k-', lw=3, alpha=.35, label='true floor (origin during ride)')
        if os.path.exists(p):
            rows = list(csv.DictReader(open(p)))
            a.plot([float(x['stamp']) for x in rows], [int(x['floor']) for x in rows], 'r-', lw=1.2, label=f'estimate: {name}')
            ts = np.array([float(x['stamp']) for x in rows]); m = np.array([x['state'] != 'on_floor' for x in rows])
            a.fill_between(ts, -0.2, 2.2, where=m, color='orange', alpha=.2, step='post', label='estimator in "transitioning"')
        a.set_yticks([0, 1, 2]); a.set_ylabel('floor'); a.legend(loc='upper left', fontsize=8); a.grid(True, alpha=.3)
    ax[3].plot(bias[:, 0], bias[:, 3], 'b-', lw=1, label='injected baro bias total [Pa] (OU + step)')
    ax[3].plot(bias[:, 0], bias[:, 1], 'c-', lw=.7, alpha=.6, label='OU part'); ax[3].axhline(0, color='k', lw=.5)
    ax[3].axhline(12 * 0.5, color='gray', ls=':'); ax[3].axhline(-12 * 0.5, color='gray', ls=':', label='+-0.5 m of height (12 Pa/m)')
    ax[3].set_ylabel('bias [Pa]'); ax[3].set_xlabel('sim time [s]'); ax[3].legend(loc='upper left', fontsize=8)
    ax[0].set_title(f'{run} [{rnd}]: floor estimate vs truth, three estimator modes, with injected barometer bias')
    fig.tight_layout(); fig.savefig(f'{DOC}/{fname}', dpi=110); plt.close(fig)
    return fname


def plot_bias_belief(rnd, run, fname):
    """Injected barometer bias (as equivalent height) on top, belief floor vs true floor below."""
    fc = np.genfromtxt(f'{REC}/{run}/floors.csv', delimiter=',', names=True, dtype=None, encoding=None)
    bias = np.loadtxt(f'{REC}/{run}/baro_bias_injected.csv', delimiter=',', skiprows=1)
    rows = list(csv.DictReader(open(rpath(rnd, run, 'belief.csv'))))
    r = load(rnd, run)
    bt = np.array([float(x['stamp']) for x in rows]); bf = np.array([int(x['floor']) for x in rows])
    st = np.array([x['state'] != 'on_floor' for x in rows])
    fig, ax = plt.subplots(2, 1, figsize=(13, 7), sharex=True, gridspec_kw={'height_ratios': [1, 1]})
    ax[0].plot(bias[:, 0], bias[:, 3], 'b-', lw=1.2, label='injected bias total (OU + step) [Pa]')
    ax[0].plot(bias[:, 0], bias[:, 1], 'c-', lw=.8, alpha=.7, label='OU part [Pa]')
    ax[0].axhline(0, color='k', lw=.5)
    ax[0].set_ylabel('barometer bias [Pa]'); ax[0].grid(True, alpha=.3)
    ax2 = ax[0].twinx(); ax2.set_ylim(np.array(ax[0].get_ylim()) / 12.0); ax2.set_ylabel('equivalent height [m] (12 Pa/m)')
    ax[0].legend(loc='upper left', fontsize=8)
    for a in ax:
        for x in r['rides']:
            a.axvspan(x['start'], x['end'], color='orange', alpha=.15)
    ax[1].plot(fc['t'], fc['true_floor'], 'k-', lw=4, alpha=.3, label='true floor (origin during a ride)')
    ax[1].plot(bt, bf, 'r-', lw=1.3, label='belief floor (committed)')
    ax[1].fill_between(bt, -0.2, 2.2, where=st, color='orange', alpha=.2, step='post', label='estimator "transitioning"')
    ax[1].set_yticks([0, 1, 2]); ax[1].set_ylabel('floor'); ax[1].set_xlabel('sim time [s]'); ax[1].legend(loc='upper left', fontsize=8)
    ax[1].grid(True, alpha=.3)
    ax[0].set_title(f'{run} [{rnd}]: injected barometer drift and the floor belief (orange bands in the top panel = labelled rides)')
    fig.tight_layout(); fig.savefig(f'{DOC}/{fname}', dpi=110); plt.close(fig)
    return fname


def plot_baselines(rnd, fname):
    runs = [('s09', 's09'), ('s09_drift', 's09_drift')]
    modes = [('', 'default (zones-gated)', 'C2'), ('_ungated', 'B1 ungated (use_zones:=false)', 'C1'), ('_threshold', 'B0 threshold', 'C3')]
    fig, ax = plt.subplots(figsize=(9, 5.5))
    w = 0.26
    for i, (suf, name, col) in enumerate(modes):
        vals = [100 * load(rnd, f'{r}{suf}')['overall']['rmse'] for r, _ in runs]
        b = ax.bar(np.arange(len(runs)) + (i - 1) * w, vals, w, label=name, color=col)
        for rect, v in zip(b, vals):
            ax.text(rect.get_x() + rect.get_width() / 2, v * 1.08, f'{v:.1f}', ha='center', fontsize=9)
    ax.axhline(10, color='k', ls=':', label='10 cm target')
    ax.set_yscale('log'); ax.set_xticks(np.arange(len(runs))); ax.set_xticklabels([r for r, _ in runs])
    ax.set_ylabel('ATE rmse, all floors [cm] (log)'); ax.legend(fontsize=8, loc='upper left'); ax.grid(True, alpha=.3, axis='y')
    ax.set_title('Held-out s09: ATE rmse by floor-estimation mode (per-floor frames)')
    ax.set_ylim(1, 400)
    fig.tight_layout(); fig.savefig(f'{DOC}/{fname}', dpi=110); plt.close(fig)
    return fname


def plot_history(fname):
    runs = ['s07', 's07_drift', 's08', 's08_drift']
    fig, ax = plt.subplots(figsize=(11, 5.5))
    n = len(HIST_ROUNDS); w = 0.8 / n
    for i, (rnd, name) in enumerate(HIST_ROUNDS):
        xs, vals, lost = [], [], []
        for j, run in enumerate(runs):
            r = load(rnd, run)
            if r is not None:
                xs.append(j + (i - (n - 1) / 2) * w); vals.append(100 * r['overall']['rmse']); lost.append(r['n_lost_episodes'])
        b = ax.bar(xs, vals, w, label=name)
        for x, v, l in zip(xs, vals, lost):
            ax.text(x, v * 1.08, f'{v:.1f}' + (f'\n{l} lost' if l else ''), ha='center', fontsize=8)
    ax.axhline(10, color='k', ls=':', label='10 cm target')
    ax.set_yscale('log'); ax.set_xticks(range(len(runs))); ax.set_xticklabels(runs)
    ax.set_ylabel('ATE rmse, all floors [cm] (log)'); ax.set_ylim(1, 5000); ax.grid(True, alpha=.3, axis='y')
    ax.legend(fontsize=8, loc='upper right')
    ax.set_title('Development history: ATE rmse per round (a missing bar = the run did not exist yet in that round)')
    fig.tight_layout(); fig.savefig(f'{DOC}/{fname}', dpi=110); plt.close(fig)
    return fname


# ------------------------------------------------------------------ main
def copy_runs():
    n = 0
    for rnd, runs in ROUND_RUNS.items():
        for run in runs:
            if os.path.exists(rpath(rnd, run)):
                d = f'{DOC}/runs/{rnd}/{run}'
                os.makedirs(d, exist_ok=True)
                shutil.copy(rpath(rnd, run), f'{d}/results.json')
                n += 1
    # the FREEZE manifests and times of the two held-out rounds
    os.makedirs(f'{DOC}/freeze', exist_ok=True)
    for rnd in ('heldout_s08', 'heldout_s09'):
        for f in ('FREEZE_src.sha256', 'FREEZE_time.txt'):
            if os.path.exists(f'{RES}/{rnd}/{f}'):
                shutil.copy(f'{RES}/{rnd}/{f}', f'{DOC}/freeze/{rnd}_{f}')
    return n


def sections():
    S = {}
    S['s09'] = table([('heldout_s09', 's09', 's09 [default]'), ('heldout_s09', 's09_ungated', 's09 [B1 ungated]'),
                      ('heldout_s09', 's09_threshold', 's09 [B0 threshold]'),
                      ('heldout_s09', 's09_drift', 's09_drift [default]'), ('heldout_s09', 's09_drift_ungated', 's09_drift [B1 ungated]'),
                      ('heldout_s09', 's09_drift_threshold', 's09_drift [B0 threshold]')], 'compact')
    S['s09_full'] = table([('heldout_s09', 's09', 's09 [default]'), ('heldout_s09', 's09_ungated', 's09 [B1 ungated]'),
                           ('heldout_s09', 's09_threshold', 's09 [B0 threshold]'),
                           ('heldout_s09', 's09_drift', 's09_drift [default]'), ('heldout_s09', 's09_drift_ungated', 's09_drift [B1 ungated]'),
                           ('heldout_s09', 's09_drift_threshold', 's09_drift [B0 threshold]')], 'full')
    S['s09_targets'] = '\n'.join(targets('heldout_s09', r) for r in ('s09', 's09_drift'))
    S['s09_baseline_detail'] = baseline_detail('heldout_s09', ['s09', 's09_drift'])
    S['dev'] = table([('fix2b', r) for r in DEV] + [('fix2b', 's08_drift_ungated', 's08_drift [B1 ungated]'),
                                                    ('fix2b', 's08_drift_threshold', 's08_drift [B0 threshold]')], 'compact')
    S['dev_targets'] = '\n'.join(targets('fix2b', r) for r in DEV)
    S['hist'] = history_table(DEV)
    S['s08'] = table([('heldout_s08', 's08', 's08 [default]'), ('heldout_s08', 's08_ungated', 's08 [B1 ungated]'),
                      ('heldout_s08', 's08_threshold', 's08 [B0 threshold]'),
                      ('heldout_s08', 's08_drift', 's08_drift [default]'), ('heldout_s08', 's08_drift_ungated', 's08_drift [B1 ungated]'),
                      ('heldout_s08', 's08_drift_threshold', 's08_drift [B0 threshold]')], 'full')
    S['final'] = table([('final', r) for r in ROUND_RUNS['final'][:6]] +
                       [('final', f'{b}{s}', f'{b} [{nm}]') for b in ('s04', 's07', 's07_drift')
                        for s, nm in (('_ungated', 'B1 ungated'), ('_threshold', 'B0 threshold'))], 'full')
    S['fix'] = table([('fix', r) for r in ROUND_RUNS['fix']], 'full')
    return S


def main():
    n = copy_runs()
    S = sections()
    plots = {
        'a': plot_error('heldout_s09', 's09', 'error_vs_time_s09.png'),
        'a2': plot_error('heldout_s09', 's09_drift', 'error_vs_time_s09_drift.png'),
        'b': plot_bias_belief('heldout_s09', 's09_drift', 'baro_bias_belief_s09_drift.png'),
        'b2': plot_floor_modes('heldout_s09', 's09_drift', 'floor_modes_s09_drift.png'),
        'c': plot_baselines('heldout_s09', 'ate_baselines_s09.png'),
        'd': plot_history('dev_history_ate.png'),
        # kept from the first pass (round 1 = final): still valid as history
        'r1a': plot_error('final', 's04', 'error_vs_time_s04.png'),
        'r1b': plot_error('final', 's07', 'error_vs_time_s07.png'),
        'r1c': plot_error('final', 's07_drift', 'error_vs_time_s07_drift.png'),
        'r1d': plot_floor_modes('final', 's07_drift', 'floor_modes_s07_drift.png'),
    }
    L = ['# Phase 3 evaluation: all rounds', '',
         'Generated by `docs/results/phase3/aggregate_phase3.py` from `data/results/phase3/<round>/<run>/results.json` '
         f'({n} run files; copies in `runs/<round>/<run>/results.json`; FREEZE manifests in `freeze/`). '
         'All numbers are from real runs of the full pipeline. Rounds: `final` = round 1, `fix` = fix round 1, '
         '`heldout_s08` = frozen code on s08, `fix2b` = fix round 2 with the ambiguity guard, `heldout_s09` = frozen code on s09.', '',
         'Floor metrics are TIME-BASED on the floor estimator\'s own output (`belief.csv`, committed floor id), weighted by time. '
         'Truth is `floors.csv` `true_floor` (origin floor during a ride, destination from the labelled end). strict = must equal that; '
         'tolerant = during a ride origin or destination is accepted; outside = only samples outside rides. '
         'A switch is "spurious" if it is not the commit to a labelled ride\'s destination within [ride start, ride end + 30 s]. '
         'Switch latency = commit time minus labelled ride end (negative = committed before the labelled end). '
         'Recovery = first time after the labelled ride end where the pose error stays < 10 cm for 1 s (so it includes the '
         'position error settling, not only the first pose). '
         'No-pose time = gaps > 0.5 s without a published pose in [ride start, end + 30 s] (scans are deliberately gated during rides). '
         'ATE columns are in the per-floor frames (per-floor survey registrations, evaluation only); "global-frame" places the poses with '
         'the map\'s fused floor transforms and one fitted T_world_map.', '']

    def sec(title, src, body):
        L.extend([f'## {title}', '', f'Source: {src}', '', body, ''])

    sec('Held-out s09 (final test, single attempt) with baselines', '`data/results/phase3/heldout_s09/{s09,s09_drift,...}/results.json`', S['s09_full'])
    sec('Targets on s09', '`heldout_s09`', S['s09_targets'])
    sec('s09 baseline detail', '`heldout_s09`', S['s09_baseline_detail'])
    L += [f'![s09 error]({plots["a"]})', f'![s09_drift error]({plots["a2"]})', f'![bias and belief]({plots["b"]})',
          f'![floor modes s09_drift]({plots["b2"]})', f'![baselines]({plots["c"]})', '']
    sec('Dev runs with the final code (fix round 2b)', '`data/results/phase3/fix2b/<run>/results.json`', table([('fix2b', r) for r in DEV] + [
        ('fix2b', 's08_drift_ungated', 's08_drift [B1 ungated]'), ('fix2b', 's08_drift_threshold', 's08_drift [B0 threshold]')], 'full'))
    sec('Targets on the dev runs (fix2b)', '`fix2b`', S['dev_targets'])
    sec('History: overall ATE rmse/max [cm]; lost episodes; strict floor accuracy', '`final`, `fix`, `heldout_s08`, `fix2b` results.json', S['hist'])
    L += [f'![history]({plots["d"]})', '']
    sec('Held-out s08 (frozen code, partly failed)', '`data/results/phase3/heldout_s08/<run>/results.json`', S['s08'])
    sec('Round 1 (`final`): dev runs and held-out s07 / s07_drift (failed), with baselines', '`data/results/phase3/final/<run>/results.json`', S['final'])
    sec('Fix round 1 (`fix`)', '`data/results/phase3/fix/<run>/results.json`', S['fix'])
    sec('Baseline detail, round 1', '`final`', baseline_detail('final', ['s04', 's07', 's07_drift']))
    L += ['## Round 1 plots (kept for the history)', '', f'![s04]({plots["r1a"]})', f'![s07]({plots["r1b"]})',
          f'![s07_drift]({plots["r1c"]})', f'![floor modes]({plots["r1d"]})', '']
    open(f'{DOC}/aggregate.md', 'w').write('\n'.join(L))
    print(f'wrote {DOC}/aggregate.md ({len(L)} lines), {n} run files copied, plots: ' + ', '.join(v for v in plots.values() if v))


if __name__ == '__main__':
    main()
