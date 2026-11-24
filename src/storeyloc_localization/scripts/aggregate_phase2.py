#!/usr/bin/env python3
"""Aggregate Phase-2 localization runs into markdown tables and plots.

usage: aggregate_phase2.py <results_root> [--plots_dir DIR] [--copy_runs DIR] [--gt groundtruth.tum] [--best_a RUN --best_b RUN]
Reads <results_root>/*/results.json. Runs named <map>_<reg>_<imu> (map A|B, e.g. A_NDT_OMP_false)
form the main matrix; any other run directory is listed in a second table by name.
Prints:
  1. main table: ATE abs RMSE / max, SE3-aligned RMSE, featureless / rest RMSE, RPE@1m, yaw RMSE,
     rejection %, lost episodes, alignment time median / p95, CPU (mean % of one core)
  2. fitness_score distribution (p50/p90/p99/max, from alignment.csv) for every run
Optional: --plots_dir writes ate_by_zone.png (8 matrix runs) and error_vs_time_best.png
(best Map A and best Map B run); --copy_runs copies results.json/trajectory.png/error_vs_time.png.
Run with the eval venv (needs numpy, matplotlib).
"""
import argparse, csv, glob, json, os, shutil
import numpy as np


def load(root):
    runs = {}
    for p in sorted(glob.glob(os.path.join(root, '*', 'results.json'))):
        runs[os.path.basename(os.path.dirname(p))] = json.load(open(p))
    return runs


def g(d, *ks):
    for k in ks:
        if d is None or k not in d:
            return float('nan')
        d = d[k]
    return d if d is not None else float('nan')


def fit_dist(path):
    try:
        v = np.array([float(r['fitness_score']) for r in csv.DictReader(open(path))])
    except OSError:
        return None
    v = v[np.isfinite(v)]
    return None if len(v) == 0 else [float(np.percentile(v, q)) for q in (50, 90, 99)] + [float(v.max())]


def parse(name):
    p = name.split('_')
    if len(p) >= 4 and p[0] in ('A', 'B') and p[-1] in ('true', 'false'):
        return p[0], '_'.join(p[1:-1]), p[-1]
    return name, '-', '-'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root'); ap.add_argument('--plots_dir'); ap.add_argument('--copy_runs')
    ap.add_argument('--gt', default='data/sim/three_floor_identical/s01/groundtruth.tum')
    ap.add_argument('--best_a'); ap.add_argument('--best_b')
    a = ap.parse_args()
    runs = load(a.root)
    cm = lambda x: f'{x*100:.1f}'
    print('| run | map | registration | IMU | ATE abs RMSE / max [cm] | ATE SE3-aligned RMSE [cm] | featureless RMSE [cm] | rest RMSE [cm] '
          '| RPE@1m RMSE [cm] | yaw RMSE [deg] | reject % | lost | align time med / p95 [ms] | CPU [% core] | poses |')
    print('|' + '---|' * 15)
    for n, r in runs.items():
        m, reg, imu = parse(n)
        print(f"| {n} | {m} | {reg} | {imu} | {cm(g(r,'ate_absolute_no_alignment','rmse'))} / {cm(g(r,'ate_absolute_no_alignment','max'))} "
              f"| {cm(g(r,'ate_se3_aligned','rmse'))} | {cm(g(r,'ate_by_zone','featureless_corridor','rmse'))} "
              f"| {cm(g(r,'ate_by_zone','rest','rmse'))} | {cm(g(r,'rpe_1m','rmse'))} | {g(r,'yaw_error_deg','rmse'):.2f} "
              f"| {100*g(r,'alignment','rejection_rate'):.1f} | {g(r,'lost_episodes','count'):.0f} "
              f"| {g(r,'latency','alignment_time_sec','median')*1e3:.0f} / {g(r,'latency','alignment_time_sec','p95')*1e3:.0f} "
              f"| {g(r,'localizer_cpu_percent_of_one_core','mean'):.0f} | {g(r,'n_est_poses'):.0f} |")
    print('\nfitness_score distribution (alignment.csv, all scans incl. rejected)\n')
    print('| run | p50 | p90 | p99 | max |\n|---|---|---|---|---|')
    for n in runs:
        d = fit_dist(os.path.join(a.root, n, 'alignment.csv'))
        print(f'| {n} | ' + (' | '.join(f'{x:.3f}' for x in d) if d else 'n/a | n/a | n/a | n/a') + ' |')
    if a.copy_runs:
        for n in runs:
            dst = os.path.join(a.copy_runs, n); os.makedirs(dst, exist_ok=True)
            for f in ('results.json', 'trajectory.png', 'error_vs_time.png'):
                shutil.copy(os.path.join(a.root, n, f), dst)
    if a.plots_dir:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        os.makedirs(a.plots_dir, exist_ok=True)
        main_runs = [n for n in runs if parse(n)[1] != '-']
        fig, ax = plt.subplots(figsize=(11, 5)); w = 0.27
        x = np.arange(len(main_runs))
        for i, (lab, f) in enumerate((('featureless corridor', lambda r: g(r, 'ate_by_zone', 'featureless_corridor', 'rmse')),
                                      ('rest', lambda r: g(r, 'ate_by_zone', 'rest', 'rmse')),
                                      ('overall', lambda r: g(r, 'ate_absolute_no_alignment', 'rmse')))):
            ax.bar(x + (i - 1) * w, [100 * f(runs[n]) for n in main_runs], w, label=lab)
        ax.axhline(10, color='r', ls=':', label='10 cm target')
        ax.set_xticks(x); ax.set_xticklabels(main_runs, rotation=30, ha='right'); ax.set_ylabel('ATE RMSE [cm]')
        ax.set_title('Per-zone ATE (s01 localized in s05 maps)'); ax.legend()
        fig.savefig(os.path.join(a.plots_dir, 'ate_by_zone.png'), dpi=110, bbox_inches='tight'); plt.close(fig)
        ba = a.best_a or min((n for n in main_runs if n[0] == 'A'), key=lambda n: g(runs[n], 'ate_absolute_no_alignment', 'rmse'))
        bb = a.best_b or min((n for n in main_runs if n[0] == 'B'), key=lambda n: g(runs[n], 'ate_absolute_no_alignment', 'rmse'))
        fig, axs = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
        for ax, n in zip(axs, (ba, bb)):
            e = np.loadtxt(os.path.join(a.root, n, 'poses.tum')); gtm = np.loadtxt(a.gt)
            gp = np.array([np.interp(e[:, 0], gtm[:, 0], gtm[:, i]) for i in (1, 2, 3)]).T
            ax.plot(e[:, 0], np.linalg.norm(e[:, 1:4] - gp, axis=1), lw=0.8)
            ax.set_yscale('symlog', linthresh=0.1); ax.set_ylabel('error [m]'); ax.axhline(0.1, color='r', ls=':')
            ax.set_title(f'{n}  ATE RMSE {100*g(runs[n],"ate_absolute_no_alignment","rmse"):.1f} cm')
        axs[1].set_xlabel('sim time [s]')
        fig.savefig(os.path.join(a.plots_dir, 'error_vs_time_best.png'), dpi=110, bbox_inches='tight'); plt.close(fig)


if __name__ == '__main__':
    main()
