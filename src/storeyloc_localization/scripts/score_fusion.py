#!/usr/bin/env python3
"""Score the localization runs of one recording (Phase 4 T6b): table + along-x error plot.

usage: score_fusion.py --gt groundtruth.tum --stretch 50 --out_prefix <path/world> [--vio_ref <run_dir>] label=run_dir ...
 stretch  the degenerate stretch is abs(GT x) < stretch (c01: 20, t01: 50)
 ATE      RMSE of the absolute position error (no alignment) over the published poses
 lost     fraction of the scan times (every 0.1 s from the first to the last scan of the recording, taken from the run with the
          most alignment rows) at which the nearest published pose is more than 0.5 s away (no estimate: the run stopped or the
          localizer dropped scans for a long time) or has an error above 0.5 m. Single dropped scans are bridged by their neighbours.
 strict lost  per scan (the scan stamps of the reference run): no pose with that stamp, or error above 0.5 m (nothing bridged)
 longest gap  longest time between two consecutive published poses of the run (interior gaps only; a run that stops early is
          visible in coverage / the lost fractions, not here)
 coverage published poses / all scans (the VIO-seeded runs drop scans: the TF lookup of the VIO pose waits for the VIO)
 VIO alone   from vio_odom.tum of --vio_ref (use the F2 run); --vio_extra <dir> (repeatable) adds runs for the spread line only
 vio_ref  run dir with vio_odom.tum: VIO alone, anchored at the ground-truth pose at the first VIO message
Writes <out_prefix>_table.md, <out_prefix>_scores.json, <out_prefix>_alongx.png"""
import argparse, csv, json, os
import numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt


def qmat(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def tmat(row):
    T = np.eye(4); T[:3, :3] = qmat(row[3:7]); T[:3, 3] = row[:3]; return T


def read_csv(path):
    return list(csv.DictReader(open(path))) if os.path.exists(path) else []


def fl(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return float('nan')


def vio_alone(vio_tum, gt):
    v = np.loadtxt(vio_tum)
    gi = np.argmin(abs(gt[:, 0] - v[0, 0]))
    T0 = tmat(gt[gi, 1:8]) @ np.linalg.inv(tmat(v[0, 1:8]))
    out = np.array([[r[0], *(T0 @ tmat(r[1:8]))[:3, 3]] for r in v])
    return out  # t, x, y, z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gt', required=True); ap.add_argument('--stretch', type=float, required=True)
    ap.add_argument('--out_prefix', required=True); ap.add_argument('--vio_ref'); ap.add_argument('--vio_extra', action='append', default=[]); ap.add_argument('--lost', type=float, default=0.5)
    ap.add_argument('runs', nargs='+')
    a = ap.parse_args()
    gt = np.loadtxt(a.gt)
    runs = [r.split('=', 1) for r in a.runs]
    total = max(len(read_csv(f'{d}/alignment.csv')) for _, d in runs)
    ref = max(runs, key=lambda r: len(read_csv(f'{r[1]}/alignment.csv')))[1]
    st = np.array([fl(x['stamp']) for x in read_csv(f'{ref}/alignment.csv')])
    grid = np.arange(st[0], st[-1] + 1e-6, 0.1)
    res = {}; series = {}
    def score(label, t, p, extra=None):
        g = np.stack([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], 1)
        e = np.linalg.norm(p - g, axis=1); inside = abs(g[:, 0]) < a.stretch
        j = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
        j = np.where(abs(t[j - 1] - grid) < abs(t[j] - grid), j - 1, j)
        lost_mask = (abs(t[j] - grid) > 0.5) | (e[j] > a.lost)
        lost = lost_mask.sum(); ngrid = len(grid)
        js = np.clip(np.searchsorted(t, st), 1, len(t) - 1)
        js = np.where(abs(t[js - 1] - st) < abs(t[js] - st), js - 1, js)
        strict = (abs(t[js] - st) > 1e-3) | (e[js] > a.lost)
        r = dict(n_pub=int(len(t)), n_total=int(total), ate_all=float(np.sqrt((e**2).mean())),
                 ate_stretch=float(np.sqrt((e[inside]**2).mean())) if inside.any() else None, max_err=float(e.max()),
                 lost_fraction=float(lost / ngrid), strict_lost_fraction=float(strict.mean()), longest_gap_s=float(np.diff(t).max()) if len(t) > 1 else None, coverage=float(len(t) / total), final_err=float(e[-1]), final_err_x=float((p[-1, 0] - g[-1, 0])))
        if extra: r.update(extra)
        res[label] = r; series[label] = (t, p[:, 0] - g[:, 0])
    for label, d in runs:
        p = np.loadtxt(f'{d}/poses.tum')
        extra = {}
        deg = read_csv(f'{d}/degeneracy.csv')
        if deg:
            src = [x['registration_seed_source'] for x in deg]
            extra['seed_sources'] = {s: round(src.count(s) / len(src), 3) for s in sorted(set(src))}
            if 'gicp_degeneracy_degenerate' in deg[0] and deg[0]['gicp_degeneracy_degenerate'] != '':
                ts = np.array([fl(x['stamp']) for x in deg]); fg = np.array([x['gicp_degeneracy_degenerate'] == 'true' for x in deg])
                gx = np.interp(ts, gt[:, 0], gt[:, 1]); ins = abs(gx) < a.stretch
                extra['flag_fraction_all'] = float(fg.mean()); extra['flag_fraction_stretch'] = float(fg[ins].mean()) if ins.any() else None
                extra['flag_fraction_outside'] = float(fg[~ins].mean()) if (~ins).any() else None
                ra = np.array([x['gicp_degeneracy_remap_applied'] == 'true' for x in deg])
                rm = np.array([fl(x['gicp_degeneracy_remap_removed_translation_m']) for x in deg])
                extra['remap_applied_fraction'] = float(ra.mean())
                if ra.any():
                    extra['remap_removed_m_mean'] = float(rm[ra].mean()); extra['remap_removed_m_max'] = float(rm[ra].max())
                    extra['remap_removed_m_sum'] = float(rm[ra].sum())
                mn = np.array([fl(x['gicp_degeneracy_trans_eig_0']) for x in deg])
                extra['trans_eig_min_median_stretch'] = float(np.nanmedian(mn[ins])) if ins.any() else None
                extra['trans_eig_min_median_outside'] = float(np.nanmedian(mn[~ins])) if (~ins).any() else None
        score(label, p[:, 0], p[:, 1:4], extra)
    vio_spread = ''
    if a.vio_ref:
        v = vio_alone(f'{a.vio_ref}/vio_odom.tum', gt)
        score('VIO alone', v[:, 0], v[:, 1:4])
        res['VIO alone']['strict_lost_fraction'] = None; res['VIO alone']['longest_gap_s'] = None
        ates = []
        for d in [a.vio_ref] + list(a.vio_extra):
            vv = vio_alone(f'{d}/vio_odom.tum', gt)
            gg = np.stack([np.interp(vv[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)], 1)
            ates.append(float(np.sqrt((np.linalg.norm(vv[:, 1:4] - gg, axis=1) ** 2).mean())))
        res['VIO alone']['ate_over_runs'] = ates
        vio_spread = ('VIO alone ATE over %d runs (%s): min %.3f, max %.3f, mean %.3f m. The table row is %s.'
                      % (len(ates), ', '.join(os.path.basename(d.rstrip('/')) for d in [a.vio_ref] + list(a.vio_extra)),
                         min(ates), max(ates), float(np.mean(ates)), os.path.basename(a.vio_ref.rstrip('/'))))
    with open(a.out_prefix + '_scores.json', 'w') as f:
        json.dump(res, f, indent=1)
    L = ['| config | published/scans (coverage) | ATE all [m] | ATE stretch abs(x)<%g [m] | max err [m] | lost fraction | strict lost fraction | longest gap [s] | final err [m] | flagged (stretch / outside) | remap removed [m] mean / sum | seed sources |' % a.stretch,
         '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for k, r in res.items():
        fs = f"{r['flag_fraction_stretch']:.2f} / {r['flag_fraction_outside']:.2f}" if r.get('flag_fraction_stretch') is not None and r.get('flag_fraction_outside') is not None else (f"{r['flag_fraction_stretch']:.2f} / -" if r.get('flag_fraction_stretch') is not None else '-')
        rm = f"{r['remap_removed_m_mean']:.3f} / {r['remap_removed_m_sum']:.1f}" if 'remap_removed_m_mean' in r else '-'
        ss = ', '.join(f'{s} {f:.2f}' for s, f in r.get('seed_sources', {}).items()) or '-'
        L.append(f"| {k} | {(str(r['n_pub']) + '/' + str(r['n_total']) + ' (%.2f)' % r['coverage']) if k != 'VIO alone' else '-'} | {r['ate_all']:.3f} | {(('%.3f' % r['ate_stretch']) if r['ate_stretch'] is not None else '-')} | {r['max_err']:.2f} | {r['lost_fraction']:.3f} | {('%.3f' % r['strict_lost_fraction']) if r.get('strict_lost_fraction') is not None else '-'} | {('%.1f' % r['longest_gap_s']) if r.get('longest_gap_s') is not None else '-'} | {r['final_err']:.2f} | {fs} | {rm} | {ss} |")
    L += ['',
          'Definitions. ATE: RMSE of the absolute position error (no alignment) over the published poses; stretch: GT abs(x) < %g m. '
          'lost fraction: share of the scan times (every 0.1 s over the recording) at which the nearest published pose is more than 0.5 s away '
          'or has an error above 0.5 m (single dropped scans are bridged by their neighbours). strict lost fraction: share of the %d scans '
          'with no pose for that scan or an error above 0.5 m (nothing bridged). longest gap: longest time between two consecutive published '
          'poses (interior only). coverage: published poses / %d scans. flagged: share of scans with the degeneracy flag (threshold from the '
          'run), inside / outside the stretch. remap removed: translation removed by solution remapping, per remapped scan (mean) and summed. '
          'VIO alone: vio_odom.tum of the F2 run, anchored at the GT pose of its first message.' % (a.stretch, total, total)]
    if vio_spread:
        L += ['', vio_spread]
    open(a.out_prefix + '_table.md', 'w').write('\n'.join(L) + '\n'); print('\n'.join(L))
    fig, ax = plt.subplots(figsize=(12, 5.5))
    for k, (t, ex) in series.items():
        ax.plot(t, ex, lw=1.2 if k.startswith('F') else 0.8, ls='--' if k.startswith('L') else ('-.' if k == 'VIO alone' else '-'), label=k)
    ax.axhline(0, color='k', lw=0.5); ax.set_yscale('symlog', linthresh=0.1)
    ax.set_xlabel('sim time [s]'); ax.set_ylabel('along-x error est - GT [m] (symlog)'); ax.legend(ncol=2, fontsize=8)
    ax.set_title(os.path.basename(a.out_prefix) + ': along-x error vs time (L = LiDAR-only, F = VIO-seeded)')
    fig.savefig(a.out_prefix + '_alongx.png', dpi=110, bbox_inches='tight')


if __name__ == '__main__':
    main()
