#!/usr/bin/env python3
"""Information only (NOT a scoring): which trials of a trials YAML would the coverage rule of make_trials_s11.py have excluded?

usage (workspace root): python3 data/results/phase4/heldout_s11/kidnap/audit_trials_vs_mask.py <recording dir> <trials.yaml> [--mask mapped_mask.json]
For every cold trial the window [t0-3, t0+25], for every kidnap trial [tk-15, tk+31] (the windows of the coverage rule) is checked against the ground truth of the
recording: the unmapped rooms (mapped_mask.json) the GT is inside during the window are listed with first / last time and seconds. Kidnaps also show the seconds of GT in
unmapped rooms BEFORE the window (in `full` mode a kidnap replays from the bag start, so the localizer has passed through them). Trials whose `rec` differs from the
recording dir name are skipped. Reads groundtruth.tum / floors.csv only.
"""
import argparse, os, sys
sys.dont_write_bytecode = True
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_trials_s11 as T   # noqa: E402
import mapped_mask as MM      # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rec'); ap.add_argument('trials'); ap.add_argument('--mask', default=MM.MASK_JSON)
    a = ap.parse_args()
    R = T.Rec(a.rec, MM.load_mask(a.mask))
    trials = [t for t in yaml.safe_load(open(a.trials))['trials'] if t['rec'] == R.name]
    n_bad = 0
    for t in trials:
        if t['kind'] == 'kidnap':
            c = t['tk']; w = (c - T.KID_COVER[0], c + T.KID_COVER[1])
        else:
            c = t['t0']; w = (c - T.COLD_COVER[0], c + T.COLD_COVER[1])
        hit = R.unmapped_in(*w)
        n_bad += bool(hit)
        before = R.unmapped_seconds(0.0, w[0]) if t['kind'] == 'kidnap' else None
        print('%-14s %-6s t=%6.1f window %6.1f-%6.1f  %s%s' % (
            t['id'], t['kind'], c, w[0], w[1],
            ('EXCLUDED by the coverage rule: ' + '; '.join('%s GT %.1f-%.1f (%.1f s)' % (r, f, l, s) for r, (f, l, s) in sorted(hit.items()))) if hit else 'kept',
            '' if before is None else '   [unmapped GT before the window: %.1f s]' % before))
    print('%d of %d trials of %s touch an unmapped room in their coverage window' % (n_bad, len(trials), R.name))


if __name__ == '__main__':
    main()
