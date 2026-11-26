#!/usr/bin/env python3
"""Trial definitions of the frozen held-out cold-start / kidnap test on s10 (Phase 4). Reads s10's groundtruth.tum / floors.csv and the
survey registrations to PLACE trials (like make_kidnap_trials.py does for the dev set); it runs nothing on the recording.

usage (workspace root): python3 data/results/phase4/heldout/kidnap/make_trials_s10.py data/results/phase4/heldout/kidnap/trials_s10.yaml [--seed 20261126]

Same generation rules as the dev set (src/storeyloc_localization/scripts/make_kidnap_trials.py, whose helper functions are imported unchanged: that
script hard-codes the recordings and 3+3 trials per recording and has no exclusion option, and src/ is frozen for review, so the allocation and the exclusions
live here):
  cold:   t0 >= max(45 s, end of settle + 2 s); true floor constant over [t0-3, t0+15] (no ride flag in it); not within 10 s of a ride flag; starts >= 8 s apart.
  kidnap: tk >= max(50 s, end of settle + 14 s); true floor constant over [tk-12, tk+25] (no ride flag); the wrong pose is a GT pose of the SAME recording on
          the SAME floor (free space), 3..15 m (floor-frame xy) from the true pose at tk, random yaw in (-pi, pi), in the frame of that floor.
Held-out additions (the exclusion rule recorded in freeze/manifest_kidnap.md):
  (1) no trial window touches a ride or stairs: no floors.csv segment_type elevator/stairs and no in_transition flag in [t0-3, t0+22] (cold) / [tk-12, tk+28] (kidnap),
      i.e. including the elevator door waits and the walk onto the stairs is allowed only if it is not part of the elevator/stairs segment;
  (2) the unmapped room S2 on floor 1 (GT t 174.5-204.4 s: door to door; header of scenarios/s10_heldout_kidnap.yaml: room S2 = scenario t 170-200 + 4.9 s offset):
      the run window of a trial ([t0, t0+22] cold, [tk, tk+28] kidnap) must not intersect [174.5-3, 204.4+3] s, so t0 and tk are never in or near the room and
      neither the recovery nor the 'no wrong pose after recovery' scoring covers it; GT poses of that interval are not used as wrong poses;
  (3) allocation: cold 15 = floor 0: 6, floor 1: 2 (all the rules leave on floor 1), floor 2: 7; kidnap 15 = floor 0: 7, floor 1: 1 (same reason), floor 2: 7; within a
      floor one draw in each equal part of the floor's candidate list (seed 20261126), kidnaps >= 3 s apart.
"""
import argparse, math, os, sys
sys.dont_write_bytecode = True
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, os.path.join(WS, 'src/storeyloc_localization/scripts'))
import make_kidnap_trials as M   # noqa: E402  (helpers: load, floor_const, near_ride, settle_end, nearest)

S2 = (174.5, 204.4)     # GT time of the door-to-door excursion into room S2 on floor 1 (confirmed from s10 groundtruth.tum: 180.3-201.7 s inside the room)
S2_MARGIN = 3.0
COLD_RUN, KID_PRE, KID_POST = 22.0, 12.0, 28.0   # run lengths of the trial runner: cold play 22 s; kidnap tk-12 .. tk+28 (sim s)
ALLOC_COLD = {0: 6, 1: 2, 2: 7}
ALLOC_KID = {0: 7, 1: 1, 2: 7}


def segments_in(fc, a, b):
    m = (fc['t'] >= a) & (fc['t'] <= b)
    return set(str(s) for s in fc['segment_type'][m]), bool((fc['in_transition'][m] == 1).any())


def clean_window(fc, a, b):
    segs, trans = segments_in(fc, a, b)
    return not trans and not (segs & {'elevator', 'stairs'})


def touches_s2(a, b):
    return b >= S2[0] - S2_MARGIN and a <= S2[1] + S2_MARGIN


def stratified(rng, cands, n, min_gap, chosen_all):
    """One random draw in each of n equal parts of the (time-sorted) candidate list; resample to keep min_gap to all chosen times."""
    cands = sorted(cands)
    out = []
    for q in range(n):
        lo, hi = int(len(cands) * q / n), int(len(cands) * (q + 1) / n)
        part = [t for t in cands[lo:max(lo + 1, hi)] if all(abs(t - c) >= min_gap for c in chosen_all + out)]
        if not part:   # the part is crowded out by neighbours: any remaining candidate
            part = [t for t in cands if all(abs(t - c) >= min_gap for c in chosen_all + out)]
        if not part:
            raise SystemExit('cannot place trial %d of %d with min gap %.1f among %d candidates' % (q + 1, n, min_gap, len(cands)))
        out.append(float(rng.choice(part)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--seed', type=int, default=20261126)
    ap.add_argument('--root', default=os.path.join(WS, 'data/sim/three_floor_identical')); ap.add_argument('--prefix', default=os.path.join(WS, 'data/maps/p3_s06b_floor'))
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    gt, fc = M.load(os.path.join(a.root, 's10'))
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    Twi = {k: np.linalg.inv(v) for k, v in Tw.items()}

    def to_floor(k, p, yaw):
        q = Twi[k] @ np.append(p, 1.0)
        return float(q[0]), float(q[1]), float(q[2]), yaw - math.atan2(Tw[k][1, 0], Tw[k][0, 0])

    se = M.settle_end(fc)
    # confirm S2 from the GT itself: floor 1, inside the room (y < -1.45 m), world frame
    ts = gt[:, 0]
    fl = np.round(np.interp(ts, fc['t'], fc['true_floor'])).astype(int)
    m = (fl == 1) & (gt[:, 2] < -1.45) & (gt[:, 1] > -0.5) & (gt[:, 1] < 2.5)
    print('S2 inside the room (floor 1, y<-1.45): GT t %.1f-%.1f s; excursion door-to-door used for the exclusion: %.1f-%.1f s (+-%.0f s margin)' % (
        ts[m].min(), ts[m].max(), S2[0], S2[1], S2_MARGIN))
    assert abs(ts[m].min() - S2[0]) < 8 and abs(ts[m].max() - S2[1]) < 8

    cold_cand = {0: [], 1: [], 2: []}
    for t in np.arange(max(45.0, se + 2.0), fc['t'][-1] - 20.0, 1.0):
        f = M.floor_const(fc, t - 3.0, t + 15.0)
        if f is None or M.near_ride(fc, t, 10.0) or not clean_window(fc, t - 3.0, t + COLD_RUN) or touches_s2(t, t + COLD_RUN):
            continue
        cold_cand[f].append(float(t))
    kid_cand = {0: [], 1: [], 2: []}
    for t in np.arange(max(50.0, se + 14.0), fc['t'][-1] - 25.0, 1.0):
        f = M.floor_const(fc, t - 12.0, t + 25.0)
        if f is None or not clean_window(fc, t - KID_PRE, t + KID_POST) or touches_s2(t, t + KID_POST):
            continue
        kid_cand[f].append(float(t))
    for k in range(3):
        print('floor %d: cold candidates %s, kidnap candidates %s' % (k, (min(cold_cand[k]), max(cold_cand[k]), len(cold_cand[k])) if cold_cand[k] else None,
              (min(kid_cand[k]), max(kid_cand[k]), len(kid_cand[k])) if kid_cand[k] else None))

    cold = []
    for f in (0, 1, 2):
        if ALLOC_COLD[f] and cold_cand[f]:
            cold += [(t, f) for t in stratified(rng, cold_cand[f], ALLOC_COLD[f], 8.0, [c for c, _ in cold])]
    cold.sort()
    kid = []
    for f in (0, 1, 2):
        if ALLOC_KID[f] and kid_cand[f]:
            kid += [(t, f) for t in stratified(rng, kid_cand[f], ALLOC_KID[f], 3.0, [c for c, _ in kid])]
    kid.sort()

    trials = []
    for i, (t0, f) in enumerate(cold):
        trials.append(dict(id='cold_s10_%02d' % (i + 1), kind='cold', rec='s10', t0=round(t0, 2), true_floor=int(f)))
    for i, (tk, f) in enumerate(kid):
        j = M.nearest(gt[:, 0], tk)
        p_true = to_floor(f, gt[j, 1:4], 0.0)
        pool = []
        for k in range(0, len(gt), 5):
            tg = gt[k, 0]
            if S2[0] - S2_MARGIN <= tg <= S2[1] + S2_MARGIN or M.floor_const(fc, tg - 0.5, tg + 0.5) != f:
                continue
            q = to_floor(f, gt[k, 1:4], 0.0)
            d = math.hypot(q[0] - p_true[0], q[1] - p_true[1])
            if 3.0 <= d <= 15.0:
                pool.append((q, d))
        q, d = pool[int(rng.integers(len(pool)))]
        yaw = float(rng.uniform(-math.pi, math.pi))
        trials.append(dict(id='kidnap_s10_%02d' % (i + 1), kind='kidnap', rec='s10', tk=round(tk, 2), floor=int(f), start_before_s=12.0, run_after_s=25.0,
                           wrong_pose=dict(x=round(q[0], 3), y=round(q[1], 3), z=round(q[2], 3), yaw=round(yaw, 4)), offset_m=round(d, 2)))
    note = ('HELD-OUT s10 (never used for tuning/mapping/development; nothing run on it before the frozen one-shot evaluation). Rules: see make_trials_s10.py and '
            'freeze/manifest_kidnap.md. Excluded: windows touching rides/stairs, windows intersecting the unmapped room S2 on floor 1 (GT %.1f-%.1f s +-%.0f s).' % (S2[0], S2[1], S2_MARGIN))
    yaml.safe_dump(dict(seed=a.seed, note=note, trials=trials), open(a.out, 'w'), sort_keys=False)
    for t in trials:
        print(t)


if __name__ == '__main__':
    main()
