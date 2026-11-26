#!/usr/bin/env python3
"""Generate the dev cold-start / kidnap trial definitions (fixed seed) -> YAML.

usage: make_kidnap_trials.py <out.yaml> [--seed 4711] [--root data/sim/three_floor_identical] [--prefix data/maps/p3_s06b_floor]
Cold start: recordings s01 s03 s05, 3 start times each (floor stratified over the floors the recording visits), start
  not within 10 s of a ride, true floor constant over [t0-3, t0+15], t0 >= 45 s (the first ~40 s of every sim recording are the
  settle segment, the baro still settles), starts >= 8 s apart (s03 has only short stays on its floors).
Kidnap: recordings s02 s04 s07, 3 injections each at tk with a constant true floor over [tk-12, tk+25] (no ride), tk >= 50 s,
  one in each third of the usable times (s02 has only one ~25 s usable stay per floor); the wrong pose is a GT pose of the SAME recording on the SAME floor (guaranteed free space) 3..15 m (floor-frame xy)
  from the true pose at tk, random yaw. The wrong pose is expressed in the floor frame (survey registration of that floor).
Uses ground truth: this is trial DEFINITION (evaluation set-up), the pipeline never sees it except for the injected pose.
"""
import argparse, math, os
import numpy as np
import yaml


def load(rec):
    gt = np.loadtxt(os.path.join(rec, 'groundtruth.tum'))
    fc = np.genfromtxt(os.path.join(rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    return gt, fc


def nearest(ts, t):
    return int(np.argmin(abs(ts - t)))


def floor_const(fc, t0, t1):
    m = (fc['t'] >= t0) & (fc['t'] <= t1)
    if not m.any():
        return None
    f = np.unique(fc['true_floor'][m])
    if len(f) != 1 or (fc['in_transition'][m] == 1).any():
        return None
    return int(f[0])


def near_ride(fc, t, margin):
    m = (fc['t'] >= t - margin) & (fc['t'] <= t + margin)
    return bool((fc['in_transition'][m] == 1).any())


def settle_end(fc):
    s = fc[fc['segment_type'] == 'settle']
    return float(s['t'].max()) if len(s) else float(fc['t'][0])


def yaw_of(q):
    qx, qy, qz, qw = q
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--seed', type=int, default=4711)
    ap.add_argument('--root', default='data/sim/three_floor_identical'); ap.add_argument('--prefix', default='data/maps/p3_s06b_floor')
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    Twi = {k: np.linalg.inv(v) for k, v in Tw.items()}

    def to_floor(k, p, yaw):
        q = Twi[k] @ np.append(p, 1.0)
        return float(q[0]), float(q[1]), float(q[2]), yaw - math.atan2(Tw[k][1, 0], Tw[k][0, 0])

    trials = []
    for name in ('s01', 's03', 's05'):
        gt, fc = load(os.path.join(a.root, name))
        cand = []
        for t in np.arange(max(45.0, settle_end(fc) + 2.0), fc['t'][-1] - 20.0, 1.0):
            f = floor_const(fc, t - 3.0, t + 15.0)
            if f is not None and not near_ride(fc, t, 10.0):
                cand.append((float(t), f))
        floors = sorted({f for _, f in cand})
        want = [floors[i % len(floors)] for i in range(3)]   # cycle over the floors the recording visits
        chosen = []
        for f in want:
            pool = [t for t, ff in cand if ff == f and all(abs(t - c) >= 8.0 for c in chosen)]
            if not pool:   # that floor has no room left (short stay): take any floor of the recording
                pool = [t for t, ff in cand if all(abs(t - c) >= 8.0 for c in chosen)]
            chosen.append(float(rng.choice(pool)))
        for i, t0 in enumerate(sorted(chosen)):
            f = floor_const(fc, t0 - 3.0, t0 + 15.0)
            trials.append(dict(id='cold_%s_%d' % (name, i + 1), kind='cold', rec=name, t0=round(t0, 2), true_floor=int(f)))
    for name in ('s02', 's04', 's07'):
        gt, fc = load(os.path.join(a.root, name))
        cand = []
        for t in np.arange(max(50.0, settle_end(fc) + 14.0), fc['t'][-1] - 25.0, 1.0):
            f = floor_const(fc, t - 12.0, t + 25.0)
            if f is not None:
                cand.append((float(t), f))
        ts_ = [t for t, _ in cand]   # spread over the usable times: one draw in each third of the candidate list
        chosen = []
        for q in range(3):
            lo, hi = int(len(ts_) * q / 3), int(len(ts_) * (q + 1) / 3)
            chosen.append(float(ts_[int(rng.integers(lo, max(lo + 1, hi)))]))
        for i, tk in enumerate(sorted(chosen)):
            f = floor_const(fc, tk - 12.0, tk + 25.0)
            j = nearest(gt[:, 0], tk)
            p_true = to_floor(f, gt[j, 1:4], 0.0)
            # free-space candidates: GT poses of this recording on this floor (not in rides), 3..15 m away
            sel = [(k, gt[k]) for k in range(0, len(gt), 5)
                   if floor_const(fc, gt[k, 0] - 0.5, gt[k, 0] + 0.5) == f]
            pool = []
            for k, g in sel:
                q = to_floor(f, g[1:4], 0.0)
                d = math.hypot(q[0] - p_true[0], q[1] - p_true[1])
                if 3.0 <= d <= 15.0:
                    pool.append((q, d))
            q, d = pool[int(rng.integers(len(pool)))]
            yaw = float(rng.uniform(-math.pi, math.pi))
            trials.append(dict(id='kidnap_%s_%d' % (name, i + 1), kind='kidnap', rec=name, tk=round(tk, 2), floor=int(f),
                               start_before_s=12.0, run_after_s=25.0,
                               wrong_pose=dict(x=round(q[0], 3), y=round(q[1], 3), z=round(q[2], 3), yaw=round(yaw, 4)),
                               offset_m=round(d, 2)))
    yaml.safe_dump(dict(seed=a.seed, note='dev trials only (s01..s05, s07); s06 built the map; s08/s09 held out', trials=trials),
                   open(a.out, 'w'), sort_keys=False)
    for t in trials:
        print(t)


if __name__ == '__main__':
    main()
