#!/usr/bin/env python3
"""Coverage-aware trial definitions of the held-out cold-start / kidnap test on s11 (Phase 4). Reads the recording's groundtruth.tum / floors.csv and the
survey registrations to PLACE trials (like make_trials_s10.py and make_kidnap_trials.py do); it runs nothing on the recording.

usage (workspace root):
  python3 data/results/phase4/heldout_s11/kidnap/make_trials_s11.py <recording dir> <out dir> [--seed 20261127] [--bag-per-sim 1.6]
  needs a sourced ROS 2 (source /opt/ros/jazzy/setup.bash; source install/setup.bash): play_s is converted through the bag's /clock timing (see below);
  --bag-per-sim X is the explicit FALLBACK that skips the bag (play_s = ceil(play_sim_s * X)).
  writes <out dir>/trials_s11.yaml (main set, the format of heldout/kidnap/trials_s10.yaml: run_kidnap_trials.py / eval_kidnap.py run it unchanged),
         <out dir>/trials_unmapped_s11.yaml (secondary UNMAPPED-START set), <out dir>/trials_s11.md (both sets as tables). The recording's name (basename of the
         recording dir, e.g. s11; s10 / s09 for dev tests) is the `rec` of the trials and the middle part of the ids.

Why the changes w.r.t. make_trials_s10.py: the s10 test failed because trials fell inside room N0, which the mapping run s06 never entered; s10's generator excluded only
the hand-listed room S2 (floor 1). Here the exclusion is computed from the MAP's coverage (mapped_mask.py: a room is mapped iff a mapping keyframe lies inside it),
independent of the localizer's own scoring.

MAIN SET (5 cold + 5 kidnap per floor; 15 + 15 for three floors), rules of make_trials_s10.py (code copied, helpers of make_kidnap_trials.py imported unchanged) plus:
  cold:   t0 >= max(45 s, end of settle + 2 s); true floor constant over [t0-3, t0+15] (no ride flag in it); not within 10 s of a ride flag;
          (a) no floors.csv elevator/stairs segment and no in_transition flag in [t0-3, t0+22];
          (b) NEW coverage rule: no GT sample inside an UNMAPPED room in [t0-3, t0+25].
  kidnap: tk >= max(50 s, end of settle + 14 s); true floor constant over [tk-12, tk+25]; (a) no elevator/stairs segment / in_transition flag in [tk-12, tk+28];
          (b) NEW coverage rule: no GT sample inside an unmapped room in [tk-15, tk+31];
          wrong pose = a GT pose of the SAME recording and floor, 3..15 m (floor-frame xy) from the true pose at tk, not in an unmapped room, not in a transition
          (no in_transition flag, floors.csv segment_type not elevator / stairs within +-0.5 s of the sample), not inside the stairwell or the elevator shaft
          (mapped_mask.json core: the walk out of the lift cabin is a 'cruise' segment, so the flag alone is not enough), random yaw in (-pi, pi), expressed in the floor frame.
  (c) allocation per floor and kind (all deterministic for a seed; candidates are on a 1 s grid, windows must lie inside the recording):
          1. max packing = the largest number of starts >= 15 s apart among the floor's candidates (earliest-first greedy over the time-sorted list: exact in 1-D);
          2. if >= 5 fit: one random draw in each of 5 equal parts of the candidate list, all >= 15 s apart (up to 1000 seeded attempts); if the random draw keeps failing, the
             earliest-first packing spread as evenly as possible (5 of its starts at evenly spaced indices). 15 s is NEVER relaxed while 5 fit at 15 s;
          3. only if fewer than 5 fit at 15 s: the same at >= 10 s for that floor, with a NOTE line;
          4. if fewer than 5 fit even at 10 s: the maximum packing at 10 s with a SHORTFALL line (count); a floor without any candidate also prints SHORTFALL.
UNMAPPED-START SET (secondary, trials_unmapped_s11.yaml): cold starts with t0 INSIDE an unmapped room, GT still in an unmapped room for >= 3 s after t0, no ride/stairs flag
  and constant true floor in [t0-3, exit_t+20] (exit_t = first GT time after t0 at which the rig is no longer in an unmapped room), t0 >= max(45 s, end of settle + 2 s),
  starts >= 8 s apart, at most 2 per room visit (a visit = one contiguous GT stay in unmapped room(s); one draw in each half of its candidate list), at most 6 in total
  (the first pick of every visit first, in random order, then the second picks). Drawn from a fresh rng with the same seed, so the main set does not depend on this set.
  play_sim_s = ceil(exit_t + 20 - t0) + 2 [SIM/GT seconds]; play_s = the same in BAG seconds (what play_duration:= takes).
  SIM vs BAG time: the simulation ran slower than real time, so the bag (replayed in bag time) is longer than the sim /clock: bag seconds per sim second were measured on
  the /clock of the dev recordings s01-s10: 1.05-1.08 typical, 1.14-1.19 over a 20 s window in s10, up to 1.58 over a 20 s window in s06 (it varies along a recording).
  DEFAULT: run_kidnap_trials.bag_offset(rec, sim_time) converts exactly by reading the bag's /clock timing (via prep_start.py; it reads only the /clock topic):
  play_s = int(bag_offset(rec, t0 + play_sim_s) - bag_offset(rec, t0) + 1), the formula of the kidnap play duration of the main runner. FALLBACK, only with an explicit
  --bag-per-sim X (1.6 is an upper bound of all dev windows): play_s = ceil(play_sim_s * X); the replay is then never shorter than needed but up to ~0.5 x play_sim_s longer.
"""
import argparse, math, os, sys
sys.dont_write_bytecode = True
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(WS, 'src/storeyloc_localization/scripts'))
import mapped_mask as MM            # noqa: E402  (the coverage mask of the map)
import make_kidnap_trials as M      # noqa: E402  (helpers: load, floor_const, near_ride, settle_end, nearest)

DEFAULT_SEED = 20261127
# (before, after) of the windows, in seconds around t0 / tk
COLD_RIDE, COLD_COVER = (3.0, 22.0), (3.0, 25.0)     # no ride/stairs; no GT in an unmapped room
KID_RIDE, KID_COVER = (12.0, 28.0), (15.0, 31.0)
PER_FLOOR = 5
GAPS = (15.0, 10.0)             # minimum spacing of same-kind starts on a floor; 10 s only for a floor where 5 do not fit at 15 s
ATTEMPTS = 1000                 # seeded random draws before the random allocation falls back to the evenly spread earliest-first packing
UNM_AFTER_EXIT, UNM_STAY, UNM_GAP, UNM_PER_VISIT, UNM_MAX = 20.0, 3.0, 8.0, 2, 6
BAG_PER_SIM = 1.6                # upper bound of the sim/bag lag of the dev recordings; only used with the explicit --bag-per-sim fallback
SPACING_EPS = 1e-6              # tolerance of the spacing tests (grid values are floats)
NOTES = []                      # NOTE / SHORTFALL lines of this run (printed and written into the md)


# ------------------------------------------------------------------------------------------------------ recording
class Rec:
    """Ground truth + floors.csv of one recording, with the unmapped-room flag of every GT sample."""

    def __init__(self, rec_dir, mask):
        self.dir = rec_dir
        self.name = os.path.basename(os.path.normpath(rec_dir))
        self.gt, self.fc = M.load(rec_dir)
        self.t = self.gt[:, 0]
        self.t_end = float(min(self.t[-1], self.fc['t'][-1]))
        self.se = M.settle_end(self.fc)
        # true floor of every GT sample: the last floors.csv row at or before it (a step function, no interpolation across a ride)
        idx = np.clip(np.searchsorted(self.fc['t'], self.t, side='right') - 1, 0, len(self.fc) - 1)
        self.floor = self.fc['true_floor'][idx].astype(int)
        self.unm = MM.unmapped_room_array(self.floor, self.gt[:, 1], self.gt[:, 2], mask)   # '' or the unmapped room name
        self.core = MM.core_area_array(self.floor, self.gt[:, 1], self.gt[:, 2], mask)       # '' or stairwell / elevator_shaft (not rooms; see the wrong-pose pool)
        self.cum = np.concatenate([[0], np.cumsum(self.unm != '')])                          # prefix sum for window queries
        self.dt = float(np.median(np.diff(self.t)))

    def _span(self, a, b):
        return int(np.searchsorted(self.t, a, side='left')), int(np.searchsorted(self.t, b, side='right'))

    def has_unmapped(self, a, b):
        """True if any GT sample with a <= t <= b is inside an unmapped room."""
        i, j = self._span(a, b)
        return bool(self.cum[j] - self.cum[i] > 0)

    def unmapped_in(self, a, b):
        """{room: (first t, last t, seconds)} of the unmapped rooms the GT is in during [a, b]."""
        i, j = self._span(a, b)
        out = {}
        for k in range(i, j):
            if self.unm[k]:
                f, l, s = out.get(self.unm[k], (self.t[k], self.t[k], 0.0))
                out[self.unm[k]] = (f, self.t[k], s + self.dt)
        return out

    def unmapped_seconds(self, a, b):
        i, j = self._span(a, b)
        return float((self.cum[j] - self.cum[i]) * self.dt)


# ------------------------------------------------------------------------------------------------------ window rules (copied from make_trials_s10.py)
def segments_in(fc, a, b):
    m = (fc['t'] >= a) & (fc['t'] <= b)
    return set(str(s) for s in fc['segment_type'][m]), bool((fc['in_transition'][m] == 1).any())


def clean_window(fc, a, b):
    """No elevator/stairs segment and no in_transition flag in [a, b]."""
    segs, trans = segments_in(fc, a, b)
    return not trans and not (segs & {'elevator', 'stairs'})


def far(t, chosen, gap):
    return all(abs(t - c) >= gap - SPACING_EPS for c in chosen)


def note(msg):
    print(msg)
    NOTES.append(msg)


def draw(rng, cands, n, gap, strict):
    """One random draw in each of n equal parts of the (time-sorted) candidate list, all >= gap apart. strict: a part with no candidate left fails
    the attempt (-> None); not strict: it takes any remaining candidate."""
    cands = sorted(cands)
    out = []
    for q in range(n):
        lo, hi = int(len(cands) * q / n), int(len(cands) * (q + 1) / n)
        part = [t for t in cands[lo:max(lo + 1, hi)] if far(t, out, gap)]
        if not part and not strict:
            part = [t for t in cands if far(t, out, gap)]
        if not part:
            return None
        out.append(float(rng.choice(part)))
    return out


def max_packing(cands, gap):
    """Largest set of candidates with all starts >= gap apart: earliest-first greedy over the time-sorted list (exact for 1-D spacing)."""
    out = []
    for t in sorted(cands):
        if not out or t - out[-1] >= gap - SPACING_EPS:
            out.append(float(t))
    return out


def spread(pack, n):
    """n starts of a packing at evenly spaced indices (a subset of the packing, so its spacing is kept)."""
    idx = sorted(set(int(i) for i in np.round(np.linspace(0, len(pack) - 1, n))))
    assert len(idx) == n, (len(pack), n)
    return [pack[i] for i in idx]


def allocate(rng, cands, n, label):
    """n starts on one floor for one kind -> (sorted starts, gap used or None, [max packing at each gap of GAPS]). Rules (c) of the module docstring."""
    packs = [max_packing(cands, g) for g in GAPS]
    sizes = [len(p) for p in packs]
    print('%s: %d candidates, max packing %s' % (label, len(cands), ', '.join('%d at >= %.0f s' % (m, g) for m, g in zip(sizes, GAPS))))
    if not cands:
        note('SHORTFALL %s: no candidates, 0 of %d starts' % (label, n))
        return [], None, sizes
    for g, pack in zip(GAPS, packs):
        if len(pack) < n:
            if g == GAPS[0]:
                note('NOTE %s: only %d of %d starts fit at >= %.0f s, relaxing to >= %.0f s for this floor' % (label, len(pack), n, g, GAPS[1]))
            continue
        for _ in range(ATTEMPTS):
            r = draw(rng, cands, n, g, strict=True)
            if r is not None:
                return sorted(r), g, sizes
        note('NOTE %s: %d random draws (one per equal part, >= %.0f s) failed, using the earliest-first packing spread evenly' % (label, ATTEMPTS, g))
        return spread(pack, n), g, sizes
    note('SHORTFALL %s: only %d of %d starts fit even at >= %.0f s (%d candidates); taking the maximum packing' % (label, sizes[-1], n, GAPS[-1], len(cands)))
    return packs[-1], GAPS[-1], sizes


# ------------------------------------------------------------------------------------------------------ main set
def main_candidates(R, floors):
    cold = {f: [] for f in floors}
    for t in np.arange(max(45.0, R.se + 2.0), R.t_end - COLD_COVER[1] + 1e-9, 1.0):
        f = M.floor_const(R.fc, t - 3.0, t + 15.0)
        if (f is None or M.near_ride(R.fc, t, 10.0) or not clean_window(R.fc, t - COLD_RIDE[0], t + COLD_RIDE[1])
                or R.has_unmapped(t - COLD_COVER[0], t + COLD_COVER[1])):
            continue
        cold[f].append(float(t))
    kid = {f: [] for f in floors}
    for t in np.arange(max(50.0, R.se + 14.0), R.t_end - KID_COVER[1] + 1e-9, 1.0):
        f = M.floor_const(R.fc, t - 12.0, t + 25.0)
        if f is None or not clean_window(R.fc, t - KID_RIDE[0], t + KID_RIDE[1]) or R.has_unmapped(t - KID_COVER[0], t + KID_COVER[1]):
            continue
        kid[f].append(float(t))
    return cold, kid


def main_set(R, rng, floors, prefix):
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (prefix, k)).reshape(4, 4) for k in floors}
    Twi = {k: np.linalg.inv(v) for k, v in Tw.items()}
    gt, fc = R.gt, R.fc

    def to_floor(k, p):
        q = Twi[k] @ np.append(p, 1.0)
        return float(q[0]), float(q[1]), float(q[2])

    cold_c, kid_c = main_candidates(R, floors)
    for f in floors:
        span = lambda c: '%d candidates, t %.0f-%.0f' % (len(c), min(c), max(c)) if c else 'none'
        print('floor %d: cold %s | kidnap %s' % (f, span(cold_c[f]), span(kid_c[f])))
    cold, kid, plan = [], [], {}   # plan[(kind, floor)] = dict(n_cand, max15, max10, placed, gap): the allocation against the maximum packing
    for kind, cands, out in (('cold', cold_c, cold), ('kidnap', kid_c, kid)):
        for f in floors:
            ts, g, sizes = allocate(rng, cands[f], PER_FLOOR, '%s floor %d' % (kind, f))
            out += [(t, f) for t in ts]
            plan[(kind, f)] = dict(n_cand=len(cands[f]), max_pack=dict(zip(GAPS, sizes)), placed=len(ts), gap=g)
    cold.sort(); kid.sort()

    trials, info = [], {}
    for i, (t0, f) in enumerate(cold):
        trials.append(dict(id='cold_%s_%02d' % (R.name, i + 1), kind='cold', rec=R.name, t0=round(t0, 2), true_floor=int(f)))
    for i, (tk, f) in enumerate(kid):
        j = M.nearest(gt[:, 0], tk)
        p_true = to_floor(f, gt[j, 1:4])
        pool = []
        for k in range(0, len(gt), 5):
            tg = gt[k, 0]
            # not in an unmapped room; not inside the stairwell / elevator shaft (the segment flag alone misses the lift cabin: the walk out of it after a
            # ride is a 'cruise' segment); on this floor; not in a transition (no in_transition flag, no elevator / stairs segment within +-0.5 s)
            if R.unm[k] or R.core[k] or M.floor_const(fc, tg - 0.5, tg + 0.5) != f or not clean_window(fc, tg - 0.5, tg + 0.5):
                continue
            q = to_floor(f, gt[k, 1:4])
            d = math.hypot(q[0] - p_true[0], q[1] - p_true[1])
            if 3.0 <= d <= 15.0:
                pool.append((q, d))
        q, d = pool[int(rng.integers(len(pool)))]
        yaw = float(rng.uniform(-math.pi, math.pi))
        tid = 'kidnap_%s_%02d' % (R.name, i + 1)
        trials.append(dict(id=tid, kind='kidnap', rec=R.name, tk=round(tk, 2), floor=int(f), start_before_s=12.0, run_after_s=25.0,
                           wrong_pose=dict(x=round(q[0], 3), y=round(q[1], 3), z=round(q[2], 3), yaw=round(yaw, 4)), offset_m=round(d, 2)))
        info[tid] = R.unmapped_seconds(0.0, tk - KID_COVER[0])   # informational: in `full` a kidnap replays from the bag start
    return trials, plan, info


# ------------------------------------------------------------------------------------------------------ unmapped-start set
def bag_play_s(R, t0, play_sim, factor):
    """play_duration in BAG seconds for a replay that starts at sim time t0 and must cover play_sim sim seconds (see the module docstring).
    factor None (default): exact, through the bag's /clock timing like the main runner's kidnap play duration; else the explicit fallback ceil(play_sim * factor)."""
    if factor is not None:
        return int(math.ceil(play_sim * factor))
    import run_kidnap_trials as K   # main runner, imported unchanged (needs a sourced ROS 2: prep_start.py reads the bag's /clock topic only)
    end, start = K.bag_offset(R.dir, t0 + play_sim), K.bag_offset(R.dir, t0)
    if end is None or start is None:
        raise SystemExit('no bag /clock offset for %s at t0 %.1f / end %.1f s: ROS not sourced (source /opt/ros/jazzy/setup.bash; source install/setup.bash) '
                         'or the /clock does not reach it; use --bag-per-sim X for the fallback' % (R.dir, t0, t0 + play_sim))
    return int(end - start + 1)


def unmapped_visits(R):
    """Contiguous GT stays in unmapped room(s): [(i_first, i_last)] sample indices; stays that run to the end of the recording are dropped."""
    inroom = R.unm != ''
    edges = np.flatnonzero(np.diff(np.concatenate([[0], inroom.astype(int), [0]])))
    out = []
    for a, b in zip(edges[0::2], edges[1::2]):    # run is [a, b)
        if b < len(R.t):
            out.append((int(a), int(b - 1)))
    return out


def unmapped_set(R, rng, factor):
    grid = np.arange(max(45.0, R.se + 2.0), R.t_end, 1.0)
    per_visit = []
    for (i0, i1) in unmapped_visits(R):
        t_first, t_last, exit_t = float(R.t[i0]), float(R.t[i1]), float(R.t[i1 + 1])   # exit_t: first GT sample no longer in an unmapped room
        cands = []
        for t in grid[(grid >= t_first) & (grid + UNM_STAY <= t_last)]:
            f = M.floor_const(R.fc, t - 3.0, exit_t + UNM_AFTER_EXIT)
            if f is None or not clean_window(R.fc, t - 3.0, exit_t + UNM_AFTER_EXIT) or exit_t + UNM_AFTER_EXIT + 3.0 > R.t_end:
                continue
            cands.append((float(t), int(f), str(R.unm[M.nearest(R.t, t)]), exit_t))
        if not cands:
            continue
        times = [c[0] for c in cands]
        n = min(UNM_PER_VISIT, len(max_packing(times, UNM_GAP)))    # two per visit if two starts >= 8 s apart fit, else one
        picks = None
        for _ in range(ATTEMPTS):    # a random pick in one half can crowd out the other half: draw again
            picks = draw(rng, times, n, UNM_GAP, strict=False)
            if picks is not None:
                break
        if picks is None:
            picks = max_packing(times, UNM_GAP)[:n]
        by_t = {c[0]: c for c in cands}
        per_visit.append(dict(t_first=t_first, t_last=t_last, exit_t=exit_t, n_cand=len(cands), picks=[by_t[t] for t in picks]))
        print('unmapped visit %-4s floor %d GT %.1f-%.1f (exit %.2f): %d candidates, picked t0 %s' % (
            cands[0][2], cands[0][1], t_first, t_last, exit_t, len(cands), ['%.0f' % t for t in picks]))
    # at most UNM_MAX: first picks of all visits (random order), then second picks, keeping every pick >= UNM_GAP from the chosen ones
    firsts = [v['picks'][0] for v in per_visit]
    seconds = [p for v in per_visit for p in v['picks'][1:]]
    order = [firsts[i] for i in rng.permutation(len(firsts))] + [seconds[i] for i in rng.permutation(len(seconds))]
    chosen = []
    for c in order:
        if len(chosen) < UNM_MAX and far(c[0], [x[0] for x in chosen], UNM_GAP):
            chosen.append(c)
    trials = []
    for i, (t0, f, room, exit_t) in enumerate(sorted(chosen)):
        play_sim = int(math.ceil(exit_t + UNM_AFTER_EXIT - t0)) + 2
        trials.append(dict(id='unm_%s_%02d' % (R.name, i + 1), kind='cold_unmapped', rec=R.name, floor=f, t0=round(t0, 2), room=room, exit_t=round(exit_t, 2),
                           play_s=bag_play_s(R, t0, play_sim, factor), play_sim_s=play_sim))
    return trials, len(per_visit)


# ------------------------------------------------------------------------------------------------------ reports
def plan_lines(main, plan, floors):
    """One line per kind and floor: trials placed vs the maximum packing at 15 / 10 s, the gap rule used and the spacing of the placed starts."""
    out = []
    for kind, key in (('cold', 'true_floor'), ('kidnap', 'floor')):
        for f in floors:
            p = plan[(kind, f)]
            ts = sorted(t.get('t0', t.get('tk')) for t in main if t['kind'] == kind and t[key] == f)
            g = np.diff(ts)
            out.append('%-6s floor %d: placed %d of %d | %d candidates, max packing %s | gap rule %s | %s' % (
                kind, f, len(ts), PER_FLOOR, p['n_cand'], ', '.join('%d at >= %.0f s' % (m, gap) for gap, m in p['max_pack'].items()),
                '>= %.0f s' % p['gap'] if p['gap'] else '-', 'min gap %.0f s, median gap %.0f s' % (g.min(), np.median(g)) if len(g) else 'single start' if len(ts) else 'no start'))
    return out


def play_text(factor):
    return ('exact, through the bag /clock timing (run_kidnap_trials.bag_offset: int(offset(t0 + play_sim_s) - offset(t0) + 1))' if factor is None
            else 'FALLBACK, play_sim_s x %.2f (no bag read)' % factor)


def write_md(path, R, main, unm, plan, info, mask, n_visits, a):
    cold = [t for t in main if t['kind'] == 'cold']; kid = [t for t in main if t['kind'] == 'kidnap']
    L = ['# Trials of the held-out %s kidnap / cold-start test (coverage-aware generator)' % R.name, '',
         'Generated by `make_trials_s11.py` (seed %d) from %s groundtruth.tum / floors.csv and `mapped_mask.json`. GT time = sim time.' % (a.seed, R.name), '',
         'Unmapped rooms (no mapping keyframe inside; trial windows may not contain GT in them): ' + '; '.join(
             'floor %s: %s' % (k, ' '.join(r['name'] for r in f['rooms'] if not r['mapped'])) for k, f in mask['floors'].items()) + '.',
         'Mapped (mask): ' + '; '.join('floor %s: %s' % (k, ' '.join(r['name'] for r in f['rooms'] if r['mapped'])) for k, f in mask['floors'].items()) + '.', '',
         '## Main set: %d cold starts, play window t0 .. t0+22 s (coverage window t0-3 .. t0+25)' % len(cold), '', '| id | t0 [s] | true floor |', '|---|---|---|']
    L += ['| %s | %.1f | %d |' % (t['id'], t['t0'], t['true_floor']) for t in cold]
    L += ['', '%d kidnaps, window tk-12 .. tk+28 (coverage window tk-15 .. tk+31); wrong pose in the floor frame of the true floor, 3-15 m from the true pose; '
          '"unmapped GT before" = seconds of GT inside an unmapped room before tk-15, information only (in `full` mode a kidnap replays from the bag start):' % len(kid), '',
          '| id | tk [s] | floor | wrong pose (floor frame) | offset [m] | unmapped GT before [s] |', '|---|---|---|---|---|---|']
    L += ['| %s | %.1f | %d | (%.3f, %.3f, yaw %.3f) | %.2f | %.1f |' % (t['id'], t['tk'], t['floor'], t['wrong_pose']['x'], t['wrong_pose']['y'], t['wrong_pose']['yaw'],
                                                                  t['offset_m'], info[t['id']]) for t in kid]
    L += ['', 'Allocation per floor (placed vs maximum packing of the candidates at >= 15 s / >= 10 s; the gap is relaxed to 10 s only where 5 do not fit at 15 s):', '']
    L += ['- ' + x for x in plan_lines(main, plan, sorted(int(k) for k in mask['floors']))]
    L += ['- NOTE / SHORTFALL lines of the run: ' + ('none' if not NOTES else '')] + ['  - ' + x for x in NOTES]
    L += ['', '## Secondary set: %d unmapped starts (cold start inside an unmapped room, from %d visits to unmapped rooms)' % (len(unm), n_visits), '',
          'play_s = BAG seconds to play from t0 (%s); play_sim_s = ceil(exit_t + 20 - t0) + 2 sim seconds.' % play_text(a.bag_per_sim), '',
          '| id | floor | room | t0 [s] | exit_t [s] | play_sim_s | play_s (bag) |', '|---|---|---|---|---|---|---|']
    L += ['| %s | %d | %s | %.1f | %.1f | %d | %d |' % (t['id'], t['floor'], t['room'], t['t0'], t['exit_t'], t['play_sim_s'], t['play_s']) for t in unm]
    open(path, 'w').write('\n'.join(L) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rec'); ap.add_argument('out')
    ap.add_argument('--seed', type=int, default=DEFAULT_SEED)
    ap.add_argument('--prefix', default=os.path.join(WS, 'data/maps/p3_s06b_floor'))
    ap.add_argument('--mask', default=MM.MASK_JSON)
    ap.add_argument('--bag-per-sim', type=float, default=None, metavar='X',
                    help='explicit FALLBACK (e.g. %.1f): play_s = ceil(play_sim_s * X) instead of the exact conversion through the bag /clock (default; needs a sourced ROS 2)' % BAG_PER_SIM)
    a = ap.parse_args()
    mask = MM.load_mask(a.mask)
    floors = sorted(int(k) for k in mask['floors'])
    os.makedirs(a.out, exist_ok=True)
    R = Rec(a.rec, mask)
    print('%s: GT %.1f-%.1f s, settle ends %.1f s, %d GT samples in unmapped rooms (%.0f s)' % (R.name, R.t[0], R.t[-1], R.se, int((R.unm != '').sum()), R.unmapped_seconds(0, 1e9)))

    main_trials, plan, info = main_set(R, np.random.default_rng(a.seed), floors, a.prefix)
    unm_trials, n_visits = unmapped_set(R, np.random.default_rng(a.seed), a.bag_per_sim)

    note_ = ('HELD-OUT %s (coverage-aware generator: make_trials_s11.py, seed %d). Rules: no trial window touches a ride/stairs; no GT sample inside a room that the mapping run '
             '(s06 -> p3_s06b) never entered (mapped_mask.json) in [t0-3, t0+25] (cold) / [tk-15, tk+31] (kidnap); wrong poses are GT poses of the same floor outside unmapped rooms '
             'and outside rides / stairs.' % (R.name, a.seed))
    yaml.safe_dump(dict(seed=a.seed, note=note_, trials=main_trials), open(os.path.join(a.out, 'trials_s11.yaml'), 'w'), sort_keys=False)
    unote = ('Secondary set of %s: cold starts inside an unmapped room (mapped_mask.json). play_s = bag seconds from t0 (%s); play_sim_s = ceil(exit_t + 20 - t0) + 2 sim seconds.' % (
        R.name, play_text(a.bag_per_sim)))
    yaml.safe_dump(dict(seed=a.seed, note=unote, trials=unm_trials), open(os.path.join(a.out, 'trials_unmapped_s11.yaml'), 'w'), sort_keys=False)
    write_md(os.path.join(a.out, 'trials_s11.md'), R, main_trials, unm_trials, plan, info, mask, n_visits, a)

    cold = [t for t in main_trials if t['kind'] == 'cold']; kid = [t for t in main_trials if t['kind'] == 'kidnap']
    print('\nmain set: %d cold + %d kidnap; unmapped-start set: %d' % (len(cold), len(kid), len(unm_trials)))
    for x in plan_lines(main_trials, plan, floors):
        print('  ' + x)
    print('NOTE/SHORTFALL lines: %s' % ('none' if not NOTES else '%d (above)' % len(NOTES)))
    for t in main_trials + unm_trials:
        print(t)


if __name__ == '__main__':
    main()
