#!/usr/bin/env python3
"""Zones YAML + floor heights from a StrataSLAM map (no building.json, no ground truth).

usage: zones_from_map.py <map_dir> <out_zones.yaml> [--margin 1.0] [--heights-out heights.txt]

Meaning of the ids (StrataSLAM docs/data_format.md, transitions.yaml): `kf_before` is the last keyframe recorded on
floor `from` before the transition, `kf_after` the first keyframe on floor `to` after it; both are keyframes
of the saved floors (keyframes.csv, in that floor's own frame). So kf_before is where the robot left floor
`from` (stairs foot / elevator door on `from`) and kf_after where it arrived on `to`.

Zones are written PER FLOOR FRAME. For every transition and for each of its two floors F the two keyframe
positions are expressed in F's frame with the fused transforms (T_floor_F<-floor_k = T_map_F^-1 * T_map_k;
fused/floor_transforms.yaml, falling back to metadata.yaml `placement`), and the zone polygon (frame: F) is their
xy bounding box grown by --margin. Zone kind = transition type, floors = [from, to].

Elevators: an elevator transition a -> b implies a shaft spanning all floors between a and b (the ride passes
them), so a zone is also written for every intermediate floor (same shaft xy, via the fused transforms) and each
elevator zone connects all floors of the span any-to-any. Stairs: only the two floors actually traversed.

Floor heights (for the floor estimator, relative to floor 0): the floors are linked by the transitions'
delta_z (barometer-based height change of the ride, available for stairs and elevators); a breadth-first walk from
floor 0 over the transition graph assigns every floor a height (cumulative delta_z along the walk; the first,
i.e. fewest-rides, edge reaching a floor wins, so a loop-closing edge is not used and drift accumulates over as few
rides as possible: on p3_s06b floor 2 gets 7.034 from the direct elevator edge, not 6.921 via the stairs). Fused z is
NOT used: the fused floor origins sit at the (arbitrary) keyframe where each floor's frame was anchored, e.g. fused
z of floor 1 is 3.71 against a delta_z of 3.46.
"""
import argparse
import collections
import math
import os

import numpy as np
import yaml


def pose4(theta, t):
    T = np.eye(4)
    c, s = math.cos(theta), math.sin(theta)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = t
    return T


def load_floor_transforms(map_dir, floor_ids):
    p = os.path.join(map_dir, 'fused', 'floor_transforms.yaml')
    out = {}
    if os.path.exists(p):
        for f in yaml.safe_load(open(p))['floors']:
            out[int(f['floor'])] = pose4(f['theta'], f['t'])
    for i in floor_ids:
        if i not in out:
            md = yaml.safe_load(open(os.path.join(map_dir, 'floor_%03d' % i, 'metadata.yaml')))
            out[i] = pose4(md['placement']['theta'], md['placement']['t'])
    return out


def load_keyframes(map_dir, floor_ids):
    kfs = {}   # id -> (floor, xyz in floor frame)
    for i in floor_ids:
        with open(os.path.join(map_dir, 'floor_%03d' % i, 'keyframes.csv')) as fh:
            next(fh)
            for line in fh:
                v = line.strip().split(',')
                qx, qy, qz, qw = (float(c) for c in v[6:10])
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                kfs[int(v[0])] = (i, np.array([float(v[3]), float(v[4]), float(v[5])]), yaw)
    return kfs


def floor_heights(n_floors, transitions):
    h = {0: 0.0}
    q = collections.deque([0])
    while q:
        a = q.popleft()
        for t in transitions:
            if t.get('delta_z') is None:
                continue
            if t['from'] == a and t['to'] not in h:
                h[t['to']] = h[a] + t['delta_z']; q.append(t['to'])
            elif t['to'] == a and t['from'] not in h:
                h[t['from']] = h[a] - t['delta_z']; q.append(t['from'])
    return [h.get(i) for i in range(n_floors)]


def build(map_dir, margin=1.0, with_arrivals=False):
    man = yaml.safe_load(open(os.path.join(map_dir, 'manifest.yaml')))
    floor_ids = [int(f['id']) for f in man['floors']]
    trans = yaml.safe_load(open(os.path.join(map_dir, man.get('transitions', 'transitions.yaml'))))['transitions']
    T = load_floor_transforms(map_dir, floor_ids)
    kfs = load_keyframes(map_dir, floor_ids)
    zones = []
    arrivals = []
    for tr in trans:
        fr, to = int(tr['from']), int(tr['to'])
        pts = []
        for key in ('kf_before', 'kf_after'):
            k = int(tr[key])
            if k not in kfs:
                raise SystemExit('transition %s: keyframe %d is not in any floor' % (tr, k))
            fl, p, _ = kfs[k]
            pts.append((fl, p))
        if tr['type'] == 'elevator':
            # Inference: an elevator ride a -> b passes every floor between them, so the shaft exists on all of them
            # and connects them any-to-any (the map only records the rides that were driven during mapping).
            span = list(range(min(fr, to), max(fr, to) + 1))
            conn, frames = span, span
        else:
            conn, frames = [fr, to], [fr, to]   # stairs: only the adjacent floors actually traversed
        def pose_in(kf, F):
            fl, p, yaw = kfs[kf]
            q = np.linalg.inv(T[F]) @ T[fl] @ np.append(p, 1.0)
            th = lambda M: math.atan2(M[1, 0], M[0, 0])
            return [round(float(q[0]), 4), round(float(q[1]), 4),
                    round(float(math.atan2(math.sin(yaw + th(T[fl]) - th(T[F])), math.cos(yaw + th(T[fl]) - th(T[F])))), 4)]
        # arrival poses (map keyframes where the robot arrived on a floor through this kind of transition)
        for F in (frames if tr['type'] == 'elevator' else [to]):
            arrivals.append({'floor': F, 'kind': tr['type'], 'pose': pose_in(int(tr['kf_after']), F),
                             'label': 'arrival_%s_%d_%d_kf%d' % (tr['type'], fr, to, int(tr['kf_after']))})
        if tr['type'] != 'elevator':   # walking the stairs the other way arrives at the foot, facing back
            q = pose_in(int(tr['kf_before']), fr)
            q[2] = round(float(math.atan2(math.sin(q[2] + math.pi), math.cos(q[2] + math.pi))), 4)
            arrivals.append({'floor': fr, 'kind': tr['type'], 'pose': q,
                             'label': 'arrival_%s_%d_%d_rev_kf%d' % (tr['type'], to, fr, int(tr['kf_before']))})
        for F in frames:
            xy = []
            for fl, p in pts:
                q = np.linalg.inv(T[F]) @ T[fl] @ np.append(p, 1.0)
                xy.append(q[:2])
            xy = np.array(xy)
            lo, hi = xy.min(0) - margin, xy.max(0) + margin
            zones.append({'name': '%s_%d_%d_f%d' % (tr['type'], fr, to, F), 'kind': tr['type'], 'floors': conn,
                          'frame': F,
                          'polygon': [[round(float(lo[0]), 3), round(float(lo[1]), 3)],
                                      [round(float(hi[0]), 3), round(float(lo[1]), 3)],
                                      [round(float(hi[0]), 3), round(float(hi[1]), 3)],
                                      [round(float(lo[0]), 3), round(float(hi[1]), 3)]]})
    if with_arrivals:
        return zones, floor_heights(len(floor_ids), trans), arrivals
    return zones, floor_heights(len(floor_ids), trans)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_dir'); ap.add_argument('out')
    ap.add_argument('--margin', type=float, default=1.0)
    ap.add_argument('--heights-out', default='')
    a = ap.parse_args()
    zones, heights, arrivals = build(a.map_dir, a.margin, with_arrivals=True)
    if any(h is None for h in heights):
        raise SystemExit('floor heights undetermined (floor not connected by a transition with delta_z): %s' % heights)
    with open(a.out, 'w') as f:
        f.write('# Generated by zones_from_map.py from %s (margin %.2f m); zones are per floor frame.\n' % (a.map_dir, a.margin))
        f.write('floor_heights: [%s]\n' % ', '.join('%.4f' % h for h in heights))
        f.write('arrival_poses:   # base pose [x, y, yaw] in the frame of `floor` where the robot arrived by this kind of transition\n')
        for ar in arrivals:
            f.write('  - {floor: %d, kind: %s, pose: %s, label: %s}\n' % (ar['floor'], ar['kind'], ar['pose'], ar['label']))
        f.write('zones:\n')
        for z in zones:
            f.write('  - {name: %s, kind: %s, floors: %s, frame: %d, polygon: %s}\n' % (
                z['name'], z['kind'], z['floors'], z['frame'], z['polygon']))
    if a.heights_out:
        open(a.heights_out, 'w').write(','.join('%.4f' % h for h in heights) + '\n')
    print('wrote %d zones, floor_heights %s -> %s' % (len(zones), ['%.3f' % h for h in heights], a.out))


if __name__ == '__main__':
    main()
