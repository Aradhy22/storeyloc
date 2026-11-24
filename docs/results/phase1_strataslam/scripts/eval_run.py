#!/usr/bin/env python3
"""Build TUM trajectories from a saved StrataSLAM map and compute floor/transition statistics.
usage: eval_run.py <map_dir> <s04_dir> <out_dir>   -> writes <out_dir>/<name>_{saved,fused}.tum and <name>_floors.json"""
import csv, json, sys
from pathlib import Path
import numpy as np, yaml
from scipy.spatial.transform import Rotation as Rot

mapd, s04, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
name = mapd.name
man = yaml.safe_load((mapd / 'manifest.yaml').read_text())
trans = yaml.safe_load((mapd / 'transitions.yaml').read_text())['transitions']
fused = {}
fp = mapd / 'fused' / 'floor_transforms.yaml'
if fp.exists():
    fused = {int(f['floor']): (float(f['theta']), np.array(f['t'], float)) for f in yaml.safe_load(fp.read_text())['floors']}

kfs = {}
place = {}
for f in man['floors']:
    d = mapd / f['dir']
    kfs[f['id']] = np.loadtxt(d / 'keyframes.csv', delimiter=',', skiprows=1, ndmin=2)
    pl = yaml.safe_load((d / 'metadata.yaml').read_text())['placement']
    place[f['id']] = (float(pl['theta']), np.array(pl['t'], float))

def build(pl):
    rows = []
    for fid, kf in kfs.items():
        th, t = pl[fid]
        Rz = Rot.from_euler('z', th)
        for r in kf:
            p = Rz.apply(r[3:6]) + t
            q = (Rz * Rot.from_quat(r[6:10])).as_quat()
            rows.append((r[1] * 1e-9, *p, *q, fid, int(r[0])))
    return sorted(rows)

out.mkdir(parents=True, exist_ok=True)
for tag, pl in (('saved', place), ('fused', fused)):
    if not pl: continue
    rows = build(pl)
    np.savetxt(out / f'{name}_{tag}.tum', np.array([r[:8] for r in rows]), fmt='%.9f')

# floors
gt = list(csv.DictReader(open(s04 / 'floors.csv')))
gt_t = np.array([float(r['t']) for r in gt]); gt_f = np.array([int(r['true_floor']) for r in gt])
gt_seg = [r['segment_type'] for r in gt]; gt_tr = np.array([int(r['in_transition']) for r in gt])
rows = build(place)
est_t = np.array([r[0] for r in rows]); est_f = np.array([r[8] for r in rows])
idx = np.array([np.argmin(abs(gt_t - t)) for t in est_t])
valid = abs(gt_t[idx] - est_t) < 0.1
true_f = gt_f[idx]
res = {'map': name, 'n_floors': len(man['floors']), 'n_keyframes': len(rows),
       'keyframes_per_floor': {str(f['id']): f['keyframes'] for f in man['floors']}}
# majority mapping est floor -> true floor
mapping = {}
for e in sorted(set(est_f)):
    m = valid & (est_f == e)
    vals, cnt = np.unique(true_f[m], return_counts=True)
    mapping[int(e)] = int(vals[np.argmax(cnt)])
res['majority_map_est_to_true'] = mapping
kf_stamp = {}
for fid, kf in kfs.items():
    for r in kf: kf_stamp[(fid, int(r[0]))] = r[1] * 1e-9
pred = np.array([mapping[int(e)] for e in est_f])
ok = (pred == true_f) & valid
res['floor_accuracy_all'] = float(ok[valid].mean())
notrans = valid & (gt_tr[idx] == 0)
res['floor_accuracy_outside_transitions'] = float(ok[notrans].mean())
res['confusion_est_vs_true'] = {str(int(e)): {str(int(t)): int(((est_f == e) & (true_f == t) & valid).sum()) for t in sorted(set(true_f))} for e in sorted(set(est_f))}
# transitions
tl = []
allkf = {}
for fid, kf in kfs.items():
    for r in kf: allkf[(int(r[0]))] = r[1] * 1e-9   # keyframe ids are global
for t in trans:
    tl.append({'type': t['type'], 'from': t['from'], 'to': t['to'], 'delta_z': t['delta_z'],
               't_before_s': allkf.get(t['kf_before']), 't_after_s': allkf.get(t['kf_after'])})
res['transitions'] = tl
# truth transitions
tr_true = []
prev = 0
for i, r in enumerate(gt):
    if gt_tr[i] and not prev: s = gt_t[i]; seg = gt_seg[i]
    if not gt_tr[i] and prev: tr_true.append({'segment': seg, 'start_s': float(s), 'end_s': float(gt_t[i]), 'from': int(gt_f[i-1]), 'to': int(gt_f[i])})
    prev = gt_tr[i]
res['truth_transitions'] = tr_true
(out / f'{name}_floors.json').write_text(json.dumps(res, indent=1))
print(json.dumps(res, indent=1))
