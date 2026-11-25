#!/usr/bin/env python3
"""Offline evaluation of the floor estimator on recorded bags.

For every scenario the bag is replayed (`ros2 bag play`, allow-list /clock /air_pressure /imu. The
bag's own /clock carries sim time, which matches the message stamps; the player's --clock option would publish
bag receive (wall) time instead, so it is NOT used) on ROS_DOMAIN_ID=88 into three floor_belief_node instances:
  ungated    mode=bayes,  use_zones=false
  threshold  mode=threshold (baseline B0)
  gated      mode=bayes,  use_zones=true; position = groundtruth.tum republished as /pcl_pose
             (ORACLE POSITION, DEVELOPMENT ONLY: ground truth is not an allowed real input)
/floor/belief of each node is recorded to an mcap bag, then scored against floors.csv.
Ground truth (floors.csv, groundtruth.tum) is used only for scoring and the oracle-position run.

  eval_floor.py run   --run NAME [--scenarios s02 s03 s04] [--rate 3]
  eval_floor.py score --run NAME [--scenarios ...]          (re-score existing recordings)
Environment: source ROS 2 + workspace install + scripts/env_localhost.sh first.
"""
import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

WS = Path(os.environ.get('STOREYLOC_WS', os.getcwd()))
DATA = WS / 'data/sim/three_floor_identical'
OUT = WS / 'data/results/phase3/t3'
MODES = {  # tag -> (label, node params)
    'ungated': ('ungated (Bayes, transitions anywhere)', ['-p', 'mode:=bayes', '-p', 'use_zones:=false']),
    'threshold': ('B0 threshold (round(h/3.5)+hysteresis)', ['-p', 'mode:=threshold']),
    'gated': ('gated, ORACLE position (dev only)', ['-p', 'mode:=bayes', '-p', 'use_zones:=true']),
}
FLOOR_HEIGHTS = '[0.0, 3.5, 7.0]'  # "nominal"
# All recordings spend t<~37.8 s in a 'settle' phase in which the sensor is raised ~1 m to its working height
# (floors.csv segment 'settle', then 'hold' 37.8-39.8 s). P_ref must be taken at the working height, so the
# reference window starts in the 'hold' phase.
REF_START_S = 38.0


# ------------------------------------------------------------------ replay
def spawn(cmd, log):
    return subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT)


def stop(p, sig=signal.SIGINT, wait=15):
    if p.poll() is None:
        os.kill(p.pid, sig)
        try:
            p.wait(wait)
        except subprocess.TimeoutExpired:
            os.kill(p.pid, signal.SIGKILL)
            p.wait()


def replay(scn, outdir, rate, zones):
    outdir.mkdir(parents=True, exist_ok=True)
    env_note = os.environ.get('ROS_DOMAIN_ID')
    assert env_note == '88', 'ROS_DOMAIN_ID must be 88 (got %r)' % env_note
    node = str(WS / 'install/storeyloc_floor_belief/lib/storeyloc_floor_belief/floor_belief_node')
    gtpub = str(WS / 'install/storeyloc_floor_belief/lib/storeyloc_floor_belief/gt_pose_pub.py')
    procs = []
    for tag, (_, params) in MODES.items():
        cmd = [node, '--ros-args', '-r', '__node:=fb_' + tag, '-p', 'use_sim_time:=true',
               '-p', 'floor_heights:=' + FLOOR_HEIGHTS, '-p', 'initial_floor:=0', '-p', 'ref_start_s:=%.1f' % REF_START_S,
               '-p', 'zones_file:=' + str(zones)] + params
        for t in ('belief', 'id', 'event'):
            cmd += ['-r', '/floor/%s:=/%s/floor/%s' % (t, tag, t)]
        if tag != 'gated':  # only the oracle run gets a position
            cmd += ['-r', '/pcl_pose:=/unused/pcl_pose']
        procs.append(spawn(cmd, outdir / ('node_%s.log' % tag)))
    gt = spawn([sys.executable, gtpub, '--ros-args', '-p', 'use_sim_time:=true',
                '-p', 'tum_file:=' + str(DATA / scn / 'groundtruth.tum')], outdir / 'gt_pose_pub.log')
    procs.append(gt)
    bagdir = outdir / 'belief_bag'
    if bagdir.exists():
        import shutil
        shutil.rmtree(bagdir)
    rec = spawn(['ros2', 'bag', 'record', '-o', str(bagdir), '--storage', 'mcap']
                + ['/%s/floor/belief' % t for t in MODES] + ['/%s/floor/event' % t for t in MODES],
                outdir / 'record.log')
    time.sleep(4.0)
    t0 = time.time()
    play = spawn(['ros2', 'bag', 'play', str(DATA / scn / 'bag'), '-r', str(rate),
                  '--topics', '/clock', '/air_pressure', '/imu'], outdir / 'play.log')
    play.wait()
    time.sleep(2.0)
    stop(rec)
    for p in procs:
        stop(p, signal.SIGINT, 5)
    print('  replayed %s at %gx in %.0f s' % (scn, rate, time.time() - t0), flush=True)
    return bagdir


# ------------------------------------------------------------------ scoring
def read_beliefs(bagdir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bagdir), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    cls = get_message('storeyloc_interfaces/msg/FloorBelief')
    ecls = get_message('std_msgs/msg/String')
    data = {t: [] for t in MODES}
    events = {t: [] for t in MODES}
    while r.has_next():
        topic, raw, _ = r.read_next()
        tag = topic.split('/')[1]
        if topic.endswith('/belief'):
            m = deserialize_message(raw, cls)
            data[tag].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.floor, m.baro_height,
                              m.confidence, m.vertical_velocity, m.state, m.transition_kind))
        else:
            events[tag].append(json.loads(deserialize_message(raw, ecls).data))
    return data, events


def read_floors(scn):
    rows = list(csv.DictReader(open(DATA / scn / 'floors.csv')))
    return (np.array([float(r['t']) for r in rows]), np.array([int(r['true_floor']) for r in rows]),
            np.array([int(r['in_transition']) for r in rows]), [r['segment_type'] for r in rows])


def transitions(ft, ff, fi):
    """Contiguous in_transition runs -> list of dict(t_start, t_end, origin, dest)."""
    out = []
    i = 0
    n = len(ft)
    while i < n:
        if fi[i]:
            j = i
            while j < n and fi[j]:
                j += 1
            if j < n:
                out.append(dict(t_start=float(ft[i]), t_end=float(ft[j]), origin=int(ff[i]), dest=int(ff[j])))
            i = j
        else:
            i += 1
    return out


def score(est, scn, nfloors=3):
    ft, ff, fi, _ = read_floors(scn)
    tr = transitions(ft, ff, fi)
    t = np.array([e[0] for e in est])
    f = np.array([e[1] for e in est])
    m = (t >= ft[0]) & (t <= ft[-1])
    t, f = t[m], f[m]
    idx = np.clip(np.searchsorted(ft, t, side='right') - 1, 0, len(ft) - 1)
    tf, tin = ff[idx], fi[idx]
    # during a true transition the label is the origin floor; also accept the destination
    tol_ok = (f == tf)
    for k in tr:
        sel = (t >= k['t_start']) & (t < k['t_end'])
        tol_ok[sel] |= (f[sel] == k['dest'])
    out = dict(n_samples=int(len(t)),
               pct_correct_all=float(100 * np.mean(f == tf)),
               pct_correct_outside_transition=float(100 * np.mean((f == tf)[tin == 0])),
               pct_correct_all_transition_tolerant=float(100 * np.mean(tol_ok)))
    cm_out = np.zeros((nfloors, nfloors), int)
    cm_all = np.zeros((nfloors, nfloors), int)
    for a, b, c in zip(tf, f, tin):
        cm_all[a, b] += 1
        if not c:
            cm_out[a, b] += 1
    out['confusion_outside_transition(rows=true,cols=est)'] = cm_out.tolist()
    out['confusion_all(rows=true,cols=est)'] = cm_all.tolist()
    # switches
    sw = [(float(t[i]), int(f[i - 1]), int(f[i])) for i in range(1, len(f)) if f[i] != f[i - 1]]
    pre, post = 5.0, 15.0
    per = []
    used = set()
    for k in tr:
        win = [i for i, s in enumerate(sw) if k['t_start'] - pre <= s[0] <= k['t_end'] + post]
        used.update(win)
        hit = [i for i in win if sw[i][2] == k['dest']]
        lat = (sw[hit[0]][0] - k['t_end']) if hit else None
        per.append(dict(origin=k['origin'], dest=k['dest'], t_start=k['t_start'], t_end=k['t_end'],
                        latency_s=lat, n_switches_in_window=len(win)))
    outside = [s for i, s in enumerate(sw) if i not in used]
    extra = sum(max(0, p['n_switches_in_window'] - 1) for p in per)
    out.update(n_true_transitions=len(tr), n_est_switches=len(sw), n_switches_outside_windows=len(outside),
               n_extra_switches_in_windows=int(extra), spurious_switches=len(outside) + int(extra),
               missed_transitions=sum(1 for p in per if p['latency_s'] is None),
               transitions=per, est_switches=[dict(t=s[0], frm=s[1], to=s[2]) for s in sw])
    lats = [p['latency_s'] for p in per if p['latency_s'] is not None]
    out['latency_mean_s'] = float(np.mean(lats)) if lats else None
    out['latency_note'] = ('latency = first estimated switch to the destination floor minus the end of the true '
                           'transition (floors.csv); negative = estimate switched before the true transition ended')
    return out


def plot(scn, data, outpng):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ft, ff, fi, _ = read_floors(scn)
    gt = np.loadtxt(DATA / scn / 'groundtruth.tum')
    fig, ax = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
    ax[0].step(ft, ff, 'k', where='post', lw=3, alpha=0.4, label='true floor')
    for tr in transitions(ft, ff, fi):
        for a in ax:
            a.axvspan(tr['t_start'], tr['t_end'], color='orange', alpha=0.15)
    col = dict(ungated='tab:red', threshold='tab:green', gated='tab:blue')
    for k, tag in enumerate(MODES):
        e = np.array([[x[0], x[1], x[2]] for x in data[tag]])
        if len(e) == 0:
            continue
        ax[0].step(e[:, 0], e[:, 1] + 0.04 * (k - 1), col[tag], where='post', lw=1.2, label=MODES[tag][0])
        ax[1].plot(e[:, 0], e[:, 2], col[tag], lw=0.9, label=MODES[tag][0] + ' height')
    ax[1].plot(gt[:, 0], gt[:, 3] - gt[0, 3], 'k', lw=1, alpha=0.5, label='true height (scoring only)')
    for h in (0, 3.5, 7.0):
        ax[1].axhline(h, color='gray', lw=0.4, ls=':')
    ax[0].set_ylabel('floor')
    ax[0].set_yticks([0, 1, 2])
    ax[1].set_ylabel('height [m] (baro, filtered)')
    ax[1].set_xlabel('time [s]')
    ax[0].legend(fontsize=7, loc='upper left')
    ax[1].legend(fontsize=7, loc='upper left')
    ax[0].set_title('%s: floor estimate (shaded = true transition; nominal floor heights [0,3.5,7]; '
                    'gated uses ORACLE position)' % scn, fontsize=9)
    fig.tight_layout()
    fig.savefig(outpng, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['run', 'score'])
    ap.add_argument('--run', required=True)
    ap.add_argument('--scenarios', nargs='+', default=['s02', 's03', 's04'])
    ap.add_argument('--rate', type=float, default=3.0)
    ap.add_argument('--zones', default=str(OUT / 'zones_dev.yaml'))
    a = ap.parse_args()
    summary = {}
    for scn in a.scenarios:
        outdir = OUT / a.run / scn
        if a.cmd == 'run':
            replay(scn, outdir, a.rate, a.zones)
        data, events = read_beliefs(outdir / 'belief_bag')
        res = {}
        for tag in MODES:
            res[tag] = score(data[tag], scn)
            res[tag]['label'] = MODES[tag][0]
            res[tag]['n_belief_msgs'] = len(data[tag])
            res[tag]['events'] = events[tag]
            ts = [x[0] for x in data[tag]]
            res[tag]['publish_rate_hz_sim_time'] = float((len(ts) - 1) / (ts[-1] - ts[0])) if len(ts) > 1 else 0.0
        res['_notes'] = ['floor_heights = nominal [0,3.5,7.0]', 'gated = ORACLE position from groundtruth.tum (development only)',
                         'zones = data/results/phase3/t3/zones_dev.yaml (development only, from building.json)']
        json.dump(res, open(outdir / 'results.json', 'w'), indent=1)
        plot(scn, data, outdir / 'plot.png')
        summary[scn] = res
    json.dump(summary, open(OUT / a.run / 'summary.json', 'w'), indent=1)
    print('\n%-4s %-10s %8s %8s %8s %6s %7s  %s' % ('scn', 'mode', 'ok_all%', 'ok_out%', 'ok_tol%', 'spur', 'missed', 'latencies_s'))
    for scn, res in summary.items():
        for tag in MODES:
            r = res[tag]
            lat = ['%.1f' % p['latency_s'] if p['latency_s'] is not None else 'miss' for p in r['transitions']]
            print('%-4s %-10s %8.1f %8.1f %8.1f %6d %7d  %s' % (
                scn, tag, r['pct_correct_all'], r['pct_correct_outside_transition'],
                r['pct_correct_all_transition_tolerant'], r['spurious_switches'], r['missed_transitions'], lat))


if __name__ == '__main__':
    main()
