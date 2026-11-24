#!/usr/bin/env python3
"""Validate a recording made by scripts/record_scenario.sh.

usage: validate_recording.py <out_dir>      (needs: source /opt/ros/jazzy/setup.bash)
Prints per-topic counts/rates, GT stats, floor transitions, barometer-vs-GT check,
IMU spike check. Rates are computed against the simulated-time span (from /clock).
"""
import csv
import os
import struct
import subprocess
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FLOOR_Z = [0.0, 3.5, 7.0]
SENSOR_H = 1.0


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


FAILS = []
NOMINAL = {'/lidar/points': 10.0, '/rgbd/image': 15.0, '/rgbd/depth_image': 15.0,
           '/rgbd/camera_info': 15.0, '/imu': 200.0, '/air_pressure': 20.0, '/rig/odom': 50.0}


def fail(msg):
    FAILS.append(msg)
    print('FAIL: ' + msg)


def main():
    out = os.path.abspath(sys.argv[1])  # other args ignored
    bag = os.path.join(out, 'bag')
    size = sum(os.path.getsize(os.path.join(bag, f)) for f in os.listdir(bag))
    print('== %s' % out)
    print('bag size: %.2f GB (%d bytes)' % (size / 1e9, size))
    try:
        info = subprocess.run(['ros2', 'bag', 'info', bag], capture_output=True, text=True, timeout=120).stdout
        print('--- ros2 bag info ---\n' + info)
    except Exception as e:  # noqa
        print('ros2 bag info failed: %s' % e)

    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    deser = {'/imu', '/air_pressure', '/clock', '/rig/odom'}
    msgcls = {k: get_message(types[k]) for k in deser if k in types}
    counts = {k: 0 for k in types}
    imu_t, imu_a, imu_w, baro_t, baro_p, clock_t = [], [], [], [], [], []
    lidar_t = []
    while rd.has_next():
        topic, data, t_ns = rd.read_next()
        counts[topic] += 1
        if topic == '/lidar/points':
            # CDR: 4-byte encapsulation header, then Header.stamp (int32 sec, uint32 nanosec)
            sec, nsec = struct.unpack_from('<iI' if data[1] == 1 else '>iI', data, 4)
            lidar_t.append(sec + nsec * 1e-9)
        if topic == '/clock':
            m = deserialize_message(data, msgcls[topic])
            clock_t.append(m.clock.sec + m.clock.nanosec * 1e-9)
        elif topic == '/imu':
            m = deserialize_message(data, msgcls[topic])
            imu_t.append(stamp(m.header))
            imu_a.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            imu_w.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        elif topic == '/air_pressure':
            m = deserialize_message(data, msgcls[topic])
            baro_t.append(stamp(m.header))
            baro_p.append(m.fluid_pressure)
    clock_t = np.array(clock_t)
    span = clock_t[-1] - clock_t[0] if len(clock_t) > 1 else float('nan')
    print('--- topics (count, avg rate vs sim-time span %.1f s) ---' % span)
    for k in sorted(counts):
        print('%-20s %8d msgs  %7.2f Hz' % (k, counts[k], counts[k] / span))
    print('sim duration (clock span): %.2f s' % span)
    for name, arr in (('/imu', imu_t), ('/lidar/points', lidar_t)):
        a = np.array(arr)
        bad = np.where(np.diff(a) <= 0)[0]
        if len(bad):
            fail('%s header stamps not strictly increasing: %d offending, first at t=%.4f' % (name, len(bad), a[bad[0] + 1]))
        else:
            print('stamps strictly increasing: %s (%d msgs)' % (name, len(a)))
    for k, nom in NOMINAL.items():
        r = counts.get(k, 0) / span
        if abs(r - nom) > 0.05 * nom:
            fail('%s rate %.2f Hz deviates >5%% from nominal %.1f Hz' % (k, r, nom))
        else:
            print('rate ok: %s %.2f Hz (nominal %.1f)' % (k, r, nom))
    if counts.get('/clock', 0) > 1:
        dt = np.diff(clock_t)
        if (dt < 0).any() or (dt == 0).any():
            fail('/clock has %d backwards/duplicate stamps (overlapping sims?)' % int(((dt <= 0)).sum()))

    # ---- GT
    gt = np.loadtxt(os.path.join(out, 'groundtruth.tum'))
    gt_t, gt_z = gt[:, 0], gt[:, 3]
    gdur = gt_t[-1] - gt_t[0]
    print('--- ground truth ---')
    print('groundtruth.tum rows: %d  duration %.2f s  rate %.2f Hz' % (len(gt), gdur, (len(gt) - 1) / gdur))
    if np.any(np.diff(gt_t) <= 0):
        fail('groundtruth.tum timestamps not strictly increasing (%d bad)' % int((np.diff(gt_t) <= 0).sum()))
    if abs(gdur - span) > 10.0:
        fail('GT span %.1f s differs from clock span %.1f s by >10 s' % (gdur, span))
    print('GT t range [%.2f, %.2f]; x range [%.2f, %.2f]; y range [%.2f, %.2f]; z range [%.3f, %.3f]' % (
        gt_t[0], gt_t[-1], gt[:, 1].min(), gt[:, 1].max(), gt[:, 2].min(), gt[:, 2].max(), gt_z.min(), gt_z.max()))

    # ---- completeness: recording must have run to the end of the scenario
    rl = os.path.join(out, 'record.log')
    if os.path.exists(rl):
        lines = [ln.strip() for ln in open(rl) if ln.strip()]
        if not lines or not lines[-1].endswith('finished rc=0'):
            fail('record.log does not end with "finished rc=0" (last line: %r)' % (lines[-1] if lines else ''))
    exp = None
    mp = os.path.join(out, 'meta.yaml')
    if len(sys.argv) > 2 and sys.argv[2].startswith('--expected-duration='):
        exp = float(sys.argv[2].split('=', 1)[1])
    elif os.path.exists(mp):
        for ln in open(mp):
            if ln.startswith('expected_duration_s:'):
                exp = float(ln.split(':', 1)[1])
    rows = list(csv.DictReader(open(os.path.join(out, 'floors.csv'))))
    if exp:
        fspan = float(rows[-1]['t']) - float(rows[0]['t'])
        print('completeness: floors.csv span %.1f s vs expected scenario duration %.1f s' % (fspan, exp))
        if fspan < exp - 3.0:
            fail('recording truncated: floors.csv spans %.1f s but scenario lasts %.1f s' % (fspan, exp))
    else:
        print('completeness: no meta.yaml / --expected-duration, duration check skipped')

    # ---- floors.csv
    print('--- floors.csv: %d rows ---' % len(rows))
    settle_end = max([float(r['t']) for r in rows if r['segment_type'] == 'settle'] + [gt_t[0]])
    print('settle (initial fly-in from spawn to scenario start pose) ends at t=%.2f s' % settle_end)
    ft = np.array([float(r['t']) for r in rows])
    if np.any(np.diff(ft) < 0):
        fail('floors.csv timestamps go backwards (%d times)' % int((np.diff(ft) < 0).sum()))
    prev = None
    for r in rows:
        f = int(r['true_floor'])
        if prev is not None and f != prev:
            print('floor change %d -> %d at t=%.2f s (segment %s)' % (prev, f, float(r['t']), r['segment_type']))
        prev = f
    print('first floor: %s, last floor: %s' % (rows[0]['true_floor'], rows[-1]['true_floor']))
    tr = [float(r['t']) for r in rows if int(r['in_transition'])]
    print('in_transition rows: %d' % len(tr))

    # ---- GT z plateaus: sample z when not in transition and at rest on a floor
    tf_t = np.array([float(r['t']) for r in rows])
    tf_f = np.array([int(r['true_floor']) for r in rows])
    tf_in = np.array([int(r['in_transition']) for r in rows])
    idx = np.clip(np.searchsorted(tf_t, gt_t) - 1, 0, len(tf_t) - 1)
    g_floor, g_in = tf_f[idx], tf_in[idx]
    print('--- GT z plateaus (not in transition) vs floor z + %.1f ---' % SENSOR_H)
    for f in sorted(set(g_floor.tolist())):
        m = (g_floor == f) & (g_in == 0)
        # exclude startup settle where the rig flies to its start pose
        m &= gt_t > settle_end + 0.5
        if not m.any():
            continue
        z = gt_z[m]
        exp = FLOOR_Z[f] + SENSOR_H
        # in "not in transition" the floor flag flips only after motion ends, so use robust median
        print('floor %d: median z %.4f (expected %.3f, err %.4f), 1-99%% [%.3f, %.3f], n=%d  %s' % (
            f, np.median(z), exp, np.median(z) - exp, *np.percentile(z, [1, 99]), m.sum(),
            'OK' if abs(np.median(z) - exp) <= 0.05 else 'FAIL'))
        if abs(np.median(z) - exp) > 0.05:
            fail('floor %d GT z plateau median %.4f differs from %.3f by >0.05 m' % (f, np.median(z), exp))
    # strict check: wherever GT is stationary, z must sit at some floor plateau
    _, ui = np.unique(gt_t, return_index=True)
    zv = np.zeros_like(gt_z)
    zv[ui] = np.abs(np.gradient(gt_z[ui], gt_t[ui]))
    still = zv < 0.01
    still &= gt_t > settle_end + 0.5
    still &= (g_in == 0)  # stairs/elevator motion has momentary z-velocity zero-crossings
    dev = np.min(np.abs(gt_z[still, None] - (np.array(FLOOR_Z) + SENSOR_H)[None, :]), axis=1)
    print('stationary-z samples: %d, max |z - nearest plateau| = %.4f m (%s)' % (
        still.sum(), dev.max(), 'OK' if dev.max() <= 0.05 else 'FAIL'))
    if still.any() and dev.max() > 0.05:
        fail('stationary GT z deviates %.4f m (>0.05) from nearest floor plateau' % dev.max())

    # ---- barometer
    bt, bp = np.array(baro_t), np.array(baro_p)
    print('--- barometer ---')
    print('samples %d, pressure range [%.2f, %.2f] Pa' % (len(bp), bp.min(), bp.max()))
    t0 = bt[0]
    p0 = bp[bt < t0 + 2.0].mean()
    alt = 44330.0 * (1.0 - (bp / p0) ** (1.0 / 5.255))
    gz = np.interp(bt, gt_t, gt_z)
    inside = (bt >= gt_t[0]) & (bt <= gt_t[-1])
    ref_m = inside & (bt < max(t0, gt_t[0]) + 2.0)
    # Reference both to the first 2 s of the recorded baro data (GT mean over the same window)
    # rig sits at its spawn pose (GT z = first row) before motion starts, so that is the reference
    gz0 = gt_z[0]
    err = (alt - (gz - gz0))[inside]
    print('p0 (first 2 s mean) %.2f Pa; GT z ref %.3f' % (p0, gz0))
    print('altitude-vs-GT-z error: RMS %.4f m, max |err| %.4f m (n=%d)' % (
        np.sqrt(np.mean(err ** 2)), np.abs(err).max(), len(err)))
    bi = np.clip(np.searchsorted(tf_t, bt) - 1, 0, len(tf_t) - 1)
    bfl, bin_ = tf_f[bi], tf_in[bi]
    for f in sorted(set(bfl.tolist())):
        m = inside & (bfl == f) & (bin_ == 0) & (bt > settle_end + 0.5)
        if m.any():
            print('floor %d plateau: baro alt mean %.3f m vs GT mean %.3f m (diff %.3f), n=%d' % (
                f, alt[m].mean(), (gz - gz0)[m].mean(), alt[m].mean() - (gz - gz0)[m].mean(), m.sum()))

    # ---- IMU
    it, ia, iw = np.array(imu_t), np.array(imu_a), np.array(imu_w)
    an = np.linalg.norm(ia, axis=1)
    wn = np.linalg.norm(iw, axis=1)
    print('--- IMU ---')
    print('samples %d, rate %.1f Hz' % (len(it), (len(it) - 1) / (it[-1] - it[0])))
    print('max |accel| %.2f m/s^2, count |a|>30: %d, count |a|>20: %d' % (an.max(), (an > 30).sum(), (an > 20).sum()))
    print('accel mean |a| %.2f; max gyro |w| %.3f rad/s' % (an.mean(), wn.max()))
    post = it > settle_end + 0.5
    print('AFTER settle (t > %.2f): max |accel| %.2f, count |a|>30: %d, max gyro %.3f' % (
        settle_end + 0.5, an[post].max(), (an[post] > 30).sum(), wn[post].max()))
    # strict: the whole bag (including the settle/soft-start phase) must be spike free
    if (an > 30).any():
        fail('IMU |a| > 30 m/s^2 somewhere in the bag: %d samples, first at t=%.3f, max %.1f (settle ends t=%.2f)' % (
            (an > 30).sum(), it[an > 30][0], an.max(), settle_end))
        print('first spikes:')
        for k in np.where(an > 30)[0][:5]:
            print('  spike t=%.3f |a|=%.1f' % (it[k], an[k]))

    print('RESULT: %s' % ('FAIL (%d problems)' % len(FAILS) if FAILS else 'PASS'))
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
