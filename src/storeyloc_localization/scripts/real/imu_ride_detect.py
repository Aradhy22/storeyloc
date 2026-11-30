#!/usr/bin/env python3
"""Phase 5 T2 prototype: detect elevator rides and their height change from the IMU alone (no barometer).
Attitude: complementary filter (gyro integration + slow correction toward the measured gravity direction), so a tilted or
hand-held sensor works. Vertical acceleration in the world frame, low-passed. A ride = a vertical-acceleration pulse followed
by an opposite pulse while the sensor is otherwise calm; height = double integral between the two rest states, with the
velocity forced to zero at both ends (zero-velocity update) and the accelerometer bias taken from the rest before the ride.
usage: imu_ride_detect.py <ros2_bag_dir> [--topic /imu] [--json out.json]   (Python with `rosbags`, `numpy`)"""
import argparse, json
import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

G = 9.80665


def read_imu(bag, topic):
    ts = get_typestore(Stores.ROS2_JAZZY)
    t, a, w = [], [], []
    with Reader(bag) as r:
        cons = [c for c in r.connections if c.topic == topic]
        for c, _, raw in r.messages(connections=cons):
            m = ts.deserialize_cdr(raw, c.msgtype)
            t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            la, av = m.linear_acceleration, m.angular_velocity
            a.append([la.x, la.y, la.z]); w.append([av.x, av.y, av.z])
    return np.array(t), np.array(a), np.array(w)


def rot_from_gravity(g):
    """Rotation R (body -> world) whose world z is opposite to... i.e. R @ g_body = [0, 0, |g|]."""
    z = g / np.linalg.norm(g)
    x = np.cross([0, 1, 0], z); x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0, 0])
    y = np.cross(z, x)
    return np.vstack([x, y, z])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def vertical_accel(t, a, w, k_corr=0.02, init_s=1.0):
    n0 = max(10, int(np.searchsorted(t, t[0] + init_s)))
    R = rot_from_gravity(a[:n0].mean(0))
    az = np.zeros(len(t))
    for i in range(len(t)):
        dt = 0.0 if i == 0 else min(0.05, t[i] - t[i - 1])
        th = w[i] * dt
        ang = np.linalg.norm(th)
        if ang > 1e-12:   # Rodrigues: R <- R * exp(th)
            K = skew(th / ang)
            R = R @ (np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K)
        aw = R @ a[i]
        na = np.linalg.norm(a[i])
        if abs(na - G) < 0.6:   # slow tilt correction toward gravity when not accelerating hard
            gw = aw / np.linalg.norm(aw)
            axis = np.cross(gw, [0, 0, 1.0]); s = np.linalg.norm(axis)
            if s > 1e-9:
                corr = k_corr * np.arcsin(min(1.0, s))
                K = skew(axis / s)
                R = (np.eye(3) + np.sin(corr) * K + (1 - np.cos(corr)) * K @ K) @ R
        az[i] = (R @ a[i])[2] - G
    return az


def smooth(x, t, win_s):
    dt = np.median(np.diff(t)); n = max(1, int(round(win_s / dt)))
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def detect(t, a, w, pulse=0.12, min_pulse_s=0.5, max_ride_s=40.0, calm_gyro=0.35, min_dz=1.5):
    az = vertical_accel(t, a, w)
    azl = smooth(az, t, 0.5)
    gyro = smooth(np.linalg.norm(w, axis=1), t, 1.0)
    acc_hf = smooth(np.abs(az - azl), t, 1.0)          # high-frequency vertical energy (walking ~ large)
    calm = gyro < calm_gyro   # rotation only: the vertical high-frequency energy is large in the sim rig and in hand-held data
    # pulses: contiguous runs of |azl| > pulse, calm, long enough
    sign = np.where(azl > pulse, 1, np.where(azl < -pulse, -1, 0)) * calm
    pulses, i = [], 0
    while i < len(t):
        if sign[i] != 0:
            j = i
            while j < len(t) and sign[j] == sign[i]:
                j += 1
            if t[j - 1] - t[i] >= min_pulse_s:
                sg = int(sign[i]); a0, a1 = i, j - 1
                lo = max(0.05, 0.35 * float(np.max(sg * azl[i:j])))   # hysteresis edge relative to the pulse's own peak
                n_max = int(3.0 / float(np.median(np.diff(t))))        # grow at most 3 s on each side
                while a0 > 0 and i - a0 < n_max and sg * azl[a0 - 1] > lo:
                    a0 -= 1
                while a1 < len(t) - 1 and a1 - (j - 1) < n_max and sg * azl[a1 + 1] > lo:
                    a1 += 1
                pulses.append((t[a0], t[a1], sg, a0, a1))
            i = j
        else:
            i += 1
    # merge same-sign pulses separated by short gaps (a pulse that flickers around the threshold)
    merged = []
    for p in pulses:
        if merged and merged[-1][2] == p[2] and p[0] - merged[-1][1] < 1.5:
            q = merged[-1]; merged[-1] = (q[0], p[1], q[2], q[3], p[4])
        else:
            merged.append(p)
    pulses = merged
    quiet = np.abs(azl) < 0.04

    def settle_back(i, max_s=6.0):   # last index before i with >= 0.8 s of quiet acceleration (ride start)
        lim = np.searchsorted(t, t[i] - max_s); run = 0; n = int(0.8 / np.median(np.diff(t)))
        for j in range(i, lim, -1):
            run = run + 1 if quiet[j] else 0
            if run >= n:
                return j + n
        return lim

    def settle_fwd(i, max_s=10.0):   # first index after i with >= 0.8 s of quiet acceleration (ride end)
        lim = min(len(t) - 1, np.searchsorted(t, t[i] + max_s)); run = 0; n = int(0.8 / np.median(np.diff(t)))
        for j in range(i, lim):
            run = run + 1 if quiet[j] else 0
            if run >= n:
                return j - n
        return lim

    dtm = float(np.median(np.diff(t)))
    impulse = [float(np.sum(azl[p[3]:p[4] + 1]) * dtm) for p in pulses]   # signed velocity change of each pulse [m/s]
    rides, k, rejected = [], 0, []
    while k < len(pulses):
        p = pulses[k]
        # the end pulse is the next opposite-sign pulse; the start is the CLOSEST same-sign pulse before it (stray pulses from
        # walking start/stop before the ride are skipped)
        m = k + 1
        while m < len(pulses) and pulses[m][2] == p[2] and pulses[m][0] - p[1] < max_ride_s:
            m += 1
        if not (m < len(pulses) and pulses[m][2] == -p[2]):
            k += 1
            continue
        s = m - 1
        while s > k and abs(impulse[s]) < 0.4 * abs(impulse[m]):   # walk back to the start pulse that matches the stop pulse
            s -= 1
        p, q = pulses[s], pulses[m]
        ratio = abs(impulse[s]) / max(1e-6, abs(impulse[m]))
        calm_ride = bool(np.mean(gyro[p[3]:q[4] + 1] < calm_gyro) >= 0.7)   # a person may turn inside the cabin
        calm_frac = float(np.mean(gyro[p[3]:q[4] + 1] < calm_gyro))
        if not (q[0] - p[1] <= max_ride_s and 0.4 <= ratio <= 2.5 and calm_ride):
            rejected.append({"t0": round(float(p[0]), 1), "t1": round(float(q[1]), 1), "ratio": round(ratio, 2),
                             "calm_frac": round(calm_frac, 2), "gap_s": round(float(q[0] - p[1]), 1)})
        if q[0] - p[1] <= max_ride_s and 0.4 <= ratio <= 2.5 and calm_ride:
            i0 = settle_back(p[3]); i1 = settle_fwd(q[4])
            ib = int(np.searchsorted(t, t[i0] - 2.0))
            bias = az[ib:i0].mean() if i0 - ib > 20 else 0.0
            seg_t, seg_a = t[i0:i1 + 1], az[i0:i1 + 1] - bias
            dt = np.diff(seg_t, prepend=seg_t[0])
            v = np.cumsum(seg_a * dt)
            v = v - np.linspace(0, v[-1], len(v))   # zero velocity at both rest states
            dz = float(np.sum(v * dt))
            if abs(dz) >= min_dz:
                rides.append({"t0": round(float(t[i0]), 2), "t1": round(float(t[i1]), 2), "dz_m": round(dz, 3),
                              "peak_acc": round(float(np.max(np.abs(azl[i0:i1 + 1]))), 3), "impulse_ratio": round(ratio, 2)})
                k = m + 1
                continue
        k = m if m > k else k + 1   # the stop pulse may start the next ride
    return rides, {"n_pulses": len(pulses), "rejected": rejected}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("bag"); ap.add_argument("--topic", default="/imu"); ap.add_argument("--json")
    a = ap.parse_args()
    t, acc, gyr = read_imu(a.bag, a.topic)
    rides, info = detect(t, acc, gyr)
    t0 = t[0]
    for r in rides:
        print(f"ride {r['t0'] - t0:8.2f}-{r['t1'] - t0:8.2f} s  dz {r['dz_m']:+7.3f} m  peak {r['peak_acc']:.2f} m/s^2")
    print(f"{len(rides)} rides, sum dz {sum(r['dz_m'] for r in rides):+.3f} m, pulses {info['n_pulses']}, duration {t[-1] - t0:.1f} s")
    if a.json:
        json.dump({"bag": a.bag, "t_first": float(t0), "rides": rides, **info}, open(a.json, "w"), indent=1)
