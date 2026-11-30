#!/usr/bin/env python3
"""Phase 5 T1: inventory of the Elevator-LIO ROS 1 bags (topics, counts, rates, durations, IMU units, LiDAR scan size).
usage: elio_inventory.py <dataset_dir> [<out.json>]   (run with a Python that has `rosbags` and `numpy`, e.g. data/real_tools_venv)"""
import glob, json, os, sys
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg


def typestore_for(reader):
    ts = get_typestore(Stores.ROS1_NOETIC)
    add = {}
    for c in reader.connections:
        if c.msgtype not in ts.types and c.msgdef:
            add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, 'data') else c.msgdef, c.msgtype))
    if add:
        ts.register(add)
    return ts


def inventory(path):
    out = {"bag": os.path.basename(path), "size_gb": round(os.path.getsize(path) / 1e9, 3)}
    with Reader(path) as r:
        ts = typestore_for(r)
        out["duration_s"] = round((r.end_time - r.start_time) / 1e9, 2)
        topics = {}
        for c in r.connections:
            t = topics.setdefault(c.topic, {"type": c.msgtype, "count": 0})
            t["count"] += c.msgcount
        for t in topics.values():
            t["rate_hz"] = round(t["count"] / max(out["duration_s"], 1e-9), 2)
        out["topics"] = topics
        imu = [c for c in r.connections if c.msgtype.endswith("Imu")]
        if imu:
            acc, gyr = [], []
            for k, (c, ts_, raw) in enumerate(r.messages(connections=imu)):
                m = ts.deserialize_ros1(raw, c.msgtype)
                a = m.linear_acceleration; w = m.angular_velocity
                acc.append([a.x, a.y, a.z]); gyr.append([w.x, w.y, w.z])
                if k >= 399:
                    break
            acc = np.array(acc); n = np.linalg.norm(acc, axis=1)
            out["imu_first400"] = {"acc_norm_mean": round(float(n.mean()), 4), "acc_norm_std": round(float(n.std()), 4),
                                   "acc_mean_xyz": [round(float(x), 4) for x in acc.mean(0)],
                                   "units_guess": "g" if 0.8 < n.mean() < 1.2 else ("m/s^2" if 8.8 < n.mean() < 10.8 else "?"),
                                   "gyro_norm_mean": round(float(np.linalg.norm(np.array(gyr), axis=1).mean()), 5)}
        lid = [c for c in r.connections if "CustomMsg" in c.msgtype or c.msgtype.endswith("PointCloud2")]
        if lid:
            npts, lines = [], set()
            for k, (c, ts_, raw) in enumerate(r.messages(connections=lid)):
                m = ts.deserialize_ros1(raw, c.msgtype)
                if hasattr(m, "point_num"):
                    npts.append(int(m.point_num))
                    if k < 3:
                        lines |= {int(p.line) for p in m.points[:2000]}
                else:
                    npts.append(int(m.width * m.height))
                if k >= 29:
                    break
            out["lidar_first30"] = {"points_per_msg_mean": int(np.mean(npts)), "lines_seen": sorted(lines)}
    return out


if __name__ == "__main__":
    d = sys.argv[1]
    res = [inventory(p) for p in sorted(glob.glob(os.path.join(d, "*.bag")))]
    for x in res:
        tps = ", ".join(f"{k} {v['count']} ({v['rate_hz']} Hz)" for k, v in x["topics"].items())
        imu = x.get("imu_first400", {})
        print(f"{x['bag']:16s} {x['size_gb']:6.2f} GB {x['duration_s']:8.1f} s | IMU |a| {imu.get('acc_norm_mean')} ({imu.get('units_guess')}) "
              f"| pts/scan {x.get('lidar_first30', {}).get('points_per_msg_mean')} | {tps}", flush=True)
    if len(sys.argv) > 2:
        json.dump(res, open(sys.argv[2], "w"), indent=1)
