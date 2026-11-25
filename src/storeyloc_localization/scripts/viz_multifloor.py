#!/usr/bin/env python3
"""RViz replay of a recorded Phase 3 multi-floor localization run (display only; never feeds the localizer).

Reads RESULTS from a run dir (poses_floor.csv, belief.csv, events.log, zones.yaml) and the recording's
groundtruth.tum + floors.csv, and replays them by wall clock in frame 'building' (floors stacked in world z).

Topics (all frame 'building'):
  /viz/map_floor{0,1,2}  per-floor map, latched PointCloud2, ceiling dropped (colour each display in RViz)
  /viz/gt_path           LINE_STRIP marker, ground truth up to replay time (red)
  /viz/est_path          LINE_LIST marker, estimate mapped to world with each floor's T_world_floor (green); broken at gaps
  /viz/robot             MarkerArray: estimate arrow (green) + ground-truth sphere (red)
  /viz/status            TEXT marker: time, committed floor/state, true floor, error, last coordinator event
  /viz/zones             MarkerArray: translucent elevator (blue) / stairs (orange) boxes
Ground truth is used for display only.

usage: viz_multifloor.py <run_dir> <recording_dir> [--rate 4] [--start SEC] [--maps_dir data/maps --map_prefix p3_s06b] [--no_loop]
"""
import argparse
import bisect
import csv
import json
import os
import time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from scipy.spatial.transform import Rotation as Rot

FRAME = 'building'
FLOOR_ZMAX = 2.2  # floor-frame z above which map points are dropped from the display (ceiling)


def read_pcd_xyz(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode().strip()
            if line.startswith('DATA'):
                assert line.split()[1] == 'binary', 'only binary PCD supported'
                break
            k, *v = line.split()
            hdr[k] = v
        fields = hdr['FIELDS']
        sizes = [int(s) for s in hdr['SIZE']]
        assert all(s == 4 for s in sizes) and fields[:3] == ['x', 'y', 'z']
        n = int(hdr['POINTS'][0])
        return np.frombuffer(f.read(n * len(fields) * 4), dtype='<f4').reshape(n, len(fields))[:, :3].copy()


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def pt(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def mk(ns, id_, type_, **kw):
    m = Marker()
    m.header.frame_id = FRAME
    m.ns, m.id, m.type, m.action = ns, id_, type_, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def color(m, r, g, b, a=1.0):
    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a


class Viz(Node):
    def __init__(self, a):
        super().__init__('viz_multifloor')
        self.a = a
        self.pub_clock = self.create_publisher(Clock, '/clock', 10) if a.clock else None
        # floor registrations
        self.T = [np.loadtxt(f'{a.maps_dir}/{a.map_prefix}_floor{k}_T_world_floor.txt') for k in range(3)]
        # maps
        for k in range(3):
            pts = read_pcd_xyz(f'{a.maps_dir}/{a.map_prefix}_floor{k}_floorframe.pcd')
            pts = pts[pts[:, 2] < FLOOR_ZMAX]
            w = (np.c_[pts, np.ones(len(pts))] @ self.T[k].T)[:, :3].astype('<f4')
            m = PointCloud2()
            m.header.frame_id = FRAME
            m.height, m.width = 1, len(w)
            m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
            m.point_step, m.row_step, m.is_dense = 12, 12 * len(w), True
            m.data = w.tobytes()
            pub = self.create_publisher(PointCloud2, f'/viz/map_floor{k}', latched())
            pub.publish(m)
            setattr(self, f'_mappub{k}', pub)  # keep alive
            self.get_logger().info(f'floor {k} map: {len(w)} points')
        # ground truth (world frame already) and floors
        gt = np.loadtxt(f'{a.rec}/groundtruth.tum')
        self.gt_t, self.gt_xyz, self.gt_q = gt[:, 0], gt[:, 1:4], gt[:, 4:8]
        fl = read_csv(f'{a.rec}/floors.csv')
        self.fl_t = np.array([float(r['t']) for r in fl])
        self.fl_true = [int(r['true_floor']) for r in fl]
        self.fl_trans = [int(r['in_transition']) for r in fl]
        # estimate: floor-frame pose -> world
        pr = read_csv(f'{a.run}/poses_floor.csv')
        self.p_t = np.array([float(r['stamp']) for r in pr])
        self.p_floor = np.array([int(r['floor']) for r in pr])
        xyz = np.array([[float(r['x']), float(r['y']), float(r['z'])] for r in pr])
        q = np.array([[float(r['qx']), float(r['qy']), float(r['qz']), float(r['qw'])] for r in pr])
        self.p_xyz = np.zeros_like(xyz)
        self.p_rot = np.zeros((len(pr), 3, 3))
        for k in range(3):
            s = self.p_floor == k
            if s.any():
                self.p_xyz[s] = (np.c_[xyz[s], np.ones(s.sum())] @ self.T[k].T)[:, :3]
                self.p_rot[s] = self.T[k][:3, :3] @ Rot.from_quat(q[s]).as_matrix()
        # belief
        br = read_csv(f'{a.run}/belief.csv')
        self.b_t = [float(r['stamp']) for r in br]
        self.b = [(int(r['floor']), r['state'], r['kind']) for r in br]
        # events
        self.ev_t, self.ev = [], []
        with open(f'{a.run}/events.log') as f:
            for line in f:
                parts = line.strip().split(' ', 2)
                if len(parts) < 3:
                    continue
                try:
                    j = json.loads(parts[2])
                except ValueError:
                    continue
                if parts[1] == 'floor_belief':
                    txt = f"floor_belief {j.get('from')}->{j.get('to')} {j.get('kind')}"
                else:
                    txt = f"{j.get('type')}: {j.get('text', '')}"
                self.ev_t.append(float(parts[0])); self.ev.append(txt)
        self.zones = self.load_zones()
        # pre-subsample GT to ~10 Hz for drawing
        step = max(1, int(round(0.1 / max(np.median(np.diff(self.gt_t)), 1e-3))))
        self.gt_draw_idx = np.arange(0, len(self.gt_t), step)
        # est segments: consecutive poses are connected unless gap > 0.5 s or floor change
        gap = (np.diff(self.p_t) > a.gap) | (np.diff(self.p_floor) != 0)
        self.seg_ok = ~gap

        self.t0 = a.start if a.start is not None else float(self.p_t[0])
        self.t_end = float(self.p_t[-1])
        self.wall0 = time.time()
        self.loops = 0
        self.mpub = {n: self.create_publisher(t, f'/viz/{n}', 10) for n, t in
                     [('gt_path', Marker), ('est_path', Marker), ('robot', MarkerArray),
                      ('status', Marker), ('zones', MarkerArray)]}
        self.create_timer(1.0 / 10.0, self.tick)
        self.get_logger().info(
            f'replay {self.t0:.1f}..{self.t_end:.1f} s at {a.rate}x; {len(self.p_t)} poses, {len(self.ev)} events, {len(self.zones)} zones')

    def load_zones(self):
        zf = f'{self.a.run}/zones.yaml'
        if not os.path.exists(zf):
            return []
        z = yaml.safe_load(open(zf))
        h = z.get('floor_heights', [0, 0, 0])
        out = []
        for zn in z.get('zones', []):
            poly = np.array(zn['polygon'], float)
            k = int(zn['frame'])
            lo, hi = poly.min(0), poly.max(0)
            c = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, FLOOR_ZMAX / 2, 1.0])
            cw = self.T[k] @ c
            yaw = np.arctan2(self.T[k][1, 0], self.T[k][0, 0])
            out.append((zn['name'], zn['kind'], cw[:3], yaw, (hi[0] - lo[0], hi[1] - lo[1], FLOOR_ZMAX)))
        return out

    def replay_time(self):
        el = (time.time() - self.wall0) * self.a.rate
        span = self.t_end - self.t0
        if el > span:
            if not self.a.loop:
                return self.t_end
            if int(el // (span + 2.0)) != self.loops:
                self.loops = int(el // (span + 2.0))
            el = el % (span + 2.0)
            el = min(el, span)
        return self.t0 + el

    def at(self, tarr, t):
        return bisect.bisect_right(tarr, t) - 1

    def tick(self):
        t = self.replay_time()
        stamp = self.get_clock().now().to_msg()
        if self.pub_clock:
            c = Clock(); c.clock.sec = int(t); c.clock.nanosec = int((t % 1) * 1e9)
            self.pub_clock.publish(c)
        # GT path up to t
        gi = self.at(self.gt_t, t)
        gm = mk('gt', 0, Marker.LINE_STRIP)
        gm.scale.x = 0.08
        color(gm, 0.94, 0.16, 0.16)
        if gi >= 0:
            gm.points = [pt(p) for p in self.gt_xyz[self.gt_draw_idx[self.gt_draw_idx <= gi]]]
        self.mpub['gt_path'].publish(gm)
        # estimated path up to t, broken at gaps
        pi = self.at(self.p_t, t)
        em = mk('est', 0, Marker.LINE_LIST)
        em.scale.x = 0.06
        color(em, 0.0, 1.0, 0.31)
        if pi >= 1:
            ok = np.nonzero(self.seg_ok[:pi])[0]
            ok = ok[::2] if len(ok) > 6000 else ok
            for i in ok:
                em.points.append(pt(self.p_xyz[i])); em.points.append(pt(self.p_xyz[i + 1]))
        self.mpub['est_path'].publish(em)
        # current estimate valid only if recent
        est_valid = pi >= 0 and (t - self.p_t[pi]) <= self.a.gap
        g = None
        if gi >= 0 and gi + 1 < len(self.gt_t):
            w = (t - self.gt_t[gi]) / (self.gt_t[gi + 1] - self.gt_t[gi])
            g = (1 - w) * self.gt_xyz[gi] + w * self.gt_xyz[gi + 1]
        arr = MarkerArray()
        if est_valid:
            r = Rot.from_matrix(self.p_rot[pi]).as_quat()
            m = mk('robot', 0, Marker.ARROW)
            m.pose.position = pt(self.p_xyz[pi] + [0, 0, 0.3])
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, r)
            m.scale.x, m.scale.y, m.scale.z = 1.2, 0.25, 0.25
            color(m, 0.0, 1.0, 0.31)
            arr.markers.append(m)
        else:
            m = mk('robot', 0, Marker.ARROW); m.action = Marker.DELETE; arr.markers.append(m)
        if g is not None:
            m = mk('robot', 1, Marker.SPHERE)
            m.pose.position = pt(g + [0, 0, 0.3])
            m.scale.x = m.scale.y = m.scale.z = 0.4
            color(m, 0.94, 0.16, 0.16)
            arr.markers.append(m)
        self.mpub['robot'].publish(arr)
        # status text
        bi = self.at(self.b_t, t)
        if bi >= 0:
            bf, st, kind = self.b[bi]
            bs = f'committed floor {bf}  {st}' + (f' ({kind})' if kind != 'none' else '')
        else:
            bs = 'no belief yet'
        fi = self.at(self.fl_t, t)
        tf = f'true floor {self.fl_true[fi]}' + (' (in transition)' if self.fl_trans[fi] else '') if fi >= 0 else 'true floor ?'
        if est_valid and g is not None:
            err = f'error {100 * float(np.linalg.norm(self.p_xyz[pi] - g)):.1f} cm'
        else:
            err = 'error n/a (no pose)'
        ei = self.at(self.ev_t, t)
        ev = self.ev[ei][:90] if ei >= 0 else '-'
        tm = mk('status', 0, Marker.TEXT_VIEW_FACING)
        pos = g if g is not None else (self.p_xyz[max(pi, 0)])
        tm.pose.position = pt(pos + [0, 0, 3.0])
        tm.scale.z = 0.7
        color(tm, 1.0, 1.0, 1.0)
        tm.text = f't={t:.1f}s  {bs}\n{tf}\n{err}\nlast event: {ev}'
        self.mpub['status'].publish(tm)
        # zones
        za = MarkerArray()
        for i, (name, kind, c, yaw, size) in enumerate(self.zones):
            m = mk('zones', i, Marker.CUBE)
            m.pose.position = pt(c)
            m.pose.orientation.z, m.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            m.scale.x, m.scale.y, m.scale.z = map(float, size)
            if kind == 'elevator':
                color(m, 0.2, 0.4, 1.0, 0.25)
            else:
                color(m, 1.0, 0.6, 0.1, 0.25)
            za.markers.append(m)
        self.mpub['zones'].publish(za)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run'); ap.add_argument('rec')
    ap.add_argument('--rate', type=float, default=4.0, help='replay speed vs wall clock (default 4x)')
    ap.add_argument('--start', type=float, default=None, help='sim time to start at (default: first pose)')
    ap.add_argument('--no_loop', dest='loop', action='store_false', help='stop at the end instead of looping')
    ap.add_argument('--clock', action='store_true', help='also publish /clock')
    ap.add_argument('--gap', type=float, default=0.5, help='break the estimated path where poses are further apart than this (s)')
    ap.add_argument('--maps_dir', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../data/maps'))
    ap.add_argument('--map_prefix', default='p3_s06b')
    a, ros_args = ap.parse_known_args()
    a.maps_dir = os.path.abspath(a.maps_dir)
    rclpy.init(args=ros_args)
    n = Viz(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
