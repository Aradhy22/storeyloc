#!/usr/bin/env python3
"""Parametric multi-floor building generator for Gazebo Harmonic (offline tool).

Usage:  generate_building.py SPEC.yaml OUT_DIR

Writes OUT_DIR/world.sdf, OUT_DIR/building.json and OUT_DIR/textures/*.png.
Only needs Python 3, numpy, Pillow and PyYAML.

Coordinates: footprint centred on the origin (x in [-fx/2, fx/2], y in
[-fy/2, fy/2]); floor i has its walkable surface at z = i * floor_height.
"""
import argparse
import copy
import json
import math
import os

import numpy as np
import yaml
from PIL import Image, ImageDraw

DEFAULTS = {
    "name": "building",
    "seed": 42,
    "num_floors": 3,
    "floor_height": 3.5,
    "footprint": [40.0, 25.0],
    "wall_thickness": 0.2,
    "identical_floors": True,
    "ramp": {"enabled": False, "angle_deg": 14.0, "width": 2.0},
    "featureless_corridor": {"enabled": True, "floor": 0, "x_range": [3.0, 19.0]},
    "stairs": {"riser": 0.175, "tread": 0.28, "lane_width": 1.0},
    "elevator": {"shaft_size": 2.0},
    "furniture": {"min_per_room": 2, "max_per_room": 5},
}

SLAB = 0.2          # slab thickness
CORR_HALF = 1.5     # corridor wall centre-line offset from y = 0
DOOR_H = 2.2
DOOR_W = 1.0
MAX_PIECE = 3.0     # wall pieces are split so one texture tile covers <= 3 m
TEX_SIZE = 512
RETRO_WALL, RETRO_FURN, RETRO_FLOOR = 200.0, 100.0, 50.0


def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


# --------------------------------------------------------------------------
# Textures
# --------------------------------------------------------------------------
def fbm(rng, size, octaves=5, base=4):
    acc = np.zeros((size, size), np.float32)
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        n = base * 2 ** o
        g = (rng.random((n, n)) * 255).astype(np.uint8)
        im = Image.fromarray(g).resize((size, size), Image.BICUBIC)
        acc += amp * np.asarray(im, np.float32) / 255.0
        tot += amp
        amp *= 0.55
    return acc / tot


def _finish(arr, rng, grain=7.0):
    arr = arr + rng.normal(0, grain, arr.shape)
    return Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), "RGB")


def rand_color(rng, lo=60, hi=220):
    return rng.integers(lo, hi, 3).astype(np.float32)


def tex_noise(rng, size=TEX_SIZE):
    c1, c2 = rand_color(rng), rand_color(rng)
    f = fbm(rng, size, 6, 3)[..., None]
    return _finish(c1 * (1 - f) + c2 * f, rng, 9.0)


def tex_brick(rng, size=TEX_SIZE):
    bh, bw, mortar = 32, 64, 3
    base = rand_color(rng, 90, 200) * np.array([1.0, 0.55, 0.45]) + 30
    arr = np.zeros((size, size, 3), np.float32)
    arr[:] = rng.integers(170, 210)
    for r in range(size // bh):
        off = (bw // 2) if r % 2 else 0
        for c in range(-1, size // bw + 1):
            x0, y0 = c * bw + off, r * bh
            col = base * rng.uniform(0.7, 1.2, 3)
            xa, xb = max(x0 + mortar, 0), min(x0 + bw, size)
            if xb > xa:
                arr[y0 + mortar:y0 + bh, xa:xb] = col
    arr *= (0.75 + 0.5 * fbm(rng, size, 5, 6))[..., None]
    return _finish(arr, rng, 8.0)


def tex_tiles(rng, size=TEX_SIZE):
    ts, grout = 64, 3
    base = rand_color(rng, 100, 230)
    arr = np.full((size, size, 3), float(rng.integers(60, 120)), np.float32)
    for r in range(size // ts):
        for c in range(size // ts):
            col = base * rng.uniform(0.8, 1.15, 3)
            arr[r * ts + grout:(r + 1) * ts, c * ts + grout:(c + 1) * ts] = col
    arr *= (0.8 + 0.4 * fbm(rng, size, 4, 8))[..., None]
    img = _finish(arr, rng, 8.0)
    d = ImageDraw.Draw(img)
    for _ in range(40):  # speckles / stains
        x, y = rng.integers(0, size, 2)
        rr = int(rng.integers(2, 9))
        col = tuple(int(v) for v in rand_color(rng, 20, 160))
        d.ellipse([x - rr, y - rr, x + rr, y + rr], fill=col)
    return img


def tex_poster(rng, size=TEX_SIZE):
    bg = rand_color(rng, 120, 240)
    img = _finish(bg * (0.7 + 0.5 * fbm(rng, size, 4, 4))[..., None], rng, 6.0)
    d = ImageDraw.Draw(img)
    for _ in range(int(rng.integers(14, 26))):
        col = tuple(int(v) for v in rng.integers(0, 255, 3))
        x0, y0 = rng.integers(0, size - 40, 2)
        w, h = rng.integers(20, size // 2, 2)
        kind = int(rng.integers(0, 4))
        if kind == 0:
            d.rectangle([x0, y0, x0 + w, y0 + h], fill=col)
        elif kind == 1:
            d.ellipse([x0, y0, x0 + w, y0 + h], fill=col)
        elif kind == 2:
            d.line([x0, y0, x0 + w, y0 + h], fill=col, width=int(rng.integers(2, 10)))
        else:
            pts = [(int(x0 + rng.integers(0, w)), int(y0 + rng.integers(0, h))) for _ in range(3)]
            d.polygon(pts, fill=col)
    return img


def tex_wood(rng, size=TEX_SIZE):
    base = rand_color(rng, 80, 200) * np.array([1.0, 0.7, 0.45]) + 20
    g = (rng.random((size // 64, size)) * 255).astype(np.uint8)
    stripes = np.asarray(Image.fromarray(g).resize((size, size), Image.BICUBIC), np.float32) / 255.0
    f = (0.6 * stripes + 0.4 * fbm(rng, size, 4, 4))[..., None]
    return _finish(base * (0.6 + 0.8 * f), rng, 8.0)


WALL_GENS = [tex_brick, tex_poster, tex_tiles, tex_noise]


def make_texture_set(rng, outdir, prefix):
    """Generate textures for one floor style. Returns dict role -> filename."""
    order = list(rng.permutation(len(WALL_GENS)))
    files = {}

    def save(role, img):
        fn = "%s_%s.png" % (prefix, role)
        img.save(os.path.join(outdir, "textures", fn))
        files[role] = "textures/" + fn

    for k in range(4):
        save("wall%d" % k, WALL_GENS[order[k]](rng))
    save("floor", tex_tiles(rng) if rng.random() < 0.5 else tex_noise(rng))
    save("ceiling", tex_noise(rng))
    save("furn0", tex_wood(rng))
    save("furn1", tex_poster(rng))
    return files


# --------------------------------------------------------------------------
# SDF building blocks
# --------------------------------------------------------------------------
def f6(v):
    return " ".join("%.5g" % x for x in v)


class SdfLink:
    def __init__(self):
        self.parts = []
        self.n = 0

    def box(self, size, pos, yaw_pitch_roll=(0, 0, 0), mat=None, retro=0.0, tag="b"):
        """mat: ('tex', path) or ('flat', (r,g,b)). Pose = x y z roll pitch yaw."""
        r, p, y = yaw_pitch_roll[2], yaw_pitch_roll[1], yaw_pitch_roll[0]
        pose = f6([pos[0], pos[1], pos[2], r, p, y])
        if mat[0] == "tex":
            m = ("<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>"
                 "<pbr><metal><albedo_map>%s</albedo_map><metalness>0.0</metalness><roughness>1.0</roughness>"
                 "</metal></pbr></material>" % mat[1])
        else:
            c = mat[1]
            m = ("<material><ambient>%.3f %.3f %.3f 1</ambient><diffuse>%.3f %.3f %.3f 1</diffuse>"
                 "<specular>0 0 0 1</specular></material>" % (c + c))
        self.n += 1
        self.parts.append(
            '      <visual name="%s_%d"><pose>%s</pose><laser_retro>%g</laser_retro>'
            "<geometry><box><size>%s</size></box></geometry>%s</visual>"
            % (tag, self.n, pose, retro, f6(size), m))

    def xml(self, name):
        return '    <link name="%s">\n%s\n    </link>' % (name, "\n".join(self.parts))


def subtract_intervals(a0, a1, cuts):
    segs = [(a0, a1)]
    for c0, c1 in sorted(cuts):
        new = []
        for s0, s1 in segs:
            if c1 <= s0 or c0 >= s1:
                new.append((s0, s1))
                continue
            if c0 > s0:
                new.append((s0, c0))
            if c1 < s1:
                new.append((c1, s1))
        segs = new
    return segs


def split_pieces(s0, s1, breaks, maxlen=MAX_PIECE):
    pts = sorted({s0, s1} | {b for b in breaks if s0 < b < s1})
    out = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil((p1 - p0) / maxlen - 1e-9)))
        for k in range(n):
            out.append((p0 + (p1 - p0) * k / n, p0 + (p1 - p0) * (k + 1) / n))
    return out


# --------------------------------------------------------------------------
# Generator
# --------------------------------------------------------------------------
class Building:
    def __init__(self, spec, outdir):
        self.spec = spec
        self.outdir = outdir
        s = spec
        self.N = int(s["num_floors"])
        self.H = float(s["floor_height"])
        self.T = float(s["wall_thickness"])
        self.h = self.T / 2
        fx, fy = s["footprint"]
        self.X0, self.X1, self.Y0, self.Y1 = -fx / 2, fx / 2, -fy / 2, fy / 2
        self.seed = int(s["seed"])
        self.identical = bool(s["identical_floors"])
        fc = s["featureless_corridor"]
        self.fl_on = bool(fc["enabled"]) and 0 <= int(fc["floor"]) < self.N
        self.fl_floor = int(fc["floor"])
        self.fl_x = (float(fc["x_range"][0]), float(fc["x_range"][1]))
        self.fl_y = (-(CORR_HALF - self.h), CORR_HALF - self.h)
        self.ramp = s["ramp"]
        self.door_zones = []   # (floor-independent) xy of doors to keep furniture away from
        self.build_layout()

    # ---- layout --------------------------------------------------------
    def build_layout(self):
        st = self.spec["stairs"]
        h, T = self.h, self.T
        H = self.H
        n = max(2, int(round(H / st["riser"])))
        self.n_risers = n
        self.riser = H / n
        self.n1 = n // 2
        self.n2 = n - self.n1
        self.tread = float(st["tread"])
        lw = float(st["lane_width"])
        self.lane_w = lw
        self.st_y0 = CORR_HALF + h                    # stairwell inner south face
        self.st_y1 = self.st_y0 + 2 * lw              # inner north face
        self.st_x0 = self.X0 + h                      # inner west face
        self.flight_x0 = self.X0 + 1.4                # first step of flight 1 (entry platform before)
        self.landing_x = self.flight_x0 + (self.n1 - 1) * self.tread
        self.flight2_x_end = self.landing_x - (self.n2 - 1) * self.tread
        self.st_x1 = self.landing_x + 1.3             # inner east face
        self.st_door_x = self.X0 + 0.85
        # elevator shaft (inner), directly east of stairwell, sharing the south corridor wall
        ss = float(self.spec["elevator"]["shaft_size"])
        self.sh_x0 = self.st_x1 + T        # inner west face: stair east wall occupies [st_x1, st_x1+T]
        # Shaft west wall is the stair east wall, so shaft inner starts right after it.
        self.sh_x1 = self.sh_x0 + ss
        self.sh_y0 = self.st_y0
        self.sh_y1 = self.sh_y0 + ss
        self.sh_cx = (self.sh_x0 + self.sh_x1) / 2
        self.sh_cy = (self.sh_y0 + self.sh_y1) / 2
        # stair north wall y-line (centre) and shaft north wall must be flush
        self.core_n_y = max(self.st_y1, self.sh_y1) + h   # north wall centre line of the core
        self.div_x = self.sh_x1 + h                       # first divider (centre line)
        # rooms
        self.rooms = []
        fx = self.X1 - self.X0
        # Room A: behind the core
        ax0, ax1 = self.X0 + h, self.sh_x1
        ay0, ay1 = self.core_n_y + h, self.Y1 - h
        self.room_a = (ax0, ax1, ay0, ay1)
        self.room_a_door_y = (ay0 + ay1) / 2
        # north rooms
        nx_lo = self.div_x + h
        nx_hi = self.X1 - h
        n_n = max(1, int(round((nx_hi - nx_lo + 2 * h) / 8.0)))
        self.n_dividers = [self.div_x + k * (nx_hi + h - self.div_x) / n_n for k in range(1, n_n)]
        ramp_on = bool(self.ramp["enabled"])
        if ramp_on and len(self.n_dividers) >= 2:
            self.n_dividers = self.n_dividers[:-2]
        edges = [self.div_x] + self.n_dividers + [self.X1 - h + h]
        edges[-1] = self.X1
        self.north_rooms = []
        for a, b in zip(edges[:-1], edges[1:]):
            self.north_rooms.append((a + h, b - h, CORR_HALF + h, self.Y1 - h))
        # south rooms
        n_s = max(1, int(round(fx / 8.0)))
        self.s_dividers = [self.X0 + k * fx / n_s for k in range(1, n_s)]
        edges = [self.X0] + self.s_dividers + [self.X1]
        self.south_rooms = []
        for a, b in zip(edges[:-1], edges[1:]):
            self.south_rooms.append((a + h, b - h, self.Y0 + h, -(CORR_HALF + h)))
        # ramp geometry
        self.ramp_info = None
        if ramp_on:
            th = math.radians(float(self.ramp["angle_deg"]))
            run = H / math.tan(th)
            xb = self.X1 - 0.9
            yc = self.Y1 - h - 0.5 - float(self.ramp["width"]) / 2
            self.ramp_info = dict(angle=th, run=run, x_bottom=xb, x_top=xb - run, y_c=yc,
                                  width=float(self.ramp["width"]))

    # ---- helpers -------------------------------------------------------
    def zf(self, i):
        return i * self.H

    def in_flat(self, floor, cx, cy):
        return (self.fl_on and floor == self.fl_floor and self.fl_x[0] <= cx <= self.fl_x[1]
                and self.fl_y[0] - 1e-6 <= cy <= self.fl_y[1] + 1e-6)

    def wall_mat(self, tex, floor, cx, cy, flat):
        if flat:
            return ("flat", (0.72, 0.72, 0.70))
        k = (int(round(cx * 2)) * 7 + int(round(cy * 2)) * 13) % 4
        return ("tex", tex["wall%d" % k])

    def add_wall(self, link, tex, floor, axis, fixed, a0, a1, doors=(), flat_x=None):
        """Axis-aligned wall of one floor. axis 'x': runs along x at y=fixed."""
        z0 = self.zf(floor)
        z1 = self.zf(floor + 1) - SLAB
        T = self.T
        cuts = [(c - w / 2, c + w / 2) for c, w in doors]
        segs = subtract_intervals(a0, a1, cuts)
        flat_breaks = list(flat_x) if flat_x else []
        flat_active = bool(flat_x) and self.fl_on and floor == self.fl_floor

        def emit(p0, p1, zb, zt):
            L = p1 - p0
            c = (p0 + p1) / 2
            cx, cy = (c, fixed) if axis == "x" else (fixed, c)
            flat = flat_active and flat_x[0] - 1e-6 <= c <= flat_x[1] + 1e-6
            size = (L, T, zt - zb) if axis == "x" else (T, L, zt - zb)
            link.box(size, (cx, cy, (zb + zt) / 2), (0, 0, 0),
                     self.wall_mat(tex, floor, cx, cy, flat), RETRO_WALL, "wall")

        for s0, s1 in segs:
            for p0, p1 in split_pieces(s0, s1, flat_breaks):
                emit(p0, p1, z0, z1)
        for c, w in doors:
            for p0, p1 in split_pieces(c - w / 2, c + w / 2, flat_breaks):
                emit(p0, p1, z0 + DOOR_H, z1)

    def floor_plan_walls(self, link, tex, floor):
        h, T = self.h, self.T
        X0, X1, Y0, Y1 = self.X0, self.X1, self.Y0, self.Y1
        blocked_floor = self.fl_on and floor == self.fl_floor
        flat_x = self.fl_x if blocked_floor else None

        def door_ok(rect):
            if not blocked_floor:
                return True
            return not (rect[1] > self.fl_x[0] and rect[0] < self.fl_x[1])

        # outer walls
        self.add_wall(link, tex, floor, "x", Y1, X0 - h, X1 + h)
        self.add_wall(link, tex, floor, "x", Y0, X0 - h, X1 + h)
        self.add_wall(link, tex, floor, "y", X0, Y0 + h, Y1 - h)
        self.add_wall(link, tex, floor, "y", X1, Y0 + h, Y1 - h)
        # corridor north wall (y = +1.5): stair door, elevator door, room doors
        ndoors = [(self.st_door_x, 0.9), (self.sh_cx, 1.2)]
        for r in self.north_rooms:
            if door_ok(r):
                ndoors.append(((r[0] + r[1]) / 2, DOOR_W))
        self.add_wall(link, tex, floor, "x", CORR_HALF, X0 + h, X1 - h, ndoors, flat_x)
        sdoors = [((r[0] + r[1]) / 2, DOOR_W) for r in self.south_rooms if door_ok(r)]
        self.add_wall(link, tex, floor, "x", -CORR_HALF, X0 + h, X1 - h, sdoors, flat_x)
        # stairwell east wall / shaft west wall (shared)
        self.add_wall(link, tex, floor, "y", self.st_x1 + h, CORR_HALF + h, self.core_n_y - h)
        # core north wall (stair + shaft)
        self.add_wall(link, tex, floor, "x", self.core_n_y, X0 + h, self.sh_x1)
        # first divider (shaft east wall + room A east wall + first north room west wall)
        self.add_wall(link, tex, floor, "y", self.div_x, CORR_HALF + h, Y1 - h,
                      [(self.room_a_door_y, DOOR_W)])
        # north dividers
        for xd in self.n_dividers:
            self.add_wall(link, tex, floor, "y", xd, CORR_HALF + h, Y1 - h)
        # south dividers
        for xd in self.s_dividers:
            self.add_wall(link, tex, floor, "y", xd, Y0 + h, -CORR_HALF - h)

    # ---- slabs ---------------------------------------------------------
    def holes_for_slab(self, s):
        holes = []
        H = self.H
        if s <= self.N - 1:
            holes.append((self.sh_x0, self.sh_x1, self.sh_y0, self.sh_y1))
        if 1 <= s <= self.N - 1:
            lw = self.lane_w
            y_mid = self.st_y0 + lw
            holes.append((self.flight2_x_end, self.st_x1, y_mid, self.st_y1))
            holes.append((self.landing_x, self.st_x1, self.st_y0, self.st_y1))
            if self.ramp_info and s == 1:
                r = self.ramp_info
                holes.append((r["x_top"], r["x_bottom"], r["y_c"] - r["width"] / 2, r["y_c"] + r["width"] / 2))
        return holes

    def add_slab(self, link, tex, s):
        h = self.h
        holes = self.holes_for_slab(s)
        xs = {self.X0 - h, self.X1 + h}
        ys = {self.Y0 - h, self.Y1 + h}
        for x in np.arange(math.ceil(self.X0 / 5) * 5, self.X1, 5.0):
            xs.add(float(x))
        for y in np.arange(math.ceil(self.Y0 / 5) * 5, self.Y1, 5.0):
            ys.add(float(y))
        for hx0, hx1, hy0, hy1 in holes:
            xs |= {hx0, hx1}
            ys |= {hy0, hy1}
        if self.fl_on:
            xs |= set(self.fl_x)
            ys |= set(self.fl_y)
        xs = sorted(x for x in xs if self.X0 - h <= x <= self.X1 + h)
        ys = sorted(y for y in ys if self.Y0 - h <= y <= self.Y1 + h)
        z = self.zf(s)
        fl_idx_floor = min(s, self.N - 1)
        for x0, x1 in zip(xs[:-1], xs[1:]):
            for y0, y1 in zip(ys[:-1], ys[1:]):
                cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                if any(a < cx < b and c < cy < d for a, b, c, d in holes):
                    continue
                size = (x1 - x0, y1 - y0, SLAB / 2)
                # floor layer (top half) belongs to floor s
                flat_f = self.in_flat(s, cx, cy)
                mat = ("flat", (0.55, 0.55, 0.55)) if flat_f else ("tex", tex[min(s, self.N - 1)]["floor"])
                link.box(size, (cx, cy, z - SLAB / 4), (0, 0, 0), mat, RETRO_FLOOR, "floor%d" % s)
                # ceiling layer (bottom half) belongs to floor s-1
                cf = max(s - 1, 0)
                flat_c = self.in_flat(cf, cx, cy) and s >= 1
                mat = ("flat", (0.85, 0.85, 0.85)) if flat_c else ("tex", tex[cf]["ceiling"])
                link.box(size, (cx, cy, z - 3 * SLAB / 4), (0, 0, 0), mat, RETRO_FLOOR, "ceil%d" % s)
        if s == 0:  # elevator pit floor
            sx, sy = self.sh_x1 - self.sh_x0, self.sh_y1 - self.sh_y0
            link.box((sx, sy, 0.2), (self.sh_cx, self.sh_cy, -0.4), (0, 0, 0),
                     ("tex", tex[0]["floor"]), RETRO_FLOOR, "pit")

    # ---- stairs / ramp --------------------------------------------------
    def add_stairs(self, link, tex, p):
        z0 = self.zf(p)
        r, t, lw = self.riser, self.tread, self.lane_w
        mat = ("tex", tex[p]["floor"])
        yA = self.st_y0 + lw / 2
        yB = self.st_y0 + lw * 1.5
        for k in range(1, self.n1):  # flight 1, lane A, rising toward +x
            hgt = r * k
            link.box((t, lw, hgt), (self.flight_x0 + (k - 0.5) * t, yA, z0 + hgt / 2), (0, 0, 0),
                     mat, RETRO_FLOOR, "stepA")
        # landing
        lh = r * self.n1
        lx = (self.landing_x + self.st_x1) / 2
        link.box((self.st_x1 - self.landing_x, 2 * lw, lh),
                 (lx, self.st_y0 + lw, z0 + lh / 2), (0, 0, 0), mat, RETRO_FLOOR, "landing")
        for k in range(1, self.n2):  # flight 2, lane B, rising toward -x
            top = lh + r * k
            link.box((t, lw, top), (self.landing_x - (k - 0.5) * t, yB, z0 + top / 2), (0, 0, 0),
                     mat, RETRO_FLOOR, "stepB")

    def add_ramp(self, link, tex):
        r = self.ramp_info
        th, H = r["angle"], self.H
        length = math.hypot(r["run"], H)
        xm = (r["x_bottom"] + r["x_top"]) / 2
        zm = H / 2
        # top surface through (x_bottom, 0)-(x_top, H); box pitched by +th descends toward +x
        nx, nz = math.sin(th), math.cos(th)
        t = 0.2
        link.box((length, r["width"], t), (xm - nx * t / 2, r["y_c"], zm - nz * t / 2),
                 (0, th, 0), ("tex", tex[0]["floor"]), RETRO_FLOOR, "ramp")

    def add_core_walls(self, link, tex, floor):
        """Stairwell north wall + doors are in floor_plan_walls; nothing extra needed."""

    # ---- furniture -------------------------------------------------------
    def furniture_layout(self, rng):
        """Returns list of (x, y, sx, sy, sz, yaw, texrole)."""
        fcfg = self.spec["furniture"]
        out = []
        rooms = [("A", self.room_a, [(self.div_x, self.room_a_door_y)])]
        for i, r in enumerate(self.north_rooms):
            rooms.append(("N%d" % i, r, [((r[0] + r[1]) / 2, CORR_HALF)]))
        for i, r in enumerate(self.south_rooms):
            rooms.append(("S%d" % i, r, [((r[0] + r[1]) / 2, -CORR_HALF)]))
        for name, (x0, x1, y0, y1), doors in rooms:
            cnt = int(rng.integers(fcfg["min_per_room"], fcfg["max_per_room"] + 1))
            placed = []
            for _ in range(cnt):
                for _try in range(40):
                    sx, sy = rng.uniform(0.4, 1.6, 2)
                    sz = rng.uniform(0.3, 1.9)
                    yaw = rng.uniform(0, math.pi)
                    rad = 0.5 * math.hypot(sx, sy)
                    if x1 - x0 < 2 * (rad + 0.4) or y1 - y0 < 2 * (rad + 0.4):
                        continue
                    x = rng.uniform(x0 + rad + 0.3, x1 - rad - 0.3)
                    y = rng.uniform(y0 + rad + 0.3, y1 - rad - 0.3)
                    if any(math.hypot(x - dx, y - dy) < rad + 1.6 for dx, dy in doors):
                        continue
                    if self.ramp_info:
                        rm = self.ramp_info
                        if (rm["x_top"] - rad - 0.5 < x < rm["x_bottom"] + rad + 0.5
                                and abs(y - rm["y_c"]) < rm["width"] / 2 + rad + 0.5):
                            continue
                    if any(math.hypot(x - px, y - py) < rad + pr + 0.3 for px, py, pr in placed):
                        continue
                    placed.append((x, y, rad))
                    out.append((x, y, sx, sy, sz, yaw, "furn%d" % int(rng.integers(0, 2))))
                    break
        return out

    # ---- elevator --------------------------------------------------------
    def cabin_xml(self):
        N = self.N
        top = max((N - 1) * self.H, 0.0)
        return ('''  <model name="elevator"><pose>%s</pose>
    <link name="cabin"><pose>0 0 0 0 0 0</pose><gravity>false</gravity>
      <inertial><mass>200</mass><inertia><ixx>50</ixx><iyy>50</iyy><izz>100</izz></inertia></inertial>
      <visual name="floor"><pose>0 0 -0.05 0 0 0</pose><laser_retro>50</laser_retro><geometry><box><size>1.8 1.8 0.1</size></box></geometry>
        <material><ambient>0.45 0.45 0.5 1</ambient><diffuse>0.45 0.45 0.5 1</diffuse></material></visual>
      <visual name="wall_w"><pose>-0.875 0 1.2 0 0 0</pose><laser_retro>200</laser_retro><geometry><box><size>0.05 1.8 2.4</size></box></geometry>
        <material><ambient>0.7 0.7 0.75 1</ambient><diffuse>0.7 0.7 0.75 1</diffuse></material></visual>
      <visual name="wall_e"><pose>0.875 0 1.2 0 0 0</pose><laser_retro>200</laser_retro><geometry><box><size>0.05 1.8 2.4</size></box></geometry>
        <material><ambient>0.7 0.7 0.75 1</ambient><diffuse>0.7 0.7 0.75 1</diffuse></material></visual>
      <visual name="wall_n"><pose>0 0.875 1.2 0 0 0</pose><laser_retro>200</laser_retro><geometry><box><size>1.8 0.05 2.4</size></box></geometry>
        <material><ambient>0.7 0.7 0.75 1</ambient><diffuse>0.7 0.7 0.75 1</diffuse></material></visual>
    </link>
    <joint name="elevator_lift" type="prismatic"><parent>world</parent><child>cabin</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.02</lower><upper>%.4f</upper><effort>100000</effort><velocity>2</velocity></limit>
        <dynamics><damping>3000</damping></dynamics></axis></joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController"><joint_name>elevator_lift</joint_name><topic>/elevator/cmd_pos</topic><p_gain>30000</p_gain><i_gain>300</i_gain><d_gain>0</d_gain><i_max>5000</i_max><i_min>-5000</i_min><cmd_max>100000</cmd_max><cmd_min>-100000</cmd_min></plugin>
  </model>''' % (f6([self.sh_cx, self.sh_cy, 0, 0, 0, 0]), top + 0.02))

    # ---- rig -------------------------------------------------------------
    def rig_xml(self):
        X0, X1, Y0, Y1 = self.X0, self.X1, self.Y0, self.Y1
        ztop = self.N * self.H + 2.0

        def glink(name):
            return ('    <link name="%s"><gravity>false</gravity>'
                    '<inertial><mass>5</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial></link>' % name)

        # Optional spec key "rig_offset": [x, y, z] places the rig model (gantry zero) at that world
        # pose; joint limits are shifted so the rig can still reach the same world volume. The
        # scenario driver reads it back from building.json (rig.model_offset) and subtracts it from
        # its absolute commands. Absent -> rig model at the world origin (unchanged behaviour).
        off = list(self.spec.get("rig_offset") or [0.0, 0.0, 0.0])

        def pjoint(name, parent, child, axis, lo, hi, damping=3000):
            o = off["xyz".index(name.split("_")[-1])] if name.split("_")[-1] in "xyz" else 0.0
            lo, hi = lo - o, hi - o
            return ('    <joint name="%s" type="prismatic"><parent>%s</parent><child>%s</child>'
                    '<axis><xyz>%s</xyz><limit><lower>%g</lower><upper>%g</upper><effort>100000</effort><velocity>10</velocity></limit>'
                    '<dynamics><damping>%g</damping></dynamics></axis></joint>' % (name, parent, child, axis, lo, hi, damping))

        def ctl(joint, topic, p, i, imax):
            return ('    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
                    '<joint_name>%s</joint_name><topic>%s</topic><p_gain>%g</p_gain><i_gain>%g</i_gain><d_gain>0</d_gain>'
                    '<i_max>%g</i_max><i_min>%g</i_min><cmd_max>100000</cmd_max><cmd_min>-100000</cmd_min></plugin>'
                    % (joint, topic, p, i, imax, -imax))

        # Optional spec key "imu": {gyro_noise, gyro_bias_stddev, accel_noise, accel_bias_stddev}
        # adds gz-sensors gaussian white noise plus a constant per-run bias (bias_mean 0).
        # Absent -> the original near-ideal IMU (three_floor_* worlds are unchanged).
        imu_cfg = self.spec.get("imu")

        def noise3(tag, sd, bias_sd=None):
            def one(a):
                extra = ("<bias_mean>0</bias_mean><bias_stddev>%g</bias_stddev>" % bias_sd) if bias_sd else ""
                return ('<%s><noise type="gaussian"><mean>0</mean><stddev>%g</stddev>%s</noise></%s>'
                        % (a, sd, extra, a))
            return "<%s>%s</%s>" % (tag, "".join(one(a) for a in "xyz"), tag)
        if imu_cfg:
            imu_noise = (noise3("angular_velocity", imu_cfg["gyro_noise"], imu_cfg.get("gyro_bias_stddev")),
                         noise3("linear_acceleration", imu_cfg["accel_noise"], imu_cfg.get("accel_bias_stddev")))
        else:
            imu_noise = (noise3("angular_velocity", 0.0002), noise3("linear_acceleration", 0.01))
        body = '''    <link name="rig_body">
      <inertial><mass>5</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>
      <gravity>false</gravity>
      <visual name="body_v"><pose>0 0 0.1 0 0 0</pose><geometry><box><size>0.3 0.2 0.2</size></box></geometry>
        <material><ambient>0.2 0.2 0.9 1</ambient><diffuse>0.2 0.2 0.9 1</diffuse></material></visual>
      <sensor name="lidar" type="gpu_lidar"><pose>0 0 0.3 0 0 0</pose>
        <topic>/lidar</topic><update_rate>10</update_rate><always_on>true</always_on><visualize>false</visualize>
        <gz_frame_id>lidar_link</gz_frame_id>
        <lidar>
          <scan><horizontal><samples>1024</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
                <vertical><samples>32</samples><resolution>1</resolution><min_angle>-0.5236</min_angle><max_angle>0.5236</max_angle></vertical></scan>
          <range><min>0.3</min><max>100</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
        </lidar></sensor>
      <sensor name="rgbd" type="rgbd_camera"><pose>0.2 0 0.1 0 0 0</pose>
        <topic>/rgbd</topic><update_rate>15</update_rate><always_on>true</always_on>
        <gz_frame_id>camera_link</gz_frame_id>
        <camera><horizontal_fov>1.047</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>20</far></clip>
          <depth_camera><clip><near>0.1</near><far>10</far></clip></depth_camera></camera></sensor>
      <sensor name="imu" type="imu"><pose>0 0 0.1 0 0 0</pose>
        <topic>/imu</topic><update_rate>200</update_rate><always_on>true</always_on>
        <gz_frame_id>imu_link</gz_frame_id>
        <imu>%s%s</imu></sensor>
      <sensor name="baro" type="air_pressure"><pose>0 0 0.1 0 0 0</pose>
        <topic>/air_pressure</topic><update_rate>20</update_rate><always_on>true</always_on>
        <gz_frame_id>imu_link</gz_frame_id>
        <air_pressure><reference_altitude>0</reference_altitude>
          <pressure><noise type="gaussian"><mean>0</mean><stddev>1.0</stddev></noise></pressure></air_pressure></sensor>
    </link>''' % imu_noise
        yaw_joint = ('    <joint name="gantry_yaw" type="revolute"><parent>gantry_z_link</parent><child>rig_body</child>'
                     '<axis><xyz>0 0 1</xyz><limit><lower>-1e6</lower><upper>1e6</upper><effort>10000</effort><velocity>20</velocity></limit>'
                     '<dynamics><damping>30</damping></dynamics></axis></joint>')
        return "\n".join([
            '  <model name="rig"><pose>%s 0 0 0</pose>' % f6(off),
            body, glink("gantry_x_link"), glink("gantry_y_link"), glink("gantry_z_link"),
            pjoint("gantry_x", "world", "gantry_x_link", "1 0 0", X0 - 5, X1 + 5),
            pjoint("gantry_y", "gantry_x_link", "gantry_y_link", "0 1 0", Y0 - 5, Y1 + 5),
            pjoint("gantry_z", "gantry_y_link", "gantry_z_link", "0 0 1", -2, ztop),
            yaw_joint,
            ctl("gantry_x", "/rig/cmd/x", 30000, 300, 5000),
            ctl("gantry_y", "/rig/cmd/y", 30000, 300, 5000),
            ctl("gantry_z", "/rig/cmd/z", 30000, 300, 5000),
            ctl("gantry_yaw", "/rig/cmd/yaw", 300, 3, 50),
            '    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
            '<odom_frame>world</odom_frame><robot_base_frame>rig_body</robot_base_frame><dimensions>3</dimensions>'
            '<odom_publish_frequency>50</odom_publish_frequency><odom_topic>/rig/odom</odom_topic>'
            '<tf_topic>/rig/tf</tf_topic></plugin>',
            '  </model>'])

    # ---- top level -------------------------------------------------------
    def generate(self):
        os.makedirs(os.path.join(self.outdir, "textures"), exist_ok=True)
        # textures
        tex = []
        if self.identical:
            ts = make_texture_set(np.random.default_rng([self.seed, 100]), self.outdir, "common")
            tex = [ts] * self.N
        else:
            tex = [make_texture_set(np.random.default_rng([self.seed, 100, i + 1]), self.outdir, "floor%d" % i)
                   for i in range(self.N)]
        # furniture
        furn = []
        if self.identical:
            lay = self.furniture_layout(np.random.default_rng([self.seed, 200]))
            furn = [lay] * self.N
        else:
            furn = [self.furniture_layout(np.random.default_rng([self.seed, 200, i + 1])) for i in range(self.N)]

        link = SdfLink()
        for s in range(self.N + 1):
            self.add_slab(link, tex, s)
        for i in range(self.N):
            self.floor_plan_walls(link, tex[i], i)
            for (x, y, sx, sy, sz, yaw, role) in furn[i]:
                link.box((sx, sy, sz), (x, y, self.zf(i) + sz / 2), (yaw, 0, 0),
                         ("tex", tex[i][role]), RETRO_FURN, "furn")
        for p in range(self.N - 1):
            self.add_stairs(link, tex, p)
        if self.ramp_info:
            self.add_ramp(link, tex)
        # ground outside
        link.box((fxl := (self.X1 - self.X0) + 40, (self.Y1 - self.Y0) + 40, 0.2), (0, 0, -1.0), (0, 0, 0),
                 ("flat", (0.35, 0.4, 0.35)), RETRO_FLOOR, "ground")

        world = self.world_name = self.spec["name"]
        sdf = '''<?xml version="1.0"?>
<sdf version="1.9">
<world name="%s">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"></plugin>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"></plugin>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"></plugin>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"></plugin>
  <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"></plugin>
  <gravity>0 0 -9.8</gravity>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.7 0.7 0.7 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.5 0.1 -0.9</direction></light>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.5 0.6 0.7 1</background></scene>

  <model name="building"><static>true</static><pose>0 0 0 0 0 0</pose>
%s
  </model>

%s

%s
</world></sdf>
''' % (world, link.xml("structure"), self.cabin_xml(), self.rig_xml())
        with open(os.path.join(self.outdir, "world.sdf"), "w") as f:
            f.write(sdf)
        meta = self.metadata(furn)
        with open(os.path.join(self.outdir, "building.json"), "w") as f:
            json.dump(meta, f, indent=2)
        return meta

    def metadata(self, furn):
        H = self.H
        rect = lambda x0, x1, y0, y1: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
        r4 = lambda v: round(v, 4)
        floors = [{"index": i, "z_floor": r4(self.zf(i)), "z_ceiling": r4(self.zf(i + 1) - SLAB),
                   "z_sensor": r4(self.zf(i) + 1.0)} for i in range(self.N)]
        stairs = []
        for p in range(self.N - 1):
            stairs.append({
                "from_floor": p, "to_floor": p + 1,
                "polygon_xy": [[r4(a), r4(b)] for a, b in rect(self.st_x0, self.st_x1, self.st_y0, self.st_y1)],
                "z_min": r4(self.zf(p)), "z_max": r4(self.zf(p + 1)),
                "riser_height": r4(self.riser), "tread_depth": self.tread,
                "num_risers": self.n_risers, "risers_flight1": self.n1, "risers_flight2": self.n2,
                "landing_z": r4(self.zf(p) + self.n1 * self.riser),
                "landing_polygon_xy": [[r4(a), r4(b)] for a, b in rect(self.landing_x, self.st_x1, self.st_y0, self.st_y1)],
                "flight1": {"lane_y": [r4(self.st_y0), r4(self.st_y0 + self.lane_w)],
                            "x_start": r4(self.flight_x0), "x_end": r4(self.landing_x), "direction": "+x"},
                "flight2": {"lane_y": [r4(self.st_y0 + self.lane_w), r4(self.st_y1)],
                            "x_start": r4(self.landing_x), "x_end": r4(self.flight2_x_end), "direction": "-x"},
                "entry_door": {"x": r4(self.st_door_x), "y": CORR_HALF, "width": 0.9},
            })
        elevator = {
            "shaft_center_xy": [r4(self.sh_cx), r4(self.sh_cy)],
            "shaft_size_xy": [r4(self.sh_x1 - self.sh_x0), r4(self.sh_y1 - self.sh_y0)],
            "shaft_polygon_xy": [[r4(a), r4(b)] for a, b in rect(self.sh_x0, self.sh_x1, self.sh_y0, self.sh_y1)],
            "z_min": 0.0, "z_max": r4(self.N * H),
            "cabin_z_per_floor": [r4(self.zf(i)) for i in range(self.N)],
            "joint_name": "elevator_lift", "gz_command_topic": "/elevator/cmd_pos",
            "joint_limits": [-0.02, r4(max((self.N - 1) * H, 0) + 0.02)],
            "door": {"x": r4(self.sh_cx), "y": CORR_HALF, "width": 1.2},
            "cabin_open_side": "-y",
        }
        fl = None
        if self.fl_on:
            fl = {"floor": self.fl_floor,
                  "polygon_xy": [[r4(a), r4(b)] for a, b in rect(self.fl_x[0], self.fl_x[1], self.fl_y[0], self.fl_y[1])],
                  "z_min": r4(self.zf(self.fl_floor)), "z_max": r4(self.zf(self.fl_floor + 1) - SLAB),
                  "note": "plain flat-colour walls/floor/ceiling; no doors or furniture along this section"}
        ramp = None
        if self.ramp_info:
            r = self.ramp_info
            ramp = {"from_floor": 0, "to_floor": 1, "angle_deg": math.degrees(r["angle"]),
                    "polygon_xy": [[r4(a), r4(b)] for a, b in rect(r["x_top"], r["x_bottom"], r["y_c"] - r["width"] / 2, r["y_c"] + r["width"] / 2)],
                    "z_min": 0.0, "z_max": r4(H), "bottom_x": r4(r["x_bottom"]), "top_x": r4(r["x_top"])}
        spawns = []
        for i in range(self.N):
            zf = self.zf(i)
            for nm, x, y, yaw in [("corridor_west", self.X0 + 12.0, 0.0, 0.0),
                                  ("corridor_center", 0.0, 0.0, 0.0),
                                  ("stair_front", self.st_door_x, 0.0, 0.0),
                                  ("elevator_front", self.sh_cx, 0.0, 0.0)]:
                spawns.append({"floor": i, "name": nm, "x": r4(x), "y": r4(y), "yaw": yaw,
                               "z_floor": r4(zf), "z_sensor": r4(zf + 1.0)})
        return {
            "name": self.spec["name"], "seed": self.seed, "identical_floors": self.identical,
            "world_name": self.spec["name"],
            "footprint": {"x": [self.X0, self.X1], "y": [self.Y0, self.Y1]},
            "slab_thickness": SLAB, "floor_height": H,
            "floors": floors, "stairs": stairs, "elevator": elevator,
            "featureless_corridor": fl, "ramp": ramp, "spawn_points": spawns,
            "rig": {"model": "rig", "joints": ["gantry_x", "gantry_y", "gantry_z", "gantry_yaw"],
                    "cmd_topics": ["/rig/cmd/x", "/rig/cmd/y", "/rig/cmd/z", "/rig/cmd/yaw"],
                    "odom_topic": "/rig/odom", "sensor_height": 1.0},
            "furniture_count_per_floor": [len(f) for f in furn],
            "spec": self.spec,
        }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("spec")
    ap.add_argument("out_dir")
    a = ap.parse_args()
    with open(a.spec) as f:
        user = yaml.safe_load(f) or {}
    spec = deep_merge(DEFAULTS, user)
    b = Building(spec, a.out_dir)
    meta = b.generate()
    print("wrote %s (%d floors, seed %d)" % (a.out_dir, meta["spec"]["num_floors"], meta["seed"]))


if __name__ == "__main__":
    main()
