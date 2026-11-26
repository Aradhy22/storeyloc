#!/usr/bin/env python3
"""Long-corridor world (LiDAR-degenerate along x, textured for the camera).

Usage:  generate_long_corridor.py SPEC.yaml OUT_DIR

Reuses the texture generators, SdfLink and the rig/sensor block of generate_building.py.
Layout (single floor, z_floor = 0, ceiling at 3.3 m):
  corridor interior x in [-L/2, L/2], y in [-W/2, W/2]   (default 100 x 2.8 m)
  room A / room B: 6 x 6 m interior, beyond each end, joined by a door in the shared end wall
  featureless section: central `flat_length` metres (default 90) of the corridor: flat walls,
  floor and ceiling, no openings or objects. Surfaces are textured (a different random texture
  per <= 3 m tile, never periodic) so ORB features are plentiful.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import generate_building as gb  # noqa: E402
from generate_building import SdfLink, deep_merge, f6  # noqa: E402

DEFAULTS = {
    "name": "long_corridor",
    "seed": 7,
    "corridor_length": 100.0,
    "corridor_width": 2.8,
    "height": 3.3,
    "wall_thickness": 0.2,
    "room_size": 6.0,
    "door_width": 1.4,
    "flat_length": 90.0,
    "n_tex_per_type": 5,      # wall texture variants per procedural type (x4 types)
    "n_tex_floor": 6,
    "n_tex_ceiling": 6,
    "rig_offset": [-53.0, 0.0, 1.0],   # rig model (gantry zero) starts at the scenario start pose
    "imu": {"gyro_noise": 0.003, "gyro_bias_stddev": 0.003,
            "accel_noise": 0.03, "accel_bias_stddev": 0.05},
}
SLAB = 0.2
DOOR_H = 2.2
MAXP = 3.0


class LongCorridor(gb.Building):
    def __init__(self, spec, outdir):  # deliberately not calling Building.__init__
        self.spec, self.outdir = spec, outdir
        self.N = 1
        self.H = spec["height"] + SLAB
        self.T = spec["wall_thickness"]
        self.h = self.T / 2
        L, W, R = spec["corridor_length"], spec["corridor_width"], spec["room_size"]
        self.L, self.W, self.R = L, W, R
        self.cx0, self.cx1 = -L / 2, L / 2
        self.X0, self.X1 = self.cx0 - self.T - R - self.h, self.cx1 + self.T + R + self.h
        self.Y0, self.Y1 = -(R / 2 + self.T), R / 2 + self.T
        self.seed = int(spec["seed"])

    # ---- textures ---------------------------------------------------------------
    def make_textures(self):
        s = self.spec
        os.makedirs(os.path.join(self.outdir, "textures"), exist_ok=True)
        rng = np.random.default_rng([self.seed, 100])
        tex = {"wall": [], "floor": [], "ceiling": [], "furn": []}

        def save(img, name):
            img.save(os.path.join(self.outdir, "textures", name + ".png"))
            return "textures/%s.png" % name
        for gi, gen in enumerate(gb.WALL_GENS):
            for k in range(s["n_tex_per_type"]):
                tex["wall"].append(save(gen(rng), "wall_%s_%d" % (gen.__name__[4:], k)))
        for k in range(s["n_tex_floor"]):
            tex["floor"].append(save(gb.tex_tiles(rng) if k % 2 == 0 else gb.tex_noise(rng), "floor_%d" % k))
        for k in range(s["n_tex_ceiling"]):
            tex["ceiling"].append(save(gb.tex_noise(rng) if k % 2 == 0 else gb.tex_tiles(rng), "ceil_%d" % k))
        tex["furn"] = [save(gb.tex_wood(rng), "furn_wood"), save(gb.tex_poster(rng), "furn_poster"),
                       save(gb.tex_brick(rng), "furn_brick")]
        return tex

    @staticmethod
    def pick_sequence(rng, n, pool, avoid=None, memory=4):
        """Random texture per tile; no repeat within `memory` tiles, and != avoid[i] (opposite wall)."""
        out = []
        for i in range(n):
            cand = [t for t in range(len(pool)) if t not in out[-memory:]
                    and (avoid is None or t != avoid[i])]
            out.append(int(rng.choice(cand)))
        return out

    # ---- geometry ---------------------------------------------------------------
    def tiles(self, a0, a1, maxlen=MAXP):
        n = max(1, int(math.ceil((a1 - a0) / maxlen - 1e-9)))
        return [(a0 + (a1 - a0) * k / n, a0 + (a1 - a0) * (k + 1) / n) for k in range(n)]

    def build(self, tex, rng):
        link = SdfLink()
        T, h, zc = self.T, self.h, self.spec["height"]
        W, R = self.W, self.R
        Wo = W / 2 + h            # corridor wall centre-line |y|
        Ro = R / 2 + h            # room wall centre-line |y|
        pool = tex["wall"]
        info = {"wall_tiles": 0}

        def wall(size, pos, idx):
            link.box(size, pos, (0, 0, 0), ("tex", pool[idx]), gb.RETRO_WALL, "wall")
            info["wall_tiles"] += 1

        # corridor side walls: one texture per <=3 m tile, non-periodic, differing from opposite wall
        tl = self.tiles(self.cx0, self.cx1)
        seq_n = self.pick_sequence(rng, len(tl), pool)
        seq_s = self.pick_sequence(rng, len(tl), pool, avoid=seq_n)
        for (p0, p1), a, b in zip(tl, seq_n, seq_s):
            wall((p1 - p0, T, zc), ((p0 + p1) / 2, Wo, zc / 2), a)
            wall((p1 - p0, T, zc), ((p0 + p1) / 2, -Wo, zc / 2), b)
        self.corridor_tex = {"north": seq_n, "south": seq_s}

        dw = self.spec["door_width"]
        for side, xc, sgn in (("A", self.cx0 - h, -1), ("B", self.cx1 + h, 1)):
            # shared end wall with a door at y = 0 (header above it)
            ya, yb = -Ro - h, Ro + h
            for (q0, q1) in ((ya, -dw / 2), (dw / 2, yb)):
                for t0, t1 in self.tiles(q0, q1):
                    wall((T, t1 - t0, zc), (xc, (t0 + t1) / 2, zc / 2), int(rng.integers(len(pool))))
            wall((T, dw, zc - DOOR_H), (xc, 0, DOOR_H + (zc - DOOR_H) / 2), int(rng.integers(len(pool))))
            # room walls
            x_in = self.cx1 + T if sgn > 0 else self.cx0 - T          # inner face next to corridor end wall
            x_out = x_in + sgn * R                                      # far inner face
            xw = x_out + sgn * h                                        # far wall centre-line
            for t0, t1 in self.tiles(-Ro - h, Ro + h):
                wall((T, t1 - t0, zc), (xw, (t0 + t1) / 2, zc / 2), int(rng.integers(len(pool))))
            xa, xb = sorted((x_in - sgn * h, x_out + sgn * T))
            for ys in (Ro, -Ro):
                for t0, t1 in self.tiles(xa, xb):
                    wall((t1 - t0, T, zc), ((t0 + t1) / 2, ys, zc / 2), int(rng.integers(len(pool))))

        # floor / ceiling slabs (thin boxes, textured, <=3 m pieces)
        fl_pool, ce_pool = tex["floor"], tex["ceiling"]
        regions = [(self.cx0 - T, self.cx1 + T, -W / 2 - h, W / 2 + h)]
        for sgn in (-1, 1):
            xe = (self.cx1 + T) if sgn > 0 else (self.cx0 - T)
            regions.append(tuple(sorted((xe, xe + sgn * (R + h)))) + (-Ro, Ro))
        fseq, cseq = [], []
        for (x0, x1, y0, y1) in regions:
            ytl = self.tiles(y0, y1)
            for (p0, p1) in self.tiles(x0, x1):
                for (q0, q1) in ytl:
                    size = (p1 - p0, q1 - q0, SLAB / 2)
                    pos = ((p0 + p1) / 2, (q0 + q1) / 2)
                    fi = int(rng.choice([t for t in range(len(fl_pool)) if t not in fseq[-3:]]))
                    ci = int(rng.choice([t for t in range(len(ce_pool)) if t not in cseq[-3:]]))
                    fseq.append(fi)
                    cseq.append(ci)
                    link.box(size, (pos[0], pos[1], -SLAB / 4), (0, 0, 0), ("tex", fl_pool[fi]),
                             gb.RETRO_FLOOR, "floor")
                    link.box(size, (pos[0], pos[1], zc + SLAB / 4), (0, 0, 0), ("tex", ce_pool[ci]),
                             gb.RETRO_FLOOR, "ceil")

        # furniture (geometric anchors) in both rooms; keep |y| < 1.6 and the start/turn zone free
        # entries: (dx from the room's far inner face toward the corridor, y, sx, sy, sz, yaw, tex)
        furn = []
        spec_a = [(0.6, 2.2, 1.0, 0.8, 1.2, 0.3, 0), (0.5, -2.1, 0.6, 1.2, 0.5, 0.0, 1),
                  (3.3, -2.3, 1.4, 0.6, 1.8, 0.0, 2), (3.0, 2.3, 0.8, 0.8, 0.9, 0.7, 1),
                  (0.35, 0.2, 0.4, 0.4, 2.1, 0.0, 0)]
        spec_b = [(0.7, -2.2, 1.2, 0.7, 1.0, -0.4, 1), (0.5, 2.0, 0.7, 1.0, 1.6, 0.0, 2),
                  (3.2, 2.3, 1.6, 0.5, 1.2, 0.0, 0), (2.8, -2.3, 0.9, 0.9, 0.6, 0.4, 2)]
        for sgn, specs in ((-1, spec_a), (1, spec_b)):
            x_in = self.cx1 + T if sgn > 0 else self.cx0 - T
            x_out = x_in + sgn * R
            for dx, y, sx, sy, sz, yaw, ti in specs:
                x = x_out - sgn * dx
                link.box((sx, sy, sz), (x, y, sz / 2), (yaw, 0, 0), ("tex", tex["furn"][ti]), gb.RETRO_FURN, "furn")
                furn.append({"x": round(x, 3), "y": y, "size": [sx, sy, sz], "yaw": yaw})
        link.box((self.X1 - self.X0 + 40, self.Y1 - self.Y0 + 40, 0.2), (0, 0, -1.0), (0, 0, 0),
                 ("flat", (0.35, 0.4, 0.35)), gb.RETRO_FLOOR, "ground")
        return link, furn, info

    def cabin_xml(self):
        return ""   # no elevator in this world

    def generate(self):
        s = self.spec
        tex = self.make_textures()
        rng = np.random.default_rng([self.seed, 200])
        link, furn, info = self.build(tex, rng)
        name = s["name"]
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
</world></sdf>
''' % (name, link.xml("structure"), self.rig_xml())
        with open(os.path.join(self.outdir, "world.sdf"), "w") as f:
            f.write(sdf)
        fh = s["flat_length"] / 2
        hh = self.W / 2
        meta = {
            "name": name, "seed": self.seed, "identical_floors": True, "world_name": name,
            "footprint": {"x": [self.X0, self.X1], "y": [self.Y0, self.Y1]},
            "slab_thickness": SLAB, "floor_height": self.H,
            "floors": [{"index": 0, "z_floor": 0.0, "z_ceiling": s["height"], "z_sensor": 1.0}],
            "stairs": [],
            # placeholder (no elevator in this world); the driver's loader requires the keys
            "elevator": {"shaft_center_xy": [0.0, 0.0], "cabin_z_per_floor": [0.0],
                         "note": "none in this world"},
            "featureless_corridor": {
                "floor": 0, "polygon_xy": [[-fh, -hh], [fh, -hh], [fh, hh], [-fh, hh]],
                "z_min": 0.0, "z_max": s["height"],
                "note": "flat textured walls/floor/ceiling, no openings or objects; lidar-degenerate along x"},
            "corridor": {"x": [self.cx0, self.cx1], "y": [-hh, hh], "height": s["height"]},
            "rooms": {"A": {"x": [self.cx0 - self.T - self.R, self.cx0 - self.T], "y": [-self.R / 2, self.R / 2]},
                      "B": {"x": [self.cx1 + self.T, self.cx1 + self.T + self.R], "y": [-self.R / 2, self.R / 2]}},
            "furniture": furn, "ramp": None,
            "spawn_points": [{"floor": 0, "name": "room_a" if s["rig_offset"][0] < 0 else "room_b", "x": s["rig_offset"][0], "y": s["rig_offset"][1], "yaw": 0.0,
                              "z_floor": 0.0, "z_sensor": 1.0}],
            "rig": {"model": "rig", "joints": ["gantry_x", "gantry_y", "gantry_z", "gantry_yaw"],
                    "cmd_topics": ["/rig/cmd/x", "/rig/cmd/y", "/rig/cmd/z", "/rig/cmd/yaw"],
                    "odom_topic": "/rig/odom", "sensor_height": 1.0,
                    "model_offset": list(s["rig_offset"])},
            "wall_tile_count": info["wall_tiles"],
            "corridor_wall_texture_idx": self.corridor_tex,
            "spec": s,
        }
        with open(os.path.join(self.outdir, "building.json"), "w") as f:
            json.dump(meta, f, indent=2)
        return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("spec")
    ap.add_argument("out_dir")
    a = ap.parse_args()
    with open(a.spec) as f:
        user = yaml.safe_load(f) or {}
    spec = deep_merge(DEFAULTS, user)
    meta = LongCorridor(spec, a.out_dir).generate()
    print("wrote %s: corridor %.1f x %.1f x %.1f m, %d wall tiles, footprint x[%.1f,%.1f] y[%.1f,%.1f]" % (
        a.out_dir, spec["corridor_length"], spec["corridor_width"], spec["height"], meta["wall_tile_count"],
        *meta["footprint"]["x"], *meta["footprint"]["y"]))


if __name__ == "__main__":
    main()
