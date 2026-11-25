#!/usr/bin/env python3
"""Write a DEVELOPMENT-ONLY zones YAML from the simulator's building.json.

The real zones will come from the StrataSLAM map; this file exists so the floor estimator can be
exercised before that. Usage: make_zones_dev.py building.json out.yaml
"""
import json
import sys

b = json.load(open(sys.argv[1]))
lines = ["# DEVELOPMENT ONLY: zones taken from the simulator's building.json (ground-truth geometry).",
         "# The real system must get its transition zones from the StrataSLAM map.",
         "zones:"]


def poly(p):
    return "[" + ", ".join("[%g, %g]" % (x, y) for x, y in p) + "]"


for s in b["stairs"]:
    lines.append("  - {name: stairs_%d_%d, kind: stairs, floors: [%d, %d], polygon: %s}" % (
        s["from_floor"], s["to_floor"], s["from_floor"], s["to_floor"], poly(s["polygon_xy"])))
n = len(b["floors"])
lines.append("  - {name: elevator, kind: elevator, floors: [%s], polygon: %s}" % (
    ", ".join(str(i) for i in range(n)), poly(b["elevator"]["shaft_polygon_xy"])))
open(sys.argv[2], "w").write("\n".join(lines) + "\n")
