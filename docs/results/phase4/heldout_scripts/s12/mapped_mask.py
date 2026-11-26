#!/usr/bin/env python3
"""Coverage mask of the MAP: which rooms did the mapping run (s06 -> data/maps/p3_s06b) actually enter? (Phase 4, held-out s11 kidnap test)

Why: the s10 test failed because trials fell inside room N0, which s06 never entered, so the map holds none of its interior. The old
generator excluded one hand-listed room (S2, floor 1). This module computes the exclusion from the MAP itself, independent of the localizer:

    A room on a floor is MAPPED  <=>  at least one mapping keyframe of that floor lies strictly inside the room's interior.

Inputs (read only):  data/maps/p3_s06b/floor_00k/keyframes.csv (x, y in the FLOOR frame, one file per floor),
                     data/maps/p3_s06b_floor{k}_T_world_floor.txt (4x4, p_world = T @ p_floor; a ~180 deg rotation about z),
                     src/storeyloc_sim/config/buildings/three_floor_identical.yaml instantiated with src/storeyloc_sim/scripts/generate_building.py
                     (Building: interior bounds of the rooms = inner wall faces, door positions, corridor, stairwell, elevator shaft).
Output:              mapped_mask.json (next to this file): per floor the rooms with bounds, door, keyframe count, mapped true/false, plus the
                     corridor and the core (stairwell, elevator shaft). World frame = the Gazebo building frame = the frame of groundtruth.tum.

Use from another script:   import mapped_mask as MM;  MM.unmapped_room(floor, x_world, y_world)  -> room name (e.g. 'N0') or None
    None = the point is in the corridor, in a MAPPED room, in a wall / door gap (door thresholds are NOT inside any room), in the stairwell or
    the elevator shaft (those are handled by the ride/stairs rule, not by this mask), or outside the building.
    MM.unmapped_room_array(floor_array, x_array, y_array) is the vectorised form (returns '' instead of None).
    MM.core_area(floor, x, y) / core_area_array: 'stairwell' / 'elevator_shaft' / None (the lift cabin and the walk out of it are in the shaft).

usage (workspace root):  python3 data/results/phase4/heldout_s11/kidnap/mapped_mask.py [--out mapped_mask.json] [--selftest]
"""
import argparse, hashlib, json, os, sys
sys.dont_write_bytecode = True
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
MASK_JSON = os.path.join(HERE, 'mapped_mask.json')
SPEC = os.path.join(WS, 'src/storeyloc_sim/config/buildings/three_floor_identical.yaml')
GEN = os.path.join(WS, 'src/storeyloc_sim/scripts/generate_building.py')
MAP_DIR = os.path.join(WS, 'data/maps/p3_s06b')
T_PREFIX = os.path.join(WS, 'data/maps/p3_s06b_floor')   # + '<k>_T_world_floor.txt'
MIN_KEYFRAMES = 1   # a room is mapped with >= 1 keyframe inside it (the rule of the task)


def sha256(path):
    return hashlib.sha256(open(path, 'rb').read()).hexdigest()


def inside(b, x, y):
    """Strictly inside the axis-aligned box b = (x0, x1, y0, y1); works for scalars and numpy arrays."""
    return (b[0] < x) & (x < b[1]) & (b[2] < y) & (y < b[3])


def building():
    """The Building of the spec (rooms, doors, corridor...). Instantiating it only computes the layout; nothing is written."""
    sys.path.insert(0, os.path.dirname(GEN))
    import generate_building as G
    spec = G.deep_merge(G.DEFAULTS, yaml.safe_load(open(SPEC)) or {})
    return G, G.Building(spec, '/nonexistent-outdir-unused')


def floor_layout(G, b, floor):
    """Rooms / corridor / core of one floor as plain dicts (interior bounds in world xy)."""
    h = b.h
    blocked = b.fl_on and floor == b.fl_floor   # the featureless grey corridor section has no doors on its floor (door_ok in floor_plan_walls)

    def has_door(r):
        return not (blocked and r[1] > b.fl_x[0] and r[0] < b.fl_x[1])

    box = lambda r: dict(x0=round(r[0], 4), x1=round(r[1], 4), y0=round(r[2], 4), y1=round(r[3], 4))
    rooms = []
    for i, r in enumerate(b.north_rooms):
        door = dict(x=round((r[0] + r[1]) / 2, 4), y=G.CORR_HALF, width=G.DOOR_W) if has_door(r) else None
        rooms.append(dict(name='N%d' % i, **box(r), door=door))
    for i, r in enumerate(b.south_rooms):
        door = dict(x=round((r[0] + r[1]) / 2, 4), y=-G.CORR_HALF, width=G.DOOR_W) if has_door(r) else None
        rooms.append(dict(name='S%d' % i, **box(r), door=door))
    # room A (behind the stairwell / shaft core): its only door is in the divider wall to the first north room (N0)
    rooms.append(dict(name='A', **box(b.room_a), door=dict(x=round(b.div_x, 4), y=round(b.room_a_door_y, 4), width=G.DOOR_W, to='N0')))
    corridor = [dict(name='corridor', x0=round(b.X0 + h, 4), x1=round(b.X1 - h, 4), y0=round(-(G.CORR_HALF - h), 4), y1=round(G.CORR_HALF - h, 4))]
    core = [dict(name='stairwell', **box((b.st_x0, b.st_x1, b.st_y0, b.st_y1))),
            dict(name='elevator_shaft', **box((b.sh_x0, b.sh_x1, b.sh_y0, b.sh_y1)))]
    return rooms, corridor, core


def keyframes_world(k):
    """Mapping keyframes of floor k as world xy (n, 2): floor-frame x, y through T_world_floor."""
    T = np.loadtxt('%s%d_T_world_floor.txt' % (T_PREFIX, k)).reshape(4, 4)
    kf = np.genfromtxt(os.path.join(MAP_DIR, 'floor_%03d' % k, 'keyframes.csv'), delimiter=',', names=True)
    P = np.c_[kf['x'], kf['y'], kf['z'], np.ones(len(kf))]
    return (T @ P.T).T[:, :2]


def compute_mask():
    G, b = building()
    mask = dict(
        note='MAPPED = at least %d mapping keyframe strictly inside the room interior. World frame (Gazebo building frame). Bounds are interior (inner wall faces).' % MIN_KEYFRAMES,
        inputs={os.path.relpath(p, WS): sha256(p) for p in
                [SPEC, GEN] + ['%s%d_T_world_floor.txt' % (T_PREFIX, k) for k in range(b.N)] +
                [os.path.join(MAP_DIR, 'floor_%03d' % k, 'keyframes.csv') for k in range(b.N)]},
        floors={})
    for k in range(b.N):
        rooms, corridor, core = floor_layout(G, b, k)
        xy = keyframes_world(k)
        for r in rooms + core:
            r['n_keyframes'] = int(inside((r['x0'], r['x1'], r['y0'], r['y1']), xy[:, 0], xy[:, 1]).sum())
        for r in rooms:
            r['mapped'] = bool(r['n_keyframes'] >= MIN_KEYFRAMES)
        corridor[0]['n_keyframes'] = int(inside((corridor[0]['x0'], corridor[0]['x1'], corridor[0]['y0'], corridor[0]['y1']), xy[:, 0], xy[:, 1]).sum())
        mask['floors'][str(k)] = dict(n_keyframes_total=int(len(xy)), corridor=corridor, core=core, rooms=rooms)
    return mask


_CACHE = {}


def load_mask(path=MASK_JSON):
    """mapped_mask.json as a dict (cached per path)."""
    if path not in _CACHE:
        if not os.path.exists(path):
            raise FileNotFoundError('%s missing: run  python3 %s' % (path, os.path.relpath(__file__, WS)))
        _CACHE[path] = json.load(open(path))
    return _CACHE[path]


def unmapped_room(floor, x_world, y_world, mask=None):
    """Name of the UNMAPPED room whose interior strictly contains (x_world, y_world) on `floor`, else None."""
    for r in (mask or load_mask())['floors'][str(int(floor))]['rooms']:
        if not r['mapped'] and inside((r['x0'], r['x1'], r['y0'], r['y1']), x_world, y_world):
            return r['name']
    return None


def unmapped_room_array(floor, x_world, y_world, mask=None):
    """Vectorised unmapped_room: arrays of floor index, x, y -> object array of room names ('' = None)."""
    floor, x, y = np.asarray(floor), np.asarray(x_world, float), np.asarray(y_world, float)
    out = np.full(x.shape, '', dtype=object)
    m = mask or load_mask()
    for k, f in m['floors'].items():
        on = floor == int(k)
        for r in f['rooms']:
            if not r['mapped']:
                out[on & inside((r['x0'], r['x1'], r['y0'], r['y1']), x, y)] = r['name']
    return out


def core_area_array(floor, x_world, y_world, mask=None):
    """Vectorised: 'stairwell' / 'elevator_shaft' if the point is strictly inside that core space of the floor (the lift cabin of a ride, or the walk out of it, is in the
    shaft), else ''. The core spaces are not rooms (unmapped_room ignores them); trial generators use this to keep wrong poses out of them."""
    floor, x, y = np.asarray(floor), np.asarray(x_world, float), np.asarray(y_world, float)
    out = np.full(x.shape, '', dtype=object)
    for k, f in (mask or load_mask())['floors'].items():
        on = floor == int(k)
        for r in f['core']:
            out[on & inside((r['x0'], r['x1'], r['y0'], r['y1']), x, y)] = r['name']
    return out


def core_area(floor, x_world, y_world, mask=None):
    """Scalar form of core_area_array: 'stairwell', 'elevator_shaft' or None."""
    return str(core_area_array(np.array([floor]), np.array([x_world]), np.array([y_world]), mask)[0]) or None


def print_table(mask):
    print('%-5s %-15s %-34s %-14s %6s  %s' % ('floor', 'area', 'interior x0..x1, y0..y1 [m]', 'door (x, y)', 'kf', 'mapped'))
    for k, f in mask['floors'].items():
        for kind in ('corridor', 'rooms', 'core'):
            for r in f[kind]:
                d = r.get('door')
                print('%-5s %-15s %-34s %-14s %6d  %s' % (k, r['name'], '%.2f..%.2f, %.2f..%.2f' % (r['x0'], r['x1'], r['y0'], r['y1']),
                      '-' if kind != 'rooms' else ('none' if d is None else '(%.2f, %.1f)' % (d['x'], d['y'])), r['n_keyframes'],
                      {True: 'MAPPED', False: 'unmapped'}[r['mapped']] if 'mapped' in r else '(not a room)'))
        print('      keyframes on floor %s: %d' % (k, f['n_keyframes_total']))


def selftest(mask):
    """Unit checks of unmapped_room on points whose expected answer follows from the geometry and from mapped = N1, S0, S1 (floors 0-2)."""
    n0 = next(r for r in mask['floors']['1']['rooms'] if r['name'] == 'N0')
    s2 = next(r for r in mask['floors']['1']['rooms'] if r['name'] == 'S2')
    cases = [  # floor, x, y, expected, what
        (0, 0.0, 0.0, None, 'corridor centre'), (1, -8.0, -1.3, None, 'corridor, 0.1 m from the south wall'), (2, 15.0, 0.9, None, 'corridor'),
        (0, -0.3, 2.5, None, 'N1 interior (mapped)'), (1, -8.0, -3.0, None, 'S1 interior (mapped)'), (2, -16.0, -2.5, None, 'S0 interior (mapped)'),
        (0, -8.42, 2.5, 'N0', 'N0 interior (unmapped), floor 0'), (1, -8.42, 5.0, 'N0', 'N0 interior, floor 1'), (2, -6.0, 3.0, 'N0', 'N0 interior, floor 2'),
        (1, 1.0, -3.0, 'S2', 'S2 interior, floor 1 (the s10 room)'), (2, 1.0, -3.0, 'S2', 'S2 interior, floor 2'),
        (0, -8.42, 1.5, None, 'door threshold of N0 (wall line y = 1.5, inside the door gap)'), (0, -8.42, 1.59, None, 'N0 door, wall thickness, 1 cm outside the interior'),
        (0, -8.42, 1.61, 'N0', 'N0, 1 cm inside the interior'), (1, 0.0, -1.5, None, 'door threshold of S2'),
        (1, -17.0, 2.5, None, 'stairwell (not a room)'), (1, -13.58, 2.6, None, 'elevator shaft (not a room)'),
        (0, 30.0, 0.0, None, 'outside the building'), (0, n0['x0'], 5.0, None, 'exactly on the N0 west bound (strict interior)'),
        (1, (s2['x0'] + s2['x1']) / 2, s2['y0'] + 0.01, 'S2', 'S2 just inside its south face')]
    bad = 0
    for f, x, y, want, what in cases:
        got = unmapped_room(f, x, y, mask)
        ok = got == want
        bad += not ok
        print('  %-4s floor %d (%7.2f, %6.2f): got %-5s expected %-5s  %s' % ('ok' if ok else 'FAIL', f, x, y, got, want, what))
    for f, x, y, want in [(0, -13.58, 2.6, 'elevator_shaft'), (1, -17.0, 2.5, 'stairwell'), (0, -13.58, 1.5, None), (2, 0.0, 0.0, None)]:
        got = core_area(f, x, y, mask)
        print('  %-4s core_area floor %d (%7.2f, %5.2f): got %s expected %s' % ('ok' if got == want else 'FAIL', f, x, y, got, want))
        bad += got != want
    arr = unmapped_room_array(np.array([0, 1, 1]), np.array([-8.42, 1.0, 0.0]), np.array([2.5, -3.0, 0.0]), mask)
    assert list(arr) == ['N0', 'S2', ''], arr
    print('  vectorised form ok: %s' % list(arr))
    if bad:
        raise SystemExit('selftest: %d failure(s)' % bad)
    print('selftest: all cases ok')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=MASK_JSON); ap.add_argument('--selftest', action='store_true', help='check unmapped_room() on a few points of the mask in --out')
    a = ap.parse_args()
    if a.selftest and os.path.exists(a.out):
        mask = json.load(open(a.out))
    else:
        mask = compute_mask()
        json.dump(mask, open(a.out, 'w'), indent=1)
        print('wrote %s' % a.out)
    print_table(mask)
    unm = {k: [r['name'] for r in f['rooms'] if not r['mapped']] for k, f in mask['floors'].items()}
    mp = {k: [r['name'] for r in f['rooms'] if r['mapped']] for k, f in mask['floors'].items()}
    for k in mask['floors']:
        print('floor %s: MAPPED %s | unmapped %s' % (k, ' '.join(mp[k]), ' '.join(unm[k])))
    if a.selftest:
        selftest(mask)


if __name__ == '__main__':
    main()
