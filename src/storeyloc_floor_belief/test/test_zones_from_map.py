import importlib.util
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
FIX = os.path.join(HERE, '..', '..', 'storeyloc_map_server', 'test', 'fixtures', 'two_floor_map')
spec = importlib.util.spec_from_file_location('zones_from_map', os.path.join(HERE, '..', 'scripts', 'zones_from_map.py'))
zfm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(zfm)


def bbox(poly):
    a = np.array(poly)
    return a.min(0), a.max(0)


def test_zones_per_floor_frame_on_fixture():
    # kf 1 = floor 0 (1,0); kf 2 = floor 1 (1,0). Floor 1 frame: yaw 90 deg, t = (10, 20).
    # In floor 0's frame kf 2 is (10, 20) + Rz(90)(1,0) = (10, 21); in floor 1's frame kf 1 is (-20, 9).
    zones, heights = zfm.build(FIX, margin=0.0)
    assert len(zones) == 2
    z0 = [z for z in zones if z['frame'] == 0][0]
    z1 = [z for z in zones if z['frame'] == 1][0]
    for z in zones:
        assert z['kind'] == 'stairs' and z['floors'] == [0, 1]
    lo, hi = bbox(z0['polygon'])
    assert np.allclose(lo, [1, 0]) and np.allclose(hi, [10, 21])
    lo, hi = bbox(z1['polygon'])
    assert np.allclose(lo, [-20, 0]) and np.allclose(hi, [1, 9])
    assert heights == [0.0, 3.0]


def test_margin_grows_box():
    zones, _ = zfm.build(FIX, margin=2.0)
    lo, hi = bbox([z for z in zones if z['frame'] == 0][0]['polygon'])
    assert np.allclose(lo, [-1, -2]) and np.allclose(hi, [12, 23])


def test_real_map_elevator_zone_contains_both_keyframes_and_heights():
    real = os.path.join(HERE, '..', '..', '..', 'data', 'maps', 'p3_s06b')
    if not os.path.isdir(real):
        return
    zones, heights = zfm.build(real, margin=1.0)
    assert len(zones) == 7   # elevator 2->0 also yields a zone on floor 1
    assert abs(heights[1] - 3.4620) < 1e-3 and abs(heights[2] - 7.0336) < 1e-3
    assert {z['kind'] for z in zones} == {'stairs', 'elevator'}


def test_cli_writes_loadable_yaml(tmp_path):
    out = tmp_path / 'z.yaml'
    sys.argv = ['x', FIX, str(out), '--margin', '1.0']
    zfm.main()
    d = yaml.safe_load(open(out))
    assert d['floor_heights'] == [0.0, 3.0]
    assert all('frame' in z for z in d['zones'])


def _synthetic_three_floor_map(d):
    for i, (th, t) in enumerate([(0.0, [0, 0, 0]), (0.0, [5, 0, 3.5]), (0.0, [0, 7, 7.0])]):
        os.makedirs(d / ('floor_%03d' % i))
        (d / ('floor_%03d' % i) / 'keyframes.csv').write_text(
            'id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n%d,0,0,%g,%g,0,0,0,0,1\n' % (
                i, 1.0 if i == 0 else 0.0, 2.0 if i == 0 else 0.0))
    os.makedirs(d / 'fused')
    (d / 'fused' / 'floor_transforms.yaml').write_text(
        'floors:\n  - {floor: 0, theta: 0.0, t: [0, 0, 0]}\n  - {floor: 1, theta: 0.0, t: [5, 0, 3.5]}\n'
        '  - {floor: 2, theta: 0.0, t: [0, 7, 7.0]}\n')
    (d / 'manifest.yaml').write_text('floors:\n  - {id: 0}\n  - {id: 1}\n  - {id: 2}\ntransitions: transitions.yaml\n')
    # elevator 2 -> 0: kf 2 (floor 2 frame (0,0)) before, kf 0 (floor 0 (1,2)) after
    (d / 'transitions.yaml').write_text(
        'transitions:\n  - {type: elevator, from: 2, to: 0, kf_before: 2, kf_after: 0, delta_z: -7.0}\n')


def test_elevator_zone_appears_on_intermediate_floor(tmp_path):
    _synthetic_three_floor_map(tmp_path)
    zones, heights = zfm.build(str(tmp_path), margin=0.0)
    assert sorted(z['frame'] for z in zones) == [0, 1, 2]
    for z in zones:
        assert z['kind'] == 'elevator' and z['floors'] == [0, 1, 2]
    z1 = [z for z in zones if z['frame'] == 1][0]
    # kf 2 = floor 2 (0,0) -> floor 1 frame: (0,7)-(5,0) = (-5, 7); kf 0 = floor 0 (1,2) -> (1,2)-(5,0) = (-4, 2)
    lo, hi = bbox(z1['polygon'])
    assert np.allclose(lo, [-5, 2]) and np.allclose(hi, [-4, 7])


def test_arrival_poses_on_fixture():
    zones, heights, arr = zfm.build(FIX, margin=1.0, with_arrivals=True)
    # stairs 0->1: arrival on floor 1 = kf 2 (floor 1 frame (1, 0), yaw 0); reverse arrival on floor 0 = kf 1 (1, 0), yaw pi
    a1 = [a for a in arr if a['floor'] == 1][0]
    assert a1['kind'] == 'stairs' and np.allclose(a1['pose'][:2], [1, 0]) and abs(a1['pose'][2]) < 1e-6
    a0 = [a for a in arr if a['floor'] == 0][0]
    assert np.allclose(a0['pose'][:2], [1, 0]) and abs(abs(a0['pose'][2]) - np.pi) < 1e-3
    zones, heights = zfm.build(FIX, margin=1.0)   # old signature still works


def test_elevator_arrival_on_every_floor_of_span(tmp_path):
    _synthetic_three_floor_map(tmp_path)
    _, _, arr = zfm.build(str(tmp_path), margin=0.0, with_arrivals=True)
    assert sorted(a['floor'] for a in arr) == [0, 1, 2]
    a1 = [a for a in arr if a['floor'] == 1][0]
    assert np.allclose(a1['pose'][:2], [-4, 2])   # kf 0 = floor 0 (1, 2) in floor 1's frame
