#!/usr/bin/env python3
"""Run the cold-start / kidnap dev trials (bag replays through run_multifloor.sh), two replays at a time.

usage: run_kidnap_trials.py <trials.yaml> <results_dir> [--modes camera,lidar_only] [--jobs 2] [--domains 91,92] [--only id,id]
  [--force] [--timeout 260]
Each (mode, trial) writes <results_dir>/<mode>/<trial id>/ (recorder output, launch.log). Mode `camera` = use_camera_reloc:=true,
`lidar_only` = false (whole-floor LiDAR grid only); `*_notrust` (kidnap trials only; redundant since T7b: the injected pose also becomes the
coordinator's belief via /coordinator/force_pose): lost_trust_last_pose:=false, skips the local search around the last good pose.
T7b modes (same trial definitions): `legacy` = Phase 3 behaviour (PHASE3=1: single-shot searches, no camera, no hypotheses; kidnap trials only),
`lidar_hyp` = hypothesis tracking, no camera, no cross-check, no VIO (stationary fallback), `full` = hypothesis tracking + camera proposals +
camera cross-check + VIO odometry (vio:=true, storeyloc_vio overlay install_vio5). In `full` the VIO starts with the replay: cold trials start the
replay at t0 (a robot that boots), kidnap trials replay from the BAG START (the VIO initialises in the initial still segment and its
odometry is running when the kidnap hits; the initial pose is the GT start pose, like every run).
Extra launch args can be added with --launch-arg key:=value (repeatable), e.g. reloc_odom_topic:=/vio/odom. A finished trial (poses_floor.csv present) is skipped unless --force.
Kills only the process group it started.
"""
import argparse, os, queue, re, signal, subprocess, sys, threading, time
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../..'))


MODES = {
    'legacy': dict(kinds=('kidnap',), env={'PHASE3': '1'}, args=['use_camera_reloc:=false', 'reloc_odom_topic:=none'], bag_start=False),
    'lidar_hyp': dict(kinds=('cold', 'kidnap'), env={}, args=['reloc_hypotheses:=true', 'use_camera_reloc:=false', 'camera_crosscheck:=false',
                                                            'reloc_odom_topic:=none'], bag_start=False),
    'full': dict(kinds=('cold', 'kidnap'), env={}, args=['reloc_hypotheses:=true', 'use_camera_reloc:=true', 'camera_crosscheck:=true',
                                                        'vio:=true'], bag_start=True),
}


def first_floor_row(rec, t):
    """(first sim time, true floor at the first row) of floors.csv: the recording starts on this floor, standing still."""
    import numpy as np
    fl = np.genfromtxt(os.path.join(rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    i = int(np.argmin(abs(fl['t'] - t)))
    return float(fl['t'][0]), int(fl['true_floor'][i])


def bag_offset(rec, sim_time):
    """Seconds from the bag start at which the /clock reaches `sim_time` (prep_start.py). The simulation ran slower than real time
    (the bag is replayed in bag time), so a duration given in sim seconds must be converted: the sim clock lags the bag time by ~10 %."""
    try:
        out = subprocess.check_output(['python3', os.path.join(HERE, 'prep_start.py'), rec, '--sim_time', '%.3f' % sim_time], text=True,
                                      stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError:
        return None   # beyond the end of the recording
    return float(re.search(r'START_OFFSET=([-\d.]+)', out).group(1))


def run_one(tr, mode, results, domain, args):
    if mode in MODES:
        return run_one_t7b(tr, mode, results, domain, args)
    return run_one_old(tr, mode, results, domain, args)


def run_one_t7b(tr, mode, results, domain, args):
    cfg = MODES[mode]
    if tr['kind'] not in cfg['kinds']:
        return 'n/a'
    out = os.path.join(results, mode, tr['id'])
    if os.path.exists(os.path.join(out, 'DONE')) and not args.force:
        return 'skip'
    os.makedirs(out, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), SKIP_EVAL='1', **cfg['env'])
    extra = list(cfg['args']) + ['visual_db:=%s' % os.path.join(WS, 'data/maps/p3_s06b_visual')]
    rec = os.path.join(WS, 'data/sim/three_floor_identical', tr['rec'])
    mp = os.path.join(WS, 'data/maps/p3_s06b')
    if tr['kind'] == 'cold':
        env['COLD'] = '1'; env['START_SIM_AT'] = '%.3f' % tr['t0']
        play = 22
        extra += ['play_duration:=%d' % play]
        initf = 0
    else:
        w = tr['wrong_pose']
        if cfg['bag_start']:
            _, initf = first_floor_row(rec, 0.0)
            start = 0.0   # prep_start.py: the first /clock message of the bag (the robot stands still for the first ~6 s)
        else:
            start = tr['tk'] - tr['start_before_s']
            initf = tr['floor']
        env['START_SIM_AT'] = '%.3f' % start
        # play_duration is BAG time: convert the end of the window (tk + run_after + 3 s of SIM time) to a bag offset
        end_off = bag_offset(rec, tr['tk'] + tr['run_after_s'] + 3)
        play = -1 if end_off is None else int(end_off - bag_offset(rec, start) + 1)   # -1: to the end of the recording
        extra += ['kidnap_t:=%.3f' % tr['tk'], 'kidnap_floor:=%d' % tr['floor'], 'kidnap_x:=%.4f' % w['x'], 'kidnap_y:=%.4f' % w['y'],
                  'kidnap_z:=%.4f' % w['z'], 'kidnap_yaw:=%.4f' % w['yaw'], 'play_duration:=%d' % play]
    extra += args.launch_arg
    cmd = ['bash', os.path.join(HERE, 'run_multifloor.sh'), rec, mp, out, str(initf)] + extra
    with open(os.path.join(out, 'cmd.txt'), 'w') as f:
        f.write('ROS_DOMAIN_ID=%d %s %s\n' % (domain, ' '.join('%s=%s' % kv for kv in cfg['env'].items()), ' '.join(cmd)))
    log = open(os.path.join(out, 'run.log'), 'w')
    timeout = max(args.timeout, play + 150)
    return _spawn(cmd, env, log, out, timeout)


def _spawn(cmd, env, log, out, timeout):
    p = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        p.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
        return 'timeout'
    finally:
        try:
            os.killpg(p.pid, signal.SIGTERM)   # stragglers of our own group
        except ProcessLookupError:
            pass
    open(os.path.join(out, 'DONE'), 'w').write('%d\n' % p.returncode)
    return 'ok'


def run_one_old(tr, mode, results, domain, args):
    out = os.path.join(results, mode, tr['id'])
    if os.path.exists(os.path.join(out, 'poses_floor.csv')) and not args.force and os.path.exists(os.path.join(out, 'DONE')):
        return 'skip'
    notrust = mode.endswith('_notrust')
    if notrust and tr['kind'] == 'cold':
        return 'n/a'
    cam = mode.replace('_notrust', '') == 'camera'
    os.makedirs(out, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), SKIP_EVAL='1')
    extra = ['use_camera_reloc:=%s' % ('true' if cam else 'false'), 'lost_trust_last_pose:=%s' % ('false' if notrust else 'true'),
             'visual_db:=%s' % os.path.join(WS, 'data/maps/p3_s06b_visual')]
    rec = os.path.join(WS, 'data/sim/three_floor_identical', tr['rec'])
    mp = os.path.join(WS, 'data/maps/p3_s06b')
    if tr['kind'] == 'cold':
        env['COLD'] = '1'; env['START_SIM_AT'] = '%.3f' % tr['t0']
        extra += ['play_duration:=22']
        initf = 0
    else:
        w = tr['wrong_pose']
        env['START_SIM_AT'] = '%.3f' % (tr['tk'] - tr['start_before_s'])
        extra += ['kidnap_t:=%.3f' % tr['tk'], 'kidnap_floor:=%d' % tr['floor'], 'kidnap_x:=%.4f' % w['x'], 'kidnap_y:=%.4f' % w['y'], 'kidnap_z:=%.4f' % w['z'],
                  'kidnap_yaw:=%.4f' % w['yaw'], 'play_duration:=%d' % int(tr['start_before_s'] + tr['run_after_s'] + 3)]
        initf = tr['floor']
    extra += args.launch_arg
    cmd = ['bash', os.path.join(HERE, 'run_multifloor.sh'), rec, mp, out, str(initf)] + extra
    log = open(os.path.join(out, 'run.log'), 'w')
    p = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        p.wait(timeout=args.timeout)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
        return 'timeout'
    finally:
        try:
            os.killpg(p.pid, signal.SIGTERM)   # stragglers of our own group
        except ProcessLookupError:
            pass
    open(os.path.join(out, 'DONE'), 'w').write('%d\n' % p.returncode)
    return 'ok'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trials'); ap.add_argument('results')
    ap.add_argument('--modes', default='camera,lidar_only'); ap.add_argument('--domains', default='91,92')
    ap.add_argument('--launch-arg', action='append', default=[]); ap.add_argument('--only', default=''); ap.add_argument('--force', action='store_true'); ap.add_argument('--timeout', type=int, default=260)
    args = ap.parse_args()
    trials = yaml.safe_load(open(args.trials))['trials']
    if args.only:
        keep = set(args.only.split(','))
        trials = [t for t in trials if t['id'] in keep]
    domains = [int(d) for d in args.domains.split(',')]
    jobs = [(tr, m) for tr in trials for m in args.modes.split(',')]
    q = queue.Queue()
    for j in jobs:
        q.put(j)
    free = queue.Queue()
    for d in domains:
        free.put(d)

    def worker():
        while True:
            try:
                tr, m = q.get_nowait()
            except queue.Empty:
                return
            d = free.get()
            t0 = time.time()
            try:
                r = run_one(tr, m, args.results, d, args)
            except Exception as e:   # noqa
                r = 'error %s' % e
            free.put(d)
            print('%s %s domain %d: %s (%.0f s)' % (m, tr['id'], d, r, time.time() - t0), flush=True)

    th = [threading.Thread(target=worker) for _ in domains]
    [t.start() for t in th]
    [t.join() for t in th]


if __name__ == '__main__':
    main()
