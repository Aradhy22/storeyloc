#!/usr/bin/env python3
"""Runner of the secondary "unmapped start" set of the held-out s11 test (Phase 4). A thin wrapper around the frozen
src/storeyloc_localization/scripts/run_kidnap_trials.py (imported, not copied): everything a cold trial does there is done here unchanged
(COLD=1, START_SIM_AT=t0, no initial pose, initial floor 0, the same mode arguments (MODES), visual_db, cmd.txt, run.log, the DONE marker,
the resume rule, the timeout, at most one replay per ROS domain, kills only its own process group) EXCEPT the play duration, which comes from
the trial (play_s, BAG seconds) instead of the fixed 22 s.

usage: run_unmapped_trials.py <trials_unmapped_s11.yaml> <results_dir> [--modes full,lidar_hyp] [--domains 91,92] [--only id,id] [--force]
         [--timeout 260] [--launch-arg key:=value ...]
  trials YAML entries: {id: unm_s11_NN, kind: cold_unmapped, rec: s11, floor: <true floor>, t0: <sim s>, room: <name>, exit_t: <sim s>,
                        play_s: <bag seconds to play from t0>}      (optional: enter_t, used by eval_unmapped.py only)
  modes: full and lidar_hyp only (the same arguments as the main runner's MODES; `legacy` cannot cold start). Default --modes full,lidar_hyp.
  Each (mode, trial) writes <results_dir>/<mode>/<trial id>/ exactly like the main runner (cmd.txt, run.log, launch.log, poses_floor.csv, events.log,
  DONE) plus unmapped_trial.json (the trial entry and the effective play_duration).

How the play duration gets in without touching the frozen runner: run_kidnap_trials.run_one_t7b hard-codes `play_duration:=22` for a cold trial and
appends `--launch-arg` values after it; ros2 launch keeps the LAST value of a repeated argument (ros2launch.api.parse_launch_arguments: "last one
wins is intentional"). So the trial's play_duration is passed as a final launch arg (and the timeout raised to play + 150 s, which is what the main
runner uses for a long kidnap play). cmd.txt therefore shows `play_duration:=22 ... play_duration:=<play_s>`; the second one is the effective one.

Computing play_s (the trial generator and the dev test use this): play_s_for(rec_dir, t0, exit_t) = bag seconds from the playback start at t0 to the
bag time at which the /clock reaches exit_t + 20 s, plus 1 s (the formula of the main runner's kidnap play duration). Needs a sourced ROS 2 (prep_start.py).
"""
import copy, math, os, sys
sys.dont_write_bytecode = True
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, os.path.join(WS, 'src/storeyloc_localization/scripts'))
import run_kidnap_trials as K   # noqa: E402  (frozen main runner: MODES, run_one_t7b, _spawn, bag_offset, main)

UNMAPPED_MODES = ('full', 'lidar_hyp')
REQUIRED = ('id', 'kind', 'rec', 'floor', 't0', 'room', 'exit_t', 'play_s')
AFTER_EXIT_S = 20.0


def play_s_for(rec_dir, t0, exit_t, after_exit=AFTER_EXIT_S):
    """Bag-time play duration [s] for a cold start at sim time t0 that must cover exit_t + after_exit (same formula as the kidnap trials of the main runner)."""
    end = K.bag_offset(rec_dir, exit_t + after_exit)
    start = K.bag_offset(rec_dir, t0)
    if start is None:
        raise ValueError('t0 %.1f is beyond the end of the recording' % t0)
    return -1 if end is None else int(end - start + 1)   # -1: to the end of the recording (ros2 bag play convention)


def run_one_unmapped(tr, mode, results, domain, args):
    if mode not in UNMAPPED_MODES or tr.get('kind') != 'cold_unmapped':
        return 'n/a'
    play = int(math.ceil(float(tr['play_s'])))
    a = copy.copy(args)                         # per-trial copy: the shared args object is used by the other worker thread
    a.launch_arg = list(args.launch_arg) + ['play_duration:=%d' % play]
    a.timeout = max(args.timeout, play + 150)
    r = K.run_one_t7b(dict(tr, kind='cold'), mode, results, domain, a)   # a cold trial of the main runner (floor / t0 / rec as given)
    if r != 'skip':
        out = os.path.join(results, mode, tr['id'])
        if os.path.isdir(out):
            import json
            json.dump(dict(trial=tr, effective_play_duration_bag_s=play, runner_result=r), open(os.path.join(out, 'unmapped_trial.json'), 'w'), indent=1, default=str)
    return r


def check_trials(path):
    trials = yaml.safe_load(open(path))['trials']
    ids = set()
    for tr in trials:
        miss = [k for k in REQUIRED if k not in tr]
        if miss:
            raise SystemExit('trial %s: missing key(s) %s' % (tr.get('id'), ', '.join(miss)))
        if tr['kind'] != 'cold_unmapped':
            raise SystemExit('trial %s: kind must be cold_unmapped, got %r' % (tr['id'], tr['kind']))
        if not (float(tr['play_s']) > 0 and float(tr['exit_t']) > float(tr['t0'])):
            raise SystemExit('trial %s: need play_s > 0 and exit_t > t0' % tr['id'])
        if tr['id'] in ids:
            raise SystemExit('duplicate trial id %s' % tr['id'])
        ids.add(tr['id'])
    return trials


def main():
    import argparse
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('trials'); pre.add_argument('results'); pre.add_argument('--modes', default=None)
    pa, _ = pre.parse_known_args()
    check_trials(pa.trials)
    if pa.modes is None:
        sys.argv += ['--modes', ','.join(UNMAPPED_MODES)]
    else:
        bad = [m for m in pa.modes.split(',') if m not in UNMAPPED_MODES]
        if bad:
            raise SystemExit('modes %s are not allowed here (only %s)' % (','.join(bad), ','.join(UNMAPPED_MODES)))
    K.run_one = run_one_unmapped                # K.main() looks run_one up in its own module at call time
    K.main()


if __name__ == '__main__':
    main()
