#!/usr/bin/env python3
"""T11e normal-tracking regression: data/results/phase4/t11c_integration/run_baseline.py (imported, unmodified) with the baseline_tracking jobs
re-pointed to data/results/phase4/t11e_dev/tracking/<rec> (same cmd: full mode, whole recording, known initial pose, run_multifloor.sh).
A half-finished output directory (no results.json) is moved aside to <dir>.partial.<time>. usage: run_tracking.py [rec ...]  (default s11 s09 s04 s05)"""
import os, sys, time
sys.dont_write_bytecode = True
sys.path.insert(0, '/home/aradhy/major_slam_ws/data/results/phase4/t11c_integration')
import run_baseline as rb
T = 'data/results/phase4/t11e_dev/tracking'
rb.JOBS = {r: dict(rec=r, out=T + '/' + r, env={}, args=rb.FULL) for r in ('s11', 's09', 's04', 's05')}
stamp = time.strftime('%Y%m%d%H%M%S')
for r, j in rb.JOBS.items():
    d = j['out']
    if os.path.isdir(d) and not os.path.exists(os.path.join(d, 'results.json')):
        os.rename(d, '%s.partial.%s' % (d, stamp)); print('moved aside half-finished', d, flush=True)
rb.main()
