# Re-runs of the frozen held-out evaluation
None. All 18 planned runs (12 on t02, 6 on c02) were executed once by `run_tunnel_heldout.sh` and are the runs reported. No process crash, no missing
data, no DDS failure: every run has poses.tum, alignment.csv, degeneracy.csv and (VIO runs) vio_odom.tum and a results.json; `grep -l "FATAL\|process has died"`
over the t02 launch logs finds nothing.

## Planner note (added after the run, disclosure)
The frozen plan said "one replay at a time". The planner started the separate s10 held-out kidnap run (domains 91/92) at
03:42 while this run was still going, so t02 F2_rep3 (03:42:17) and all six c02 runs (03:48-04:16) ran with up to two
additional replays on the machine. Different ROS domains (no data cross-talk), but extra CPU load can raise the
VIO-seeded scan-drop rate (coverage / strict lost fraction). F2_rep3 ATE 0.261 m is inside the dev-variance range
(0.232-0.270) and its alignment time is normal (median 36 ms); the done-check margin (0.238 m vs 42.5 m) does not
depend on it. No run was repeated.
