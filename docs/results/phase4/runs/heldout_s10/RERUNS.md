# Re-runs of the frozen s10 cold-start / kidnap evaluation

None. All 75 (mode, trial) runs were executed exactly once by data/results/phase4/heldout/run_kidnap_heldout.sh (started 03:43:01 IST, one pass,
no resume, no `.partial.*` directory). Infrastructure check over all 75 run directories: every DONE marker holds exit code 0, launch.log contains no
"process has died" / non-zero exit / ERROR / segfault line, every run recorded poses and events (cold_s10_11 in full and lidar_hyp published no pose
by itself being unresolved: its coordinator events.log shows the search running for the whole 22 s window, i.e. a system result, not a missing recording),
and the driver's domain guard found nothing else on ROS_DOMAIN_ID 91/92. No trial was re-run for any reason.
