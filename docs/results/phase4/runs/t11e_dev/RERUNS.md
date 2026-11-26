# T11e re-runs

None. Every (mode, trial) and tracking job was executed exactly once by `run_dev.sh` (started 20:02:36, finished 22:33:58 IST, one pass, no resume, no `.partial.*`
directory). Infrastructure check over all 132 run directories (s10 main 60, s11 main 60, s11 unmapped 12): every DONE marker holds exit code 0 and every tracking job
returned rc=0 (s11 685 s, s09 614 s, s05 221 s, s04 315 s). The only "process has died" lines in the launch logs are the VIO node exiting with code 2 after a failed static
initialisation in `s11/full/cold_s11_09` and `s11/unmapped/full/unm_s11_02`; the pre-fix runs of the same two (mode, trial) pairs show the same line (a property of the
recording segment, not of this run), the coordinator carried on without odometry, and both trials were scored normally. No re-run was needed or done.
