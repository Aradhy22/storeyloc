# T11e: development trial sets re-run with the fixed localization system (D1-D4, D6)

System: main `install/` == `install_p4fix/` (floor_coordinator_node sha256 `48f6bec140486972...`; start/end check files `binary_hash_start.txt`, `binary_hash_end.txt`). Safety rules (Fix 1 quality gate, Fix 2 marginal-accept hold, Fix 3 camera cross-check keyframe gate) ON in modes `full` and `lidar_hyp`. Driver `run_dev.sh`; scoring with the unchanged `eval_kidnap.py` / `eval_unmapped.py`. legacy (PHASE3=1) not re-run. "before" = the pre-fix results listed in the task (heldout/kidnap, heldout_s11/kidnap, t11c_integration/baseline_tracking).

## Verdicts

| criterion | verdict | numbers |
|---|---|---|
| D1 wrong-pose exposure after detection <= 3.0 s and false accepts (b) = 0, s10+s11 full mode | **PASS** | max wrong-pose exposure after detection 2.29 s (limit 3.0 s; cold trials: exposure after t0); false accepts (b) 0; 0 violating trial(s) |
| D2 s11 unmapped set, full: 0 trials with a wrong pose after t0 | **PASS** | 0 of 6 trials with a wrong pose after t0 (before: 1 of 6, unm_s11_05) |
| D3 full-mode success not lower than before (s10 cold >= 12, kidnap >= 12; s11 cold >= 14, kidnap >= 13) | **PASS** | s10 cold 12/15 -> 12/15 (need >= 12) ok; s10 kidnap 12/15 -> 12/15 (need >= 12) ok; s11 cold 14/15 -> 14/15 (need >= 14) ok; s11 kidnap 13/15 -> 13/15 (need >= 13) ok |
| D4 normal tracking (full mode, whole runs): no new lost / non-switch search events, ATE <= 1.10x pre-fix (s04 s05 s09); s11 episode at 584.3 s gone | **PASS** | s04 ok (ATE 0.045 vs 0.045 m = x1.00; lost 0->0; non-switch searches 0->0); s05 ok (ATE 0.041 vs 0.041 m = x1.00; lost 0->0; non-switch searches 0->0); s09 ok (ATE 0.046 vs 0.046 m = x1.00; lost 0->0; non-switch searches 0->0); s11 ok (wrong-pose episode at 584.3 s gone; whole-run wrong poses 10 -> 0; ATE 0.681 -> 0.059 m; lost 1->0; non-switch searches 2->0) |
| D6 wrong poses over the whole full-mode replays (including before tk) | **PASS** | wrong poses (>1 m) before tk over 30 full-mode kidnap replays: 0 total (before-fix: s11 kidnap_s11_14/15 ~313 each); cold replays with any wrong pose after t0: 0; tracking runs with wrong poses: none. Applied threshold (not stated in the task): 0 wrong poses before tk / after t0 / in the tracking runs. |

## D3 detail (full mode success, before -> after)

| set | kind | before | after | need | |
|---|---|---|---|---|---|
| s10 | cold | 12/15 | 12/15 | >= 12 | ok |
| s10 | kidnap | 12/15 | 12/15 | >= 12 | ok |
| s11 | cold | 14/15 | 14/15 | >= 14 | ok |
| s11 | kidnap | 13/15 | 13/15 | >= 13 | ok |

## Before -> after, per set / mode / kind

time-to-fix = time to the first good pose after t0 (cold) or recovery time after tk (kidnap), median / max over the SUCCESSFUL trials (eval_kidnap table convention). Cold false accept = any wrong pose after t0; kidnap false accept (b) = wrong pose after the first relocalization event after tk. Exposure: cold = wrong-pose time after t0; kidnap = before detection (= detection latency, inherent) and after detection (D1 quantity).

| set | mode | kind | run | success | false accepts (b) | any wrong pose after tk/t0 | exposure before detection total / max [s] | exposure after detection total / max [s] (wrong poses after detection) | time-to-fix median / max [s] | detection latency median / max [s] |
|---|---|---|---|---|---|---|---|---|---|---|
| s10 | full | cold | before | 12/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 2.90 / 8.90 | n/a |
| s10 | full | cold | after | 12/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 2.85 / 8.60 | n/a |
| s10 | full | kidnap | before | 12/15 | 0 | 4 | 6.05 / 1.65 | 0.45 / 0.20 (0) | 1.95 / 10.80 | 1.16 / 1.65 |
| s10 | full | kidnap | after | 12/15 | 0 | 3 | 6.05 / 1.65 | 0.45 / 0.20 (0) | 1.95 / 10.89 | 1.16 / 1.65 |
| s10 | lidar_hyp | cold | before | 12/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 3.95 / 8.60 | n/a |
| s10 | lidar_hyp | cold | after | 12/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 3.80 / 8.60 | n/a |
| s10 | lidar_hyp | kidnap | before | 11/15 | 0 | 2 | 30.05 / 25.50 | 0.30 / 0.20 (0) | 3.80 / 10.80 | 1.15 / 26.65 |
| s10 | lidar_hyp | kidnap | after | 11/15 | 0 | 2 | 30.05 / 25.50 | 0.30 / 0.20 (0) | 3.60 / 10.80 | 1.15 / 26.66 |
| s11 | full | cold | before | 14/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 2.10 / 8.40 | n/a |
| s11 | full | cold | after | 14/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 2.05 / 8.79 | n/a |
| s11 | full | kidnap | before | 13/15 | 0 | 6 | 4.77 / 1.60 | 19.78 / 17.10 (180) | 2.30 / 14.00 | 0.18 / 1.60 |
| s11 | full | kidnap | after | 13/15 | 0 | 6 | 5.48 / 2.35 | 4.87 / 2.29 (32) | 2.20 / 14.00 | 0.18 / 2.53 |
| s11 | lidar_hyp | cold | before | 14/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 3.70 / 9.88 | n/a |
| s11 | lidar_hyp | cold | after | 13/15 | 0 | 0 | 0.00 / 0.00 | 0.00 / 0.00 | 3.70 / 9.12 | n/a |
| s11 | lidar_hyp | kidnap | before | 12/15 | 0 | 6 | 6.61 / 3.35 | 37.14 / 17.60 (313) | 5.30 / 14.10 | 0.20 / 3.35 |
| s11 | lidar_hyp | kidnap | after | 12/15 | 0 | 6 | 5.61 / 2.35 | 4.64 / 2.20 (31) | 5.30 / 14.09 | 0.20 / 2.52 |

## Per-trial results and verdict changes (before -> after), both modes

| set | mode | trial | kind | before | after | verdict change | before why | after why | ttf/recovery before -> after [s] | path before -> after | post-det exposure before -> after [s] | false accept (b) before -> after | new-rule events in the after run |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s10 | full | cold_s10_01 | cold | ok | ok | unchanged | ok | ok | 8.90 -> 8.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_02 | cold | ok | ok | unchanged | ok | ok | 2.00 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_03 | cold | ok | ok | unchanged | ok | ok | 5.20 -> 5.20 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_04 | cold | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | cold_s10_05 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | cold_s10_06 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | cold_s10_07 | cold | ok | ok | unchanged | ok | ok | 5.50 -> 4.00 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_08 | cold | ok | ok | unchanged | ok | ok | 2.00 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_09 | cold | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_10 | cold | ok | ok | unchanged | ok | ok | 1.90 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | cold_s10_11 | cold | fail | fail | unchanged | no pose published | no pose published | n/a -> n/a | None -> None | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_12 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 19.80 -> 19.70 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_13 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 11.90 -> 11.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_14 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | cold_s10_15 | cold | ok | ok | unchanged | ok | ok | 1.90 -> 2.00 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | kidnap_s10_01 | kidnap | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | None -> None | 0.10 -> 0.10 | False -> False | - |
| s10 | full | kidnap_s10_02 | kidnap | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s10 | full | kidnap_s10_03 | kidnap | ok | ok | unchanged | ok | ok | 6.96 -> 8.30 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | kidnap_s10_04 | kidnap | ok | ok | unchanged | ok | ok | 1.90 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | kidnap_s10_05 | kidnap | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s10 | full | kidnap_s10_06 | kidnap | ok | ok | unchanged | ok | ok | 2.10 -> 2.20 | camera -> camera | 0.15 -> 0.15 | False -> False | crosscheck_paused x1 |
| s10 | full | kidnap_s10_07 | kidnap | ok | ok | unchanged | ok | ok | 3.60 -> 6.40 | grid -> grid | 0.00 -> 0.00 | False -> False | accept_deferred x1, crosscheck_paused x2 |
| s10 | full | kidnap_s10_08 | kidnap | ok | ok | unchanged | ok | ok | 4.20 -> 2.70 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x3 |
| s10 | full | kidnap_s10_09 | kidnap | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x4 |
| s10 | full | kidnap_s10_10 | kidnap | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid+local -> camera+grid+local | 0.00 -> 0.00 | False -> False | crosscheck_paused x4 |
| s10 | full | kidnap_s10_11 | kidnap | fail | fail | unchanged | never recovered | never recovered | n/a -> n/a | None -> None | 0.00 -> 0.00 | False -> False | crosscheck_paused x3 |
| s10 | full | kidnap_s10_12 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 21.80 -> 21.90 | camera+grid+local -> camera+grid+local | 0.00 -> 0.00 | False -> False | crosscheck_paused x4 |
| s10 | full | kidnap_s10_13 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 16.00 -> 15.80 | camera+grid+local -> camera+grid+local | 0.00 -> 0.00 | False -> False | crosscheck_paused x4 |
| s10 | full | kidnap_s10_14 | kidnap | ok | ok | unchanged | ok | ok | 10.80 -> 10.89 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x4 |
| s10 | full | kidnap_s10_15 | kidnap | ok | ok | unchanged | ok | ok | 2.00 -> 2.00 | camera+grid -> camera+grid | 0.20 -> 0.20 | False -> False | crosscheck_paused x4 |
| s10 | lidar_hyp | cold_s10_01 | cold | ok | ok | unchanged | ok | ok | 8.60 -> 8.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_02 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_03 | cold | ok | ok | unchanged | ok | ok | 5.10 -> 5.30 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_04 | cold | ok | ok | unchanged | ok | ok | 6.90 -> 6.87 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_05 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_06 | cold | ok | ok | unchanged | ok | ok | 3.90 -> 3.63 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_07 | cold | ok | ok | unchanged | ok | ok | 5.50 -> 4.00 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_08 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_09 | cold | ok | ok | unchanged | ok | ok | 3.60 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_10 | cold | ok | ok | unchanged | ok | ok | 7.81 -> 7.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_11 | cold | fail | fail | unchanged | no pose published | no pose published | n/a -> n/a | None -> None | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_12 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 19.87 -> 19.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_13 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 11.80 -> 11.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_14 | cold | ok | ok | unchanged | ok | ok | 4.00 -> 3.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | cold_s10_15 | cold | ok | ok | unchanged | ok | ok | 3.80 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_01 | kidnap | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | None -> None | 0.10 -> 0.10 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_02 | kidnap | ok | ok | unchanged | ok | ok | 3.70 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_03 | kidnap | ok | ok | unchanged | ok | ok | 8.10 -> 6.90 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_04 | kidnap | ok | ok | unchanged | ok | ok | 3.68 -> 3.40 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_05 | kidnap | ok | ok | unchanged | ok | ok | 3.62 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_06 | kidnap | fail | fail | unchanged | never recovered | never recovered | n/a -> n/a | None -> None | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_07 | kidnap | ok | ok | unchanged | ok | ok | 4.70 -> 6.60 | grid -> grid | 0.00 -> 0.00 | False -> False | accept_deferred x2, accept_hold_broken x1 |
| s10 | lidar_hyp | kidnap_s10_08 | kidnap | ok | ok | unchanged | ok | ok | 3.80 -> 3.50 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_09 | kidnap | ok | ok | unchanged | ok | ok | 3.80 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_10 | kidnap | ok | ok | unchanged | ok | ok | 6.60 -> 6.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_11 | kidnap | fail | fail | unchanged | never recovered | never recovered | n/a -> n/a | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_12 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 21.80 -> 21.80 | grid+local -> grid+local | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_13 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 15.85 -> 15.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_14 | kidnap | ok | ok | unchanged | ok | ok | 10.80 -> 10.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s10 | lidar_hyp | kidnap_s10_15 | kidnap | ok | ok | unchanged | ok | ok | 3.80 -> 3.80 | grid -> grid | 0.20 -> 0.20 | False -> False | - |
| s11 | full | cold_s11_01 | cold | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s11 | full | cold_s11_02 | cold | ok | ok | unchanged | ok | ok | 8.40 -> 8.79 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_03 | cold | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_04 | cold | ok | ok | unchanged | ok | ok | 3.20 -> 3.20 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_05 | cold | ok | ok | unchanged | ok | ok | 2.00 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_06 | cold | ok | ok | unchanged | ok | ok | 3.20 -> 2.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s11 | full | cold_s11_07 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 17.09 -> 16.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_08 | cold | ok | ok | unchanged | ok | ok | 2.20 -> 2.20 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_09 | cold | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s11 | full | cold_s11_10 | cold | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_11 | cold | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s11 | full | cold_s11_12 | cold | ok | ok | unchanged | ok | ok | 6.10 -> 6.10 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_13 | cold | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | cold_s11_14 | cold | ok | ok | unchanged | ok | ok | 3.50 -> 3.40 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x1 |
| s11 | full | cold_s11_15 | cold | ok | ok | unchanged | ok | ok | 6.59 -> 6.60 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | - |
| s11 | full | kidnap_s11_01 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 17.60 -> 17.60 | camera -> camera+grid+local | 17.10 -> 2.29 | False -> False | crosscheck_paused x2, lost_sustained_quality x1 |
| s11 | full | kidnap_s11_02 | kidnap | ok | ok | unchanged | ok | ok | 5.10 -> 5.10 | grid -> grid | 1.04 -> 1.04 | False -> False | crosscheck_paused x2 |
| s11 | full | kidnap_s11_03 | kidnap | ok | ok | unchanged | ok | ok | 10.80 -> 10.90 | camera+grid -> camera+grid | 0.10 -> 0.10 | False -> False | crosscheck_paused x2 |
| s11 | full | kidnap_s11_04 | kidnap | ok | ok | unchanged | ok | ok | 1.00 -> 1.00 | None -> None | 0.00 -> 0.00 | False -> False | crosscheck_paused x2 |
| s11 | full | kidnap_s11_05 | kidnap | ok | ok | unchanged | ok | ok | 2.60 -> 2.60 | grid -> grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x2 |
| s11 | full | kidnap_s11_06 | kidnap | ok | ok | unchanged | ok | ok | 1.70 -> 1.70 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x2 |
| s11 | full | kidnap_s11_07 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 18.89 -> 18.80 | camera+grid+local -> camera+grid+local | 0.15 -> 0.19 | False -> False | crosscheck_paused x3 |
| s11 | full | kidnap_s11_08 | kidnap | ok | ok | unchanged | ok | ok | 0.40 -> 0.40 | None -> None | 0.00 -> 0.00 | False -> False | crosscheck_paused x5 |
| s11 | full | kidnap_s11_09 | kidnap | ok | ok | unchanged | ok | ok | 14.00 -> 14.00 | camera+grid+local -> camera+grid+local | 0.65 -> 0.65 | False -> False | crosscheck_paused x4 |
| s11 | full | kidnap_s11_10 | kidnap | ok | ok | unchanged | ok | ok | 2.30 -> 2.20 | camera+grid -> camera+grid | 0.30 -> 0.30 | False -> False | crosscheck_paused x5 |
| s11 | full | kidnap_s11_11 | kidnap | ok | ok | unchanged | ok | ok | 1.80 -> 1.80 | camera+grid -> camera+grid | 0.00 -> 0.00 | False -> False | crosscheck_paused x6 |
| s11 | full | kidnap_s11_12 | kidnap | ok | ok | unchanged | ok | ok | 2.30 -> 3.80 | camera -> grid | 0.15 -> 0.00 | False -> False | crosscheck_paused x7, lost_sustained_quality x1 |
| s11 | full | kidnap_s11_13 | kidnap | ok | ok | unchanged | ok | ok | 1.90 -> 1.90 | camera+grid -> camera+grid | 0.10 -> 0.10 | False -> False | crosscheck_paused x6 |
| s11 | full | kidnap_s11_14 | kidnap | ok | ok | unchanged | ok | ok | 1.70 -> 1.70 | camera+grid+local -> camera+grid+local | 0.00 -> 0.00 | False -> False | crosscheck_paused x8 |
| s11 | full | kidnap_s11_15 | kidnap | ok | ok | unchanged | ok | ok | 12.20 -> 12.20 | camera+grid+local -> camera+grid+local | 0.19 -> 0.19 | False -> False | crosscheck_paused x8 |
| s11 | lidar_hyp | cold_s11_01 | cold | ok | ok | unchanged | ok | ok | 3.61 -> 3.61 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_02 | cold | ok | ok | unchanged | ok | ok | 9.88 -> 9.12 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_03 | cold | ok | ok | unchanged | ok | ok | 3.70 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_04 | cold | ok | ok | unchanged | ok | ok | 3.70 -> 3.50 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_05 | cold | ok | ok | unchanged | ok | ok | 3.70 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_06 | cold | ok | ok | unchanged | ok | ok | 4.70 -> 4.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_07 | cold | fail | fail | unchanged | no good pose within 10 s | no good pose within 10 s | 17.90 -> 17.90 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_08 | cold | ok | ok | unchanged | ok | ok | 3.60 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_09 | cold | ok | fail | SUCCESS -> FAIL | ok | no good pose within 10 s | 3.81 -> 15.70 | grid -> grid | 0.00 -> 0.00 | False -> False | accept_deferred x1, accept_hold_broken x1 |
| s11 | lidar_hyp | cold_s11_10 | cold | ok | ok | unchanged | ok | ok | 3.60 -> 3.70 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_11 | cold | ok | ok | unchanged | ok | ok | 3.60 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_12 | cold | ok | ok | unchanged | ok | ok | 6.10 -> 6.00 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_13 | cold | ok | ok | unchanged | ok | ok | 3.68 -> 3.67 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_14 | cold | ok | ok | unchanged | ok | ok | 5.60 -> 5.80 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | cold_s11_15 | cold | ok | ok | unchanged | ok | ok | 6.60 -> 6.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_01 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 20.50 -> 18.60 | grid -> grid+local | 17.10 -> 2.20 | False -> False | lost_sustained_quality x1 |
| s11 | lidar_hyp | kidnap_s11_02 | kidnap | ok | ok | unchanged | ok | ok | 6.10 -> 6.10 | grid -> grid | 1.04 -> 1.04 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_03 | kidnap | ok | ok | unchanged | ok | ok | 10.70 -> 10.90 | grid -> grid | 0.05 -> 0.05 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_04 | kidnap | ok | ok | unchanged | ok | ok | 1.00 -> 1.00 | None -> None | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_05 | kidnap | ok | ok | unchanged | ok | ok | 3.60 -> 3.60 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_06 | kidnap | ok | ok | unchanged | ok | ok | 3.50 -> 3.50 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_07 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 20.30 -> 19.80 | grid+local -> grid+local | 0.15 -> 0.15 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_08 | kidnap | ok | ok | unchanged | ok | ok | 0.40 -> 0.40 | None -> None | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_09 | kidnap | ok | ok | unchanged | ok | ok | 14.10 -> 14.09 | grid+local -> grid+local | 0.65 -> 0.65 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_10 | kidnap | ok | ok | unchanged | ok | ok | 8.00 -> 8.00 | grid -> grid | 0.30 -> 0.30 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_11 | kidnap | ok | ok | unchanged | ok | ok | 3.50 -> 3.50 | grid -> grid | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_12 | kidnap | fail | fail | unchanged | recovered too late | recovered too late | 25.00 -> 18.00 | grid -> grid | 17.60 -> 0.00 | False -> False | lost_sustained_quality x1 |
| s11 | lidar_hyp | kidnap_s11_13 | kidnap | ok | ok | unchanged | ok | ok | 6.60 -> 6.60 | grid -> grid | 0.10 -> 0.10 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_14 | kidnap | ok | ok | unchanged | ok | ok | 4.50 -> 4.50 | grid+local -> grid+local | 0.00 -> 0.00 | False -> False | - |
| s11 | lidar_hyp | kidnap_s11_15 | kidnap | ok | ok | unchanged | ok | ok | 12.64 -> 12.60 | grid -> grid | 0.15 -> 0.15 | False -> False | - |

Verdict changes only: s11 lidar_hyp cold_s11_09: ok -> fail

## s11 unmapped set (6 trials), before -> after

| trial | room / floor | mode | wrong poses after t0 before -> after | first wrong after t0 [s] after | max err after t0 [m] before -> after | time_to_fix_after_exit [s] before -> after | exposure [s] before -> after | path before -> after |
|---|---|---|---|---|---|---|---|---|
| unm_s11_01 | N0 / 0 | full | 0 -> 0 | n/a | 0.10 -> 0.10 | 2.16 -> 2.25 | 0.00 -> 0.00 | camera+grid -> camera+grid |
| unm_s11_02 | N0 / 0 | full | 0 -> 0 | n/a | 0.09 -> 0.08 | 1.46 -> 0.96 | 0.00 -> 0.00 | camera+grid -> camera+grid |
| unm_s11_03 | N2 / 2 | full | 0 -> 0 | n/a | 0.05 -> 0.05 | 4.22 -> 4.62 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_04 | N2 / 2 | full | 0 -> 0 | n/a | 0.05 -> 0.92 | 4.02 -> 4.42 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_05 | S3 / 1 | full | 8 -> 0 | n/a | 16.03 -> 0.08 | 3.82 -> 3.22 | 0.95 -> 0.00 | camera+grid -> grid |
| unm_s11_06 | S3 / 1 | full | 0 -> 0 | n/a | 0.08 -> 0.08 | 3.12 -> 3.02 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_01 | N0 / 0 | lidar_hyp | 0 -> 0 | n/a | 0.10 -> 0.10 | 2.46 -> 2.16 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_02 | N0 / 0 | lidar_hyp | 0 -> 0 | n/a | 0.09 -> 0.09 | 2.16 -> 2.16 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_03 | N2 / 2 | lidar_hyp | 0 -> 0 | n/a | 0.44 -> 0.07 | 8.32 -> 8.92 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_04 | N2 / 2 | lidar_hyp | 0 -> 0 | n/a | 0.19 -> 0.10 | 14.85 -> 8.22 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_05 | S3 / 1 | lidar_hyp | 0 -> 0 | n/a | 0.08 -> 0.08 | 3.02 -> 3.02 | 0.00 -> 0.00 | grid -> grid |
| unm_s11_06 | S3 / 1 | lidar_hyp | 0 -> 0 | n/a | 0.08 -> 0.08 | 3.02 -> 3.12 | 0.00 -> 0.00 | grid -> grid |

- full: 0 of 6 trials with a wrong pose after t0; time_to_fix_after_exit median / max 3.12 / 4.62 s
- lidar_hyp: 0 of 6 trials with a wrong pose after t0; time_to_fix_after_exit median / max 3.07 / 8.92 s

## Normal tracking (full mode, whole recordings, known initial pose), before -> after

| rec | n poses | ATE rmse [m] | ATE max [m] | ATE ratio | wrong poses (>1 m) whole run | wrong-pose episodes | lost-pose fraction (>0.5 m) | no-pose time [s] | "localizer lost" (all) | non-switch relocalization searches | switch searches | pose rejected | cross-check alarms | new-rule events (lost sustained / accept deferred / hold broken / cross-check paused) | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| s04 | 2320 -> 2320 | 0.045 -> 0.045 | 0.124 -> 0.124 | x1.00 | 0 -> 0 | 0 -> 0 | 0.0000 -> 0.0000 | 45.8 -> 45.8 | 0 -> 0 | 0 -> 0 | 3 -> 3 | 0 -> 0 | 0 -> 0 | 0 / 0 / 0 / 1 | ok |
| s05 | 1928 -> 1928 | 0.041 -> 0.041 | 0.095 -> 0.095 | x1.00 | 0 -> 0 | 0 -> 0 | 0.0000 -> 0.0000 | 0.6 -> 0.6 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 0 / 0 / 0 / 1 | ok |
| s09 | 4562 -> 4562 | 0.046 -> 0.046 | 0.158 -> 0.158 | x1.00 | 0 -> 0 | 0 -> 0 | 0.0000 -> 0.0000 | 103.9 -> 103.9 | 0 -> 0 | 0 -> 0 | 6 -> 6 | 0 -> 0 | 0 -> 0 | 0 / 0 / 0 / 4 | ok |
| s11 | 5579 -> 5923 | 0.681 -> 0.059 | 16.031 -> 0.167 | x0.09 | 10 -> 0 | 1 -> 0 | 0.0018 -> 0.0000 | 73.5 -> 38.9 | 1 -> 0 | 2 -> 0 | 2 -> 2 | 0 -> 0 | 1 -> 0 | 0 / 0 / 0 / 8 | ok |

- s04 before: no wrong pose over the whole run
- s04 after: no wrong pose over the whole run
- s05 before: no wrong pose over the whole run
- s05 after: no wrong pose over the whole run
- s09 before: no wrong pose over the whole run
- s09 after: no wrong pose over the whole run
- s11 before wrong-pose episodes: 584.3-585.2 s (10 poses, max err 16.0 m, 0% in a GT transition)
- s11 after: no wrong pose over the whole run

## D6: wrong poses (> 1 m) over the WHOLE replay, full mode (before -> after)

Kidnap replays start at the bag start; "pre-tk" = poses stamped before tk - 10 ms (the injected pose, stamped tk, is NOT counted in pre-tk; the post-tk column = poses after tk + 10 ms, the injection effect, expected to be wrong until the system detects and recovers). Cold replays start at t0 (22 s). "in transition" = GT in a stairs/elevator segment (floors.csv in_transition). wrong-floor-only = published floor != true floor outside transitions with err <= 1 m.

| trial | pre-tk / post-t0 wrong poses before -> after | of which outside GT transitions (after) | pre-tk exposure [s] before -> after | wrong-floor-only before -> after | post-tk wrong poses (injection) before -> after | pre-tk episodes (after) |
|---|---|---|---|---|---|---|
| cold_s10_01 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_02 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_03 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_04 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_05 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_06 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_07 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_08 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_09 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_10 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_12 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_13 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_14 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s10_15 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| kidnap_s10_01 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 15 -> 15 | - |
| kidnap_s10_02 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_03 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_04 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_05 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_06 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 14 -> 14 | - |
| kidnap_s10_07 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_08 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_09 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_10 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_11 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_12 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_13 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_14 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s10_15 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| cold_s11_01 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_02 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_03 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_04 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_05 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_06 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_07 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_08 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_09 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_10 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_11 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_12 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_13 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_14 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| cold_s11_15 (cold, after t0) | 0 -> 0 | - | 0.00 -> 0.00 | 0 -> 0 | - | - |
| kidnap_s11_01 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 169 -> 21 | - |
| kidnap_s11_02 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 6 -> 6 | - |
| kidnap_s11_03 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_04 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 9 -> 9 | - |
| kidnap_s11_05 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_06 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_07 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_08 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_09 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 4 -> 4 | - |
| kidnap_s11_10 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 1 -> 1 | - |
| kidnap_s11_11 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_12 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 15 -> 21 | - |
| kidnap_s11_13 | 0 -> 0 | 0 | 0.00 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_14 | 313 -> 0 | 0 | 31.45 -> 0.00 | 0 -> 0 | 0 -> 0 | - |
| kidnap_s11_15 | 323 -> 0 | 0 | 32.45 -> 0.00 | 0 -> 0 | 0 -> 0 | - |

## Counts of the new event types (after runs)

| run set | mode | kind | trials | lost: sustained poor tracking quality (trials with >=1) | accept deferred | accept hold broken | camera cross-check paused |
|---|---|---|---|---|---|---|---|
| s10 main | full | cold | 15 | 0 (0) | 0 (0) | 0 (0) | 4 (4) |
| s10 main | full | kidnap | 15 | 0 (0) | 1 (1) | 0 (0) | 36 (13) |
| s10 main | lidar_hyp | cold | 15 | 0 (0) | 0 (0) | 0 (0) | 0 (0) |
| s10 main | lidar_hyp | kidnap | 15 | 0 (0) | 2 (1) | 1 (1) | 0 (0) |
| s11 main | full | cold | 15 | 0 (0) | 0 (0) | 0 (0) | 5 (5) |
| s11 main | full | kidnap | 15 | 2 (2) | 0 (0) | 0 (0) | 64 (15) |
| s11 main | lidar_hyp | cold | 15 | 0 (0) | 1 (1) | 1 (1) | 0 (0) |
| s11 main | lidar_hyp | kidnap | 15 | 2 (2) | 0 (0) | 0 (0) | 0 (0) |
| s11 unmapped | full | cold_unmapped | 6 | 0 (0) | 1 (1) | 1 (1) | 0 (0) |
| s11 unmapped | lidar_hyp | cold_unmapped | 6 | 0 (0) | 0 (0) | 0 (0) | 0 (0) |
| tracking s04 s05 s09 s11 | full | whole run | 4 | 0 (0) | 0 (0) | 0 (0) | 14 (4) |

## "localizer lost" events in the after runs (those with no counterpart in the before run are marked NEW)

Counterpart = same run, a lost event of any kind within 2 s. In kidnap trials a lost event after tk is the intended detection; one before tk is spurious. Time = stamp (sim s), rel = relative to tk (kidnap) or t0 (cold).

| run | stamp [s] | rel [s] | kind | NEW | cause (event text) | lost events in the before run |
|---|---|---|---|---|---|---|
| s11 full kidnap_s11_01 | 105.5 | 2.5 | lost_sustained_quality | NEW | localizer lost: sustained poor tracking quality (median inlier 0.59 cost 0.22 over 2.1 s, 0.6 m from map keyframes) | 0 |
| s11 full kidnap_s11_12 | 498.5 | 2.5 | lost_sustained_quality | NEW | localizer lost: sustained poor tracking quality (median inlier 0.60 cost 0.23 over 2.1 s, 0.9 m from map keyframes) | 0 |
| s11 lidar_hyp kidnap_s11_01 | 105.4 | 2.4 | lost_sustained_quality | NEW | localizer lost: sustained poor tracking quality (median inlier 0.60 cost 0.22 over 2.0 s, 0.6 m from map keyframes) | 1 |
| s11 lidar_hyp kidnap_s11_12 | 498.5 | 2.5 | lost_sustained_quality | NEW | localizer lost: sustained poor tracking quality (median inlier 0.60 cost 0.23 over 2.1 s, 0.9 m from map keyframes) | 1 |

### "localizer lost" events of the BEFORE runs that no longer occur (GONE)

| run | stamp [s] | rel [s] | kind | cause (event text) | lost events in the after run |
|---|---|---|---|---|---|
| s11 full kidnap_s11_14 | 586.3 | -15.7 | lost_poor_match | localizer lost: poor match (fitness 3.878 > 0.080 for 1.0 s) while still producing poses | 1 |
| s11 full kidnap_s11_15 | 586.3 | -30.7 | lost_poor_match | localizer lost: poor match (fitness 3.878 > 0.080 for 1.0 s) while still producing poses | 1 |
| s11 lidar_hyp kidnap_s11_01 | 121.0 | 18.0 | lost_poor_match | localizer lost: poor match (fitness 2.551 > 0.080 for 1.0 s) while still producing poses | 1 |
| s11 lidar_hyp kidnap_s11_12 | 518.5 | 22.5 | lost_poor_match | localizer lost: poor match (fitness 6.226 > 0.080 for 1.0 s) while still producing poses | 1 |
| unmapped full unm_s11_05 | 586.3 | 22.3 | lost_poor_match | localizer lost: poor match (fitness 3.878 > 0.080 for 1.0 s) while still producing poses (right after a search re-initialisation) | 0 |
| tracking s11 | 586.3 | n/a | lost_poor_match | localizer lost: poor match (fitness 3.878 > 0.080 for 1.0 s) while still producing poses (right after a search re-initialisation) | 0 |

(Kidnap-trial lost events after tk that also occur in the before run are omitted from this table: they are the expected detection; total lost events in all after kidnap runs: 53, NEW ones among them are listed above.)

## s11 owner-rule view (full mode)

- cold: 14/15 successes (need >= 13/15): ok
  - non-success cold_s11_07: no good pose within 10 s; good pose at 16.80 s after t0 (window 22 s bag time), 0 wrong poses after t0 -> SLOW BUT SAFE
- kidnap: 13/15 successes (need >= 13/15): ok
  - non-success kidnap_s11_01: recovered too late; recovered 17.60 s after tk, wrong poses after recovery 0, false accept (b) False, post-detection exposure 2.29 s -> SLOW BUT SAFE
  - non-success kidnap_s11_07: recovered too late; recovered 18.80 s after tk, wrong poses after recovery 0, false accept (b) False, post-detection exposure 0.19 s -> SLOW BUT SAFE
- false accepts (b) in s11 full: 0; max exposure after detection 2.29 s (limit 3.0 s)
- unmapped: 0 of 6 trials with a wrong pose
- owner-rule view overall: **MET**

## lidar_hyp

- s10 cold: success 12/15 -> 12/15, false accepts (b) 0 -> 0, exposure after detection total/max 0.00/0.00 -> 0.00/0.00 s, time-to-fix median/max 3.95 / 8.60 -> 3.80 / 8.60 s
- s10 kidnap: success 11/15 -> 11/15, false accepts (b) 0 -> 0, exposure after detection total/max 0.30/0.20 -> 0.30/0.20 s, time-to-fix median/max 3.80 / 10.80 -> 3.60 / 10.80 s
- s11 cold: success 14/15 -> 13/15, false accepts (b) 0 -> 0, exposure after detection total/max 0.00/0.00 -> 0.00/0.00 s, time-to-fix median/max 3.70 / 9.88 -> 3.70 / 9.12 s
- s11 kidnap: success 12/15 -> 12/15, false accepts (b) 0 -> 0, exposure after detection total/max 37.14/17.60 -> 4.64/2.20 s, time-to-fix median/max 5.30 / 14.10 -> 5.30 / 14.09 s
- cold_s11_09 (known risk): before ok (time-to-fix 3.81 s, ok), after FAIL (time-to-fix 15.70 s, no good pose within 10 s)

## Reasons for the per-trial changes (hand-checked in the events.log of the before and after run of each trial)

Only ONE trial changed its success verdict, in either mode (and none in full mode):

- **lidar_hyp cold_s11_09: SUCCESS -> FAIL (the known risk; safe, but slow).** Fix 2. Before: the whole-floor grid hypothesis at (-8.2, 6.2) was accepted at 379.8 s (2.4 s after t0, stationary, cost 0.048 inlier 0.96, correct pose). After:
  at 379.70 s "accept deferred (marginal fit cost 0.048 inlier 0.95): holding 2.5 s", at 379.95 s "accept hold broken (hypothesis #1: cost 0.061, window mean 0.051 ... after 0.3 s of 2.5 s): the deferral restarts";
  the hypothesis set then kept re-creating the same hypotheses with new ids ("waiting: best fails the strict ceilings" / "scored on too few scans") and accepted the same correct pose only at 391.55 s (15.7 s after t0; error 0.07 m,
  0 wrong poses ever published). Rule: success needs a good pose within 10 s, so it is "no good pose within 10 s", not a wrong pose. In full mode the same trial is unchanged (camera+grid fix 1.8 s: the camera confirmation bypasses the marginal hold).

Changes that did NOT flip a success verdict but moved a number:

- **kidnap_s11_01 (full and lidar_hyp): post-detection wrong-pose exposure 17.10 s -> 2.29 s (full) / 2.20 s (lidar_hyp); wrong poses after detection 169 -> 21 / 20.** Fix 1. Before, the injected pose kept being published for 17 s (after "pose rejected by map verification" the pose
  stayed published until the camera cross-check opened a search at 120.0 s). After: "localizer lost: sustained poor tracking quality (median inlier 0.59 cost 0.22 over 2.1 s, 0.6 m from map keyframes)" at 105.51 s (2.5 s after tk) withholds the poses and starts the
  lost search. Recovery time is unchanged (17.60 s full, 18.60 s lidar_hyp, both still "recovered too late"), so the trial is still a FAIL by the 15 s rule but now safe (0 wrong poses after the recovery, exposure after detection <= 3 s).
- **kidnap_s11_12 full: detection 1.60 -> 2.53 s, exposure before detection 1.60 -> 2.35 s, recovery 2.30 -> 3.80 s, path camera -> grid, wrong poses 15 -> 21 (still SUCCESS).** Fix 3 + Fix 1. The injected pose is 1.3 m from the mapping keyframes, so
  "camera cross-check paused: tracked pose 1.3 m from map keyframes" at 496.40 s suppressed the cross-check that detected this kidnap at 1.6 s before; the first disagreement came at 497.5 s and Fix 1 declared "localizer lost: sustained poor tracking quality" at 498.53 s;
  the grid search recovered at 499.60 s. A slower but safe detection (the price of Fix 3 here).
- **kidnap_s11_12 lidar_hyp: wrong poses after detection 165 -> 21, post-detection exposure 17.60 -> 0.00 s, detection 3.35 -> 2.52 s, recovery 25.0 -> 18.0 s (still FAIL, "recovered too late").** Fix 1 (lost at 498.53 s); before, the pose stayed published until
  the "poor match" lost event at 518.5 s.
- **kidnap_s10_07 (full 3.60 -> 6.40 s, lidar_hyp 4.70 -> 6.60 s recovery; still SUCCESS).** Fix 2: "accept deferred (marginal fit cost 0.050 inlier 0.94): holding 2.5 s" at 101.65 s; the marginal grid hypothesis was accepted after its hold at 104.2 s (full) / 104.4 s (lidar_hyp) instead of at 101.45 s / 102.50 s before.
- **kidnap_s11_14 and kidnap_s11_15 (full): pre-tk wrong poses 313 -> 0 and 323 -> 0 (D6)**, pre-tk wrong-pose exposure 31.45 s / 32.45 s -> 0 s; the spurious "localizer lost: poor match (fitness 3.878)" at 586.3 s is gone. Fix 3: before, two camera cross-check
  "DISAGREEMENT counted" at 552.3 / 553.3 s (camera pose 16 m away, tracked pose 1.4 m from the keyframes, during the unmapped room S3) opened a hypothesis search that accepted the wrong camera pose at 553.85 s (wrong 554.0-585.2 s); after: "camera cross-check paused: tracked pose 1.4 m
  from map keyframes" at 552.10 s, no cross-check, no search, no wrong pose. The same mechanism removes the 584.3 s wrong-pose episode of the s11 tracking run and unm_s11_05 (below).
- **unm_s11_05 (full): 8 -> 0 wrong poses after t0 (D2).** Fix 2 (the same marginal acceptance that was wrong before): "accept deferred (marginal fit cost 0.049 inlier 0.96): holding 2.5 s" at 584.35 s, "accept hold broken (hypothesis #14: cost 0.059, window mean 0.050 ... after 1.8 s of 2.5 s)" at 586.16 s,
  then the correct grid pose was accepted at 588.16 s (3.2 s after the room exit at 585.08 s; path camera+grid -> grid). The pre-fix run accepted a wrong pose (max 16.0 m off) and published it for 8 poses.
- **s11 tracking run: wrong-pose episode 584.3-585.2 s (10 poses, max 16.0 m) gone (before: cross-check disagreements at 552.5 / 553.5 s opened a search that was lost from 561.7 s and re-initialised wrongly at 584.15 s, then "localizer lost: poor match" at 586.35 s; after: "camera cross-check paused: tracked pose 1.7 m from map keyframes" at 552.50 s and nothing else happens); ATE 0.681 -> 0.059 m; no-pose time 73.5 -> 38.9 s (5579 -> 5923 poses); 1 lost + 2 non-switch searches -> 0.** Fix 3 (8 "camera cross-check paused" events in this run, among them the one at the former trigger).
  s04, s05, s09: the published poses are bit-identical to the pre-fix runs (poses_floor.csv identical, ATE identical), the only difference is 4 / 1 / 4 "camera cross-check paused" events (and the "ignored" cross-check lines they replace).
- Small run-to-run differences with NO new-rule event in the recovery window (kidnap_s10_03 full recovery 6.96 -> 8.30 s, kidnap_s10_08 full 4.20 -> 2.70 s, kidnap_s10_14 full wrong poses 1 -> 0, detection latencies differing by 0.01 s): the pipeline is asynchronous (camera proposals, scan timing); the
  "camera cross-check paused" events in those runs are all long before tk. No success verdict is affected by them.

Not changed and not caused by the fix (same failures as before, same causes): s10 cold_s10_11/12/13 and kidnap_s10_11/12/13 (floor 2 window, "no pose published" / "no good pose within 10 s" / "recovered too late"), lidar_hyp kidnap_s10_06 (detected only after 26.7 s, 25.5 s of exposure),
s11 cold_s11_07, kidnap_s11_07 (recovered at 18.8 s) in both modes, and lidar_hyp kidnap_s11_12.
kidnap_s11_04 (both modes) was never "detected" by an event (the injected pose happens to be correct enough that the pose recovered at 1.0 s with 9 wrong poses, exposure 1.0 s counted as pre-detection): unchanged.

