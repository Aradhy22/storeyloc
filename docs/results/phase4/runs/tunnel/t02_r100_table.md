| config | published/scans (coverage) | ATE all [m] | ATE stretch abs(x)<50 [m] | max err [m] | lost fraction | strict lost fraction | longest gap [s] | final err [m] | flagged (stretch / outside) | remap removed [m] mean / sum | seed sources |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L1 rep1 | 3200/3261 (0.98) | 85.086 | 67.715 | 171.22 | 0.704 | 0.704 | 0.1 | 27.77 | - | - | imu_preintegration 0.98, previous_delta 0.02 |
| L1 rep2 | 3200/3261 (0.98) | 85.086 | 67.715 | 171.22 | 0.704 | 0.704 | 0.1 | 27.77 | - | - | imu_preintegration 0.98, previous_delta 0.02 |
| L1 rep3 | 3200/3261 (0.98) | 85.086 | 67.715 | 171.22 | 0.704 | 0.704 | 0.1 | 27.77 | - | - | imu_preintegration 0.98, previous_delta 0.02 |
| L2 rep1 | 1567/3261 (0.48) | 43.797 | 74.563 | 109.41 | 0.772 | 0.772 | 0.2 | 109.41 | 0.71 / 0.47 | - | imu_preintegration 0.66, previous_delta 0.34 |
| L2 rep2 | 1761/3261 (0.54) | 40.108 | 62.001 | 130.19 | 0.771 | 0.771 | 0.2 | 130.19 | 0.82 / 0.31 | - | imu_preintegration 0.59, previous_delta 0.41 |
| L2 rep3 | 1591/3261 (0.49) | 43.675 | 74.057 | 109.34 | 0.772 | 0.772 | 0.1 | 109.34 | 0.69 / 0.48 | - | imu_preintegration 0.66, previous_delta 0.34 |
| F1 rep1 | 2715/3261 (0.83) | 4.561 | 4.134 | 7.55 | 0.674 | 0.705 | 0.3 | 6.22 | 1.00 / 0.68 | - | odom_tf_prediction 0.99, previous_delta 0.01 |
| F1 rep2 | 2955/3261 (0.91) | 7.518 | 7.215 | 16.01 | 0.693 | 0.706 | 6.8 | 15.01 | 1.00 / 0.79 | - | odom_tf_prediction 0.99, previous_delta 0.01 |
| F1 rep3 | 3014/3261 (0.92) | 8.589 | 8.426 | 16.07 | 0.713 | 0.720 | 6.8 | 14.74 | 1.00 / 0.78 | - | odom_tf_prediction 0.99, previous_delta 0.01 |
| F2 rep1 | 2788/3261 (0.85) | 0.221 | 0.223 | 0.49 | 0.000 | 0.145 | 0.3 | 0.01 | 1.00 / 0.62 | 0.033 / 67.9 | odom_tf_prediction 0.99, previous_delta 0.01 |
| F2 rep2 | 3053/3261 (0.94) | 0.231 | 0.226 | 0.53 | 0.038 | 0.101 | 0.3 | 0.01 | 1.00 / 0.63 | 0.033 / 76.5 | odom_tf_prediction 0.99, previous_delta 0.01 |
| F2 rep3 | 2978/3261 (0.91) | 0.261 | 0.253 | 0.59 | 0.086 | 0.170 | 0.4 | 0.01 | 1.00 / 0.62 | 0.034 / 75.6 | odom_tf_prediction 0.99, previous_delta 0.01 |
| VIO alone | - | 1.841 | 0.801 | 4.25 | 0.578 | - | - | 4.25 | - | - | - |

Definitions. ATE: RMSE of the absolute position error (no alignment) over the published poses; stretch: GT abs(x) < 50 m. lost fraction: share of the scan times (every 0.1 s over the recording) at which the nearest published pose is more than 0.5 s away or has an error above 0.5 m (single dropped scans are bridged by their neighbours). strict lost fraction: share of the 3261 scans with no pose for that scan or an error above 0.5 m (nothing bridged). longest gap: longest time between two consecutive published poses (interior only). coverage: published poses / 3261 scans. flagged: share of scans with the degeneracy flag (threshold from the run), inside / outside the stretch. remap removed: translation removed by solution remapping, per remapped scan (mean) and summed. VIO alone: vio_odom.tum of the F2 run, anchored at the GT pose of its first message.

VIO alone ATE over 6 runs (F2_rep1, F2_rep2, F2_rep3, F1_rep1, F1_rep2, F1_rep3): min 1.434, max 2.593, mean 1.979 m. The table row is F2_rep1.
