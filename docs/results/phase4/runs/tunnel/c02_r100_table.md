| config | published/scans (coverage) | ATE all [m] | ATE stretch abs(x)<20 [m] | max err [m] | lost fraction | strict lost fraction | longest gap [s] | final err [m] | flagged (stretch / outside) | remap removed [m] mean / sum | seed sources |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L1 NDT+IMU | 2541/2541 (1.00) | 0.034 | 0.038 | 0.12 | 0.000 | 0.000 | 0.1 | 0.01 | - | - | imu_preintegration 1.00, previous_delta 0.00 |
| L2 GICP+IMU | 1990/2541 (0.78) | 1.215 | 1.968 | 18.18 | 0.251 | 0.251 | 0.2 | 18.18 | 0.89 / 0.12 | - | imu_preintegration 0.86, previous_delta 0.14 |
| F2 GICP+VIO seed+remap | 2462/2541 (0.97) | 0.020 | 0.032 | 0.09 | 0.000 | 0.031 | 0.3 | 0.01 | 0.97 / 0.15 | 0.016 / 17.3 | odom_tf_prediction 0.98, previous_delta 0.01 |
| VIO alone | - | 0.760 | 0.647 | 1.86 | 0.394 | - | - | 1.86 | - | - | - |

Definitions. ATE: RMSE of the absolute position error (no alignment) over the published poses; stretch: GT abs(x) < 20 m. lost fraction: share of the scan times (every 0.1 s over the recording) at which the nearest published pose is more than 0.5 s away or has an error above 0.5 m (single dropped scans are bridged by their neighbours). strict lost fraction: share of the 2541 scans with no pose for that scan or an error above 0.5 m (nothing bridged). longest gap: longest time between two consecutive published poses (interior only). coverage: published poses / 2541 scans. flagged: share of scans with the degeneracy flag (threshold from the run), inside / outside the stretch. remap removed: translation removed by solution remapping, per remapped scan (mean) and summed. VIO alone: vio_odom.tum of the F2 run, anchored at the GT pose of its first message.

VIO alone ATE over 1 runs (F2_r100): min 0.760, max 0.760, mean 0.760 m. The table row is F2_r100.
