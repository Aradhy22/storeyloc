| config | published/scans (coverage) | ATE all [m] | ATE stretch abs(x)<20 [m] | max err [m] | lost fraction | strict lost fraction | longest gap [s] | final err [m] | flagged (stretch / outside) | remap removed [m] mean / sum | seed sources |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L1 NDT+IMU | 2541/2541 (1.00) | 23.665 | 11.404 | 58.83 | 0.690 | 0.690 | 0.1 | 58.82 | - | - | imu_preintegration 0.99, previous_delta 0.01 |
| L2 GICP+IMU | 2280/2541 (0.90) | 16.976 | 17.078 | 59.29 | 0.789 | 0.789 | 0.2 | 8.54 | 1.00 / 0.38 | - | imu_preintegration 0.88, previous_delta 0.12 |
| F2 GICP+VIO seed+remap | 2486/2541 (0.98) | 0.021 | 0.033 | 0.07 | 0.000 | 0.022 | 0.3 | 0.01 | 1.00 / 0.15 | 0.017 / 19.3 | odom_tf_prediction 0.99, previous_delta 0.01 |
| VIO alone | - | 0.663 | 0.603 | 1.52 | 0.402 | - | - | 1.50 | - | - | - |

Definitions. ATE: RMSE of the absolute position error (no alignment) over the published poses; stretch: GT abs(x) < 20 m. lost fraction: share of the scan times (every 0.1 s over the recording) at which the nearest published pose is more than 0.5 s away or has an error above 0.5 m (single dropped scans are bridged by their neighbours). strict lost fraction: share of the 2541 scans with no pose for that scan or an error above 0.5 m (nothing bridged). longest gap: longest time between two consecutive published poses (interior only). coverage: published poses / 2541 scans. flagged: share of scans with the degeneracy flag (threshold from the run), inside / outside the stretch. remap removed: translation removed by solution remapping, per remapped scan (mean) and summed. VIO alone: vio_odom.tum of the F2 run, anchored at the GT pose of its first message.

VIO alone ATE over 1 runs (F2_r30): min 0.663, max 0.663, mean 0.663 m. The table row is F2_r30.
