| run | map | registration | IMU | ATE abs RMSE / max [cm] | ATE SE3-aligned RMSE [cm] | featureless RMSE [cm] | rest RMSE [cm] | RPE@1m RMSE [cm] | yaw RMSE [deg] | reject % | lost | align time med / p95 [ms] | CPU [% core] | poses |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A_NDT_OMP_false | A | NDT_OMP | false | 4.6 / 10.1 | 4.3 | 5.2 | 4.3 | 2.4 | 0.18 | 0.0 | 0 | 3 / 5 | 42 | 1309 |
| A_NDT_OMP_true | A | NDT_OMP | true | 4.5 / 10.0 | 4.2 | 5.1 | 4.3 | 2.5 | 0.08 | 0.0 | 0 | 2 / 4 | 32 | 1309 |
| A_SMALL_GICP_false | A | SMALL_GICP | false | 1.7 / 4.3 | 1.7 | 1.5 | 1.8 | 1.1 | 0.05 | 0.0 | 0 | 15 / 17 | 137 | 1309 |
| A_SMALL_GICP_true | A | SMALL_GICP | true | 1.7 / 4.2 | 1.6 | 1.4 | 1.7 | 1.0 | 0.05 | 0.0 | 0 | 15 / 16 | 109 | 1309 |
| A_mapserver_SMALL_GICP_true | A | mapserver_SMALL_GICP | true | 1.9 / 5.0 | 1.8 | 1.3 | 2.1 | 1.0 | 0.05 | 0.0 | 0 | 2 / 3 | 34 | 1309 |
| B_NDT_OMP_false | B | NDT_OMP | false | 2.8 / 18.3 | 2.7 | 2.1 | 3.0 | 3.2 | 0.15 | 0.0 | 0 | 3 / 8 | 38 | 1309 |
| B_NDT_OMP_true | B | NDT_OMP | true | 2.6 / 5.6 | 2.5 | 2.0 | 2.8 | 1.6 | 0.07 | 0.0 | 0 | 2 / 4 | 32 | 1309 |
| B_SMALL_GICP_false | B | SMALL_GICP | false | 0.3 / 1.1 | 0.3 | 0.4 | 0.3 | 0.3 | 0.01 | 0.0 | 0 | 15 / 17 | 149 | 1309 |
| B_SMALL_GICP_true | B | SMALL_GICP | true | 0.3 / 1.0 | 0.3 | 0.4 | 0.3 | 0.3 | 0.01 | 0.0 | 0 | 14 / 16 | 114 | 1309 |
| robust_A_large | robust_A_large | - | - | 2.1 / 41.1 | 2.1 | 1.4 | 2.3 | 11.0 | 1.62 | 2.6 | 0 | 15 / 17 | 113 | 1275 |
| robust_A_small | robust_A_small | - | - | 1.7 / 4.2 | 1.6 | 1.4 | 1.7 | 1.0 | 0.05 | 0.0 | 0 | 14 / 16 | 109 | 1309 |
| robust_B_large | robust_B_large | - | - | 1.1 / 38.3 | 1.1 | 0.4 | 1.3 | 5.2 | 0.48 | 1.0 | 0 | 14 / 15 | 114 | 1296 |
| robust_B_small | robust_B_small | - | - | 0.3 / 1.0 | 0.3 | 0.4 | 0.3 | 0.3 | 0.01 | 0.0 | 0 | 14 / 16 | 114 | 1309 |

fitness_score distribution (alignment.csv, all scans incl. rejected)

| run | p50 | p90 | p99 | max |
|---|---|---|---|---|
| A_NDT_OMP_false | 0.003 | 0.014 | 0.025 | 0.030 |
| A_NDT_OMP_true | 0.003 | 0.013 | 0.025 | 0.030 |
| A_SMALL_GICP_false | 0.009 | 0.018 | 0.032 | 0.037 |
| A_SMALL_GICP_true | 0.009 | 0.018 | 0.032 | 0.037 |
| A_mapserver_SMALL_GICP_true | 0.009 | 0.020 | 0.032 | 0.037 |
| B_NDT_OMP_false | 0.002 | 0.011 | 0.023 | 0.031 |
| B_NDT_OMP_true | 0.002 | 0.010 | 0.023 | 0.027 |
| B_SMALL_GICP_false | 0.008 | 0.016 | 0.030 | 0.036 |
| B_SMALL_GICP_true | 0.008 | 0.016 | 0.030 | 0.036 |
| robust_A_large | 0.009 | 0.019 | 12.111 | 77.819 |
| robust_A_small | 0.009 | 0.018 | 0.032 | 0.037 |
| robust_B_large | 0.008 | 0.016 | 0.035 | 2.718 |
| robust_B_small | 0.008 | 0.016 | 0.030 | 0.036 |
